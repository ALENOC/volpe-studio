//! Continuous Fox acquisition with a latest-frame mailbox.

use std::{
    path::PathBuf,
    sync::{
        mpsc::{self, Receiver, TryRecvError},
        Arc, Condvar, Mutex,
    },
    thread,
    time::Instant,
};

use volpe_device::Frame;
use volpe_geom::{cloud::PointCloud, pose::Pose};
use volpe_recon::{dense::{downsample_depth, scale_intrinsics}, table::{Platform, PlatformFinder}};

use super::{color::ColorFrame, Args, CameraInput, Report, Sample, Session};

/// Progress of the turntable recognition during the preview.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum PlatformState {
    /// No turntable volume: the whole view is scanned.
    #[default]
    Off,
    /// Looking at the empty turntable; share of the needed frames seen.
    Searching(f32),
    /// Recognized, with its radius in millimetres.
    Ready(f64),
}

/// Stage of an acquisition session.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Mode {
    #[default]
    Preview,
    Recording,
    Paused,
    Saving,
    Finished,
    Cancelled,
}

/// Live tracking feedback for the latest processed frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TrackingStatus {
    #[default]
    Idle,
    Tracking,
    Recovered,
    NoDepth,
    Lost,
}

/// An oriented camera-A preview in row-major grayscale.
pub struct Preview {
    pub width: usize,
    pub height: usize,
    pub gray: Vec<u8>,
}

/// Latest session state. Reading it takes at most one pending preview frame.
pub struct Update {
    pub mode: Mode,
    pub ready: bool,
    pub preview: Option<Preview>,
    pub cloud: Option<PointCloud>,
    pub is_preview_cloud: bool,
    /// Where the scanner is: turns model coordinates into what the camera sees.
    pub pose: Option<Pose>,
    pub tracking: TrackingStatus,
    pub frame_points: usize,
    pub decode_ms: u32,
    pub fps: f32,
    pub report: Report,
    pub distance_mm: Option<f32>,
    pub overexposed_ratio: f32,
    pub mean_luma: f32,
    pub camera_error: Option<String>,
    pub save_error: Option<String>,
    pub saved_copy: Option<Saved>,
    pub platform: PlatformState,
    /// Recording was paused because the frame limit was reached.
    pub limit_reached: bool,
    /// The background stood still while the object turned, so it was left out.
    pub background_dropped: bool,
}

/// The scan saved by an explicit save request.
pub struct Saved {
    pub path: PathBuf,
    pub report: Report,
}

struct SaveRequest {
    path: PathBuf,
    finish: bool,
}

#[derive(Default)]
struct Queue {
    mode: Mode,
    epoch: u64,
    ready: bool,
    latest: Option<(Frame, Option<ColorFrame>)>,
    preview: Option<Preview>,
    cloud: Option<PointCloud>,
    is_preview_cloud: bool,
    pose: Option<Pose>,
    tracking: TrackingStatus,
    frame_points: usize,
    decode_ms: u32,
    fps: f32,
    report: Report,
    distance_mm: Option<f32>,
    overexposed_ratio: f32,
    mean_luma: f32,
    pending_brightness: Option<u8>,
    pending_sensitivity: Option<u8>,
    platform: PlatformState,
    platform_changed: bool,
    limit_reached: bool,
    background_dropped: bool,
    camera_error: Option<String>,
    save_error: Option<String>,
    output: Option<SaveRequest>,
    saved_copy: Option<Saved>,
}

impl Queue {
    fn transition(&mut self, mode: Mode) {
        self.mode = mode;
        self.epoch = self.epoch.wrapping_add(1);
        self.latest = None;
    }

    fn terminal(&self) -> bool {
        matches!(self.mode, Mode::Finished | Mode::Cancelled)
    }
}

#[derive(Default)]
struct Shared {
    queue: Mutex<Queue>,
    wake: Condvar,
}

/// Handle to a camera and reconstruction running on background threads.
/// Dropping the handle shuts down acquisition without requesting an export.
pub struct LiveScan {
    shared: Arc<Shared>,
    result: Receiver<Result<Option<Saved>, String>>,
}

impl LiveScan {
    /// Opens a calibrated preview. The user can start recording after it is ready.
    pub fn start(args: Args, brightness: u8) -> Self {
        let shared = Arc::new(Shared::default());
        let background = Arc::clone(&shared);
        let (send, result) = mpsc::channel();
        thread::spawn(move || {
            let _ = send.send(run(&args, brightness, &background));
        });
        Self { shared, result }
    }

    pub fn record(&self) -> bool {
        let mut q = self.shared.queue.lock().unwrap_or_else(|e| e.into_inner());
        if !q.ready || q.camera_error.is_some() || !matches!(q.mode, Mode::Preview | Mode::Paused) {
            return false;
        }
        q.is_preview_cloud = false;
        q.limit_reached = false;
        if matches!(q.platform, PlatformState::Searching(_)) {
            q.platform = PlatformState::Off;
            q.platform_changed = true;
        }
        q.transition(Mode::Recording);
        self.shared.wake.notify_one();
        true
    }

    pub fn pause(&self) -> bool {
        let mut q = self.shared.queue.lock().unwrap_or_else(|e| e.into_inner());
        if q.mode != Mode::Recording {
            return false;
        }
        q.transition(Mode::Paused);
        self.shared.wake.notify_one();
        true
    }

    /// Updates the camera manual exposure/gain level (`1..=9`) while streaming.
    pub fn set_brightness(&self, level: u8) -> Result<(), String> {
        if volpe_core::brightness::level(level).is_none() {
            return Err("brightness level must be 1..9".into());
        }
        let mut q = self.shared.queue.lock().unwrap_or_else(|e| e.into_inner());
        q.pending_brightness = Some(level);
        Ok(())
    }

    /// Changes how faint a stripe may be (`1..=9`) from the next frame on.
    pub fn set_sensitivity(&self, level: u8) {
        self.shared.queue.lock().unwrap_or_else(|e| e.into_inner()).pending_sensitivity = Some(level.clamp(1, 9));
    }

    /// Starts or restarts the recognition of the empty turntable. Preview only.
    pub fn find_platform(&self) -> bool {
        self.set_platform(PlatformState::Searching(0.0))
    }

    /// Forgets the turntable and scans the whole view again. Preview only.
    pub fn clear_platform(&self) -> bool {
        self.set_platform(PlatformState::Off)
    }

    fn set_platform(&self, state: PlatformState) -> bool {
        let mut q = self.shared.queue.lock().unwrap_or_else(|e| e.into_inner());
        if q.mode != Mode::Preview || q.report.tracked > 0 {
            return false;
        }
        q.platform = state;
        q.platform_changed = true;
        true
    }

    /// Requests a save after at least two frames have been accepted.
    /// A failed write leaves the reconstruction paused so saving can be retried.
    pub fn save(&self, path: PathBuf) -> bool {
        self.request_save(path, true)
    }

    /// Saves the current reconstruction and keeps the recording session paused.
    pub fn save_copy(&self, path: PathBuf) -> bool {
        self.request_save(path, false)
    }

    fn request_save(&self, path: PathBuf, finish: bool) -> bool {
        let mut q = self.shared.queue.lock().unwrap_or_else(|e| e.into_inner());
        if !matches!(q.mode, Mode::Recording | Mode::Paused) || q.report.tracked < 2 {
            return false;
        }
        q.save_error = None;
        q.output = Some(SaveRequest { path, finish });
        q.transition(Mode::Saving);
        self.shared.wake.notify_one();
        true
    }

    /// Stops acquisition and discards the in-memory reconstruction.
    pub fn cancel(&self) {
        let mut q = self.shared.queue.lock().unwrap_or_else(|e| e.into_inner());
        if q.mode != Mode::Saving && !q.terminal() {
            q.transition(Mode::Cancelled);
            self.shared.wake.notify_one();
        }
    }

    pub fn update(&self) -> Update {
        let mut q = self.shared.queue.lock().unwrap_or_else(|e| e.into_inner());
        Update {
            mode: q.mode,
            ready: q.ready,
            preview: q.preview.take(),
            cloud: q.cloud.take(),
            is_preview_cloud: q.is_preview_cloud,
            pose: q.pose,
            tracking: q.tracking,
            frame_points: q.frame_points,
            decode_ms: q.decode_ms,
            fps: q.fps,
            report: q.report,
            distance_mm: q.distance_mm,
            overexposed_ratio: q.overexposed_ratio,
            mean_luma: q.mean_luma,
            camera_error: q.camera_error.clone(),
            save_error: q.save_error.clone(),
            saved_copy: q.saved_copy.take(),
            platform: q.platform,
            limit_reached: q.limit_reached,
            background_dropped: q.background_dropped,
        }
    }

    /// Polls for the saved result, cancellation, or a startup failure.
    pub fn result(&self) -> Option<Result<Option<Saved>, String>> {
        match self.result.try_recv() {
            Ok(result) => Some(result),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => Some(Err("scan worker stopped unexpectedly".into())),
        }
    }
}

impl Drop for LiveScan {
    fn drop(&mut self) {
        let mut q = self.shared.queue.lock().unwrap_or_else(|e| e.into_inner());
        if !q.terminal() {
            q.transition(Mode::Cancelled);
            self.shared.wake.notify_one();
        }
    }
}

fn run(args: &Args, brightness: u8, shared: &Shared) -> Result<Option<Saved>, String> {
    let mut session = Session::open(args)?;
    if shared.queue.lock().unwrap_or_else(|e| e.into_inner()).terminal() {
        return Ok(None);
    }
    let camera = CameraInput::open(session.serial.as_deref(), brightness, args.color)?;
    thread::scope(|scope| {
        let capture = scope.spawn(|| acquire(camera, shared));
        let result = reconstruct(&mut session, shared);
        {
            let mut q = shared.queue.lock().unwrap_or_else(|e| e.into_inner());
            if !q.terminal() {
                q.transition(Mode::Finished);
            }
        }
        capture.join().map_err(|_| "camera worker stopped unexpectedly".to_owned())?;
        result
    })
}

fn acquire(mut source: CameraInput, shared: &Shared) {
    loop {
        let pending_b = {
            let mut q = shared.queue.lock().unwrap_or_else(|e| e.into_inner());
            if q.terminal() {
                return;
            }
            q.pending_brightness.take()
        };
        if let Some(level) = pending_b {
            if let Err(e) = source.set_brightness(level) {
                shared.queue.lock().unwrap_or_else(|e| e.into_inner()).camera_error = Some(e);
            }
        }
        let frame = source.next().and_then(|f| f.decode());
        let mut q = shared.queue.lock().unwrap_or_else(|e| e.into_inner());
        if q.terminal() {
            return;
        }
        let (frame, b) = match frame {
            Ok(f) => f,
            Err(e) => {
                q.camera_error = Some(e);
                if q.mode == Mode::Recording {
                    q.transition(Mode::Paused);
                } else {
                    q.latest = None;
                }
                shared.wake.notify_one();
                return;
            }
        };
        let total = frame.data.len().max(1);
        let mut over = 0usize;
        let mut sum = 0u64;
        for &px in &frame.data {
            sum += u64::from(px);
            if px >= 250 {
                over += 1;
            }
        }
        q.overexposed_ratio = over as f32 / total as f32;
        q.mean_luma = sum as f32 / total as f32;
        q.ready = true;
        q.preview = Some(downsample(&frame));
        if q.mode != Mode::Saving {
            q.latest = Some((frame, b));
            shared.wake.notify_one();
        }
    }
}

fn downsample(frame: &Frame) -> Preview {
    let width = frame.width.div_ceil(4);
    let height = frame.height.div_ceil(4);
    let mut gray = Vec::with_capacity(width * height);
    // Process() rotates Camera A 180 deg into the Fox calibration frame; undo that
    // rotation here so the live camera monitor displays upright to the user.
    for row in frame.data.chunks_exact(frame.width).step_by(4).rev() {
        gray.extend(row.iter().step_by(4).rev().copied());
    }
    Preview { width, height, gray }
}

enum Work {
    Frame(Frame, Option<ColorFrame>, Mode, u64),
    Save(SaveRequest),
    Stop,
}

fn next_work(shared: &Shared) -> Work {
    let mut q = shared.queue.lock().unwrap_or_else(|e| e.into_inner());
    loop {
        if q.terminal() {
            return Work::Stop;
        }
        if q.mode == Mode::Saving {
            let request = q.output.take().expect("saving mode has a destination");
            return Work::Save(request);
        }
        if let Some((frame, b)) = q.latest.take() {
            return Work::Frame(frame, b, q.mode, q.epoch);
        }
        q = shared.wake.wait(q).unwrap_or_else(|e| e.into_inner());
    }
}

fn reconstruct(session: &mut Session, shared: &Shared) -> Result<Option<Saved>, String> {
    let mut last_frame_at: Option<Instant> = None;
    let mut last_preview_at: Option<Instant> = None;
    let mut fps_ema = 0.0f32;
    let mut prev_status = TrackingStatus::Idle;
    let mut finder: Option<PlatformFinder> = None;
    let scan_log = std::env::var_os("VOLPE_SCAN_LOG").is_some();
    loop {
        match next_work(shared) {
            Work::Stop => return Ok(None),
            Work::Save(request) => {
                let result = session.finish(&request.path);
                if scan_log {
                    match &result {
                        Ok(r) => eprintln!(
                            "volpe-scan: saved {} pts ({} tracked, {} rec, {} no_depth, {} lost) -> {}",
                            r.points, r.tracked, r.recovered, r.no_depth, r.lost, request.path.display(),
                        ),
                        Err(e) => eprintln!("volpe-scan: save failed: {e}"),
                    }
                }
                let mut q = shared.queue.lock().unwrap_or_else(|e| e.into_inner());
                if let Some(saved) = finish_save(&mut q, request, result) {
                    return Ok(Some(saved));
                }
            }
            Work::Frame(frame, b, mode, epoch) => {
                {
                    let mut q = shared.queue.lock().unwrap_or_else(|e| e.into_inner());
                    if let Some(level) = q.pending_sensitivity.take() {
                        session.options.sensitivity = level;
                    }
                    if std::mem::take(&mut q.platform_changed) {
                        session.options.platform = None;
                        finder = matches!(q.platform, PlatformState::Searching(_)).then(PlatformFinder::default);
                    }
                }
                let t0 = Instant::now();
                let depth = session.depth(&frame.data, frame.width, frame.height);
                let decode_ms = t0.elapsed().as_millis().min(u32::MAX as u128) as u32;
                let now = Instant::now();
                if let Some(prev) = last_frame_at {
                    let dt = now.duration_since(prev).as_secs_f32();
                    if dt > 1e-4 {
                        let inst = (1.0 / dt).clamp(0.1, 60.0);
                        fps_ema = if fps_ema == 0.0 { inst } else { 0.7 * fps_ema + 0.3 * inst };
                    }
                }
                last_frame_at = Some(now);

                let (distance, raw_points) = depth
                    .as_ref()
                    .ok()
                    .map(|map| {
                        let mut samples: Vec<_> = map.depth.iter().copied().filter(|&z| z > 0.0).collect();
                        let count = samples.len();
                        let med = (!samples.is_empty()).then(|| {
                            let mid = count / 2;
                            *samples.select_nth_unstable_by(mid, f32::total_cmp).1
                        });
                        (med, count)
                    })
                    .unwrap_or((None, 0));

                if mode == Mode::Recording {
                    let fallback_preview = if session.report.tracked == 0 {
                        depth.as_ref().ok().and_then(|map| session.preview_cloud(map, b.as_ref()))
                    } else {
                        None
                    };
                    let sample = session.prepare_next(depth, b.as_ref());
                    let mut q = shared.queue.lock().unwrap_or_else(|e| e.into_inner());
                    if q.epoch != epoch {
                        continue;
                    }
                    q.distance_mm = distance;
                    q.frame_points = raw_points;
                    q.decode_ms = decode_ms;
                    q.fps = fps_ema;
                    let sample = sample?;
                    let sample_overlap = match &sample {
                        Sample::Dense(d) => d.tracked.overlap,
                        Sample::Tracked(_, t, _) => t.overlap,
                        Sample::NoDepth | Sample::Lost => 0.0,
                    };
                    q.tracking = match &sample {
                        Sample::Tracked(_, t, _) if t.recovered => TrackingStatus::Recovered,
                        Sample::Tracked(_, _, _) => TrackingStatus::Tracking,
                        Sample::Dense(d) if d.tracked.recovered => TrackingStatus::Recovered,
                        Sample::Dense(_) => TrackingStatus::Tracking,
                        Sample::NoDepth => TrackingStatus::NoDepth,
                        Sample::Lost => TrackingStatus::Lost,
                    };
                    let tracked_before = session.report.tracked;
                    let foreground = session.options.foreground;
                    session.integrate(sample)?;
                    q.background_dropped |= session.options.foreground && !foreground;
                    q.pose = session.dense_tracker.last_pose();
                    if session.report.tracked != tracked_before {
                        let due = session.report.tracked <= 3
                            || last_preview_at.is_none_or(|t| t.elapsed() >= std::time::Duration::from_millis(150));
                        if due {
                            let (cloud, total_pts) = session.live_preview(24_000);
                            q.cloud = Some(cloud);
                            q.is_preview_cloud = false;
                            q.report = Report { points: total_pts, ..session.report };
                            last_preview_at = Some(Instant::now());
                        } else {
                            q.report = Report { points: session.live_point_count(), ..session.report };
                        }
                    } else if session.report.tracked == 0 {
                        if let Some(cloud) = fallback_preview {
                            q.cloud = Some(cloud);
                            q.is_preview_cloud = true;
                        }
                        q.report = Report { points: 0, ..session.report };
                    } else {
                        q.report = Report { points: session.live_point_count(), ..session.report };
                    }
                    if scan_log {
                        let rec_frames = q.report.tracked + q.report.no_depth + q.report.lost;
                        if matches!(q.tracking, TrackingStatus::Lost | TrackingStatus::Recovered)
                            || q.tracking != prev_status
                            || rec_frames % 5 == 0
                        {
                            let total_ms = t0.elapsed().as_millis();
                            let cam = session.last_camera_pos().unwrap_or([0.0; 3]);
                            eprintln!(
                                "volpe-scan: {:?} dec={}ms tot={}ms fps={:.1} ov={:.2} cam=({:.0},{:.0},{:.0}) raw={} tracked={} rec={} lost={} pts={}",
                                q.tracking, decode_ms, total_ms, fps_ema, sample_overlap,
                                cam[0], cam[1], cam[2],
                                raw_points, q.report.tracked, q.report.recovered, q.report.lost, q.report.points,
                            );
                        }
                        prev_status = q.tracking;
                    }
                    if session.report.tracked >= session.options.frame_limit {
                        q.limit_reached = true;
                        q.transition(Mode::Paused);
                    }
                } else {
                    if let (Some(search), Ok(map)) = (&mut finder, &depth) {
                        let range = (session.range.near, session.range.far);
                        let (small, w, _) = downsample_depth(&map.depth, map.width, map.height, 4, range);
                        let found = search.push(Platform::detect(&small, w, scale_intrinsics(session.intrinsics, 4)));
                        let mut q = shared.queue.lock().unwrap_or_else(|e| e.into_inner());
                        // A request made meanwhile wins over this frame.
                        if !q.platform_changed {
                            q.platform = match found {
                                Some(platform) => PlatformState::Ready(platform.radius),
                                None => PlatformState::Searching(search.progress()),
                            };
                            if found.is_some() {
                                session.options.platform = found;
                                finder = None;
                            }
                        }
                    }
                    let preview_cloud = if matches!(mode, Mode::Preview | Mode::Paused) && session.report.tracked == 0 {
                        depth.ok().and_then(|map| session.preview_cloud(&map, b.as_ref()))
                    } else {
                        None
                    };
                    let mut q = shared.queue.lock().unwrap_or_else(|e| e.into_inner());
                    if q.epoch != epoch {
                        continue;
                    }
                    q.distance_mm = distance;
                    q.frame_points = raw_points;
                    q.decode_ms = decode_ms;
                    q.fps = fps_ema;
                    q.tracking = if raw_points > 0 { TrackingStatus::Tracking } else { TrackingStatus::NoDepth };
                    if let Some(cloud) = preview_cloud {
                        q.cloud = Some(cloud);
                        q.is_preview_cloud = true;
                    }
                }
            }
        }
    }
}

fn finish_save(q: &mut Queue, request: SaveRequest, result: Result<Report, String>) -> Option<Saved> {
    if q.terminal() {
        return None;
    }
    match result {
        Ok(report) => {
            let saved = Saved { path: request.path, report };
            if request.finish {
                return Some(saved);
            }
            q.saved_copy = Some(saved);
        }
        Err(error) => q.save_error = Some(error),
    }
    q.transition(Mode::Paused);
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn saving_copy_keeps_the_session_and_a_failed_save_can_be_retried() {
        let shared = Arc::new(Shared::default());
        let (_send, result) = mpsc::channel();
        let live = LiveScan { shared: shared.clone(), result };
        shared.queue.lock().unwrap().ready = true;
        assert!(live.record());
        shared.queue.lock().unwrap().report.tracked = 4;
        assert!(live.save_copy("copy.ply".into()));
        let Work::Save(request) = next_work(&shared) else { panic!("save was not queued") };
        let report = Report { tracked: 4, points: 400, ..Report::default() };
        assert!(finish_save(&mut shared.queue.lock().unwrap(), request, Ok(report)).is_none());
        let update = live.update();
        assert_eq!(update.mode, Mode::Paused);
        assert_eq!(update.saved_copy.unwrap().path, PathBuf::from("copy.ply"));
        assert!(live.record());
        assert_eq!(live.update().report.tracked, 4);
        assert!(live.save_copy("existing.ply".into()));
        let Work::Save(request) = next_work(&shared) else { panic!("save was not queued") };
        finish_save(&mut shared.queue.lock().unwrap(), request, Err("already exists".into()));
        let update = live.update();
        assert_eq!(update.mode, Mode::Paused);
        assert_eq!(update.save_error.as_deref(), Some("already exists"));
        assert!(live.save("done.ply".into()));
        let Work::Save(request) = next_work(&shared) else { panic!("save was not queued") };
        assert_eq!(finish_save(&mut shared.queue.lock().unwrap(), request, Ok(report)).unwrap().path, PathBuf::from("done.ply"));
    }
}

//! Fox capture and pose-aware fusion of sparse measured points.

use std::{fs::File, io::BufWriter, path::{Path, PathBuf}};

use volpe_core::{calib, sonix::{FOX_CAMERA_A_PID, FOX_CAMERA_B_PID, SONIX_VID}};
use volpe_device::{process, v4l2::V4l2Source, Frame, FrameSource, RawFrame, Side};
use volpe_geom::{cloud::PointCloud, gridfuse::GridFuse, normals};
use volpe_io::{ply, Mesh};
use volpe_oneshot::{decode::ScanRange, device, fox::{DecodeQuality, Decoder, DepthMap, Error}, undistort};
use volpe_recon::{
    backdrop::{background_start, clear_ragged_edges, keep_foreground, StillBackground},
    dense::{downsample_depth, scale_intrinsics, DenseTracker},
    sparse::{back_project, Tracked, Tracker},
    vmap::Intrinsics,
};
use frames::FrameSet;
use volpe_recon::{table::Platform, texture_track::{Features, TextureTracker}};
use volpe_tsdf::{DepthImage, Intrinsics as TsdfIntrinsics, Pose as TsdfPose, Tsdf};

use crate::{err, ext, read_gray_frame, read_pfm};

pub mod live;
mod color;
pub mod photo;
pub mod texture;
pub mod frames;
pub mod repair;
mod trajectory;

/// Settings shared by captured and replayed scans.
pub struct Args {
    pub calibration: PathBuf,
    pub output: PathBuf,
    pub voxel: f32,
    pub range: ScanRange,
    /// Sample the paired texture camera.
    pub color: bool,
    pub options: Options,
}

/// Capture and tracking choices of a scan.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Options {
    /// Decode weaker stripes and smaller surface patches at a higher cost per frame.
    pub fine: bool,
    /// From 1 (bright surfaces, little noise) to 9 (dark surfaces, more noise).
    pub sensitivity: u8,
    /// Register at twice the resolution: steadier stitching, fewer frames per second.
    pub stitching: bool,
    /// Also follow the printed or painted texture seen by camera B.
    pub texture: bool,
    /// Recording pauses once this many frames are registered.
    pub frame_limit: usize,
    /// Scan volume above a recognized turntable.
    pub platform: Option<Platform>,
    /// Scan only the object in front, not what stands behind it.
    pub foreground: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self { fine: false, sensitivity: 5, stitching: false, texture: false, frame_limit: DEFAULT_FRAME_LIMIT, platform: None, foreground: false }
    }
}

/// Registered frames allowed in one scan, and with the extended limit.
pub const DEFAULT_FRAME_LIMIT: usize = 2_000;
pub const EXTENDED_FRAME_LIMIT: usize = 5_000;

/// Result of registering and fusing a sequence into a PLY point cloud.
#[derive(Debug, Clone, Copy, Default)]
pub struct Report {
    pub tracked: usize,
    pub recovered: usize,
    pub no_depth: usize,
    pub lost: usize,
    pub points: usize,
    pub colored_points: usize,
    pub loop_closures: usize,
    /// Percent of the surface that was recorded twice.
    pub doubled: u8,
}

struct Session {
    decoder: Decoder,
    intrinsics: Intrinsics,
    tracker: Tracker,
    dense_tracker: DenseTracker,
    tsdf: Tsdf,
    dense_mode: Option<bool>,
    last_live_points: usize,
    trajectory: trajectory::Trajectory,
    fusion: GridFuse,
    voxel: f32,
    range: ScanRange,
    options: Options,
    texture_tracker: TextureTracker,
    frames: Option<FrameSet>,
    still_background: StillBackground,
    /// Depth, width and pose of the last registered frame, for the live view.
    last_view: Option<(Vec<f32>, usize, volpe_geom::pose::Pose)>,
    /// Where the background started in the last view that showed one.
    background: Option<f32>,
    serial: Option<String>,
    camera_b: Option<color::CameraB>,
    report: Report,
}

struct DenseSample {
    fuse_depth: Vec<f32>,
    fuse_w: usize,
    fuse_h: usize,
    track_depth: Vec<f32>,
    track_w: usize,
    track_h: usize,
    colors: Option<Vec<Option<[u8; 3]>>>,
    features: Option<Features>,
    tracked: Tracked,
    anchors_cloud: PointCloud,
}

enum Sample {
    NoDepth,
    Lost,
    Tracked(PointCloud, Tracked, Option<Vec<Option<[u8; 3]>>>),
    Dense(DenseSample),
}

impl Sample {
    fn tracked(&self) -> Option<Tracked> {
        match self {
            Self::Tracked(_, t, _) => Some(*t),
            Self::Dense(d) => Some(d.tracked),
            Self::NoDepth | Self::Lost => None,
        }
    }
}

impl Session {
    fn open(args: &Args) -> Result<Self, String> {
        if !args.voxel.is_finite() || args.voxel < 0.05 {
            return Err("scan voxel size must be at least 0.05 mm".into());
        }
        let range = args.range;
        if !(range.near > 0.0 && range.far.is_finite() && range.far > range.near) {
            return Err("scan depth bounds must be finite, positive, and increasing".into());
        }
        let text = std::fs::read_to_string(&args.calibration)
            .map_err(|e| format!("{}: {e}", args.calibration.display()))?;
        let file = device::parse(&text).map_err(|_| "unreadable calibration".to_owned())?;
        let lens = undistort::Intrinsics::from_line(&file.cameras[0]);
        let serial = calib::parse_calib(&text).map_err(err)?.dev_id;
        if args.options.texture && !args.color {
            return Err("texture tracking needs the color camera".into());
        }
        Ok(Self {
            decoder: Decoder::new(&file).map_err(err)?,
            intrinsics: Intrinsics {
                fx: f64::from(lens.fx), fy: f64::from(lens.fy),
                cx: f64::from(lens.cx), cy: f64::from(lens.cy),
            },
            tracker: Tracker::default(),
            dense_tracker: DenseTracker::default(),
            tsdf: frames::new_volume(args.voxel),
            dense_mode: None,
            last_live_points: 0,
            trajectory: trajectory::Trajectory::new().map_err(|e| format!("cannot store scan frames: {e}"))?,
            fusion: GridFuse::new(args.voxel, [f32::NEG_INFINITY; 3], [f32::INFINITY; 3]),
            voxel: args.voxel,
            range,
            options: args.options,
            texture_tracker: TextureTracker::default(),
            frames: None,
            still_background: StillBackground::default(),
            background: None,
            last_view: None,
            serial,
            camera_b: args.color.then(|| color::CameraB::new(&file)).transpose()?,
            report: Report::default(),
        })
    }

    fn depth(&self, gray: &[u8], width: usize, height: usize) -> Result<DepthMap, Error> {
        let quality = DecodeQuality::Level { sensitivity: self.options.sensitivity, fine: self.options.fine };
        self.decoder.decode_with_quality(gray, width, height, self.range, quality)
    }

    /// Image reduction used for tracking.
    fn track_step(&self) -> usize {
        if self.options.stitching { 2 } else { 4 }
    }

    /// Clears depth outside the working range and the turntable volume.
    fn keep_volume(&self, depth: &mut [f32], width: usize) {
        for z in depth.iter_mut() {
            if !self.range.contains(*z) {
                *z = 0.0;
            }
        }
        if let Some(platform) = &self.options.platform {
            platform.mask(depth, width, self.intrinsics);
        }
        if self.options.foreground {
            keep_foreground(depth, self.background);
        }
        clear_ragged_edges(depth, width, 0.6);
    }

    fn image(&mut self, width: usize, height: usize, gray: &[u8], b: Option<&color::ColorFrame>) -> Result<(), String> {
        let frame = self.depth(gray, width, height);
        let sample = self.prepare_next(frame, b)?;
        self.integrate(sample)
    }

    /// Prepares the next frame of the sequence, in order.
    fn prepare_next(&mut self, frame: Result<DepthMap, Error>, b: Option<&color::ColorFrame>) -> Result<Sample, String> {
        if let Ok(map) = &frame {
            self.watch_background(&map.depth);
        }
        self.prepare_frame(frame, b)
    }

    fn prepare_frame(&self, frame: Result<DepthMap, Error>, b: Option<&color::ColorFrame>) -> Result<Sample, String> {
        match frame {
            Ok(map) => self.prepare_depth(map.width, map.height, map.depth, b),
            Err(Error::NoMatches) => Ok(Sample::NoDepth),
            Err(e) => Err(err(e)),
        }
    }

    fn fuse_colors(&self, depth: &[f32], width: usize, height: usize, k: Intrinsics, b: Option<&color::ColorFrame>) -> Result<Option<Vec<Option<[u8; 3]>>>, String> {
        let Some(camera) = &self.camera_b else {
            return Ok(None);
        };
        let Some(frame) = b else {
            return Err("scan frame is missing its camera-B image".into());
        };
        let mut pts = Vec::new();
        let mut idx = Vec::new();
        for v in 0..height {
            for u in 0..width {
                let z = depth[v * width + u];
                if z.is_finite() && z > 0.0 {
                    pts.push([
                        ((u as f64 - k.cx) / k.fx) as f32 * z,
                        ((v as f64 - k.cy) / k.fy) as f32 * z,
                        z,
                    ]);
                    idx.push(v * width + u);
                }
            }
        }
        let obs = camera.colors(&pts, frame);
        let mut grid = vec![None; width * height];
        for (pix, col) in idx.into_iter().zip(obs) {
            grid[pix] = col;
        }
        Ok(Some(grid))
    }

    fn prepare_depth(&self, width: usize, height: usize, mut depth: Vec<f32>, b: Option<&color::ColorFrame>) -> Result<Sample, String> {
        if (width, height) != (1280, 720) || depth.len() != width * height {
            return Err("depth image dimensions disagree with Fox calibration".into());
        }
        self.keep_volume(&mut depth, width);
        let range_tuple = (self.range.near, self.range.far);
        let (track_depth, tw, th) = downsample_depth(&depth, width, height, self.track_step(), range_tuple);
        let track_k = scale_intrinsics(self.intrinsics, self.track_step());
        if self.dense_mode != Some(false) && DenseTracker::is_trackable(&track_depth, tw, th, track_k) {
            let model_depth = if self.report.tracked >= 1 {
                self.dense_tracker.last_pose().map(|last_pose| {
                    let tsdf_k = TsdfIntrinsics {
                        fx: track_k.fx as f32,
                        fy: track_k.fy as f32,
                        cx: track_k.cx as f32,
                        cy: track_k.cy as f32,
                    };
                    self.tsdf.raster(&tsdf_k, &TsdfPose(last_pose.to_mat4()), tw, th, range_tuple)
                })
            } else {
                None
            };
            let (fuse_depth, fw, fh) = downsample_depth(&depth, width, height, 2, range_tuple);
            let fuse_k = scale_intrinsics(self.intrinsics, 2);
            let colors = self.fuse_colors(&fuse_depth, fw, fh, fuse_k, b)?;
            let features = colors.as_ref().filter(|_| self.options.texture).map(|colors| {
                let gray: Vec<_> = colors.iter().map(|c| c.map(|[r, g, b]| {
                    (0.299 * f32::from(r) + 0.587 * f32::from(g) + 0.114 * f32::from(b)) / 255.0
                })).collect();
                Features::extract(&gray, &fuse_depth, fw, fh, fuse_k)
            });
            let hint = features.as_ref().zip(self.dense_tracker.last_pose())
                .and_then(|(features, last)| self.texture_tracker.estimate(features, last));
            let by_shape = self.dense_tracker
                .estimate_with_hint(&track_depth, tw, th, track_k, model_depth.as_deref(), hint.as_ref());
            // Where the shape says too little, a well supported texture match stands alone.
            let by_texture = || hint.as_ref().filter(|h| h.pins.len() >= 20)
                .map(|h| Tracked { pose: h.pose, overlap: 0.5, recovered: false });
            let Some(tracked) = by_shape.or_else(by_texture) else {
                return Ok(Sample::Lost);
            };
            let mut anchors_cloud = back_project(&track_depth, tw, track_k);
            if anchors_cloud.len() > 400 {
                let step = anchors_cloud.len().div_ceil(400);
                anchors_cloud = PointCloud::new(anchors_cloud.points.into_iter().step_by(step).collect());
            }
            anchors_cloud.normals = vec![[0.0, 0.0, -1.0]; anchors_cloud.len()];
            return Ok(Sample::Dense(DenseSample {
                fuse_depth,
                fuse_w: fw,
                fuse_h: fh,
                track_depth,
                track_w: tw,
                track_h: th,
                colors,
                features,
                tracked,
                anchors_cloud,
            }));
        }
        if self.dense_mode == Some(true) {
            return if depth.iter().any(|&z| z > 0.0) {
                Ok(Sample::Lost)
            } else {
                Ok(Sample::NoDepth)
            };
        }
        let mut cloud = back_project(&depth, width, self.intrinsics);
        if cloud.points.is_empty() {
            return Ok(Sample::NoDepth);
        }
        let Some(tracked) = self.tracker.estimate(&cloud) else {
            return Ok(Sample::Lost);
        };
        cloud.normals = normals::estimate_normals(&cloud, 12);
        normals::orient_towards_viewpoint(&mut cloud, [0.0; 3]);
        let colors = match (&self.camera_b, b) {
            (Some(camera), Some(frame)) => Some(camera.colors(&cloud.points, frame)),
            (Some(_), None) => return Err("scan frame is missing its camera-B image".into()),
            (None, _) => None,
        };
        Ok(Sample::Tracked(cloud, tracked, colors))
    }

    fn preview_cloud(&self, map: &DepthMap, b: Option<&color::ColorFrame>) -> Option<PointCloud> {
        if (map.width, map.height) != (1280, 720) || map.depth.len() != map.width * map.height {
            return None;
        }
        let range_tuple = (self.range.near, self.range.far);
        let mut depth = map.depth.clone();
        self.keep_volume(&mut depth, map.width);
        let (ds, dw, dh) = downsample_depth(&depth, map.width, map.height, 2, range_tuple);
        let k_ds = scale_intrinsics(self.intrinsics, 2);
        let mut cloud = back_project(&ds, dw, k_ds);
        if cloud.points.is_empty() {
            return None;
        }
        let _ = dh;
        if cloud.points.len() > 15_000 {
            let step = cloud.points.len().div_ceil(15_000);
            cloud = PointCloud::new(cloud.points.into_iter().step_by(step).collect());
        }
        if let (Some(camera), Some(frame)) = (&self.camera_b, b) {
            let obs = camera.colors(&cloud.points, frame);
            cloud.colors = obs.into_iter().map(|c| c.unwrap_or([180, 180, 180])).collect();
        }
        Some(cloud)
    }

    fn live_preview(&mut self, limit: usize) -> (PointCloud, usize) {
        if self.dense_mode == Some(true) {
            let min_w = if self.report.tracked >= 20 { 2.0 } else if self.report.tracked >= 3 { 1.2 } else { 0.0 };
            let (mut pts, mut cols, mut total) = self.tsdf.preview_surface(min_w, limit);
            if pts.is_empty() && min_w > 0.0 {
                (pts, cols, total) = self.tsdf.preview_surface(0.0, limit);
            }
            self.last_live_points = total;
            let mut cloud = PointCloud::new(pts);
            cloud.normals = cloud.points.iter().map(|&p| self.tsdf.surface_normal(p)).collect();
            cloud.colors = if cols.is_empty() { vec![[240, 151, 77]; cloud.len()] } else { cols };
            self.mark_seen(&mut cloud);
            (cloud, total)
        } else {
            let total = self.fusion.len();
            self.last_live_points = total;
            (self.fusion.preview(limit), total)
        }
    }

    /// Tints the part of the model that the last frame saw.
    fn mark_seen(&self, cloud: &mut PointCloud) {
        let Some((view, width, pose)) = &self.last_view else { return };
        let k = scale_intrinsics(self.intrinsics, self.track_step());
        let height = view.len() / width;
        for (p, color) in cloud.points.iter().zip(&mut cloud.colors) {
            let [x, y, z] = pose.apply(p.map(f64::from));
            let (u, v) = ((x / z * k.fx + k.cx).round(), (y / z * k.fy + k.cy).round());
            if z <= 0.0 || u < 0.0 || v < 0.0 || u >= *width as f64 || v >= height as f64 {
                continue;
            }
            let seen = view[v as usize * width + u as usize];
            if seen > 0.0 && (f64::from(seen) - z).abs() < 4.0 {
                *color = std::array::from_fn(|i| ((u16::from(color[i]) + 2 * [80, 225, 120][i]) / 3) as u8);
            }
        }
    }

    fn live_point_count(&self) -> usize {
        if self.dense_mode == Some(true) {
            self.last_live_points
        } else {
            self.fusion.len()
        }
    }

    fn last_camera_pos(&self) -> Option<[f64; 3]> {
        self.dense_tracker.last_pose().map(|p| p.inverse().trans)
    }

    fn integrate(&mut self, sample: Sample) -> Result<(), String> {
        match sample {
            Sample::NoDepth => {
                self.report.no_depth += 1;
                return Ok(());
            }
            Sample::Lost => {
                self.dense_tracker.note_lost();
                self.report.lost += 1;
                return Ok(());
            }
            Sample::Dense(dense) => {
                self.dense_mode = Some(true);
                let track_k = scale_intrinsics(self.intrinsics, self.track_step());
                let fuse_k = scale_intrinsics(self.intrinsics, 2);
                self.trajectory
                    .append(&dense.anchors_cloud, dense.tracked, None)
                    .map_err(|e| format!("cannot store scan frame: {e}"))?;
                self.dense_tracker
                    .accept(&dense.track_depth, dense.track_w, dense.track_h, track_k, dense.tracked);
                if !dense.tracked.recovered {
                    if let Some(features) = &dense.features {
                        self.texture_tracker.accept(features, dense.tracked.pose);
                    }
                    if self.frames.is_none() {
                        let layout = frames::Layout {
                            width: dense.fuse_w, height: dense.fuse_h, intrinsics: fuse_k, voxel: self.voxel, range: self.range,
                        };
                        self.frames = Some(FrameSet::new(layout).map_err(|e| format!("cannot store scan frames: {e}"))?);
                    }
                    if let Some(set) = &mut self.frames {
                        set.push(dense.tracked.pose, &dense.fuse_depth, dense.colors.as_deref())
                            .map_err(|e| format!("cannot store scan frame: {e}"))?;
                    }
                    let tsdf_k = TsdfIntrinsics {
                        fx: fuse_k.fx as f32,
                        fy: fuse_k.fy as f32,
                        cx: fuse_k.cx as f32,
                        cy: fuse_k.cy as f32,
                    };
                    let tsdf_pose = TsdfPose(dense.tracked.pose.to_mat4());
                    let img = DepthImage {
                        width: dense.fuse_w,
                        height: dense.fuse_h,
                        data: &dense.fuse_depth,
                    };
                    let range_tuple = (self.range.near, self.range.far);
                    if let Some(cols) = &dense.colors {
                        self.tsdf.integrate_colored(&tsdf_k, &tsdf_pose, &img, cols, range_tuple);
                    } else {
                        self.tsdf.integrate(&tsdf_k, &tsdf_pose, &img, range_tuple);
                    }
                }
                self.report.tracked += 1;
                self.report.recovered += usize::from(dense.tracked.recovered);
                self.last_view = Some((dense.track_depth.clone(), dense.track_w, dense.tracked.pose));
                if !self.options.foreground && !dense.tracked.recovered
                    && self.still_background.push(&dense.track_depth, dense.track_w, track_k, dense.tracked.pose)
                {
                    self.options.foreground = true;
                    self.retrack()?;
                    self.last_view = None;
                }
                return Ok(());
            }
            Sample::Tracked(cloud, tracked, colors) => {
                self.dense_mode = Some(false);
                self.trajectory.append(&cloud, tracked, colors.as_deref())
                    .map_err(|e| format!("cannot store scan frame: {e}"))?;
                self.tracker.accept(&cloud, tracked);
                let world_from_camera = tracked.pose.inverse();
                for (i, (&p, &n)) in cloud.points.iter().zip(&cloud.normals).enumerate() {
                    trajectory::fuse_sample(&mut self.fusion, world_from_camera, p, n, colors.as_ref().and_then(|c| c[i]));
                }
                self.report.tracked += 1;
                self.report.recovered += usize::from(tracked.recovered);
            }
        }
        Ok(())
    }

    /// Notes where the background starts in a new view. When an object appears in
    /// front of a view that held only background, the scan starts over from it.
    fn watch_background(&mut self, depth: &[f32]) {
        if !self.options.foreground {
            return;
        }
        let Some(limit) = background_start(depth) else { return };
        if self.background.is_none() && self.report.tracked > 0 {
            let only_background = self.dense_tracker.last_distance().is_some_and(|z| z >= f64::from(limit));
            if only_background {
                self.restart();
            }
        }
        self.background = Some(limit);
    }

    fn restart(&mut self) {
        self.dense_tracker = DenseTracker::default();
        self.tsdf = frames::new_volume(self.voxel);
        self.frames = None;
        self.report = Report::default();
    }

    /// Registers the recorded frames again, now without their background.
    fn retrack(&mut self) -> Result<(), String> {
        let Some(old) = self.frames.take() else { return Ok(()) };
        let lost = self.report.lost;
        self.restart();
        let l = *old.layout();
        let k = l.intrinsics;
        let range = (self.range.near, self.range.far);
        let (step, track_k) = (self.track_step() / 2, scale_intrinsics(self.intrinsics, self.track_step()));
        let tsdf_k = |k: Intrinsics| TsdfIntrinsics { fx: k.fx as f32, fy: k.fy as f32, cx: k.cx as f32, cy: k.cy as f32 };
        let mut fresh = FrameSet::new(l).map_err(|e| format!("cannot store scan frames: {e}"))?;
        for index in 0..old.len() {
            let (mut depth, colors) = old.read(index).map_err(|e| e.to_string())?;
            self.watch_background(&depth);
            if self.report.tracked == 0 && !fresh.is_empty() {
                fresh = FrameSet::new(l).map_err(|e| format!("cannot store scan frames: {e}"))?;
            }
            keep_foreground(&mut depth, self.background);
            let (track, w, h) = downsample_depth(&depth, l.width, l.height, step, range);
            let model = self.dense_tracker.last_pose()
                .map(|p| self.tsdf.raster(&tsdf_k(track_k), &TsdfPose(p.to_mat4()), w, h, range));
            let found = self.dense_tracker.estimate(&track, w, h, track_k, model.as_deref());
            let Some(tracked) = found.filter(|_| DenseTracker::is_trackable(&track, w, h, track_k)) else {
                self.dense_tracker.note_lost();
                self.report.lost += 1;
                continue;
            };
            self.dense_tracker.accept(&track, w, h, track_k, tracked);
            self.report.tracked += 1;
            self.report.recovered += usize::from(tracked.recovered);
            if tracked.recovered {
                continue;
            }
            fresh.push(tracked.pose, &depth, colors.as_deref()).map_err(|e| format!("cannot store scan frame: {e}"))?;
            let (pose, image) = (TsdfPose(tracked.pose.to_mat4()), DepthImage { width: l.width, height: l.height, data: &depth });
            match &colors {
                Some(colors) => self.tsdf.integrate_colored(&tsdf_k(k), &pose, &image, colors, range),
                None => self.tsdf.integrate(&tsdf_k(k), &pose, &image, range),
            }
        }
        self.report.lost += lost;
        self.frames = Some(fresh);
        Ok(())
    }

    fn finish(&self, output: &Path) -> Result<Report, String> {
        if ext(output) != "ply" {
            return Err("scan output must have a .ply extension".into());
        }
        if self.report.tracked < 2 {
            return Err(format!("only {} frames tracked ({} without depth, {} lost)",
                self.report.tracked, self.report.no_depth, self.report.lost));
        }
        let mut settled = None;
        let (mesh, colored_points, loop_closures) = if self.dense_mode == Some(true) {
            // Recording may go on after a copy: the session keeps its own positions.
            if let Some(set) = self.frames.as_ref().filter(|set| set.len() >= 12) {
                let mut set = set.share().map_err(|e| format!("cannot read scan frames: {e}"))?;
                if set.settle()?.is_some_and(|(before, after)| after < before) {
                    settled = Some(set);
                }
            }
            let volume = settled.as_ref().map(FrameSet::fused).transpose()?;
            let (mesh, colored) = frames::surface(volume.as_ref().unwrap_or(&self.tsdf), self.report.tracked);
            (mesh, colored, 0usize)
        } else {
            let corrected = self.trajectory.corrected().map_err(err)?;
            let refusion = corrected.as_ref().map(|poses| self.trajectory.fuse(poses, self.voxel)).transpose().map_err(err)?;
            let fusion = refusion.as_ref().unwrap_or(&self.fusion);
            let cloud = fusion.finish();
            let colored_points = fusion.colored_count();
            let mesh = Mesh {
                positions: cloud.points,
                normals: Some(cloud.normals),
                colors: (!cloud.colors.is_empty()).then_some(cloud.colors),
                ..Mesh::default()
            };
            let loop_closures = corrected.as_ref().map_or(0, |trajectory| trajectory.closures);
            (mesh, colored_points, loop_closures)
        };
        let doubled = crate::quality::doubled(&mesh).map_or(0, |d| (d * 100.0).round() as u8);
        let report = Report { points: mesh.vertex_count(), colored_points, loop_closures, doubled, ..self.report };
        let f = File::create_new(output).map_err(|e| format!("{}: {e}", output.display()))?;
        use std::io::Write;
        let mut dest = BufWriter::new(f);
        let result = ply::write(&mesh, ply::PlyFormat::BinaryLittleEndian, &mut dest)
            .map_err(err)
            .and_then(|_| dest.flush().map_err(err));
        if let Err(e) = result {
            drop(dest);
            let _ = std::fs::remove_file(output);
            return Err(e);
        }
        if let Some(set) = settled.as_ref().or(self.frames.as_ref()).filter(|set| !set.is_empty()) {
            let all: Vec<usize> = (0..set.len()).collect();
            set.save(&all, &FrameSet::companion(output))?;
        }
        Ok(report)
    }
}

/// Registers oriented Fox PGM images or undistorted single-channel PFM maps
/// in the supplied capture order.
pub fn replay(args: &Args, frames: &[PathBuf]) -> Result<Report, String> {
    let mut session = Session::open(args)?;
    if let [stored] = frames {
        if ext(stored) == "frames" {
            session.track_again(stored)?;
            return session.finish(&args.output);
        }
    }
    if frames.len() < 2 {
        return Err("reconstruction requires at least two frames".into());
    }
    for path in frames {
        let b = args.color.then(|| color::companion(path)).transpose()?;
        let sample = session.prepare_file(path, b.as_ref())?;
        session.integrate(sample)?;
    }
    session.finish(&args.output)
}

impl Session {
    /// Tracks the frames kept with an earlier scan from scratch, without color.
    fn track_again(&mut self, path: &Path) -> Result<(), String> {
        let set = FrameSet::open(path)?;
        let (w, h) = (set.layout().width, set.layout().height);
        if self.camera_b.is_some() || (w * 2, h * 2) != (1280, 720) {
            return Err("these stored frames cannot be tracked again".into());
        }
        for index in 0..set.len() {
            let (half, _) = set.read(index).map_err(|e| e.to_string())?;
            let depth: Vec<f32> = (0..1280 * 720).map(|i| half[i / 1280 / 2 * w + i % 1280 / 2]).collect();
            self.watch_background(&depth);
            let sample = self.prepare_depth(1280, 720, depth, None)?;
            self.integrate(sample)?;
        }
        Ok(())
    }

    fn prepare_file(&mut self, path: &Path, b: Option<&color::ColorFrame>) -> Result<Sample, String> {
        match ext(path).as_str() {
            "pfm" => {
                let (w, h, depth) = read_pfm(path)?;
                self.watch_background(&depth);
                self.prepare_depth(w, h, depth, b)
            }
            "pgm" => {
                let (w, h, pixels) = read_gray_frame(path)?;
                let depth = self.depth(&pixels, w, h);
                self.prepare_next(depth, b)
            }
            _ => Err(format!("{}: expected a PGM frame or PFM depth map", path.display())),
        }
    }
}

/// Captures a fixed-length burst from the connected Fox, then reconstructs it.
/// Capture finishes before decoding so decode speed does not pace the camera.
pub fn capture(args: &Args, frames: usize, level: u8) -> Result<Report, String> {
    if !(2..=128).contains(&frames) {
        return Err("scan frame count must be between 2 and 128".into());
    }
    let mut session = Session::open(args)?;
    let mut source = CameraInput::open(session.serial.as_deref(), level, args.color)?;
    let raw = (0..frames)
        .map(|_| source.next())
        .collect::<Result<Vec<_>, _>>()?;
    drop(source);
    for pair in raw {
        let (frame, b) = pair.decode()?;
        session.image(frame.width, frame.height, &frame.data, b.as_ref())?;
    }
    session.finish(&args.output)
}

struct CameraInput {
    a: V4l2Source,
    b: Option<V4l2Source>,
}

struct Captured {
    a: RawFrame,
    b: Option<RawFrame>,
}

impl Captured {
    fn decode(self) -> Result<(Frame, Option<color::ColorFrame>), String> {
        let a = process(Side::A, self.a.sequence, &self.a).map_err(err)?;
        let b = self.b.map(|b| {
            let frame = process(Side::B, b.sequence, &b).map_err(err)?;
            color::ColorFrame::from_capture(frame)
        }).transpose()?;
        Ok((a, b))
    }
}

impl CameraInput {
    fn open(expected: Option<&str>, level: u8, color: bool) -> Result<Self, String> {
        let cameras = volpe_uvc::discover(SONIX_VID, None).map_err(err)?;
        let a_nodes: Vec<_> = cameras.iter().filter(|c| c.pid == FOX_CAMERA_A_PID).collect();
        let b_nodes: Vec<_> = cameras.iter().filter(|c| c.pid == FOX_CAMERA_B_PID).collect();
        let first = *a_nodes.first().ok_or("Fox camera A was not found")?;
        let a = if let Some(serial) = expected {
            a_nodes
                .iter()
                .copied()
                .find(|c| volpe_uvc::read_fox_serial(c).ok().flatten().as_deref() == Some(serial))
                .ok_or_else(|| format!("calibration serial {serial} does not match a connected Fox"))?
        } else {
            if a_nodes.len() > 1 {
                return Err("multiple Fox units found; use a calibration with a serial number".into());
            }
            first
        };
        let b = if color {
            let actual = volpe_uvc::read_fox_serial(a).ok().flatten();
            let b_node = if let Some(serial) = expected.or(actual.as_deref()) {
                let paired = format!("{serial}_B");
                b_nodes
                    .iter()
                    .copied()
                    .find(|c| volpe_uvc::usb_serial(&c.usb_dir).as_deref() == Some(paired.as_str()))
                    .or_else(|| (a_nodes.len() == 1 && b_nodes.len() == 1).then(|| b_nodes[0]))
                    .ok_or("the matching camera B was not found")?
            } else if a_nodes.len() == 1 && b_nodes.len() == 1 {
                b_nodes[0]
            } else {
                return Err("camera A has no serial number".into());
            };
            Some(V4l2Source::open(b_node, level).map_err(err)?)
        } else {
            None
        };
        let mut source = Self { a: V4l2Source::open(a, level).map_err(err)?, b };
        for _ in 0..3 {
            source.next()?;
        }
        Ok(source)
    }

    pub(super) fn set_brightness(&mut self, level: u8) -> Result<(), String> {
        self.a.set_brightness(level).map_err(err)?;
        if let Some(b) = &mut self.b {
            b.set_brightness(level).map_err(err)?;
        }
        Ok(())
    }

    fn next(&mut self) -> Result<Captured, String> {
        let mut a = self.a.next_frame().map_err(err)?;
        let Some(camera_b) = &mut self.b else { return Ok(Captured { a, b: None }) };
        let mut b = camera_b.next_frame().map_err(err)?;
        for _ in 0..12 {
            if a.timestamp_ms.abs_diff(b.timestamp_ms) <= 80 {
                return Ok(Captured { a, b: Some(b) });
            }
            if a.timestamp_ms < b.timestamp_ms {
                a = self.a.next_frame().map_err(err)?;
            } else {
                b = camera_b.next_frame().map_err(err)?;
            }
        }
        Err("the two Fox cameras did not supply a synchronized pair".into())
    }
}

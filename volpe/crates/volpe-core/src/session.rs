//! Live scanning session state machine.
//!
//! Governs the preview -> record -> optimize flow that ties together stripe
//! decode, SLAM tracking and TSDF fusion. The module owns only state and
//! transition guards; the caller performs the actual decode/track/fuse work
//! between transitions and feeds results back through the setters. UI signals
//! are modelled as a drainable event queue.

use std::fmt;

/// Single-pass or multi-pass capture optimization.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScanKind {
    /// One capture pass.
    Single,
    /// Several passes merged before optimization.
    Multi,
}

/// High-level session state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SessionState {
    /// Nothing running.
    Idle,
    /// Live preview decode, not recording.
    Preview,
    /// Accepting frames into the record.
    Recording,
    /// Recording suspended.
    Paused,
    /// Offline optimization in progress.
    Optimizing,
    /// Optimization finished, result ready.
    Done,
}

/// SLAM tracking state reported to the UI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlamState {
    /// Tracker not initialized.
    Uninit,
    /// Tracking the surface.
    Tracking,
    /// Tracking lost.
    Lost,
    /// Tracking recovered after a loss.
    Relocalized,
}

impl SlamState {
    /// Whether frames may be recorded under this tracking state.
    pub fn can_record(self) -> bool {
        matches!(self, SlamState::Tracking | SlamState::Relocalized)
    }
}

/// Error from an invalid transition or an out-of-range parameter.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SessionError {
    /// The action is not allowed from the current state.
    InvalidTransition {
        /// State the session was in.
        from: SessionState,
        /// Name of the rejected action.
        action: &'static str,
    },
    /// A parameter was outside its accepted range.
    OutOfRange(&'static str),
    /// Recording requires active tracking.
    NotTracking,
}

impl fmt::Display for SessionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SessionError::InvalidTransition { from, action } => {
                write!(f, "cannot {action} from state {from:?}")
            }
            SessionError::OutOfRange(what) => write!(f, "{what} out of range"),
            SessionError::NotTracking => write!(f, "recording requires active tracking"),
        }
    }
}

impl std::error::Error for SessionError {}

/// A UI signal emitted by the session.
#[derive(Debug, Clone, PartialEq)]
pub enum SessionEvent {
    /// A preview frame was decoded, with its distance draw value.
    PreviewFrame {
        /// Zero-based preview frame index.
        index: usize,
        /// Distance to the surface in millimetres.
        distance: f32,
    },
    /// The SLAM tracking state changed.
    SlamChanged(SlamState),
    /// Recording accepted another frame.
    RecordProgress {
        /// Total recorded frames so far.
        frames: usize,
    },
    /// The high-level state changed.
    StateChanged(SessionState),
    /// The ring light was toggled.
    RingLight(bool),
    /// The turntable was started or stopped.
    Turntable(bool),
}

/// The scanning session state machine.
#[derive(Debug, Clone)]
pub struct Session {
    state: SessionState,
    kind: ScanKind,
    slam: SlamState,
    frames: usize,
    recorded: usize,
    distance: f32,
    ring_light: bool,
    turntable: bool,
    framerate: u32,
    brightness: u8,
    events: Vec<SessionEvent>,
}

impl Default for Session {
    fn default() -> Self {
        Session::new()
    }
}

impl Session {
    /// A fresh idle session in single-pass mode.
    pub fn new() -> Session {
        Session {
            state: SessionState::Idle,
            kind: ScanKind::Single,
            slam: SlamState::Uninit,
            frames: 0,
            recorded: 0,
            distance: 0.0,
            ring_light: false,
            turntable: false,
            framerate: 30,
            brightness: crate::brightness::DEFAULT_LEVEL,
            events: Vec::new(),
        }
    }

    /// Current high-level state.
    pub fn state(&self) -> SessionState {
        self.state
    }

    /// Single or multi-pass mode.
    pub fn kind(&self) -> ScanKind {
        self.kind
    }

    /// Current SLAM tracking state.
    pub fn slam(&self) -> SlamState {
        self.slam
    }

    /// Number of decoded preview frames.
    pub fn frames(&self) -> usize {
        self.frames
    }

    /// Number of frames accepted into the record.
    pub fn recorded(&self) -> usize {
        self.recorded
    }

    /// Last distance draw value in millimetres.
    pub fn distance(&self) -> f32 {
        self.distance
    }

    /// Whether the ring light is on.
    pub fn ring_light(&self) -> bool {
        self.ring_light
    }

    /// Whether the turntable is running.
    pub fn turntable(&self) -> bool {
        self.turntable
    }

    /// Configured camera framerate.
    pub fn framerate(&self) -> u32 {
        self.framerate
    }

    /// Configured projector brightness.
    pub fn brightness(&self) -> u8 {
        self.brightness
    }

    /// Drains the pending UI events.
    pub fn take_events(&mut self) -> Vec<SessionEvent> {
        std::mem::take(&mut self.events)
    }

    fn set_state(&mut self, to: SessionState) {
        self.state = to;
        self.events.push(SessionEvent::StateChanged(to));
    }

    fn reject(&self, action: &'static str) -> SessionError {
        SessionError::InvalidTransition { from: self.state, action }
    }

    /// Selects single or multi-pass mode (not while recording or optimizing).
    pub fn set_kind(&mut self, kind: ScanKind) -> Result<(), SessionError> {
        match self.state {
            SessionState::Recording | SessionState::Paused | SessionState::Optimizing => {
                Err(self.reject("set_kind"))
            }
            _ => {
                self.kind = kind;
                Ok(())
            }
        }
    }

    /// Begins live preview from idle or after a finished result.
    pub fn start_preview(&mut self) -> Result<(), SessionError> {
        match self.state {
            SessionState::Idle | SessionState::Done => {
                self.set_state(SessionState::Preview);
                Ok(())
            }
            _ => Err(self.reject("start_preview")),
        }
    }

    /// Starts recording; requires preview and active tracking.
    pub fn start_record(&mut self) -> Result<(), SessionError> {
        if self.state != SessionState::Preview {
            return Err(self.reject("start_record"));
        }
        if !self.slam.can_record() {
            return Err(SessionError::NotTracking);
        }
        self.set_state(SessionState::Recording);
        Ok(())
    }

    /// Suspends recording.
    pub fn pause(&mut self) -> Result<(), SessionError> {
        if self.state != SessionState::Recording {
            return Err(self.reject("pause"));
        }
        self.set_state(SessionState::Paused);
        Ok(())
    }

    /// Resumes recording; requires active tracking.
    pub fn resume(&mut self) -> Result<(), SessionError> {
        if self.state != SessionState::Paused {
            return Err(self.reject("resume"));
        }
        if !self.slam.can_record() {
            return Err(SessionError::NotTracking);
        }
        self.set_state(SessionState::Recording);
        Ok(())
    }

    /// Stops recording and returns to preview.
    pub fn stop_record(&mut self) -> Result<(), SessionError> {
        match self.state {
            SessionState::Recording | SessionState::Paused => {
                self.set_state(SessionState::Preview);
                Ok(())
            }
            _ => Err(self.reject("stop_record")),
        }
    }

    /// Feeds one decoded preview frame; records it when recording.
    pub fn push_frame(&mut self, distance: f32) -> Result<(), SessionError> {
        match self.state {
            SessionState::Preview | SessionState::Recording => {}
            _ => return Err(self.reject("push_frame")),
        }
        let index = self.frames;
        self.frames += 1;
        self.distance = distance;
        self.events.push(SessionEvent::PreviewFrame { index, distance });
        if self.state == SessionState::Recording && self.slam.can_record() {
            self.recorded += 1;
            self.events.push(SessionEvent::RecordProgress { frames: self.recorded });
        }
        Ok(())
    }

    /// Updates the SLAM tracking state.
    pub fn set_slam(&mut self, slam: SlamState) {
        if self.slam != slam {
            self.slam = slam;
            self.events.push(SessionEvent::SlamChanged(slam));
        }
    }

    /// Updates the distance draw value without a decoded frame.
    pub fn set_distance(&mut self, distance: f32) {
        self.distance = distance;
    }

    /// Toggles the ring light.
    pub fn enable_ring_light(&mut self, on: bool) {
        self.ring_light = on;
        self.events.push(SessionEvent::RingLight(on));
    }

    /// Starts the turntable (not while optimizing).
    pub fn start_turntable(&mut self) -> Result<(), SessionError> {
        if self.state == SessionState::Optimizing {
            return Err(self.reject("start_turntable"));
        }
        self.turntable = true;
        self.events.push(SessionEvent::Turntable(true));
        Ok(())
    }

    /// Stops the turntable.
    pub fn stop_turntable(&mut self) {
        self.turntable = false;
        self.events.push(SessionEvent::Turntable(false));
    }

    /// Sets the camera framerate (1..=120).
    pub fn set_framerate(&mut self, fps: u32) -> Result<(), SessionError> {
        if fps == 0 || fps > 120 {
            return Err(SessionError::OutOfRange("framerate"));
        }
        self.framerate = fps;
        Ok(())
    }

    /// Sets the projector brightness level (1..=9).
    pub fn set_brightness(&mut self, level: u8) -> Result<(), SessionError> {
        if !(1..=9).contains(&level) {
            return Err(SessionError::OutOfRange("brightness"));
        }
        self.brightness = level;
        Ok(())
    }

    /// Begins offline optimization from preview with at least one recorded frame.
    pub fn optimize(&mut self) -> Result<(), SessionError> {
        if self.state != SessionState::Preview {
            return Err(self.reject("optimize"));
        }
        if self.recorded == 0 {
            return Err(SessionError::OutOfRange("frames"));
        }
        self.set_state(SessionState::Optimizing);
        Ok(())
    }

    /// Marks optimization finished.
    pub fn finish(&mut self) -> Result<(), SessionError> {
        if self.state != SessionState::Optimizing {
            return Err(self.reject("finish"));
        }
        self.set_state(SessionState::Done);
        Ok(())
    }

    /// Resets the SLAM tracker without touching recorded data.
    pub fn reset_slam(&mut self) {
        self.set_slam(SlamState::Uninit);
    }

    /// Returns to idle, clearing counters, tracking and pending events.
    /// If the turntable was running, emits `SessionEvent::Turntable(false)`.
    pub fn reset(&mut self) {
        self.state = SessionState::Idle;
        self.slam = SlamState::Uninit;
        self.frames = 0;
        self.recorded = 0;
        self.distance = 0.0;
        self.ring_light = false;
        self.events.clear();
        if self.turntable {
            self.turntable = false;
            self.events.push(SessionEvent::Turntable(false));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tracking_session() -> Session {
        let mut s = Session::new();
        s.start_preview().unwrap();
        s.set_slam(SlamState::Tracking);
        s
    }

    #[test]
    fn happy_path_single_pass() {
        let mut s = tracking_session();
        s.start_record().unwrap();
        s.push_frame(300.0).unwrap();
        s.push_frame(305.0).unwrap();
        assert_eq!(s.frames(), 2);
        assert_eq!(s.recorded(), 2);
        assert_eq!(s.distance(), 305.0);
        s.stop_record().unwrap();
        assert_eq!(s.state(), SessionState::Preview);
        s.optimize().unwrap();
        assert_eq!(s.state(), SessionState::Optimizing);
        s.finish().unwrap();
        assert_eq!(s.state(), SessionState::Done);
        s.start_preview().unwrap();
        assert_eq!(s.state(), SessionState::Preview);
    }

    #[test]
    fn preview_frames_do_not_record() {
        let mut s = tracking_session();
        s.push_frame(200.0).unwrap();
        assert_eq!(s.frames(), 1);
        assert_eq!(s.recorded(), 0);
    }

    #[test]
    fn record_requires_tracking() {
        let mut s = Session::new();
        s.start_preview().unwrap();
        assert_eq!(s.start_record(), Err(SessionError::NotTracking));
        s.set_slam(SlamState::Lost);
        assert_eq!(s.start_record(), Err(SessionError::NotTracking));
        s.set_slam(SlamState::Relocalized);
        assert!(s.start_record().is_ok());
    }

    #[test]
    fn pause_resume_guards() {
        let mut s = tracking_session();
        assert!(s.pause().is_err());
        s.start_record().unwrap();
        s.pause().unwrap();
        assert_eq!(s.state(), SessionState::Paused);
        assert!(s.push_frame(1.0).is_err());
        s.set_slam(SlamState::Lost);
        assert_eq!(s.resume(), Err(SessionError::NotTracking));
        s.set_slam(SlamState::Tracking);
        s.resume().unwrap();
        assert_eq!(s.state(), SessionState::Recording);
    }

    #[test]
    fn invalid_transitions_rejected() {
        let mut s = Session::new();
        assert!(s.start_record().is_err());
        assert!(s.optimize().is_err());
        assert!(s.finish().is_err());
        assert!(s.push_frame(1.0).is_err());
        s.start_preview().unwrap();
        assert!(s.start_preview().is_err());
        assert!(s.optimize().is_err()); // no frames yet
    }

    #[test]
    fn kind_locked_while_recording() {
        let mut s = tracking_session();
        assert!(s.set_kind(ScanKind::Multi).is_ok());
        assert_eq!(s.kind(), ScanKind::Multi);
        s.start_record().unwrap();
        assert!(s.set_kind(ScanKind::Single).is_err());
    }

    #[test]
    fn framerate_range_and_brightness() {
        let mut s = Session::new();
        assert_eq!(s.brightness(), crate::brightness::DEFAULT_LEVEL);
        assert!(s.set_framerate(0).is_err());
        assert!(s.set_framerate(121).is_err());
        s.set_framerate(60).unwrap();
        assert_eq!(s.framerate(), 60);
        assert!(s.set_brightness(0).is_err());
        assert!(s.set_brightness(200).is_err());
        s.set_brightness(8).unwrap();
        assert_eq!(s.brightness(), 8);
    }

    #[test]
    fn ring_light_and_turntable_events() {
        let mut s = Session::new();
        s.enable_ring_light(true);
        s.start_turntable().unwrap();
        assert!(s.ring_light());
        assert!(s.turntable());
        s.stop_turntable();
        assert!(!s.turntable());
        let ev = s.take_events();
        assert!(ev.contains(&SessionEvent::RingLight(true)));
        assert!(ev.contains(&SessionEvent::Turntable(true)));
        assert!(ev.contains(&SessionEvent::Turntable(false)));
        assert!(s.take_events().is_empty());
    }

    #[test]
    fn reset_clears_counters_and_events() {
        let mut s = tracking_session();
        s.start_record().unwrap();
        s.push_frame(100.0).unwrap();
        s.reset_slam();
        assert_eq!(s.slam(), SlamState::Uninit);
        assert_eq!(s.recorded(), 1);
        s.reset();
        assert_eq!(s.state(), SessionState::Idle);
        assert_eq!(s.frames(), 0);
        assert_eq!(s.recorded(), 0);
        assert_eq!(s.slam(), SlamState::Uninit);
        assert!(s.take_events().is_empty());
    }

    #[test]
    fn slam_change_emits_once() {
        let mut s = Session::new();
        s.set_slam(SlamState::Tracking);
        s.set_slam(SlamState::Tracking);
        let ev = s.take_events();
        assert_eq!(ev.iter().filter(|e| matches!(e, SessionEvent::SlamChanged(_))).count(), 1);
    }
}

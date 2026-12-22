//! Turntable connection kept open on its own thread, so that motion and
//! scanning run side by side.

use std::{
    path::PathBuf,
    sync::{atomic::{AtomicBool, Ordering}, mpsc::{self, Sender}, Arc},
    time::{Duration, Instant},
};

use eframe::egui;
use volpe_core::turntable::{Axis, Course, MotionController, Transport, TurntableError, TwoAxisController};
use volpe_device::{ble::BleTransport, serial::SerialTransport};

use crate::state::WorkerMsg;

/// Where the turntable is reached.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Address {
    Serial(PathBuf),
    Bluetooth(String),
}

/// Command set spoken by the turntable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// Rotation only.
    Simple,
    /// Rotation and tilt.
    TwoAxis,
}

impl Kind {
    /// Guess from the name a Bluetooth turntable announces.
    pub fn from_name(name: &str) -> Kind {
        if name.starts_with(volpe_core::turntable::BLE_NAME_PREFIX) { Kind::Simple } else { Kind::TwoAxis }
    }
}

#[derive(Debug, Clone)]
pub enum Job {
    /// Turn by an angle: degrees, speed, and the step after which it pauses (0 = none).
    Turn { degrees: f64, dps: f64, step: f64 },
    /// Move the tilt axis to an angle.
    Tilt(f64),
    Home,
    Run(Course),
}

/// Message about the connection for the interface.
#[derive(Debug, Clone)]
pub enum Report {
    Connected,
    Busy(String),
    Done(String),
    Failed(String),
    /// The connection was lost or could not be made.
    Closed(String),
}

/// Handle to the turntable thread. Dropping it stops the motors and disconnects.
pub struct Link {
    pub kind: Kind,
    jobs: Sender<Job>,
    cancel: Arc<AtomicBool>,
}

/// Rest between two steps, for frames without motion.
const STEP_REST: Duration = Duration::from_millis(1200);

impl Link {
    pub fn open(address: Address, kind: Kind, tx: Sender<WorkerMsg>, ctx: egui::Context) -> Link {
        let (jobs, queue) = mpsc::channel::<Job>();
        let cancel = Arc::new(AtomicBool::new(false));
        let flag = cancel.clone();
        std::thread::spawn(move || {
            let tell = |report: Report| {
                let _ = tx.send(WorkerMsg::Table(report));
                ctx.request_repaint();
            };
            let port: Result<Box<dyn Transport>, String> = match &address {
                Address::Serial(path) => SerialTransport::open(path, 115_200).map(|t| Box::new(t) as _).map_err(|e| e.to_string()),
                Address::Bluetooth(address) => BleTransport::connect(address).map(|t| Box::new(t) as _).map_err(|e| e.to_string()),
            };
            let port = match port {
                Ok(port) => port,
                Err(e) => return tell(Report::Closed(e)),
            };
            tell(Report::Connected);
            let mut table = match kind {
                Kind::Simple => Table::Simple(MotionController::new(port)),
                Kind::TwoAxis => Table::TwoAxis(TwoAxisController::new(port).cancel_with(flag.clone())),
            };
            while let Ok(job) = queue.recv() {
                flag.store(false, Ordering::Relaxed);
                match table.perform(&job, &flag, &|text| tell(Report::Busy(text))) {
                    Ok(text) => tell(Report::Done(text)),
                    Err(e) => tell(Report::Failed(e.to_string())),
                }
            }
            table.halt();
        });
        Link { kind, jobs, cancel }
    }

    pub fn send(&self, job: Job) {
        let _ = self.jobs.send(job);
    }

    /// Ends the running job and stops the motors.
    pub fn stop(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

impl Drop for Link {
    fn drop(&mut self) {
        self.stop();
    }
}

enum Table {
    Simple(MotionController<Box<dyn Transport>>),
    TwoAxis(TwoAxisController<Box<dyn Transport>>),
}

impl Table {
    fn halt(&mut self) {
        let _ = match self {
            Table::Simple(t) => t.stop(),
            Table::TwoAxis(t) => t.stop(),
        };
    }

    fn perform(&mut self, job: &Job, cancel: &AtomicBool, progress: &dyn Fn(String)) -> Result<String, TurntableError> {
        let stopped = || cancel.load(Ordering::Relaxed);
        match (self, job) {
            (Table::Simple(t), Job::Turn { degrees, dps, step }) => {
                let start = t.status()?.angle;
                let mut done: f64 = 0.0;
                while done.abs() < degrees.abs() - 1e-6 {
                    let part = if *step > 0.0 { step.min(degrees.abs() - done.abs()) } else { degrees.abs() };
                    done += part * degrees.signum();
                    let target = start + done;
                    t.move_to(target, *dps)?;
                    let limit = Instant::now() + Duration::from_secs_f64(part / dps.max(0.5) * 1.5 + 5.0);
                    loop {
                        if stopped() {
                            t.stop()?;
                            return Ok("stopped".into());
                        }
                        match t.status() {
                            Ok(s) if (s.angle - target).abs() < 0.5 => break,
                            Ok(s) => progress(format!("{:.0} deg", s.angle - start)),
                            // "Position reached" can arrive in place of a status line.
                            Err(TurntableError::Frame(_)) => {}
                            Err(e) => return Err(e),
                        }
                        if Instant::now() > limit {
                            t.stop()?;
                            return Err(TurntableError::Io("the turntable did not reach its position".into()));
                        }
                        std::thread::sleep(Duration::from_millis(200));
                    }
                    if *step > 0.0 && done.abs() < degrees.abs() {
                        std::thread::sleep(STEP_REST);
                    }
                }
                Ok(format!("{degrees:.0} deg"))
            }
            (Table::Simple(_), _) => Err(TurntableError::Frame("this turntable only rotates".into())),
            (Table::TwoAxis(t), Job::Turn { degrees, dps, .. }) => {
                t.set_speed(Axis::Rotation, *dps)?;
                t.move_to(Axis::Rotation, *degrees)?;
                Ok(format!("{degrees:.0} deg"))
            }
            (Table::TwoAxis(t), Job::Tilt(angle)) => {
                t.move_to(Axis::Tilt, *angle)?;
                Ok(format!("{angle:.0} deg"))
            }
            (Table::TwoAxis(t), Job::Home) => t.home().map(|_| "0, 0".into()),
            (Table::TwoAxis(t), Job::Run(course)) => {
                let finished = course.run(t, |i| {
                    progress(format!("{} / {}", i + 1, course.stops.len()));
                    !stopped()
                })?;
                Ok(if finished { course.name.clone() } else { "stopped".into() })
            }
        }
    }
}

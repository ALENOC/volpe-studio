//! One background job at a time per panel: std::thread + mpsc, no async.

use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::mpsc::Sender;

use eframe::egui;

use crate::state::WorkerMsg;

/// Runs `job` on a thread, catching panics so busy indicators never stick forever.
pub fn spawn(tx: Sender<WorkerMsg>, ctx: egui::Context, job: impl FnOnce() -> WorkerMsg + Send + 'static) {
    std::thread::spawn(move || {
        let msg = match catch_unwind(AssertUnwindSafe(job)) {
            Ok(msg) => msg,
            Err(payload) => {
                let detail = if let Some(s) = payload.downcast_ref::<&str>() {
                    (*s).to_string()
                } else if let Some(s) = payload.downcast_ref::<String>() {
                    s.clone()
                } else {
                    "unexpected worker panic".to_string()
                };
                WorkerMsg::WorkerPanicked(detail)
            }
        };
        let _ = tx.send(msg);
        ctx.request_repaint();
    });
}

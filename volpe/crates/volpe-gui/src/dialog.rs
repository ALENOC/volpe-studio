//! Non-blocking native file/folder chooser backed by system dialog utilities.

use std::path::PathBuf;
use std::process::Command;
use std::sync::mpsc::Sender;

use eframe::egui;

use crate::lang::{say, tr};
use crate::state::WorkerMsg;

/// Destination field populated when the user confirms a file or folder dialog.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DialogTarget {
    OpenMesh,
    OpenProject,
    SaveProject,
    ScanOutput,
    CaptureDir,
    FuseOutput,
    ExportOutput,
    AlignMoving,
    CalibFile,
    DeviceFile,
    CalibPgm,
    CalibDepth,
    MeasureCsv,
    TextureOutput,
    ReceiveDir,
    ScanFolder,
    Photo,
    PhotoOutput,
    McpFolder,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DialogKind {
    OpenFile,
    SaveFile,
    Directory,
}

/// Spawns a non-blocking dialog thread and delivers the selection via `WorkerMsg`.
pub fn pick(
    target: DialogTarget,
    kind: DialogKind,
    title: &'static str,
    tx: &Sender<WorkerMsg>,
    ctx: &egui::Context,
) {
    let tx = tx.clone();
    let ctx = ctx.clone();
    std::thread::spawn(move || {
        let res = run_native_dialog(kind, title);
        let _ = tx.send(WorkerMsg::DialogResult(target, res));
        ctx.request_repaint();
    });
}

fn run_native_dialog(kind: DialogKind, title: &str) -> Result<Option<PathBuf>, String> {
    if let Some(res) = try_zenity(kind, title)? {
        return Ok(res);
    }
    if let Some(res) = try_kdialog(kind, title)? {
        return Ok(res);
    }
    Err(tr("No file dialog helper (zenity or kdialog) found; type the path directly.").into())
}

fn try_zenity(kind: DialogKind, title: &str) -> Result<Option<Option<PathBuf>>, String> {
    let mut cmd = Command::new("zenity");
    cmd.arg("--file-selection").arg(format!("--title={}", &title));
    match kind {
        DialogKind::OpenFile => {}
        DialogKind::SaveFile => {
            cmd.arg("--save").arg("--confirm-overwrite");
        }
        DialogKind::Directory => {
            cmd.arg("--directory");
        }
    }
    match cmd.output() {
        Ok(out) => {
            if out.status.success() {
                let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
                Ok(Some((!s.is_empty()).then(|| PathBuf::from(s))))
            } else {
                Ok(Some(None))
            }
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(say("zenity failed: {}", &[&e])),
    }
}

fn try_kdialog(kind: DialogKind, title: &str) -> Result<Option<Option<PathBuf>>, String> {
    let mut cmd = Command::new("kdialog");
    match kind {
        DialogKind::OpenFile => {
            cmd.arg("--getopenfilename").arg(".");
        }
        DialogKind::SaveFile => {
            cmd.arg("--getsavefilename").arg(".");
        }
        DialogKind::Directory => {
            cmd.arg("--getexistingdirectory").arg(".");
        }
    }
    cmd.arg("--title").arg(title);
    match cmd.output() {
        Ok(out) => {
            if out.status.success() {
                let s = String::from_utf8_lossy(&out.stdout).trim().to_string();
                Ok(Some((!s.is_empty()).then(|| PathBuf::from(s))))
            } else {
                Ok(Some(None))
            }
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(say("kdialog failed: {}", &[&e])),
    }
}

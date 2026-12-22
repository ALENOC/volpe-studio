//! Calibration file parsing, device file validation, undistortion preview, offline store.

use std::path::PathBuf;
use std::sync::mpsc::Sender;

use eframe::egui;
use volpe_core::calib::CalibStore;

use crate::lang::{say, tr};
use crate::dialog::{self, DialogKind, DialogTarget};
use crate::pnm;
use crate::state::{State, WorkerMsg};
use crate::worker;

/// Looks up a cached calibration file in the local store by serial number.
pub fn lookup_serial(s: &State, serial: &str) -> Option<PathBuf> {
    CalibStore::new(store_dir(s)).path_for(serial).ok().filter(|p| p.is_file())
}

pub fn refresh_store(s: &mut State) {
    let dir = store_dir(s);
    let store = CalibStore::new(dir);
    s.calib.stored = store
        .list()
        .into_iter()
        .filter_map(|sn| store.path_for(&sn).ok().map(|p| (sn, p)))
        .collect();
}

fn store_dir(s: &State) -> PathBuf {
    let raw = s.calib.store_dir.trim();
    if !raw.is_empty() {
        return PathBuf::from(raw);
    }
    let home = std::env::var_os("HOME").map(PathBuf::from).unwrap_or_else(|| PathBuf::from("."));
    home.join(".local").join("share").join("volpe-studio").join("calib")
}

fn path_row(ui: &mut egui::Ui, value: &mut String, hint: &str, target: DialogTarget, kind: DialogKind, title: &'static str, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    ui.horizontal(|ui| {
        let w = (ui.available_width() - 38.0).max(100.0);
        let edit = egui::TextEdit::singleline(value).desired_width(w);
        if hint.is_empty() {
            ui.add(edit);
        } else {
            ui.add(edit.hint_text(hint));
        }
        if ui.button("...").clicked() {
            dialog::pick(target, kind, title, tx, ctx);
        }
    });
}

pub fn ui(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    ui.heading(tr("Calibration"));

    ui.group(|ui| {
        ui.set_width(ui.available_width());
        ui.label(egui::RichText::new(tr("Calibration file (calib_<SN>.txt)")).strong());
        path_row(ui, &mut s.calib.calib_path, "calib_JMM8....txt", DialogTarget::CalibFile, DialogKind::OpenFile, tr("Calibration File"), tx, ctx);
        if ui.add_enabled(!s.calib.calib_busy, egui::Button::new(tr("Parse"))).clicked() {
            let path = PathBuf::from(s.calib.calib_path.trim());
            s.calib.calib_busy = true;
            s.calib.status = tr("Parsing...").into();
            worker::spawn(tx.clone(), ctx.clone(), move || {
                let r = std::fs::read_to_string(&path)
                    .map_err(|e| format!("{}: {e}", path.display()))
                    .and_then(|text| volpe_core::calib::parse_calib(&text).map_err(|e| e.to_string()));
                WorkerMsg::Calib(r)
            });
        }
        if let Some(c) = &s.calib.calib {
            ui.add(egui::Label::new(say("DevID: {}   date: {}   type: {}", &[&c.dev_id.as_deref().unwrap_or("-"), &c.calibrate_date.as_deref().unwrap_or("-"), &c.calib_type.as_deref().unwrap_or("-")])).wrap());
            egui::Grid::new("calib-cameras").striped(true).show(ui, |ui| {
                for h in ["cam", "fx", "fy", "cx", "cy"] {
                    ui.label(egui::RichText::new(h).strong());
                }
                ui.end_row();
                for (i, cam) in c.cameras.iter().enumerate() {
                    ui.label(format!("{i}"));
                    for v in [cam.fx, cam.fy, cam.cx, cam.cy] {
                        ui.monospace(format!("{v:.1}"));
                    }
                    ui.end_row();
                }
            });
        }
    });

    ui.add_space(8.0);
    ui.group(|ui| {
        ui.set_width(ui.available_width());
        ui.label(egui::RichText::new(tr("Device file (single-shot pattern)")).strong());
        path_row(ui, &mut s.calib.device_path, "calib_<SN>.txt", DialogTarget::DeviceFile, DialogKind::OpenFile, tr("Device File"), tx, ctx);
        if ui.add_enabled(!s.calib.device_busy, egui::Button::new(tr("Validate"))).clicked() {
            let path = PathBuf::from(s.calib.device_path.trim());
            s.calib.device_busy = true;
            s.calib.status = tr("Validating...").into();
            worker::spawn(tx.clone(), ctx.clone(), move || {
                let r = std::fs::read_to_string(&path)
                    .map_err(|e| format!("{}: {e}", path.display()))
                    .map(|text| volpe_oneshot::device::load(&text));
                WorkerMsg::Device(r)
            });
        }
        if !s.calib.device_report.is_empty() {
            ui.add(egui::Label::new(&s.calib.device_report).wrap());
        }
    });

    ui.add_space(8.0);
    ui.group(|ui| {
        ui.set_width(ui.available_width());
        ui.label(egui::RichText::new(tr("Camera A frame")).strong());
        path_row(ui, &mut s.calib.pgm_path, "image.pgm", DialogTarget::CalibPgm, DialogKind::OpenFile, tr("Camera A Image"), tx, ctx);
        path_row(ui, &mut s.calib.depth_path, "output.pfm", DialogTarget::CalibDepth, DialogKind::SaveFile, tr("Save Decoded Depth"), tx, ctx);
        ui.horizontal_wrapped(|ui| {
            let can_undist = s.calib.device.is_some() && !s.calib.prev_busy;
            if ui.add_enabled(can_undist, egui::Button::new(tr("Preview undistortion"))).clicked() {
                let path = PathBuf::from(s.calib.pgm_path.trim());
                let dev = s.calib.device.clone().expect("checked");
                s.calib.prev_busy = true;
                s.calib.status = tr("Undistorting...").into();
                worker::spawn(tx.clone(), ctx.clone(), move || {
                    let r = (|| {
                        let img = pnm::read(&path)?;
                        let k = volpe_oneshot::undistort::Intrinsics::from_line(&dev.cameras[0]);
                        let gray: Vec<u8> = img.rgb.chunks_exact(3).map(|c| c[0]).collect();
                        let out = volpe_oneshot::undistort::undistort_gray(&gray, img.width, img.height, &k);
                        Ok((img.downsample(320), pnm::Pnm::from_gray(img.width, img.height, &out).downsample(320)))
                    })();
                    WorkerMsg::Undistorted(r)
                });
            }
            let can_decode = !s.calib.prev_busy
                && !s.calib.device_path.trim().is_empty()
                && !s.calib.pgm_path.trim().is_empty()
                && !s.calib.depth_path.trim().is_empty();
            if ui.add_enabled(can_decode, egui::Button::new(tr("Decode depth"))).clicked() {
                let calib = PathBuf::from(s.calib.device_path.trim());
                let input = PathBuf::from(s.calib.pgm_path.trim());
                let output = PathBuf::from(s.calib.depth_path.trim());
                s.calib.prev_busy = true;
                s.calib.status = tr("Decoding depth...").into();
                worker::spawn(tx.clone(), ctx.clone(), move || {
                    WorkerMsg::DepthDecoded(volpe_cli::decode_depth(
                        &calib,
                        &input,
                        &output,
                        volpe_oneshot::fox::DEFAULT_RANGE,
                    ))
                });
            }
        });
        if s.calib.device.is_none() {
            ui.add(egui::Label::new(
                egui::RichText::new(tr("Validate a device file first: the camera line provides the distortion model.")).weak().small(),
            ).wrap());
        }
        if let (Some(before), Some(after)) = (&s.calib.before, &s.calib.after) {
            let max_w = ((ui.available_width() - 12.0) * 0.5).max(80.0);
            ui.horizontal(|ui| {
                for (label, tex) in [("source", before), ("undistorted", after)] {
                    ui.vertical(|ui| {
                        ui.label(egui::RichText::new(label).small());
                        let w = (tex.size()[0] as f32).min(max_w);
                        let h = w * tex.size()[1] as f32 / (tex.size()[0].max(1) as f32);
                        ui.image((tex.id(), egui::vec2(w, h)));
                    });
                }
            });
        }
    });

    ui.add_space(8.0);
    ui.group(|ui| {
        ui.set_width(ui.available_width());
        ui.label(egui::RichText::new(tr("Local Calibration Store (offline)")).strong());
        ui.horizontal(|ui| {
            ui.label(tr("Store"));
            let w = (ui.available_width() - 78.0).max(80.0);
            ui.add(egui::TextEdit::singleline(&mut s.calib.store_dir).desired_width(w).hint_text("~/.local/share/volpe-studio/calib"));
            if ui.button(tr("Refresh")).clicked() {
                refresh_store(s);
            }
        });
        let sn = s.device.report.as_ref().and_then(|r| r.serial.clone()).unwrap_or_default();
        let src_path = if !s.calib.device_path.trim().is_empty() {
            s.calib.device_path.trim().to_string()
        } else {
            s.calib.calib_path.trim().to_string()
        };
        let can_import = !sn.is_empty() && !src_path.is_empty() && !s.calib.calib_busy;
        if ui.add_enabled(can_import, egui::Button::new(tr("Import current file for probed SN"))).clicked() {
            let dir = store_dir(s);
            let src = PathBuf::from(src_path);
            s.calib.calib_busy = true;
            worker::spawn(tx.clone(), ctx.clone(), move || {
                let r = (|| {
                    let store = CalibStore::new(dir);
                    let text = std::fs::read_to_string(&src).map_err(|e| format!("{}: {e}", src.display()))?;
                    let dst = store.import(&sn, &text).map_err(|e| e.to_string())?;
                    Ok(say("Stored calibration at {}", &[&dst.display()]))
                })();
                WorkerMsg::CalibImported(r)
            });
        }
        if s.calib.stored.is_empty() {
            ui.label(egui::RichText::new(tr("No cached calibration files found.")).weak().small());
        } else {
            for (sn, p) in s.calib.stored.clone() {
                if ui.add(egui::Button::new(format!("{sn} -> {}", p.display())).truncate()).clicked() {
                    let s_path = p.to_string_lossy().into_owned();
                    s.calib.device_path = s_path.clone();
                    s.calib.calib_path = s_path.clone();
                    s.settings.values.calib_path = s_path;
                    s.settings.values.touch();
                    s.calib.status = say("Selected stored calibration for {}", &[&sn]);
                }
            }
        }
    });
    super::status(ui, &s.calib.status);
}

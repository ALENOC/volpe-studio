//! Image pair capture with brightness control and thumbnails.

use std::path::PathBuf;
use std::sync::mpsc::Sender;

use eframe::egui;

use crate::lang::{say, tr};
use crate::dialog::{self, DialogKind, DialogTarget};
use crate::pnm;
use crate::state::{State, WorkerMsg};
use crate::worker;

pub fn body(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    ui.label(tr("Grabs synchronized image pairs from the two Fox cameras (A gray, B color)."));
    ui.add_space(8.0);

    let connected = s.device.report.is_some();
    ui.add_enabled_ui(connected && !s.capture.busy && !s.scan.busy, |ui| {
        ui.horizontal(|ui| {
            ui.label(tr("Brightness"));
            ui.add(egui::Slider::new(&mut s.capture.level, 1..=9));
            if let Some(l) = volpe_core::brightness::level(s.capture.level) {
                ui.label(
                    egui::RichText::new(say("exposure 2^{} s, gain {}", &[&l.exposure_log2, &l.gain]))
                        .weak()
                        .small(),
                );
            }
        });
        ui.horizontal(|ui| {
            ui.label(tr("Pairs"));
            ui.add(egui::DragValue::new(&mut s.capture.pairs).range(1..=64));
            ui.label(tr("Output directory"));
            ui.text_edit_singleline(&mut s.capture.out);
            if ui.button("...").clicked() {
                dialog::pick(DialogTarget::CaptureDir, DialogKind::Directory, tr("Capture Directory"), tx, ctx);
            }
        });
        if ui.button(tr("Capture")).clicked() {
            let out = PathBuf::from(s.capture.out.trim());
            let (pairs, level) = (s.capture.pairs, s.capture.level);
            s.capture.busy = true;
            s.capture.status = say("Capturing {} pairs...", &[&pairs]);
            worker::spawn(tx.clone(), ctx.clone(), move || {
                WorkerMsg::Capture(volpe_cli::capture(&out, pairs, level))
            });
        }
    });
    if !connected {
        ui.label(egui::RichText::new(tr("Probe the device first (Device section).")).weak().small());
    }
    super::status(ui, &s.capture.status);

    while s.capture.thumbs.len() < s.capture.done.len() {
        let i = s.capture.thumbs.len();
        let pair = &s.capture.done[i];
        let ci = match pnm::read(&pair.a_path) {
            Ok(img) => {
                let small = img.downsample(160);
                egui::ColorImage::from_rgb([small.width, small.height], &small.rgb)
            }
            Err(_) => egui::ColorImage::filled([32, 24], egui::Color32::from_gray(48)),
        };
        let tex = ctx.load_texture(format!("capture-{}", &i), ci, egui::TextureOptions::LINEAR);
        s.capture.thumbs.push(tex);
    }
    if !s.capture.done.is_empty() {
        ui.add_space(8.0);
        ui.label(egui::RichText::new(say("{} pairs saved", &[&s.capture.done.len()])).strong());
        ui.horizontal_wrapped(|ui| {
            for (i, tex) in s.capture.thumbs.iter().enumerate() {
                let size = egui::vec2(tex.size()[0] as f32, tex.size()[1] as f32);
                ui.vertical(|ui| {
                    ui.image((tex.id(), size));
                    ui.label(egui::RichText::new(say("pair {}", &[&format!("{:04}", i)])).small());
                });
            }
        });
    }
}

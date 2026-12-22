//! Export the current scene, convert formats, or receive files over LAN.

use std::path::PathBuf;
use std::sync::mpsc::Sender;

use eframe::egui;

use crate::lang::{say, tr};
use crate::dialog::{self, DialogKind, DialogTarget};
use crate::state::{State, WorkerMsg};
use crate::worker;

/// Formats offered by the export dialog.
pub const FORMATS: [&str; 6] = ["ply", "obj", "stl", "xyz", "asc", "off"];

/// Writes the selected object, or the selected group as one OBJ, to `output`.
pub fn start(s: &mut State, output: PathBuf, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    if s.export.busy {
        return;
    }
    let is_obj = output.extension().and_then(|ext| ext.to_str()).is_some_and(|ext| ext.eq_ignore_ascii_case("obj"));
    if let Some(group) = s.groups.active() {
        if !is_obj {
            s.status = s.t("Groups are exported as OBJ. Choose that format or select one object.",
                "I gruppi si esportano in OBJ. Scegli quel formato o seleziona un oggetto.").into();
            return;
        }
        let layers: Vec<_> = s.layers.iter().filter(|layer| s.groups.in_branch(group, layer.parent)).cloned().collect();
        worker::spawn(tx.clone(), ctx.clone(), move || {
            use volpe_cli::reconstruct::texture::{write_group_obj, ExportSurface};
            let mut layers = layers;
            if let Err(e) = layers.iter_mut().try_for_each(crate::layers::Layer::unpark) {
                return WorkerMsg::Exported(Err(e));
            }
            let images: Vec<_> = layers.iter().map(|layer| layer.texture.as_ref().map(|image| image.to_atlas())).collect();
            let surfaces: Vec<_> = layers.iter().zip(&images).map(|(layer, image)| ExportSurface {
                name: &layer.name, mesh: &layer.mesh, image: image.as_ref(),
            }).collect();
            WorkerMsg::Exported(write_group_obj(&output, &surfaces))
        });
    } else if s.active_layer.is_some_and(|i| s.layers[i].parked.is_some()) {
        s.status = s.t("Load the object into memory first.", "Prima carica l'oggetto in memoria.").into();
        return;
    } else if let Some(m) = s.scene.clone() {
        let atlas = s.scene_texture.clone().filter(|_| is_obj);
        worker::spawn(tx.clone(), ctx.clone(), move || {
            let r = if let Some(atlas) = atlas {
                volpe_cli::reconstruct::texture::write_textured_obj(&output, &m, &atlas.to_atlas())
            } else {
                volpe_cli::write_mesh(&output, &m)
            };
            WorkerMsg::Exported(r.map(|_| volpe_cli::MeshReport { vertices: m.vertex_count(), faces: m.faces.len() }))
        });
    } else {
        s.status = s.t("Select an object to export.", "Seleziona un oggetto da esportare.").into();
        return;
    }
    s.export.busy = true;
    s.status = s.t("Exporting...", "Esportazione in corso...").into();
}

/// Waits for one batch of files sent by a paired device on the local network.
pub fn receive_ui(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    ui.label(egui::RichText::new(tr("Listen on TCP port for a paired handheld transfer batch.")).weak().small());
    ui.add_enabled_ui(!s.export.lan_busy, |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Port"));
            ui.add(egui::TextEdit::singleline(&mut s.export.lan_port).desired_width(58.0));
            ui.label(tr("Dir"));
            let w = (ui.available_width() - 44.0).max(80.0);
            ui.add(egui::TextEdit::singleline(&mut s.export.lan_dir).desired_width(w));
            if ui.button("...").clicked() {
                dialog::pick(DialogTarget::ReceiveDir, DialogKind::Directory, tr("Transfer Destination"), tx, ctx);
            }
        });
        if ui.button(tr("Listen and receive one batch")).clicked() {
            let port = s.export.lan_port.trim().parse::<u16>().unwrap_or(volpe_core::lan_transfer::DEFAULT_PORT);
            let dir = PathBuf::from(s.export.lan_dir.trim());
            s.export.lan_busy = true;
            s.export.lan_status = say("Listening on 0.0.0.0:{}...", &[&port]);
            worker::spawn(tx.clone(), ctx.clone(), move || {
                let r = (|| {
                    let rx = volpe_core::lan_transfer::LanReceiver::bind(&format!("0.0.0.0:{port}"), dir)
                        .map_err(|e| say("LAN bind failed: {}", &[&e]))?;
                    rx.accept_one().map_err(|e| say("LAN transfer failed: {}", &[&e]))
                })();
                WorkerMsg::LanReceived(r)
            });
        }
    });
    super::status(ui, &s.export.lan_status);
}

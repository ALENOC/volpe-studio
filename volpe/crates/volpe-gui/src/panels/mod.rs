//! One module per work area, plus project file handling.

pub mod align;
pub mod calib;
pub mod capture;
pub mod export;
pub mod frames;
pub mod fuse;
pub mod measure;
pub mod photos;
pub mod process;
pub mod scan;
pub mod settings;
pub mod view3d;

use std::path::PathBuf;
use std::sync::mpsc::Sender;

use eframe::egui;
use volpe_mesh::project::Project;

use crate::lang::tr;
use crate::dialog::{self, DialogKind, DialogTarget};
use crate::state::{State, WorkerMsg};
use crate::worker;

/// Saves to the known project file, or asks for one first. Returns true once written.
pub fn save_or_ask(s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) -> bool {
    if s.data.project_path.trim().is_empty() {
        dialog::pick(DialogTarget::SaveProject, DialogKind::SaveFile, tr("Save Project"), tx, ctx);
        return false;
    }
    save_project(s)
}

/// Writes the current scene as a Volpe project file at data.project_path.
pub fn save_project(s: &mut State) -> bool {
    let mut path = PathBuf::from(s.data.project_path.trim());
    if path.extension().is_none() {
        path.set_extension("volpe");
    }
    if s.data.project == "Untitled" {
        if let Some(stem) = path.file_stem().and_then(|n| n.to_str()) {
            s.data.project = stem.to_owned();
        }
    }
    let mut p = Project::new(s.data.project.clone());
    p.settings_text = s.layer_notes();
    match s.layers.iter().map(crate::layers::Layer::to_object).collect() {
        Ok(objects) => p.objects = objects,
        Err(e) => {
            s.status = e;
            return false;
        }
    }
    p.groups = s.groups.clone();
    p.view = Some(s.project_view());
    p.measurements = s.measure.entries.clone();
    match p.save(&path) {
        Ok(()) => {
            let text = path.to_string_lossy().into_owned();
            s.settings.values.push_recent_project(&text);
            s.data.project_path = text;
            s.mark_saved();
            s.log(s.t("Project saved", "Progetto salvato"));
            true
        }
        Err(e) => {
            s.status = e;
            false
        }
    }
}

/// Starts loading a Volpe project file into the scene.
pub fn open_project(s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context, path: PathBuf) {
    if s.view.busy {
        return;
    }
    s.view.busy = true;
    s.view.status = s.t("Loading project...", "Caricamento del progetto...").into();
    let foreign = volpe_mesh::scanproj::supported(&path);
    if foreign {
        let epoch = s.project_epoch;
        worker::spawn(tx.clone(), ctx.clone(), move || WorkerMsg::ScansImported(epoch, volpe_mesh::scanproj::open(&path)));
        return;
    }
    let p = path.to_string_lossy().to_string();
    s.settings.values.push_recent_project(&p);
    let epoch = s.project_epoch;
    worker::spawn(tx.clone(), ctx.clone(), move || {
        let result = Project::load(&path);
        WorkerMsg::ProjectLoaded(epoch, path, result)
    });
}

/// Standard status line of a panel.
pub fn status(ui: &mut egui::Ui, text: &str) {
    if !text.is_empty() {
        ui.add_space(6.0);
        ui.label(egui::RichText::new(crate::lang::any(text)).small());
    }
}

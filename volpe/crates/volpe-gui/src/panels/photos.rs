//! Texture from photos: load them, mark matching points, project them.

use std::path::PathBuf;
use std::sync::mpsc::Sender;

use eframe::egui::{self, vec2, Rect, Sense};
use volpe_cli::reconstruct::photo;
use volpe_mesh::texture::Image;
use volpe_recon::photo::{PhotoPose, MIN_POINTS};

use crate::lang::tr;
use crate::dialog::{self, DialogKind, DialogTarget};
use crate::state::{State, WorkerMsg};
use crate::theme::{self, Theme};
use crate::worker;

/// One photo with the points marked so far.
pub struct Photo {
    pub path: PathBuf,
    image: Image,
    texture: egui::TextureHandle,
    /// Marked places in the photo, in pixels.
    pub pixels: Vec<[f64; 2]>,
    /// Marked places on the model.
    pub points: Vec<[f32; 3]>,
    placed: Option<PhotoPose>,
}

#[derive(Default)]
pub struct PhotoState {
    pub photos: Vec<Photo>,
    pub current: usize,
    pub output: String,
    pub busy: bool,
    pub status: String,
    pub zoom: f32,
    pub pan: egui::Vec2,
    pub interval: f32,
    pub shots: u32,
}

/// Color of the numbered marks shared by the photo and the model.
pub fn mark_color(index: usize) -> egui::Color32 {
    let [r, g, b] = theme::layer_color(index as u64 + 1);
    egui::Color32::from_rgb(r, g, b)
}

/// Draws a numbered mark.
pub fn mark(painter: &egui::Painter, at: egui::Pos2, index: usize) {
    painter.circle(at, 9.0, mark_color(index), egui::Stroke::new(1.5, egui::Color32::from_rgb(30, 26, 24)));
    painter.text(at, egui::Align2::CENTER_CENTER, (index + 1).to_string(), theme::strong(12.0), egui::Color32::BLACK);
}

pub fn load(s: &mut State, path: PathBuf, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    s.photos.busy = true;
    s.photos.status.clear();
    worker::spawn(tx.clone(), ctx.clone(), move || {
        let image = photo::load(&path);
        WorkerMsg::PhotoLoaded(path, image)
    });
}

pub fn loaded(s: &mut State, path: PathBuf, image: Result<Image, String>, ctx: &egui::Context) {
    s.photos.busy = false;
    match image {
        Ok(image) => {
            let pixels = egui::ColorImage::from_rgb([image.width, image.height], &image.rgb);
            let texture = ctx.load_texture(format!("photo-{}", &path.display()), pixels, egui::TextureOptions::LINEAR);
            s.photos.photos.push(Photo { path, image, texture, pixels: Vec::new(), points: Vec::new(), placed: None });
            s.photos.current = s.photos.photos.len() - 1;
            (s.photos.zoom, s.photos.pan) = (1.0, egui::Vec2::ZERO);
        }
        Err(e) => s.photos.status = e,
    }
}

/// Adds a point clicked on the model to the open photo.
pub fn mark_model(s: &mut State, point: [f32; 3]) {
    if let Some(p) = s.photos.photos.get_mut(s.photos.current) {
        p.points.push(point);
        p.placed = None;
    }
    solve(s);
}

fn solve(s: &mut State) {
    let Some(p) = s.photos.photos.get_mut(s.photos.current) else { return };
    p.placed = None;
    if p.points.len() == p.pixels.len() && p.points.len() >= MIN_POINTS {
        match photo::place(&p.image, &p.points, &p.pixels) {
            Ok(placed) => {
                p.placed = Some(placed);
                s.photos.status.clear();
            }
            Err(e) => s.photos.status = e,
        }
    }
}

pub fn ui(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    theme::note(ui, s.t("Click the same details first here and then on the model: at least six, spread over the object. Right click removes the last one.",
        "Fai clic sugli stessi dettagli prima qui e poi sul modello: almeno sei, sparsi sull'oggetto. Il clic destro toglie l'ultimo."));
    ui.horizontal_wrapped(|ui| {
        if ui.add_enabled(!s.photos.busy, egui::Button::new(s.t("Add photo...", "Aggiungi foto..."))).clicked() {
            dialog::pick(DialogTarget::Photo, DialogKind::OpenFile, tr("Add Photo"), tx, ctx);
        }
        let ready = s.t("placed", "posizionata");
        for i in 0..s.photos.photos.len() {
            let p = &s.photos.photos[i];
            let name = p.path.file_name().and_then(|n| n.to_str()).unwrap_or("photo");
            let text = if p.placed.is_some() { format!("{name} ({ready})") } else { name.to_owned() };
            if ui.selectable_label(s.photos.current == i, text).clicked() {
                s.photos.current = i;
                (s.photos.zoom, s.photos.pan) = (1.0, egui::Vec2::ZERO);
                s.view.dirty = true;
            }
        }
    });
    if !s.photos.photos.is_empty() {
        s.photos.current = s.photos.current.min(s.photos.photos.len() - 1);
        let (sent, resolved) = canvas(ui, s);
        if sent || resolved {
            solve(s);
        }
        let p = &s.photos.photos[s.photos.current];
        let mut text = format!("{}: {} / {}", s.t("Marked here / on the model", "Segnati qui / sul modello"), p.pixels.len(), p.points.len());
        if let Some(placed) = &p.placed {
            text.push_str(&format!("   {} {:.1} px", s.t("mean error", "errore medio"), placed.rmse));
        }
        ui.label(text);
        ui.horizontal(|ui| {
            if ui.button(s.t("Clear points", "Cancella punti")).clicked() {
                let p = &mut s.photos.photos[s.photos.current];
                p.pixels.clear();
                p.points.clear();
                p.placed = None;
            }
            if ui.button(s.t("Remove photo", "Rimuovi foto")).clicked() {
                s.photos.photos.remove(s.photos.current);
            }
        });
    }
    ui.separator();
    ui.horizontal(|ui| {
        ui.label(s.t("Folder", "Cartella"));
        let w = (ui.available_width() - 46.0).max(80.0);
        ui.add(egui::TextEdit::singleline(&mut s.photos.output).desired_width(w).hint_text("photo-model"));
        if ui.button("...").clicked() {
            dialog::pick(DialogTarget::PhotoOutput, DialogKind::Directory, tr("Texture Output Folder"), tx, ctx);
        }
    });
    let placed: Vec<_> = s.photos.photos.iter().filter_map(|p| Some((p.path.clone(), p.placed?))).collect();
    let mesh = s.scene.clone().filter(|m| !m.faces.is_empty());
    let can = !placed.is_empty() && mesh.is_some() && !s.process.busy;
    if ui.add_enabled(can, egui::Button::new(s.t("Project the placed photos", "Proietta le foto posizionate"))).clicked() {
        let name = if s.photos.output.trim().is_empty() { "photo-model" } else { s.photos.output.trim() };
        let base = super::scan::output_folder(s).join(name);
        let mut output = base.clone();
        // Results never overwrite: an existing folder receives a new one inside it.
        for n in 1.. {
            if !output.exists() {
                break;
            }
            output = base.join(format!("textured_{}", &n));
        }
        s.process.busy = true;
        s.photos.status = s.t("Projecting photos...", "Proiezione delle foto...").into();
        if let Some(mesh) = mesh {
            worker::spawn(tx.clone(), ctx.clone(), move || {
                let result = photo::bake(&mesh, &placed, &output);
                WorkerMsg::TextureSaved(output.join("model.obj"), result)
            });
        }
    }
    if let Some(path) = s.process.texture_saved.clone() {
        if ui.add_enabled(!s.view.busy, egui::Button::new(s.t("Open the textured model", "Apri il modello con texture"))).clicked() {
            super::view3d::load(s, tx, ctx, path);
        }
    }
    super::status(ui, &s.photos.status);
    ui.collapsing(s.t("Phone shutter", "Scatto del telefono"), |ui| {
        theme::note(ui, s.t("Pair the phone with the scanner bracket and open its camera: each press of the volume key takes a photo.",
            "Abbina il telefono alla staffa dello scanner e apri la fotocamera: ogni pressione del tasto volume scatta una foto."));
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut s.photos.shots).range(1..=200));
            ui.label(s.t("photos, one every", "foto, una ogni"));
            ui.add(egui::DragValue::new(&mut s.photos.interval).range(0.5..=30.0).speed(0.1).suffix(" s"));
        });
        super::scan::shutter_button(ui, s, tx, ctx);
    });
}

/// The photo with its marks. Returns whether the marks changed.
fn canvas(ui: &mut egui::Ui, s: &mut State) -> (bool, bool) {
    let t = Theme::of(ui);
    let state = &mut s.photos;
    let p = &mut state.photos[state.current];
    let size = vec2(ui.available_width(), 330.0);
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click_and_drag());
    let natural = vec2(p.image.width as f32, p.image.height as f32);
    let fit = (rect.width() / natural.x).min(rect.height() / natural.y);
    if resp.hovered() {
        let scroll = ui.input(|i| i.smooth_scroll_delta.y);
        state.zoom = (state.zoom.max(1.0) * (scroll * 0.004).exp()).clamp(1.0, 12.0);
    }
    if resp.dragged() {
        state.pan += resp.drag_delta();
    }
    let scale = fit * state.zoom.max(1.0);
    let shown = natural * scale;
    let slack = ((shown - rect.size()) * 0.5).max(egui::Vec2::ZERO);
    state.pan = state.pan.clamp(-slack, slack);
    let picture = Rect::from_center_size(rect.center() + state.pan, shown);
    let painter = ui.painter().with_clip_rect(rect);
    painter.rect_filled(rect, 4.0, t.well);
    painter.image(p.texture.id(), picture, Rect::from_min_max(egui::Pos2::ZERO, egui::pos2(1.0, 1.0)), egui::Color32::WHITE);
    let mut changed = (false, false);
    if let Some(at) = resp.interact_pointer_pos().filter(|at| resp.clicked() && picture.contains(*at)) {
        let at = (at - picture.min) / scale;
        p.pixels.push([f64::from(at.x), f64::from(at.y)]);
        changed.0 = true;
    }
    if resp.secondary_clicked() {
        // Take back the mark that has no partner yet, or a whole pair.
        if p.points.len() >= p.pixels.len() {
            p.points.pop();
        }
        p.pixels.pop();
        changed.1 = true;
    }
    for (i, px) in p.pixels.iter().enumerate() {
        mark(&painter, picture.min + vec2(px[0] as f32, px[1] as f32) * scale, i);
    }
    changed
}

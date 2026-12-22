//! Startup screens: a short splash, then the start page with recent work.

use std::path::{Path, PathBuf};
use std::sync::mpsc::Sender;

use eframe::egui::{self, Align, Layout, RichText, Sense, Ui, vec2};

use crate::icons::{self, Icon};
use crate::shell::{self, Command};
use crate::state::{Pending, Phase, State, WorkMode, WorkerMsg};
use crate::theme::{self, Theme};

pub fn show(ui: &mut Ui, s: &mut State, tx: &Sender<WorkerMsg>) {
    match s.phase {
        Phase::Splash => splash(ui, s),
        Phase::Home => {
            shell::title_bar(ui, s, tx);
            egui::CentralPanel::default().frame(egui::Frame::new().fill(Theme::of(ui).panel)).show(ui, |ui| home(ui, s, tx));
        }
        Phase::Workspace => {}
    }
}

fn logo(ui: &mut Ui, s: &State, side: f32) {
    if let Some(tex) = &s.logo {
        ui.image((tex.id(), vec2(side, side)));
    }
}

fn splash(ui: &mut Ui, s: &mut State) {
    ui.vertical_centered(|ui| {
        ui.add_space(ui.available_height() * 0.3);
        logo(ui, s, 128.0);
        ui.add_space(10.0);
        ui.label(RichText::new("Volpe Studio").font(theme::strong(30.0)));
        ui.spinner();
    });
    if ui.input(|i| i.pointer.any_click() || i.key_pressed(egui::Key::Enter)) {
        s.phase = Phase::Home;
    }
}

fn home(ui: &mut Ui, s: &mut State, tx: &Sender<WorkerMsg>) {
    let ctx = ui.ctx().clone();
    let width = (ui.available_width() - 48.0).clamp(320.0, 860.0);
    let side = ((ui.available_width() - width) * 0.5).max(0.0);
    egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
        ui.add_space(48.0);
        ui.horizontal(|ui| {
            ui.add_space(side);
            ui.vertical(|ui| {
                ui.set_width(width);
                ui.horizontal(|ui| {
                    logo(ui, s, 84.0);
                    ui.add_space(8.0);
                    ui.vertical(|ui| {
                        ui.add_space(14.0);
                        ui.label(RichText::new(s.t("What are you scanning today?", "Cosa scansioni oggi?")).font(theme::strong(28.0)));
                        device_line(ui, s);
                    });
                });
                ui.add_space(26.0);
                cards(ui, s, tx, &ctx, width);
                ui.add_space(30.0);
                recent(ui, s, tx, &ctx);
            });
        });
    });
}

fn device_line(ui: &mut Ui, s: &State) {
    let t = Theme::of(ui);
    let (color, text) = match &s.device.report {
        Some(r) => (t.ok, format!("Fox {} {}", r.serial.as_deref().unwrap_or(""), s.t("is ready", "e' pronto"))),
        None if s.device.busy => (t.weak, s.t("Looking for the scanner...", "Ricerca dello scanner...").into()),
        None => (t.warn, s.t("Scanner offline: you can still work on files", "Scanner non collegato: puoi comunque lavorare sui file").into()),
    };
    ui.label(RichText::new(text).color(color));
}

fn cards(ui: &mut Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context, width: f32) {
    let t = Theme::of(ui);
    let size = vec2((width - 36.0) / 4.0, 128.0);
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 12.0;
        for (i, (icon, title, note)) in [
            (Icon::Light, s.t("Handheld scan", "Scansione a mano"), s.t("Large objects", "Oggetti grandi")),
            (Icon::Volume, s.t("Turntable scan", "Piatto rotante"), s.t("Small objects", "Oggetti piccoli")),
            (Icon::Layers, s.t("Edit", "Modifica"), s.t("Empty workspace", "Area di lavoro vuota")),
            (Icon::Import, s.t("Open project", "Apri progetto"), s.t("From a file", "Da file")),
        ].into_iter().enumerate() {
            let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
            let hover = resp.hovered();
            ui.painter().rect_filled(rect, 12.0, if hover { t.raised } else { t.well });
            let color = if hover || i == 0 { t.accent } else { t.text };
            icons::paint(ui.painter(), icon, egui::Rect::from_min_size(rect.min + vec2(18.0, 18.0), vec2(34.0, 34.0)), color);
            ui.painter().text(rect.left_bottom() + vec2(18.0, -36.0), egui::Align2::LEFT_BOTTOM, title, theme::strong(17.0), t.text);
            ui.painter().text(rect.left_bottom() + vec2(18.0, -16.0), egui::Align2::LEFT_BOTTOM, note, egui::FontId::proportional(14.0), t.weak);
            resp.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, title));
            if resp.clicked() {
                if i == 3 {
                    shell::run(Command::Open, s, tx, ctx);
                    continue;
                }
                s.phase = Phase::Workspace;
                let mode = [WorkMode::Easy, WorkMode::Table, WorkMode::Edit][i];
                crate::panels::scan::enter_mode(s, mode, ctx);
            }
        }
    });
}

fn recent(ui: &mut Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let t = Theme::of(ui);
    ui.horizontal(|ui| {
        ui.label(RichText::new(s.t("Recent work", "Lavori recenti")).font(theme::strong(18.0)));
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let hint = s.t("Search", "Cerca");
            ui.add(egui::TextEdit::singleline(&mut s.home_filter).hint_text(hint).desired_width(220.0));
        });
    });
    ui.add_space(6.0);
    let filter = s.home_filter.to_lowercase();
    let v = &s.settings.values;
    let items: Vec<(bool, String)> = v.recent_projects.iter().map(|p| (true, p.clone()))
        .chain(v.recent_files.iter().map(|p| (false, p.clone())))
        .filter(|(_, p)| p.to_lowercase().contains(&filter)).collect();
    if items.is_empty() {
        theme::note(ui, s.t("Projects and models you open will be listed here.", "Qui compariranno i progetti e i modelli aperti."));
    }
    for (project, path) in items {
        let exists = Path::new(&path).is_file();
        let (rect, resp) = ui.allocate_exact_size(vec2(ui.available_width(), 40.0), if exists { Sense::click() } else { Sense::hover() });
        if exists && resp.hovered() {
            ui.painter().rect_filled(rect, 8.0, t.well);
        }
        let color = if exists { t.text } else { t.weak.gamma_multiply(0.6) };
        let icon = if project { Icon::Layers } else { Icon::Volume };
        icons::paint(ui.painter(), icon, egui::Rect::from_center_size(rect.left_center() + vec2(20.0, 0.0), vec2(18.0, 18.0)), if project && exists { t.accent } else { t.weak });
        let name = Path::new(&path).file_name().and_then(|n| n.to_str()).unwrap_or(&path);
        let painter = ui.painter().with_clip_rect(rect);
        painter.text(rect.left_center() + vec2(44.0, 0.0), egui::Align2::LEFT_CENTER, name, egui::FontId::proportional(15.0), color);
        let folder = Path::new(&path).parent().map(|p| p.to_string_lossy().into_owned()).unwrap_or_default();
        let half = egui::Rect::from_min_max(egui::pos2(rect.center().x, rect.min.y), rect.max);
        ui.painter().with_clip_rect(half).text(half.right_center() - vec2(12.0, 0.0), egui::Align2::RIGHT_CENTER, folder, egui::FontId::proportional(13.0), t.weak);
        if resp.on_hover_text(&path).clicked() {
            if project {
                shell::guarded(s, Pending::Open(PathBuf::from(path)), tx, ctx);
            } else {
                s.phase = Phase::Workspace;
                crate::panels::view3d::load(s, tx, ctx, PathBuf::from(path));
            }
        }
    }
}

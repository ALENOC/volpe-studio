//! Engine parameters that rarely need changes: fusion, reconstruction, smoothing and transfer.

use eframe::egui;

use crate::state::State;
use crate::theme;

pub fn ui(ui: &mut egui::Ui, s: &mut State) {
    let names = [
        s.t("Scan point spacing (mm)", "Distanza tra i punti (mm)"),
        s.t("Reconstruction smoothing", "Morbidezza ricostruzione"),
        s.t("Reconstruction trim", "Rifilatura ricostruzione"),
        s.t("Drop pieces below this area share", "Scarta parti sotto questa quota di area"),
        s.t("Smoothing strength", "Intensita' levigatura"),
        s.t("Smoothing recovery", "Recupero levigatura"),
        s.t("Turntable step (deg)", "Passo piatto (gradi)"),
        s.t("Transfer port", "Porta di ricezione"),
    ];
    let v = &mut s.settings.values;
    let mut changed = false;
    egui::Grid::new("engine-parameters").num_columns(2).spacing([20.0, 8.0]).show(ui, |ui| {
        let widgets = [
            egui::DragValue::new(&mut v.tsdf_resolution).speed(0.05).range(0.1..=10.0),
            egui::DragValue::new(&mut v.poisson_samples_per_node).speed(0.05).range(1.0..=10.0),
            egui::DragValue::new(&mut v.poisson_trim_value).speed(0.05).range(0.0..=12.0),
            egui::DragValue::new(&mut v.poisson_island_area_ratio).speed(0.001).range(0.0..=0.5),
            egui::DragValue::new(&mut v.smooth_param1).speed(0.01).range(0.01..=0.99),
            egui::DragValue::new(&mut v.smooth_param2).speed(0.01).range(0.01..=0.99),
            egui::DragValue::new(&mut v.turntable_step).range(1..=180),
            egui::DragValue::new(&mut v.lan_port).range(1024..=65535),
        ];
        for (name, widget) in names.into_iter().zip(widgets) {
            ui.label(name);
            changed |= ui.add_sized([90.0, 24.0], widget).changed();
            ui.end_row();
        }
    });
    if changed {
        v.touch();
    }
    ui.add_space(6.0);
    theme::note(ui, format!("{}: {}", s.t("Settings file", "File impostazioni"), s.settings.path.display()));
}

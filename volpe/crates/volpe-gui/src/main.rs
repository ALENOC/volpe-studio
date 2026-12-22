//! Volpe Studio GUI: Fox scanner workflow.

mod app;
mod dialog;
mod dialogs;
mod icons;
mod lang;
mod layers;
mod panels;
mod park;
mod pnm;
mod raster;
mod screens;
mod settings;
mod shell;
mod state;
mod system;
mod table;
mod theme;
mod worker;

pub(crate) const ICON: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/volpe-128.rgba"));

fn main() -> eframe::Result {
    let smoke = std::env::var_os("VOLPE_GUI_SMOKE").is_some();
    let icon = eframe::egui::IconData { rgba: ICON.to_vec(), width: 128, height: 128 };
    let opts = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default().with_inner_size([1440.0, 860.0])
            .with_min_inner_size([1080.0, 640.0]).with_decorations(false).with_icon(icon),
        ..Default::default()
    };
    eframe::run_native("Volpe Studio", opts, Box::new(|cc| Ok(Box::new(app::VolpeApp::new(cc, smoke)))))
}

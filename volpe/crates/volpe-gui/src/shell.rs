//! Window frame around the work areas: title bar with menus, mode bar, tool rail,
//! tool strip, right panel with the object list, and status bar.

use std::{collections::HashMap, path::PathBuf, sync::mpsc::Sender};

use eframe::egui::{self, Align, Color32, Key, Layout, Margin, Modifiers, Rect, RichText, Sense, Ui, ViewportCommand, vec2};

use crate::lang::tr;
use crate::dialog::{self, DialogKind, DialogTarget};
use crate::icons::{self, Icon};
use crate::panels::{self, align, measure, process::{self, Step}, scan, view3d::{self, SelectCommand}};
use crate::raster::{camera::Projection, render::{ColorScheme, DisplayMode, ShadingMode, ViewDir, view_camera}};
use crate::state::{Extra, MeasureTool, Modal, Panel, Pending, Phase, SelectionTool, SettingsPage, State, Tool, WorkMode, WorkerMsg};
use crate::theme::{self, Theme};
use crate::worker;

type Tx = Sender<WorkerMsg>;

/// Commands reachable from menus and keyboard shortcuts.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Command {
    New, Open, Save, SaveAs, Import, Export, Receive, Settings, Quit,
    ZoomIn, ZoomOut, Fit,
    Undo, Redo, SelectAll, Invert, Boundary, Plane, ClearSelection, Delete, Refine,
    Calibration, Guide,
}

pub const COMMANDS: [Command; 23] = [
    Command::New, Command::Open, Command::Save, Command::SaveAs, Command::Import, Command::Export, Command::Receive,
    Command::Settings, Command::Quit, Command::ZoomIn, Command::ZoomOut, Command::Fit, Command::Undo, Command::Redo,
    Command::SelectAll, Command::Invert, Command::Boundary, Command::Plane, Command::ClearSelection, Command::Delete,
    Command::Refine, Command::Calibration, Command::Guide,
];

impl Command {
    pub fn name(self, s: &State) -> &'static str {
        match self {
            Command::New => s.t("New project", "Nuovo progetto"),
            Command::Open => s.t("Open project...", "Apri progetto..."),
            Command::Save => s.t("Save project", "Salva progetto"),
            Command::SaveAs => s.t("Save as...", "Salva con nome..."),
            Command::Import => s.t("Import model...", "Importa modello..."),
            Command::Export => s.t("Export...", "Esporta..."),
            Command::Receive => s.t("Receive from device...", "Ricevi da dispositivo..."),
            Command::Settings => s.t("Settings...", "Impostazioni..."),
            Command::Quit => s.t("Quit", "Esci"),
            Command::ZoomIn => s.t("Zoom in", "Ingrandisci"),
            Command::ZoomOut => s.t("Zoom out", "Riduci"),
            Command::Fit => s.t("Fit view", "Adatta vista"),
            Command::Undo => s.t("Undo", "Annulla"),
            Command::Redo => s.t("Redo", "Ripeti"),
            Command::SelectAll => s.t("Select all", "Seleziona tutto"),
            Command::Invert => s.t("Invert selection", "Inverti selezione"),
            Command::Boundary => s.t("Select open edges", "Seleziona bordi aperti"),
            Command::Plane => s.t("Extend selection to plane", "Estendi selezione al piano"),
            Command::ClearSelection => s.t("Clear selection", "Annulla selezione"),
            Command::Delete => s.t("Delete selection", "Elimina selezione"),
            Command::Refine => s.t("Refine alignment of visible objects", "Affina allineamento degli oggetti visibili"),
            Command::Calibration => s.t("Import calibration...", "Importa calibrazione..."),
            Command::Guide => s.t("Guide", "Guida"),
        }
    }

    fn keys(self) -> Option<(Modifiers, Key)> {
        let ctrl = Modifiers::COMMAND;
        Some(match self {
            Command::New => (ctrl, Key::N),
            Command::Open => (ctrl, Key::O),
            Command::Save => (ctrl, Key::S),
            Command::SaveAs => (ctrl | Modifiers::SHIFT, Key::S),
            Command::Import => (ctrl, Key::I),
            Command::Export => (ctrl, Key::E),
            Command::Quit => (ctrl, Key::Q),
            Command::ZoomIn => (ctrl, Key::ArrowUp),
            Command::ZoomOut => (ctrl, Key::ArrowDown),
            Command::Fit => (Modifiers::NONE, Key::F),
            Command::Undo => (ctrl, Key::Z),
            Command::Redo => (ctrl, Key::Y),
            Command::SelectAll => (ctrl, Key::A),
            Command::Invert => (ctrl, Key::R),
            Command::ClearSelection => (ctrl, Key::D),
            Command::Delete => (Modifiers::NONE, Key::Delete),
            Command::Calibration => (ctrl, Key::P),
            Command::Guide => (Modifiers::NONE, Key::F1),
            _ => return None,
        })
    }

    pub fn shortcut_text(self) -> String {
        self.keys().map_or(String::new(), |(m, key)| {
            let mut text = String::new();
            if m.command {
                text.push_str("Ctrl+");
            }
            if m.shift {
                text.push_str("Shift+");
            }
            text + match key {
                Key::ArrowUp => "Up",
                Key::ArrowDown => tr("Down"),
                key => key.name(),
            }
        })
    }

    fn enabled(self, s: &State) -> bool {
        let editing = s.mode == WorkMode::Edit;
        match self {
            Command::New | Command::Open | Command::Import => editing && !s.view.busy,
            Command::Export => editing && (s.scene.is_some() || s.groups.active().is_some()),
            Command::Undo => editing && s.can_undo_scene(),
            Command::Redo => editing && s.can_redo_scene(),
            Command::SelectAll | Command::Boundary => editing && s.scene.is_some(),
            Command::Invert | Command::Plane | Command::ClearSelection | Command::Delete => editing && s.view.selection.is_some(),
            Command::Refine => editing && !s.align.busy && s.layers.iter().filter(|l| s.layer_visible(l)).count() >= 2,
            _ => true,
        }
    }
}

pub fn run(command: Command, s: &mut State, tx: &Tx, ctx: &egui::Context) {
    if !command.enabled(s) {
        return;
    }
    match command {
        Command::New => guarded(s, Pending::New, tx, ctx),
        Command::Open => guarded(s, Pending::OpenDialog, tx, ctx),
        Command::Quit => guarded(s, Pending::Quit, tx, ctx),
        Command::Save => {
            panels::save_or_ask(s, tx, ctx);
        }
        Command::SaveAs => dialog::pick(DialogTarget::SaveProject, DialogKind::SaveFile, tr("Save Project As"), tx, ctx),
        Command::Import => dialog::pick(DialogTarget::OpenMesh, DialogKind::OpenFile, tr("Import Model"), tx, ctx),
        Command::Export => s.modal = Some(Modal::Export),
        Command::Receive => s.modal = Some(Modal::Receive),
        Command::Settings => open_settings(s, SettingsPage::General),
        Command::ZoomIn | Command::ZoomOut => {
            s.view.camera.zoom(if command == Command::ZoomIn { 0.85 } else { 1.0 / 0.85 });
            s.view.dirty = true;
        }
        Command::Fit => s.fit_layers(),
        Command::Undo => s.undo_scene(),
        Command::Redo => s.redo_scene(),
        Command::SelectAll => view3d::select_command(s, SelectCommand::All),
        Command::Invert => view3d::select_command(s, SelectCommand::Invert),
        Command::Boundary => view3d::select_command(s, SelectCommand::Boundary),
        Command::Plane => view3d::select_command(s, SelectCommand::Plane),
        Command::ClearSelection => view3d::select_command(s, SelectCommand::Clear),
        Command::Delete => view3d::delete_selection(s),
        Command::Refine => align::run_batch(s, tx, ctx),
        Command::Calibration => dialog::pick(DialogTarget::DeviceFile, DialogKind::OpenFile, tr("Import Calibration"), tx, ctx),
        Command::Guide => s.modal = Some(Modal::Guide),
    }
}

pub fn open_settings(s: &mut State, page: SettingsPage) {
    s.settings_backup = Some(s.settings.values.clone());
    s.modal = Some(Modal::Settings(page));
}

/// Runs `action`, first asking about unsaved changes when there are any.
pub fn guarded(s: &mut State, action: Pending, tx: &Tx, ctx: &egui::Context) {
    if scan::has_unsaved_frames(s) {
        s.status = s.t("Finish the scan or start over first.", "Prima termina o ricomincia la scansione.").into();
    } else if s.modified() {
        s.modal = Some(Modal::Unsaved(action));
    } else {
        proceed(s, action, tx, ctx);
    }
}

/// Carries out an action whose unsaved changes have been dealt with.
pub fn proceed(s: &mut State, action: Pending, tx: &Tx, ctx: &egui::Context) {
    match action {
        Pending::New => {
            s.new_project();
            s.phase = Phase::Workspace;
            s.status = s.t("New project", "Nuovo progetto").into();
        }
        Pending::OpenDialog => dialog::pick(DialogTarget::OpenProject, DialogKind::OpenFile, tr("Open Project"), tx, ctx),
        Pending::Open(path) => {
            s.phase = Phase::Workspace;
            panels::open_project(s, tx, ctx, path);
        }
        Pending::Quit => {
            s.mark_saved();
            ctx.send_viewport_cmd(ViewportCommand::Close);
        }
    }
}

pub fn shortcuts(s: &mut State, tx: &Tx, ctx: &egui::Context) {
    if s.modal.is_some() {
        if ctx.input(|i| i.key_pressed(Key::Escape)) {
            crate::dialogs::dismiss(s, ctx);
        }
        return;
    }
    let typing = ctx.egui_wants_keyboard_input();
    // Longer chords first, so that Ctrl+Shift+S is not read as Ctrl+S.
    let mut order = COMMANDS;
    order.sort_by_key(|c| !c.keys().is_some_and(|(m, _)| m.shift));
    for command in order {
        let Some((mods, key)) = command.keys() else { continue };
        if typing && (!mods.command || matches!(command, Command::SelectAll | Command::Undo | Command::Redo | Command::ZoomIn | Command::ZoomOut)) {
            continue;
        }
        if ctx.input_mut(|i| i.consume_key(mods, key)) {
            run(command, s, tx, ctx);
        }
    }
    if typing {
        return;
    }
    if s.mode != WorkMode::Edit {
        if ctx.input(|i| i.modifiers.is_none() && i.key_pressed(Key::Space)) {
            scan::toggle_recording(s);
        }
        return;
    }
    if ctx.input(|i| i.key_pressed(Key::Escape)) {
        if !s.view.polygon.is_empty() || s.view.cut.is_some() || !s.view.measure_pts.is_empty() {
            s.set_tool(s.view.tool);
        } else {
            view3d::select_command(s, SelectCommand::Clear);
        }
    }
    for (key, tool) in [(Key::S, Tool::Select), (Key::C, Tool::Clip), (Key::T, Tool::Move), (Key::M, Tool::Measure)] {
        if ctx.input(|i| i.modifiers.is_none() && i.key_pressed(key)) && s.panel != Panel::Orient {
            s.set_tool(tool);
        }
    }
}

/// Title bar shared by the home screen and the workspace.
pub fn title_bar(ui: &mut Ui, s: &mut State, tx: &Tx) {
    let ctx = ui.ctx().clone();
    let fill = Theme::of(ui).panel;
    egui::Panel::top("volpe-title").exact_size(42.0).frame(egui::Frame::new().fill(fill).inner_margin(Margin::symmetric(12, 0))).show(ui, |ui| {
        let bar = ui.max_rect();
        let drag = ui.interact(bar, ui.scope_id().with("window-drag"), Sense::click_and_drag());
        if drag.double_clicked() {
            toggle_maximized(&ctx);
        } else if drag.drag_started_by(egui::PointerButton::Primary) {
            ctx.send_viewport_cmd(ViewportCommand::StartDrag);
        }
        ui.horizontal_centered(|ui| {
            if let Some(tex) = &s.logo {
                let (rect, _) = ui.allocate_exact_size(vec2(26.0, 26.0), Sense::hover());
                ui.painter().image(tex.id(), rect, Rect::from_min_max(egui::Pos2::ZERO, egui::pos2(1.0, 1.0)), Color32::WHITE);
            }
            ui.label(RichText::new("Volpe Studio").font(theme::strong(16.0)));
            ui.add_space(12.0);
            if s.phase == Phase::Workspace {
                egui::MenuBar::new().ui(ui, |ui| menus(ui, s, tx, &ctx));
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                if theme::icon_button(ui, Icon::Close, 30.0, false, true, s.t("Close", "Chiudi")).clicked() {
                    run(Command::Quit, s, tx, &ctx);
                }
                if theme::icon_button(ui, Icon::Maximize, 30.0, false, true, s.t("Maximize", "Ingrandisci finestra")).clicked() {
                    toggle_maximized(&ctx);
                }
                if theme::icon_button(ui, Icon::Minimize, 30.0, false, true, s.t("Minimize", "Riduci a icona")).clicked() {
                    ctx.send_viewport_cmd(ViewportCommand::Minimized(true));
                }
                ui.separator();
                if theme::icon_button(ui, Icon::Book, 30.0, false, true, s.t("Guide", "Guida")).clicked() {
                    s.modal = Some(Modal::Guide);
                }
                if s.phase == Phase::Workspace {
                    if theme::icon_button(ui, Icon::House, 30.0, false, s.mode == WorkMode::Edit, s.t("Start page", "Pagina iniziale")).clicked() {
                        s.phase = Phase::Home;
                    }
                    ui.add_space(8.0);
                    let mark = if s.modified() { " *" } else { "" };
                    let mut title: String = s.data.project.chars().take(40).collect();
                    title.push_str(mark);
                    let name = RichText::new(title).font(theme::strong(15.0));
                    let tip = s.t("Rename project", "Rinomina progetto");
                    if ui.add(egui::Button::new(name).frame(false)).on_hover_text(tip).clicked() {
                        s.data.rename_project = s.data.project.clone();
                        s.modal = Some(Modal::Rename);
                    }
                }
            });
        });
        ui.painter().hline(bar.x_range().expand(12.0), bar.max.y - 0.5, egui::Stroke::new(1.0, Theme::of(ui).line));
    });
}

fn toggle_maximized(ctx: &egui::Context) {
    let on = ctx.input(|i| i.viewport().maximized.unwrap_or(false));
    ctx.send_viewport_cmd(ViewportCommand::Maximized(!on));
}

/// Lets the borderless window be resized from its edges.
pub fn resize_edges(ui: &Ui) {
    let ctx = ui.ctx();
    if ctx.input(|i| i.viewport().maximized.unwrap_or(false) || i.viewport().fullscreen.unwrap_or(false)) {
        return;
    }
    let area = ctx.content_rect();
    let Some(p) = ctx.input(|i| i.pointer.hover_pos()) else { return };
    let near = |a: f32, b: f32| (a - b).abs() < 5.0;
    let (w, e, n, s) = (near(p.x, area.min.x), near(p.x, area.max.x), near(p.y, area.min.y), near(p.y, area.max.y));
    use egui::{CursorIcon as C, ResizeDirection as D};
    let (dir, cursor) = match (n, s, w, e) {
        (true, _, true, _) => (D::NorthWest, C::ResizeNorthWest),
        (true, _, _, true) => (D::NorthEast, C::ResizeNorthEast),
        (_, true, true, _) => (D::SouthWest, C::ResizeSouthWest),
        (_, true, _, true) => (D::SouthEast, C::ResizeSouthEast),
        (true, ..) => (D::North, C::ResizeNorth),
        (_, true, ..) => (D::South, C::ResizeSouth),
        (_, _, true, _) => (D::West, C::ResizeWest),
        (_, _, _, true) => (D::East, C::ResizeEast),
        _ => return,
    };
    ctx.set_cursor_icon(cursor);
    if ctx.input(|i| i.pointer.primary_pressed()) {
        ctx.send_viewport_cmd(ViewportCommand::BeginResize(dir));
    }
}

fn entry(ui: &mut Ui, s: &mut State, command: Command, tx: &Tx, ctx: &egui::Context) {
    let button = egui::Button::new(command.name(s)).shortcut_text(command.shortcut_text());
    if ui.add_enabled(command.enabled(s), button).clicked() {
        run(command, s, tx, ctx);
        ui.close();
    }
}

fn menus(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context) {
    let editing = s.mode == WorkMode::Edit;
    ui.menu_button(s.t("File", "File"), |ui| {
        ui.set_min_width(230.0);
        entry(ui, s, Command::New, tx, ctx);
        entry(ui, s, Command::Open, tx, ctx);
        let recent = s.settings.values.recent_projects.clone();
        ui.add_enabled_ui(!recent.is_empty() && editing, |ui| {
            ui.menu_button(s.t("Recent projects", "Progetti recenti"), |ui| {
                for path in recent {
                    let name = std::path::Path::new(&path).file_name().and_then(|n| n.to_str()).unwrap_or(&path).to_owned();
                    if ui.button(name).on_hover_text(&path).clicked() {
                        guarded(s, Pending::Open(PathBuf::from(path)), tx, ctx);
                        ui.close();
                    }
                }
            });
        });
        ui.separator();
        entry(ui, s, Command::Save, tx, ctx);
        entry(ui, s, Command::SaveAs, tx, ctx);
        ui.separator();
        entry(ui, s, Command::Import, tx, ctx);
        entry(ui, s, Command::Export, tx, ctx);
        entry(ui, s, Command::Receive, tx, ctx);
        ui.separator();
        entry(ui, s, Command::Settings, tx, ctx);
        ui.separator();
        entry(ui, s, Command::Quit, tx, ctx);
    });
    ui.menu_button(s.t("View", "Vista"), |ui| {
        ui.set_min_width(210.0);
        view_menu(ui, s, tx, ctx);
    });
    ui.menu_button(s.t("Edit", "Modifica"), |ui| {
        ui.set_min_width(260.0);
        for command in [Command::Undo, Command::Redo] {
            entry(ui, s, command, tx, ctx);
        }
        ui.separator();
        for command in [Command::SelectAll, Command::Invert, Command::Boundary, Command::Plane, Command::ClearSelection, Command::Delete] {
            entry(ui, s, command, tx, ctx);
        }
        ui.separator();
        entry(ui, s, Command::Refine, tx, ctx);
        let cloud = s.scene.as_ref().map(|m| m.faces.is_empty());
        for (steps, on) in [(&Step::CLOUD[..], cloud == Some(true)), (&Step::MESH[..], cloud == Some(false))] {
            for &step in steps {
                if ui.add_enabled(on && editing && !s.process.busy, egui::Button::new(step.name(s))).clicked() {
                    process::start(s, &[step], tx, ctx);
                    ui.close();
                }
            }
            ui.separator();
        }
        ui.menu_button(s.t("Transform and repair", "Trasforma e ripara"), |ui| {
            ui.set_min_width(330.0);
            process::transform_ui(ui, s);
        });
    });
    ui.menu_button(s.t("History", "Cronologia"), |ui| {
        ui.set_min_width(230.0);
        if s.history.is_empty() {
            theme::note(ui, s.t("No operations yet", "Nessuna operazione"));
        }
        for (name, time) in s.history.iter().rev() {
            ui.horizontal(|ui| {
                ui.label(RichText::new(time).color(Theme::of(ui).weak));
                ui.label(name);
            });
        }
    });
    ui.menu_button(s.t("Device", "Dispositivo"), |ui| {
        ui.set_min_width(230.0);
        if ui.button(s.t("Scanner...", "Scanner...")).clicked() {
            s.modal = Some(Modal::Scanner);
            ui.close();
        }
        entry(ui, s, Command::Calibration, tx, ctx);
        if ui.button(s.t("Turntable...", "Piatto rotante...")).clicked() {
            s.modal = Some(Modal::Turntable);
            ui.close();
        }
        ui.separator();
        for (extra, name) in EXTRAS {
            let name = s.t(name.0, name.1);
            if ui.button(name).clicked() {
                s.extra = Some(extra);
                ui.close();
            }
        }
    });
    ui.menu_button(s.t("Help", "Aiuto"), |ui| {
        ui.set_min_width(190.0);
        entry(ui, s, Command::Guide, tx, ctx);
        if ui.button(s.t("Keyboard shortcuts", "Scorciatoie da tastiera")).clicked() {
            open_settings(s, SettingsPage::Shortcuts);
            ui.close();
        }
        ui.separator();
        if ui.button(s.t("About Volpe Studio", "Informazioni su Volpe Studio")).clicked() {
            s.modal = Some(Modal::About);
            ui.close();
        }
    });
}

/// Specialized windows with their menu names in English and Italian.
pub const EXTRAS: [(Extra, (&str, &str)); 8] = [
    (Extra::Frames, ("Scan frames", "Fotogrammi della scansione")),
    (Extra::Photos, ("Texture from photos", "Texture da foto")),
    (Extra::Calibration, ("Calibration library", "Archivio calibrazioni")),
    (Extra::FrameTools, ("Saved frame tools", "Strumenti per fotogrammi")),
    (Extra::DepthFusion, ("Depth map fusion", "Fusione mappe di profondita'")),
    (Extra::Inspection, ("Detailed inspection", "Ispezione dettagliata")),
    (Extra::Registration, ("Registration lab", "Registrazione avanzata")),
    (Extra::Engine, ("Engine parameters", "Parametri del motore")),
];

fn view_menu(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context) {
    let mut dirty = false;
    ui.menu_button(s.t("Look from", "Guarda da"), |ui| {
        for (en, it, dir) in [
            ("Corner", "Angolo", ViewDir::Iso), ("Top", "Alto", ViewDir::Top), ("Bottom", "Basso", ViewDir::Bottom),
            ("Left", "Sinistra", ViewDir::Left), ("Right", "Destra", ViewDir::Right),
            ("Front", "Fronte", ViewDir::Front), ("Back", "Retro", ViewDir::Back),
        ] {
            if ui.button(s.t(en, it)).clicked() {
                s.view.camera = view_camera(&s.view.camera, dir);
                dirty = true;
                ui.close();
            }
        }
    });
    for command in [Command::ZoomIn, Command::ZoomOut, Command::Fit] {
        entry(ui, s, command, tx, ctx);
    }
    ui.separator();
    ui.menu_button(s.t("Draw as", "Disegna come"), |ui| {
        for (en, it, mode) in [
            ("Points", "Punti", DisplayMode::Points), ("Wireframe", "Fil di ferro", DisplayMode::Wireframe),
            ("Surface", "Superficie", DisplayMode::Face), ("Surface and edges", "Superficie e bordi", DisplayMode::FaceEdge),
        ] {
            let name = s.t(en, it);
            dirty |= ui.radio_value(&mut s.view.display_mode, mode, name).changed();
        }
    });
    ui.menu_button(s.t("Projection", "Proiezione"), |ui| {
        for (en, it, mode) in [("Perspective", "Prospettica", Projection::Perspective), ("Parallel", "Parallela", Projection::Orthographic)] {
            let name = s.t(en, it);
            dirty |= ui.radio_value(&mut s.view.camera.projection, mode, name).changed();
        }
    });
    ui.menu_button(s.t("Shading", "Ombreggiatura"), |ui| {
        for (en, it, mode) in [("Smooth", "Morbida", ShadingMode::Smooth), ("Flat", "Piatta", ShadingMode::Flat)] {
            let name = s.t(en, it);
            dirty |= ui.radio_value(&mut s.view.shading_mode, mode, name).changed();
        }
    });
    ui.menu_button(s.t("Overlays", "Elementi di supporto"), |ui| {
        let names = [
            s.t("Bounding box", "Ingombro"), s.t("Floor grid", "Griglia a terra"), s.t("Axes", "Assi"),
            s.t("Highlight open edges", "Evidenzia bordi aperti"), s.t("Hide inner faces", "Nascondi facce interne"),
            s.t("Round points", "Punti tondi"), s.t("Four views", "Quattro viste"), s.t("Orientation widget", "Indicatore di orientamento"),
        ];
        let v = &mut s.view;
        for (flag, name) in [
            &mut v.show_bbox, &mut v.show_grid, &mut v.show_axes, &mut v.show_boundaries,
            &mut v.backface_cull, &mut v.spheres, &mut v.four_view, &mut v.show_gizmo,
        ].into_iter().zip(names) {
            dirty |= ui.checkbox(flag, name).changed();
        }
    });
    ui.menu_button(s.t("Color by height", "Colora per altezza"), |ui| {
        for (en, it, scheme) in [
            ("Off", "No", None), ("Gray", "Grigi", Some(ColorScheme::Gray)), ("Rainbow", "Arcobaleno", Some(ColorScheme::Jet)),
            ("Warm", "Caldi", Some(ColorScheme::Hot)), ("Cool", "Freddi", Some(ColorScheme::Cool)),
        ] {
            let name = s.t(en, it);
            dirty |= ui.radio_value(&mut s.view.scheme, scheme, name).changed();
        }
    });
    s.view.dirty |= dirty;
}

/// Draws the whole workspace below the title bar.
pub fn workspace(ui: &mut Ui, s: &mut State, tx: &Tx) {
    let ctx = ui.ctx().clone();
    let t = Theme::of(ui);
    let frame = |x: i8, y: i8| egui::Frame::new().fill(t.panel).inner_margin(Margin::symmetric(x, y));
    egui::Panel::bottom("volpe-status").exact_size(26.0).frame(frame(12, 0)).show(ui, |ui| status_bar(ui, s));
    egui::Panel::right("volpe-work").default_size(350.0).size_range(300.0..=560.0).resizable(true).frame(frame(14, 0))
        .show(ui, |ui| right_panel(ui, s, tx, &ctx));
    egui::Panel::top("volpe-modes").exact_size(50.0).frame(frame(12, 0)).show(ui, |ui| mode_bar(ui, s, tx, &ctx));
    egui::Panel::left("volpe-rail").exact_size(54.0).resizable(false).frame(frame(8, 10)).show(ui, |ui| rail(ui, s));
    egui::CentralPanel::default().frame(egui::Frame::new().fill(t.canvas)).show(ui, |ui| {
        let area = ui.max_rect();
        if s.mode != WorkMode::Edit {
            scan::viewport(ui, s, tx, &ctx);
            if s.show_hints {
                hint_card(ui, area, scan::hint(s));
            }
            return;
        }
        measure::update_solid(s);
        if s.panel == Panel::Align && s.align.manual {
            view3d::match_views(ui, s, &ctx);
        } else {
            view3d::viewport(ui, s, &ctx);
            stats(ui, s, area);
            if s.panel != Panel::Orient {
                tool_strip(ui, s, tx, &ctx, area);
            }
        }
        if s.show_hints {
            hint_card(ui, area, edit_hint(s));
        }
        action_button(ui, s, tx, &ctx, area);
    });
}

fn mode_bar(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context) {
    let t = Theme::of(ui);
    ui.horizontal_centered(|ui| {
        connection(ui, s, tx, ctx);
        let width = 390.0;
        let left = (ui.max_rect().center().x - width * 0.5 - ui.cursor().min.x).max(8.0);
        ui.add_space(left);
        ui.allocate_ui_with_layout(vec2(width, 34.0), Layout::top_down(Align::Center), |ui| {
            let mut mode = s.mode;
            let labels = [
                (WorkMode::Easy, s.t("Handheld", "A mano")), (WorkMode::Table, s.t("Turntable", "Piatto rotante")), (WorkMode::Edit, s.t("Edit", "Modifica")),
            ];
            if theme::segmented(ui, &mut mode, &labels) {
                scan::enter_mode(s, mode, ctx);
            }
        });
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let editing = s.mode == WorkMode::Edit;
            if theme::icon_button(ui, Icon::Sliders, 32.0, false, true, s.t("Settings", "Impostazioni")).clicked() {
                open_settings(s, SettingsPage::General);
            }
            for (icon, command) in [(Icon::Redo, Command::Redo), (Icon::Undo, Command::Undo)] {
                let tip = format!("{} ({})", command.name(s), command.shortcut_text());
                if theme::icon_button(ui, icon, 32.0, false, editing && command.enabled(s), &tip).clicked() {
                    run(command, s, tx, ctx);
                }
            }
        });
    });
    let bar = ui.max_rect();
    ui.painter().hline(bar.x_range().expand(12.0), bar.max.y - 0.5, egui::Stroke::new(1.0, t.line));
}

fn connection(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context) {
    let t = Theme::of(ui);
    let (icon, color, text) = match &s.device.report {
        Some(r) => (Icon::Link, t.ok, format!("Fox {}", r.serial.as_deref().unwrap_or(""))),
        None if s.device.busy => (Icon::Unlink, t.weak, s.t("Looking for the scanner...", "Ricerca dello scanner...").into()),
        None => (Icon::Unlink, t.warn, s.t("Scanner offline", "Scanner non collegato").into()),
    };
    let galley = ui.painter().layout_no_wrap(text, egui::FontId::proportional(14.0), color);
    let (rect, resp) = ui.allocate_exact_size(vec2(galley.size().x + 44.0, 32.0), Sense::click());
    if resp.hovered() {
        ui.painter().rect_filled(rect, 7.0, t.raised);
    }
    icons::paint(ui.painter(), icon, Rect::from_center_size(rect.left_center() + vec2(18.0, 0.0), vec2(18.0, 18.0)), color);
    ui.painter().galley(egui::pos2(rect.min.x + 36.0, rect.center().y - galley.size().y * 0.5), galley, color);
    let resp = resp.on_hover_text(s.t("Check the scanner connection again", "Controlla di nuovo la connessione dello scanner"));
    if resp.clicked() && !s.device.busy && s.scan.live.is_none() {
        probe(s, tx, ctx);
    }
}

pub fn probe(s: &mut State, tx: &Tx, ctx: &egui::Context) {
    s.device.busy = true;
    s.device.status.clear();
    worker::spawn(tx.clone(), ctx.clone(), || WorkerMsg::Probe(volpe_cli::probe()));
}

fn rail(ui: &mut Ui, s: &mut State) {
    let editing = s.mode == WorkMode::Edit;
    let free = editing && s.panel != Panel::Orient && !(s.panel == Panel::Align && s.align.manual);
    ui.spacing_mut().item_spacing.y = 8.0;
    if theme::icon_button(ui, Icon::Fit, 38.0, false, editing, s.t("Fit view (F)", "Adatta vista (F)")).clicked() {
        s.fit_layers();
    }
    ui.separator();
    for (icon, tool, en, it) in [
        (Icon::Select, Tool::Select, "Select (S)", "Seleziona (S)"), (Icon::Clip, Tool::Clip, "Cut with a line (C)", "Taglia con una linea (C)"),
        (Icon::Move, Tool::Move, "Move object (T)", "Sposta oggetto (T)"), (Icon::Ruler, Tool::Measure, "Measure (M)", "Misura (M)"),
    ] {
        if theme::icon_button(ui, icon, 38.0, free && s.view.tool == tool, free, s.t(en, it)).clicked() {
            s.set_tool(tool);
        }
    }
    let selected = s.view.selection.as_ref().is_some_and(|sel| sel.flags().contains(&true));
    if theme::icon_button(ui, Icon::Trash, 38.0, false, free && selected, s.t("Delete selection (Del)", "Elimina selezione (Canc)")).clicked() {
        view3d::delete_selection(s);
    }
    ui.separator();
    if theme::icon_button(ui, Icon::Dimensions, 38.0, editing && s.view.show_dims, editing, s.t("Show dimensions", "Mostra dimensioni")).clicked() {
        s.view.show_dims = !s.view.show_dims;
    }
    if theme::icon_button(ui, Icon::Texture, 38.0, editing && s.view.tex_map, editing, s.t("Show textures", "Mostra texture")).clicked() {
        s.view.tex_map = !s.view.tex_map;
        s.view.dirty = true;
    }
    ui.with_layout(Layout::bottom_up(Align::Center), |ui| {
        if theme::icon_button(ui, Icon::Keyboard, 38.0, s.show_hints, true, s.t("Show hints", "Mostra suggerimenti")).clicked() {
            s.show_hints = !s.show_hints;
            s.settings.values.guidance_tips = s.show_hints;
            s.settings.values.touch();
        }
    });
}

/// Options of the active tool, along the top of the 3D view.
fn tool_strip(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context, area: Rect) {
    if s.scene.is_none() || area.width() < 420.0 {
        return;
    }
    let t = Theme::of(ui);
    let rect = Rect::from_min_size(area.min + vec2(12.0, 12.0), vec2(area.width() - 24.0, 46.0));
    ui.scope_builder(egui::UiBuilder::new().max_rect(rect).layout(Layout::left_to_right(Align::Min)), |ui| {
        egui::Frame::new().fill(t.panel).corner_radius(9).inner_margin(Margin::symmetric(8, 5)).show(ui, |ui| {
            ui.horizontal(|ui| match s.view.tool {
                Tool::Select => select_strip(ui, s),
                Tool::Clip => {
                    let ready = s.view.cut.is_some();
                    for (en, it, side) in [("Remove side A", "Rimuovi lato A", true), ("Remove side B", "Rimuovi lato B", false)] {
                        if ui.add_enabled(ready, egui::Button::new(s.t(en, it))).clicked() {
                            view3d::apply_cut(s, side);
                        }
                    }
                    if ui.add_enabled(ready, egui::Button::new(s.t("Discard line", "Scarta linea"))).clicked() {
                        s.view.cut = None;
                    }
                }
                Tool::Move => {
                    if ui.button(s.t("Drop to floor", "Appoggia a terra")).clicked() {
                        if let Some(m) = s.scene.clone() {
                            s.edit_moved(volpe_mesh::tools::drop_to_floor(&m));
                            s.log(s.t("Drop to floor", "Appoggio a terra"));
                        }
                    }
                    ui.menu_button(s.t("Exact values...", "Valori esatti..."), |ui| {
                        ui.set_min_width(330.0);
                        process::transform_ui(ui, s);
                    });
                }
                Tool::Measure => measure_strip(ui, s, tx, ctx),
            });
        });
    });
}

fn select_strip(ui: &mut Ui, s: &mut State) {
    let mesh = s.scene.as_ref().is_some_and(|m| !m.faces.is_empty());
    for (icon, tool, en, it, on) in [
        (Icon::Lasso, SelectionTool::Lasso, "Freehand outline", "Contorno a mano libera", true),
        (Icon::Rectangle, SelectionTool::Rectangle, "Rectangle", "Rettangolo", true),
        (Icon::Polygon, SelectionTool::Polygon, "Polygon", "Poligono", true),
        (Icon::Ellipse, SelectionTool::Ellipse, "Ellipse", "Ellisse", true),
        (Icon::Connected, SelectionTool::Connected, "Connected surface", "Superficie collegata", mesh),
        (Icon::Sphere, SelectionTool::Sphere, "Around a point", "Attorno a un punto", true),
    ] {
        if theme::icon_button(ui, icon, 32.0, s.view.select_tool == tool, on, s.t(en, it)).clicked() {
            s.view.select_tool = tool;
            s.view.polygon.clear();
        }
    }
    if s.view.select_tool == SelectionTool::Sphere {
        ui.add(egui::DragValue::new(&mut s.view.select_radius).range(0.1..=1000.0).speed(0.2).suffix(" mm"));
    }
    ui.separator();
    if theme::icon_button(ui, Icon::Through, 32.0, !s.view.visible_selection, true,
        s.t("Select through the object (off: visible side only)", "Seleziona attraverso l'oggetto (spento: solo lato visibile)")).clicked() {
        s.view.visible_selection = !s.view.visible_selection;
    }
    ui.menu_button(s.t("More", "Altro"), |ui| {
        ui.set_min_width(260.0);
        ui.horizontal(|ui| {
            ui.add(egui::DragValue::new(&mut s.view.basement_offset).speed(0.5).suffix(" mm"));
            if ui.button(s.t("Select below this height", "Seleziona sotto questa quota")).clicked() {
                view3d::select_command(s, SelectCommand::Below);
                ui.close();
            }
        });
        if s.scene.as_ref().is_some_and(|m| m.colors.is_some()) {
            ui.horizontal(|ui| {
                ui.color_edit_button_srgb(&mut s.view.select_color);
                ui.add(egui::DragValue::new(&mut s.view.select_tolerance).prefix("+/- "));
                if ui.button(s.t("Select this color", "Seleziona questo colore")).clicked() {
                    view3d::select_command(s, SelectCommand::Color);
                    ui.close();
                }
            });
        }
        let label = s.t("Copies include touching triangles", "Le copie includono i triangoli adiacenti");
        ui.checkbox(&mut s.view.select_extract_any, label);
    });
    let count = s.view.selection.as_ref().map_or(0, |sel| sel.flags().iter().filter(|&&on| on).count());
    if count > 0 {
        ui.separator();
        ui.label(format!("{} {}", grouped(count), s.t("selected", "selezionati")));
        if theme::icon_button(ui, Icon::Copy, 32.0, false, true, s.t("Copy to a new object", "Copia in un nuovo oggetto")).clicked() {
            view3d::copy_selection(s);
        }
        if theme::icon_button(ui, Icon::Close, 32.0, false, true, s.t("Clear selection", "Annulla selezione")).clicked() {
            view3d::select_command(s, SelectCommand::Clear);
        }
    }
}

fn measure_strip(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context) {
    let mesh = s.scene.as_ref().is_some_and(|m| !m.faces.is_empty());
    for (icon, tool, en, it, on) in [
        (Icon::Ruler, MeasureTool::Distance, "Straight distance", "Distanza in linea retta", true),
        (Icon::Surface, MeasureTool::Surface, "Distance along the surface", "Distanza lungo la superficie", mesh),
        (Icon::Path, MeasureTool::Polyline, "Path through several points", "Percorso su piu' punti", true),
        (Icon::Angle, MeasureTool::Angle, "Angle", "Angolo", true),
        (Icon::Area, MeasureTool::Area, "Area inside an outline", "Area dentro un contorno", mesh),
        (Icon::Volume, MeasureTool::Volume, "Volume of the object", "Volume dell'oggetto", mesh),
    ] {
        if theme::icon_button(ui, icon, 32.0, s.measure.tool == tool, on, s.t(en, it)).clicked() {
            s.measure.tool = tool;
            s.view.polygon.clear();
            s.clear_measure();
            s.view.dirty = true;
        }
    }
    ui.separator();
    match measure::reading(s) {
        Some((row, text)) => {
            ui.label(RichText::new(text).font(theme::strong(15.0)));
            if s.measure.tool == MeasureTool::Volume && s.measure.solid.is_some_and(|v| !v.3) {
                let color = Theme::of(ui).warn;
                ui.label(RichText::new(s.t("open surface: volume is approximate", "superficie aperta: volume approssimato")).color(color).size(13.0));
            }
            if ui.button(s.t("Record", "Registra")).clicked() {
                s.measure.entries.push(row);
            }
        }
        None => theme::note(ui, s.t("No reading yet", "Nessuna lettura")),
    }
    if !s.measure.entries.is_empty() {
        let title = format!("{} ({})", s.t("Recorded", "Registrate"), s.measure.entries.len());
        ui.menu_button(title, |ui| {
            ui.set_min_width(280.0);
            let unit = s.settings.values.unit;
            for e in &s.measure.entries {
                ui.label(format!("{}: {}", crate::lang::any(&e.kind), measure::fmt(e.value_mm, e.dim, unit)));
            }
            ui.separator();
            if ui.button(s.t("Save as CSV...", "Salva come CSV...")).clicked() {
                dialog::pick(DialogTarget::MeasureCsv, DialogKind::SaveFile, tr("Save Measurements"), tx, ctx);
                ui.close();
            }
            if ui.button(s.t("Clear list", "Svuota elenco")).clicked() {
                s.measure.entries.clear();
                ui.close();
            }
        });
    }
}

fn edit_hint(s: &State) -> &'static str {
    if s.layers.is_empty() {
        return s.t("Import a model, open a project, or start a scan.", "Importa un modello, apri un progetto o avvia una scansione.");
    }
    if s.panel == Panel::Align && s.align.manual {
        return s.t("Click matching points in the two upper views. Right click removes the last point.",
            "Fai clic su punti corrispondenti nelle due viste in alto. Il clic destro toglie l'ultimo punto.");
    }
    if s.panel == Panel::Orient {
        return s.t("Click three points on the face to rest on the floor.", "Fai clic su tre punti della faccia da appoggiare a terra.");
    }
    match s.view.tool {
        Tool::Select => match s.view.select_tool {
            SelectionTool::Polygon => s.t("Ctrl+click to place corners, Ctrl+double click to close. Alt removes from the selection.",
                "Ctrl+clic per i vertici, Ctrl+doppio clic per chiudere. Alt toglie dalla selezione."),
            SelectionTool::Connected | SelectionTool::Sphere => s.t("Ctrl+click adds, Alt+click removes. Del deletes what is selected.",
                "Ctrl+clic aggiunge, Alt+clic toglie. Canc elimina la selezione."),
            _ => s.t("Ctrl+drag adds, Alt+drag removes, Del deletes. Drag orbits, Shift+drag pans.",
                "Ctrl+trascina aggiunge, Alt+trascina toglie, Canc elimina. Trascina per ruotare, Shift per spostare."),
        },
        Tool::Clip => s.t("Ctrl+drag a line across the object, then choose the side to remove.",
            "Ctrl+trascina una linea sull'oggetto, poi scegli il lato da rimuovere."),
        Tool::Move => s.t("Ctrl+drag turns the object, Ctrl+right drag slides it.",
            "Ctrl+trascina ruota l'oggetto, Ctrl+tasto destro lo sposta."),
        Tool::Measure => match s.measure.tool {
            MeasureTool::Volume => s.t("Whole object, or the selected part. Ctrl+drag a line to measure both sides of a cut.",
                "Intero oggetto, o la parte selezionata. Ctrl+trascina una linea per misurare i due lati di un taglio."),
            MeasureTool::Area => s.t("Click around the area, double click to close the outline.", "Fai clic attorno all'area, doppio clic per chiudere il contorno."),
            MeasureTool::Angle => s.t("Click three points: the second is the corner.", "Fai clic su tre punti: il secondo e' il vertice."),
            MeasureTool::Polyline => s.t("Click the points of the path in order. Esc starts over.", "Fai clic sui punti del percorso in ordine. Esc ricomincia."),
            _ => s.t("Click two points on the object.", "Fai clic su due punti dell'oggetto."),
        },
    }
}

fn hint_card(ui: &Ui, area: Rect, text: &str) {
    let t = Theme::of(ui);
    let galley = ui.painter().layout(text.to_owned(), egui::FontId::proportional(13.5), t.text, (area.width() - 60.0).clamp(120.0, 620.0));
    let size = galley.size() + vec2(28.0, 12.0);
    let rect = Rect::from_center_size(area.center_bottom() - vec2(0.0, 86.0 + size.y * 0.5), size);
    ui.painter().rect_filled(rect, 7.0, t.panel.gamma_multiply(0.92));
    ui.painter().rect_filled(Rect::from_min_size(rect.min + vec2(0.0, 6.0), vec2(3.0, size.y - 12.0)), 1.5, t.accent);
    ui.painter().galley(rect.min + vec2(16.0, 6.0), galley, t.text);
}

fn stats(ui: &Ui, s: &State, area: Rect) {
    let t = Theme::of(ui);
    let visible: Vec<_> = s.layers.iter().filter(|l| s.layer_visible(l)).collect();
    if visible.is_empty() {
        return;
    }
    let faces: usize = visible.iter().map(|l| l.mesh.faces.len()).sum();
    let points: usize = visible.iter().map(|l| l.mesh.positions.len()).sum();
    let mut lines = vec![
        format!("{} {}", grouped(points), s.t("points", "punti")),
        format!("{} {}", grouped(faces), s.t("triangles", "triangoli")),
    ];
    if let Some(size) = s.view.extent {
        let unit = s.settings.values.unit;
        let v = size.map(|c| f64::from(c) / unit.mm_per_unit());
        let digits = if unit.mm_per_unit() > 1.0 { 2 } else { 1 };
        lines.push(format!("{:.digits$} x {:.digits$} x {:.digits$} {}", v[0], v[1], v[2], measure::suffix(unit)));
    }
    for (i, line) in lines.iter().rev().enumerate() {
        let pos = area.left_bottom() + vec2(16.0, -14.0 - 19.0 * i as f32);
        ui.painter().text(pos, egui::Align2::LEFT_BOTTOM, line, egui::FontId::proportional(14.0), t.text);
    }
}

/// Main action of the open panel, centered at the bottom of the 3D view.
fn action_button(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context, area: Rect) {
    if s.layers.is_empty() {
        return;
    }
    let (text, enabled) = match s.panel {
        Panel::Align => (s.t("Align", "Allinea"), align::ready(s)),
        Panel::Orient => (s.t("Set as floor", "Usa come base"), s.align.fixed_pts.len() == 3),
        _ => (s.t("Process", "Elabora"), !s.process.busy && !process::planned(s).is_empty()),
    };
    let rect = Rect::from_center_size(area.center_bottom() - vec2(0.0, 42.0), vec2(210.0, 46.0));
    ui.scope_builder(egui::UiBuilder::new().max_rect(rect), |ui| {
        if s.process.busy || s.align.busy {
            ui.painter().rect_filled(rect, 9.0, Theme::of(ui).panel);
            ui.put(rect, egui::Spinner::new().size(22.0));
        } else if theme::primary(ui, text, rect.size(), enabled).clicked() {
            match s.panel {
                Panel::Align => align::start(s, tx, ctx),
                Panel::Orient => align::apply_orientation(s),
                _ => s.modal = Some(Modal::Process),
            }
        }
    });
}

fn right_panel(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context) {
    let t = Theme::of(ui);
    let editing = s.mode == WorkMode::Edit;
    ui.add_space(9.0);
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        for (icon, panel, en, it) in [
            (Icon::Light, Panel::Adjust, "Adjust", "Regola"), (Icon::Layers, Panel::Process, "Process", "Elabora"),
            (Icon::Align, Panel::Align, "Align", "Allinea"), (Icon::Level, Panel::Orient, "Orient", "Orienta"),
        ] {
            let on = s.panel == panel;
            let usable = editing == (panel != Panel::Adjust) && (panel != Panel::Orient || s.scene.is_some());
            if theme::icon_button(ui, icon, 32.0, on, usable, s.t(en, it)).clicked() && !on {
                s.set_panel(panel);
            }
            if on {
                ui.label(RichText::new(s.t(en, it)).font(theme::strong(18.0)));
                ui.add_space(6.0);
            }
        }
    });
    ui.add_space(8.0);
    ui.separator();
    let list_height = (ui.available_height() * 0.4).max(150.0);
    let options = (ui.available_height() - list_height).max(120.0);
    egui::ScrollArea::vertical().id_salt("panel-options").max_height(options).auto_shrink([false, false]).show(ui, |ui| {
        ui.set_width(ui.available_width());
        match s.panel {
            Panel::Adjust => scan::adjust_ui(ui, s),
            Panel::Process => process::ui(ui, s, tx, ctx),
            Panel::Align => align::panel_ui(ui, s, tx, ctx),
            Panel::Orient => align::orient_ui(ui, s),
        }
        ui.add_space(8.0);
    });
    let y = ui.cursor().min.y;
    ui.painter().hline(ui.max_rect().x_range().expand(14.0), y, egui::Stroke::new(1.0, t.line));
    ui.add_space(6.0);
    object_list(ui, s, tx, ctx);
}

#[derive(Clone, Copy, Debug, Hash)]
enum Row {
    Group(u64),
    Layer(usize),
}

fn object_list(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context) {
    let editing = s.mode == WorkMode::Edit;
    let chosen = editing && (s.active_layer.is_some() || s.groups.active().is_some());
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        ui.label(RichText::new(s.t("Objects", "Oggetti")).font(theme::strong(15.0)));
        ui.add_space(6.0);
        if theme::icon_button(ui, Icon::Import, 30.0, false, editing, s.t("Import model", "Importa modello")).clicked() {
            run(Command::Import, s, tx, ctx);
        }
        if theme::icon_button(ui, Icon::Export, 30.0, false, chosen, s.t("Export", "Esporta")).clicked() {
            run(Command::Export, s, tx, ctx);
        }
        if theme::icon_button(ui, Icon::Copy, 30.0, false, editing && s.active_layer.is_some(), s.t("Duplicate", "Duplica")).clicked() {
            s.duplicate_active_layer();
        }
        if theme::icon_button(ui, Icon::Trash, 30.0, false, chosen, s.t("Delete object", "Elimina oggetto")).clicked() {
            remove_chosen(s);
        }
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let any = s.layers.iter().any(|l| l.visible);
            let icon = if any { Icon::Eye } else { Icon::EyeOff };
            if theme::icon_button(ui, icon, 30.0, false, editing && !s.layers.is_empty(), s.t("Show or hide all", "Mostra o nascondi tutto")).clicked() {
                (0..s.layers.len()).for_each(|i| s.set_layer_visible(i, !any));
            }
        });
    });
    let mut children: HashMap<Option<u64>, Vec<Row>> = HashMap::new();
    for group in s.groups.items() {
        children.entry(group.parent).or_default().push(Row::Group(group.id));
    }
    for (index, layer) in s.layers.iter().enumerate() {
        children.entry(layer.parent).or_default().push(Row::Layer(index));
    }
    let mut rows: Vec<_> = children.remove(&None).unwrap_or_default().into_iter().rev().map(|row| (0usize, row)).collect();
    egui::ScrollArea::vertical().id_salt("object-list").auto_shrink([false, false]).show(ui, |ui| {
        ui.spacing_mut().item_spacing.y = 2.0;
        if rows.is_empty() {
            ui.add_space(24.0);
            ui.vertical_centered(|ui| theme::note(ui, s.t("Nothing here yet", "Ancora nessun oggetto")));
        }
        while let Some((depth, row)) = rows.pop() {
            if let Row::Group(id) = row {
                if let Some(items) = children.remove(&Some(id)) {
                    rows.extend(items.into_iter().rev().map(|row| (depth + 1, row)));
                }
            }
            ui.add_enabled_ui(editing, |ui| list_row(ui, s, depth, row));
            // An edit from the context menu can renumber the layers: finish on the next frame.
            if s.layers.len() + s.groups.items().len() < rows.len() + 1 {
                break;
            }
            if rows.iter().any(|(_, row)| matches!(row, Row::Layer(i) if *i >= s.layers.len())) {
                break;
            }
        }
    });
}

fn list_row(ui: &mut Ui, s: &mut State, depth: usize, row: Row) {
    let t = Theme::of(ui);
    let (name, visible, selected, note) = match row {
        Row::Group(id) => {
            let Some(g) = s.groups.find(id) else { return };
            (g.name.clone(), g.visible, s.groups.active() == Some(id), s.t("group", "gruppo").to_owned())
        }
        Row::Layer(i) => {
            let Some(l) = s.layers.get(i) else { return };
            let note = if l.parked.is_some() { s.t("on disk", "su disco").to_owned() } else { compact(l.count()) };
            (l.name.clone(), l.visible && l.parked.is_none(), s.active_layer == Some(i), note)
        }
    };
    let (rect, resp) = ui.allocate_exact_size(vec2(ui.available_width(), 30.0), Sense::click());
    if selected {
        ui.painter().rect_filled(rect, 6.0, t.accent.gamma_multiply(0.18));
    } else if resp.hovered() {
        ui.painter().rect_filled(rect, 6.0, t.raised.gamma_multiply(0.6));
    }
    let mut x = rect.min.x + 8.0 + depth.min(8) as f32 * 14.0;
    let eye = Rect::from_center_size(egui::pos2(x + 9.0, rect.center().y), vec2(17.0, 17.0));
    let eye_resp = ui.interact(eye.expand(4.0), ui.scope_id().with((row, "eye")), Sense::click());
    icons::paint(ui.painter(), if visible { Icon::Eye } else { Icon::EyeOff }, eye, if visible { t.text } else { t.weak });
    if eye_resp.clicked() {
        match row {
            Row::Group(id) => s.set_group_visible(id, !visible),
            Row::Layer(i) if s.layers[i].parked.is_some() => {
                s.load_objects(&[i]);
                s.set_layer_visible(i, true);
            }
            Row::Layer(i) => s.set_layer_visible(i, !visible),
        }
    }
    x += 28.0;
    if let Row::Layer(i) = row {
        let mut chip = ui.new_child(egui::UiBuilder::new().id_salt((row, "chip")).max_rect(Rect::from_min_size(egui::pos2(x, rect.center().y - 8.0), vec2(16.0, 16.0))));
        chip.spacing_mut().interact_size = vec2(16.0, 16.0);
        if chip.color_edit_button_srgb(&mut s.layers[i].color).changed() {
            s.view.dirty = true;
        }
        x += 25.0;
    }
    let note_width = 62.0;
    let mut job = egui::text::LayoutJob::simple_singleline(name, egui::FontId::proportional(15.0), if visible { t.text } else { t.weak });
    job.wrap = egui::text::TextWrapping::truncate_at_width((rect.max.x - x - note_width).max(20.0));
    let galley = ui.painter().layout_job(job);
    ui.painter().galley(egui::pos2(x, rect.center().y - galley.size().y * 0.5), galley, t.text);
    ui.painter().text(rect.right_center() - vec2(8.0, 0.0), egui::Align2::RIGHT_CENTER, note, egui::FontId::proportional(13.0), t.weak);
    if resp.clicked() || resp.secondary_clicked() {
        match row {
            Row::Group(id) => s.select_group(id),
            Row::Layer(i) => s.select_layer(i),
        }
    }
    resp.context_menu(|ui| object_menu(ui, s, row));
}

fn object_menu(ui: &mut Ui, s: &mut State, row: Row) {
    ui.set_min_width(200.0);
    ui.horizontal(|ui| {
        let edit = ui.add(egui::TextEdit::singleline(&mut s.data.rename).desired_width(140.0));
        if ui.button(s.t("Rename", "Rinomina")).clicked() || edit.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter)) {
            s.rename_active(s.data.rename.clone());
            ui.close();
        }
    });
    ui.separator();
    if ui.button(s.t("Show all", "Mostra tutti")).clicked() {
        (0..s.layers.len()).for_each(|i| s.set_layer_visible(i, true));
        ui.close();
    }
    if ui.button(s.t("Show only this", "Mostra solo questo")).clicked() {
        for i in 0..s.layers.len() {
            let on = match row {
                Row::Layer(own) => own == i,
                Row::Group(id) => s.groups.in_branch(id, s.layers[i].parent),
            };
            s.set_layer_visible(i, on);
        }
        ui.close();
    }
    if ui.button(s.t("Swap hidden and visible", "Scambia nascosti e visibili")).clicked() {
        (0..s.layers.len()).for_each(|i| s.set_layer_visible(i, !s.layers[i].visible));
        ui.close();
    }
    ui.separator();
    ui.menu_button(s.t("Move to", "Sposta in"), |ui| {
        if ui.add_enabled(s.can_move_selection(None), egui::Button::new(s.t("Project", "Progetto"))).clicked() {
            s.move_selection(None);
            ui.close();
        }
        let groups: Vec<_> = s.groups.items().iter().map(|g| (g.id, g.name.clone())).collect();
        for (id, name) in groups {
            if s.can_move_selection(Some(id)) && ui.button(name).clicked() {
                s.move_selection(Some(id));
                ui.close();
            }
        }
    });
    let has_frames = s.active_layer.and_then(|i| s.layers.get(i)).is_some_and(|l| l.frames.is_some());
    if ui.add_enabled(has_frames, egui::Button::new(s.t("Frames...", "Fotogrammi..."))).clicked() {
        s.extra = Some(Extra::Frames);
        ui.close();
    }
    let chosen = s.chosen_objects();
    if chosen.iter().any(|&i| s.layers[i].parked.is_none()) && ui.button(s.t("Unload from memory", "Scarica dalla memoria")).clicked() {
        s.unload_objects(&chosen);
        ui.close();
    }
    if chosen.iter().any(|&i| s.layers[i].parked.is_some()) && ui.button(s.t("Load into memory", "Carica in memoria")).clicked() {
        s.load_objects(&chosen);
        ui.close();
    }
    if ui.button(s.t("New group", "Nuovo gruppo")).clicked() {
        s.add_group();
        ui.close();
    }
    if matches!(row, Row::Group(_)) && ui.button(s.t("Dissolve group", "Sciogli gruppo")).clicked() {
        s.remove_group(false);
        ui.close();
    }
    if ui.button(s.t("Delete", "Elimina")).clicked() {
        remove_chosen(s);
        ui.close();
    }
}

fn remove_chosen(s: &mut State) {
    if s.groups.active().is_some() {
        s.remove_group(true);
    } else {
        s.edit_scene(None);
    }
    s.log(s.t("Delete object", "Elimina oggetto"));
}

fn status_bar(ui: &mut Ui, s: &State) {
    let t = Theme::of(ui);
    let bar = ui.max_rect();
    ui.painter().hline(bar.x_range().expand(12.0), bar.min.y + 0.5, egui::Stroke::new(1.0, t.line));
    ui.horizontal_centered(|ui| {
        if s.any_busy() && s.scan.live.is_none() {
            ui.add(egui::Spinner::new().size(13.0));
        }
        let text = if s.view.status.is_empty() || !s.view.busy { &s.status } else { &s.view.status };
        ui.add(egui::Label::new(RichText::new(crate::lang::any(text)).size(13.0)).truncate());
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let mut text = format!("v{}", env!("CARGO_PKG_VERSION"));
            if let Some((used, own)) = s.memory {
                text = format!("{} {used}%   Volpe {own} MB   {text}", s.t("Memory", "Memoria"));
            }
            ui.label(RichText::new(text).size(13.0).color(t.weak));
        });
    });
}

/// Digits in groups of three, separated by thin gaps.
pub fn grouped(n: usize) -> String {
    let digits = n.to_string();
    let mut out = String::new();
    for (i, c) in digits.chars().enumerate() {
        if i > 0 && (digits.len() - i) % 3 == 0 {
            out.push(' ');
        }
        out.push(c);
    }
    out
}

fn compact(n: usize) -> String {
    match n {
        0..1_000 => n.to_string(),
        1_000..1_000_000 => format!("{:.1}k", n as f64 / 1e3),
        _ => format!("{:.1}M", n as f64 / 1e6),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_are_readable() {
        assert_eq!((grouped(0), grouped(999), grouped(1234567)), ("0".into(), "999".into(), "1 234 567".into()));
        assert_eq!((compact(12), compact(7794), compact(2_500_000)), ("12".into(), "7.8k".into(), "2.5M".into()));
    }

    #[test]
    fn shortcuts_are_unique() {
        let mut keys: Vec<_> = COMMANDS.iter().map(|c| c.shortcut_text()).filter(|t| !t.is_empty()).collect();
        let count = keys.len();
        keys.sort();
        keys.dedup();
        assert_eq!(keys.len(), count);
    }
}

//! Dialogs shown over the window, and the floating specialized panels.

use std::{path::PathBuf, sync::mpsc::Sender};

use eframe::egui::{self, Align, Layout, RichText, Ui, vec2};
use volpe_core::settings::{Settings, Unit};

use crate::lang::tr;
use crate::dialog::{self, DialogKind, DialogTarget};
use crate::panels::{self, align, calib, export, fuse, measure, process, scan};
use crate::shell::{self, COMMANDS, EXTRAS};
use crate::state::{Extra, Modal, SettingsPage, State, WorkerMsg};
use crate::theme::{self, Theme};

type Tx = Sender<WorkerMsg>;

const BUTTON: egui::Vec2 = vec2(150.0, 40.0);

/// Closes the open dialog, undoing settings that were not applied.
pub fn dismiss(s: &mut State, ctx: &egui::Context) {
    if matches!(s.modal, Some(Modal::Settings(_))) {
        if let Some(old) = s.settings_backup.take() {
            s.settings.values = old;
            settings_changed(s, ctx);
        }
    }
    s.modal = None;
}

/// Pushes edited settings into the live view.
fn settings_changed(s: &mut State, ctx: &egui::Context) {
    let v = &mut s.settings.values;
    v.touch();
    crate::lang::set(&v.language);
    theme::install_fonts(ctx, &v.language);
    theme::apply(ctx, v.dark_theme);
    s.view.point_size = (v.point_size.round() as usize).clamp(1, 6);
    s.show_hints = v.guidance_tips;
    s.view.dirty = true;
}

pub fn show(s: &mut State, tx: &Tx, ctx: &egui::Context) {
    extra_window(s, tx, ctx);
    let Some(modal) = s.modal.clone() else { return };
    let width: f32 = match modal {
        Modal::Settings(_) => 760.0,
        Modal::Guide => 620.0,
        Modal::Process | Modal::Export | Modal::Unsaved(_) | Modal::About | Modal::Rename => 460.0,
        _ => 520.0,
    };
    let frame = egui::Frame::window(&ctx.global_style()).inner_margin(24);
    let response = egui::Modal::new(egui::Id::unique("volpe-dialog")).frame(frame).show(ctx, |ui| {
        ui.set_width(width.min(ctx.content_rect().width() - 80.0));
        match &modal {
            Modal::Unsaved(action) => unsaved(ui, s, action.clone(), tx, ctx),
            Modal::Process => confirm_process(ui, s, tx, ctx),
            Modal::Settings(page) => settings(ui, s, *page, tx, ctx),
            Modal::Export => export_dialog(ui, s, tx, ctx),
            Modal::Receive => {
                heading(ui, s, s.t("Receive from device", "Ricevi da dispositivo"));
                export::receive_ui(ui, s, tx, ctx);
            }
            Modal::Scanner => {
                heading(ui, s, "Scanner");
                scanner(ui, s, tx, ctx);
            }
            Modal::Turntable => {
                heading(ui, s, s.t("Turntable", "Piatto rotante"));
                scan::turntable_ui(ui, s, tx, ctx);
            }
            Modal::Guide => guide(ui, s),
            Modal::About => about(ui, s),
            Modal::Rename => rename(ui, s),
        }
    });
    if response.backdrop_response.clicked() && !matches!(modal, Modal::Settings(_) | Modal::Unsaved(_)) {
        dismiss(s, ctx);
    }
}

fn heading(ui: &mut Ui, s: &mut State, text: &str) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(text).font(theme::strong(20.0)));
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if theme::icon_button(ui, crate::icons::Icon::Close, 28.0, false, true, s.t("Close", "Chiudi")).clicked() {
                let ctx = ui.ctx().clone();
                dismiss(s, &ctx);
            }
        });
    });
    ui.add_space(12.0);
}

/// Right-aligned row of dialog buttons; returns (confirmed, cancelled).
fn buttons(ui: &mut Ui, s: &State, confirm: &str, enabled: bool) -> (bool, bool) {
    ui.add_space(16.0);
    let mut out = (false, false);
    ui.allocate_ui_with_layout(vec2(ui.available_width(), BUTTON.y), Layout::right_to_left(Align::Center), |ui| {
        out.0 = theme::primary(ui, confirm, BUTTON, enabled).clicked();
        out.1 = theme::secondary(ui, s.t("Cancel", "Annulla"), BUTTON, true).clicked();
    });
    out
}

fn unsaved(ui: &mut Ui, s: &mut State, action: crate::state::Pending, tx: &Tx, ctx: &egui::Context) {
    heading(ui, s, s.t("Save your changes?", "Salvare le modifiche?"));
    ui.label(format!("\"{}\" {}", s.data.project, s.t("has changes that are not saved yet.", "contiene modifiche non ancora salvate.")));
    ui.add_space(16.0);
    ui.allocate_ui_with_layout(vec2(ui.available_width(), BUTTON.y), Layout::right_to_left(Align::Center), |ui| {
        let size = vec2(136.0, 40.0);
        if theme::primary(ui, s.t("Save", "Salva"), size, true).clicked() {
            s.modal = None;
            s.after_save = Some(action.clone());
            if panels::save_or_ask(s, tx, ctx) {
                s.after_save = None;
                shell::proceed(s, action.clone(), tx, ctx);
            }
        }
        if theme::secondary(ui, s.t("Don't save", "Non salvare"), size, true).clicked() {
            s.modal = None;
            shell::proceed(s, action.clone(), tx, ctx);
        }
        if theme::secondary(ui, s.t("Cancel", "Annulla"), size, true).clicked() {
            s.modal = None;
        }
    });
}

fn confirm_process(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context) {
    heading(ui, s, s.t("Process object", "Elabora oggetto"));
    ui.label(s.t("Object", "Oggetto"));
    let current = s.active_layer.and_then(|i| s.layers.get(i)).map(|l| l.name.clone()).unwrap_or_default();
    let mut choice = s.active_layer;
    egui::ComboBox::from_id_salt("process-object").selected_text(current).width(ui.available_width()).show_ui(ui, |ui| {
        for (i, layer) in s.layers.iter().enumerate() {
            ui.selectable_value(&mut choice, Some(i), &layer.name);
        }
    });
    if let Some(i) = choice.filter(|_| choice != s.active_layer) {
        s.select_layer(i);
    }
    ui.add_space(8.0);
    let steps = process::planned(s);
    ui.label(s.t("Steps, in order", "Passaggi, in ordine"));
    for (i, step) in steps.iter().enumerate() {
        ui.label(format!("{}. {}", i + 1, step.name(s)));
    }
    if steps.is_empty() {
        theme::note(ui, s.t("No selected step applies to this object.", "Nessun passaggio selezionato e' adatto a questo oggetto."));
    }
    let (go, cancel) = buttons(ui, s, s.t("Process", "Elabora"), !steps.is_empty());
    if go {
        process::start(s, &steps, tx, ctx);
    }
    if go || cancel {
        s.modal = None;
    }
}

fn export_dialog(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context) {
    heading(ui, s, s.t("Export", "Esporta"));
    let group = s.groups.active().and_then(|id| s.groups.find(id)).map(|g| g.name.clone());
    let name = group.clone().or_else(|| s.active_layer.and_then(|i| s.layers.get(i)).map(|l| l.name.clone())).unwrap_or_default();
    ui.label(format!("{}: {name}", s.t("Selected", "Selezionato")));
    ui.add_space(8.0);
    ui.label(s.t("Format", "Formato"));
    if group.is_some() {
        s.export.format = "obj";
        theme::note(ui, s.t("Groups are written as one OBJ with separate materials.", "I gruppi vengono scritti in un unico OBJ con materiali separati."));
    } else {
        let formats = export::FORMATS.map(|f| (f, match f { "ply" => "PLY", "obj" => "OBJ", "stl" => "STL", "xyz" => "XYZ", "asc" => "ASC", _ => "OFF" }));
        theme::segmented(ui, &mut s.export.format, &formats);
        theme::note(ui, match s.export.format {
            "ply" => s.t("Geometry, normals and colors.", "Geometria, normali e colori."),
            "obj" => s.t("Geometry with material and texture image.", "Geometria con materiale e immagine texture."),
            "stl" => s.t("Triangles only, for 3D printing.", "Solo triangoli, per la stampa 3D."),
            "off" => s.t("Plain polygon list.", "Semplice elenco di poligoni."),
            _ => s.t("Points only.", "Solo punti."),
        });
    }
    let (go, cancel) = buttons(ui, s, s.t("Choose file...", "Scegli file..."), true);
    if go {
        dialog::pick(DialogTarget::ExportOutput, DialogKind::SaveFile, tr("Export Model"), tx, ctx);
    }
    if go || cancel {
        s.modal = None;
    }
}

fn scanner(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context) {
    let t = Theme::of(ui);
    match &s.device.report {
        Some(r) => {
            ui.label(RichText::new(s.t("Connected", "Collegato")).color(t.ok).font(theme::strong(16.0)));
            egui::Grid::new("scanner-facts").num_columns(2).spacing([24.0, 6.0]).show(ui, |ui| {
                for (name, value) in [
                    (s.t("Model", "Modello"), "Fox".to_owned()),
                    (s.t("Serial number", "Numero di serie"), r.serial.clone().unwrap_or_else(|| s.t("not readable", "non leggibile").into())),
                    (s.t("Cameras", "Fotocamere"), r.cameras.len().to_string()),
                ] {
                    ui.label(RichText::new(name).color(t.weak));
                    ui.label(value);
                    ui.end_row();
                }
            });
        }
        None => {
            ui.label(RichText::new(s.t("Not connected", "Non collegato")).color(t.warn).font(theme::strong(16.0)));
            theme::note(ui, s.t("Plug the scanner into a USB port of the computer. Your user needs access to video devices (group \"video\").",
                "Collega lo scanner a una porta USB del computer. L'utente deve poter accedere ai dispositivi video (gruppo \"video\")."));
            if !s.device.status.is_empty() {
                theme::note(ui, crate::lang::any(&s.device.status));
            }
        }
    }
    ui.add_space(6.0);
    let path = s.calib.device_path.trim().to_owned();
    let name = std::path::Path::new(&path).file_name().and_then(|n| n.to_str()).unwrap_or("").to_owned();
    ui.label(format!("{}: {}", s.t("Calibration", "Calibrazione"), if name.is_empty() { s.t("none", "nessuna") } else { &name }));
    ui.add_space(6.0);
    ui.horizontal(|ui| {
        if ui.add_enabled(!s.device.busy && s.scan.live.is_none(), egui::Button::new(s.t("Check connection", "Verifica connessione"))).clicked() {
            shell::probe(s, tx, ctx);
        }
        if ui.button(s.t("Import calibration...", "Importa calibrazione...")).clicked() {
            dialog::pick(DialogTarget::DeviceFile, DialogKind::OpenFile, tr("Import Calibration"), tx, ctx);
        }
    });
}

fn settings(ui: &mut Ui, s: &mut State, page: SettingsPage, tx: &Tx, ctx: &egui::Context) {
    heading(ui, s, s.t("Settings", "Impostazioni"));
    let before = s.settings.values.clone();
    ui.allocate_ui_with_layout(vec2(ui.available_width(), 455.0), Layout::left_to_right(Align::Min), |ui| {
        ui.vertical(|ui| {
            ui.set_width(150.0);
            for (target, en, it) in [
                (SettingsPage::General, "General", "Generale"), (SettingsPage::Shortcuts, "Shortcuts", "Scorciatoie"),
                (SettingsPage::Language, "Language", "Lingua"), (SettingsPage::Scanner, "Scanner", "Scanner"),
                (SettingsPage::Assistants, "AI assistants", "Assistenti AI"),
            ] {
                let button = egui::Button::selectable(page == target, s.t(en, it)).min_size(vec2(146.0, 34.0));
                if ui.add(button).clicked() {
                    s.modal = Some(Modal::Settings(target));
                }
            }
        });
        ui.separator();
        ui.vertical(|ui| {
            ui.set_width(ui.available_width());
            ui.set_height(455.0);
            egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| match page {
                SettingsPage::General => general(ui, s, tx, ctx),
                SettingsPage::Shortcuts => shortcut_table(ui, s),
                SettingsPage::Language => {
                    for (token, name) in crate::lang::LANGUAGES {
                        let on = s.settings.values.language == token;
                        let usable = token != "zh" || crate::lang::chinese_font().is_some();
                        let button = egui::Button::selectable(on, name).min_size(vec2(220.0, 34.0));
                        let missing = s.t("Install a Chinese font to use this language.", "Installa un font cinese per usare questa lingua.");
                        if ui.add_enabled(usable, button).on_disabled_hover_text(missing).clicked() {
                            s.settings.values.language = token.into();
                        }
                    }
                }
                SettingsPage::Scanner => scanner(ui, s, tx, ctx),
                SettingsPage::Assistants => assistants(ui, s, tx, ctx),
            });
        });
    });
    let changed = s.settings_backup.as_ref().is_some_and(|old| differs(old, &s.settings.values));
    if differs(&before, &s.settings.values) {
        settings_changed(s, ctx);
    }
    ui.add_space(12.0);
    ui.horizontal(|ui| {
        if theme::secondary(ui, s.t("Defaults", "Predefinite"), BUTTON, true).clicked() {
            reset_preferences(&mut s.settings.values);
            settings_changed(s, ctx);
        }
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if theme::primary(ui, s.t("Apply", "Applica"), BUTTON, changed).clicked() {
                s.settings_backup = None;
                s.modal = None;
            }
            if theme::secondary(ui, s.t("Cancel", "Annulla"), BUTTON, true).clicked() {
                dismiss(s, ctx);
            }
        });
    });
}

/// The MCP server installed next to this program.
fn mcp_server() -> PathBuf {
    let own = std::env::current_exe().ok().and_then(|p| Some(p.parent()?.join("volpe-mcp")));
    own.filter(|p| p.is_file()).unwrap_or_else(|| PathBuf::from("volpe-mcp"))
}

/// Starts the server once and counts the tools it offers.
fn check_mcp(server: &std::path::Path) -> Result<usize, String> {
    use std::io::Write;
    use std::process::{Command, Stdio};
    let mut child = Command::new(server).stdin(Stdio::piped()).stdout(Stdio::piped()).stderr(Stdio::null())
        .spawn().map_err(|e| e.to_string())?;
    let sent = child.stdin.take().map(|mut pipe| pipe.write_all(b"{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/list\"}\n"));
    let output = child.wait_with_output().map_err(|e| e.to_string())?;
    sent.transpose().map_err(|e| e.to_string())?;
    match String::from_utf8_lossy(&output.stdout).matches("\"inputSchema\"").count() {
        0 => Err(tr("the server gave no answer").into()),
        count => Ok(count),
    }
}

/// Entry for the configuration of an MCP client.
fn mcp_entry(server: &std::path::Path) -> String {
    let path = server.display().to_string().replace('\\', "\\\\").replace('"', "\\\"");
    format!("{{\n  \"mcpServers\": {{\n    \"volpe\": {{ \"command\": \"{path}\" }}\n  }}\n}}")
}

fn assistants(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context) {
    let t = Theme::of(ui);
    theme::title(ui, s.t("MCP server", "Server MCP"));
    theme::note(ui, s.t("Lets an AI assistant convert, clean, align and measure your files. It runs on this computer, only when the assistant starts it, and opens no network port. It does not control this window.",
        "Permette a un assistente AI di convertire, pulire, allineare e misurare i tuoi file. Funziona su questo computer, solo quando l'assistente lo avvia, e non apre porte di rete. Non comanda questa finestra."));
    ui.add_space(6.0);
    let label = s.t("Allow AI assistants", "Consenti agli assistenti AI");
    ui.checkbox(&mut s.settings.values.mcp_enabled, label);
    let on = s.settings.values.mcp_enabled;
    ui.add_enabled_ui(on, |ui| {
        let label = s.t("Allow use of the scanner", "Consenti l'uso dello scanner");
        ui.checkbox(&mut s.settings.values.mcp_scanner, label);
        let label = s.t("Allow pictures of the models", "Consenti immagini dei modelli");
        ui.checkbox(&mut s.settings.values.mcp_images, label).on_hover_text(s.t(
            "The assistant sees what you scanned. The pictures reach the company that runs it.",
            "L'assistente vede cio' che hai scansionato. Le immagini arrivano all'azienda che lo gestisce."));
        ui.add_space(6.0);
        ui.label(s.t("Files it may use", "File che puo' usare"));
        ui.horizontal(|ui| {
            let folder = &s.settings.values.mcp_folder;
            let shown = if folder.is_empty() { s.t("Any folder", "Qualsiasi cartella") } else { folder.as_str() };
            ui.allocate_ui_with_layout(vec2(250.0, 24.0), Layout::left_to_right(Align::Center), |ui| {
                ui.set_min_width(250.0);
                ui.add(egui::Label::new(RichText::new(shown).color(t.weak)).truncate());
            });
            if ui.button(s.t("Limit to a folder...", "Limita a una cartella...")).clicked() {
                dialog::pick(DialogTarget::McpFolder, DialogKind::Directory, tr("Folder for AI assistants"), tx, ctx);
            }
            if !s.settings.values.mcp_folder.is_empty() && ui.button(s.t("Any", "Tutte")).clicked() {
                s.settings.values.mcp_folder.clear();
            }
        });
    });
    ui.add_space(8.0);
    theme::title(ui, s.t("Connect an assistant", "Collega un assistente"));
    theme::note(ui, s.t("Add this to the MCP settings of the assistant, then restart it.", "Aggiungi questo alle impostazioni MCP dell'assistente, poi riavvialo."));
    let server = mcp_server();
    let entry = mcp_entry(&server);
    ui.horizontal(|ui| {
        if ui.button(s.t("Copy", "Copia")).clicked() {
            ctx.copy_text(entry.clone());
        }
        if ui.button(s.t("Check the server", "Verifica il server")).clicked() {
            s.mcp_status = Some(check_mcp(&server));
        }
        match &s.mcp_status {
            Some(Ok(count)) => { ui.label(RichText::new(crate::lang::say("Working, {} tools", &[count])).color(t.ok)); }
            Some(Err(e)) => { ui.label(RichText::new(crate::lang::say("Not working: {}", &[e])).color(t.bad)); }
            None => {}
        }
    });
    ui.add_space(4.0);
    egui::Frame::new().fill(t.well).corner_radius(7).inner_margin(8).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.add(egui::Label::new(RichText::new(&entry).monospace().size(13.0)).selectable(true).wrap());
    });
}

fn differs(a: &Settings, b: &Settings) -> bool {
    let mut b = b.clone();
    b.revision = a.revision;
    *a != b
}

/// Restores the options shown in the settings dialog, keeping paths, recent files and engine values.
fn reset_preferences(v: &mut Settings) {
    let d = Settings::default();
    v.point_size = 2.0;
    v.edge_color = d.edge_color;
    v.selected_color = d.selected_color;
    v.dark_theme = d.dark_theme;
    v.unit = d.unit;
    v.countdown_secs = d.countdown_secs;
    v.guidance_tips = d.guidance_tips;
    v.mcp_enabled = d.mcp_enabled;
    v.mcp_scanner = d.mcp_scanner;
    v.mcp_images = d.mcp_images;
    v.mcp_folder = d.mcp_folder;
}

fn general(ui: &mut Ui, s: &mut State, tx: &Tx, ctx: &egui::Context) {
    theme::title(ui, s.t("Appearance", "Aspetto"));
    let themes = [(true, s.t("Dark", "Scuro")), (false, s.t("Light", "Chiaro"))];
    theme::segmented(ui, &mut s.settings.values.dark_theme, &themes);
    let mut size = (s.settings.values.point_size.round() as u8).clamp(1, 6);
    if theme::stepper(ui, s.t("Point size", "Dimensione punti"), &mut size, 1..=6) {
        s.settings.values.point_size = f32::from(size);
    }
    let (edge, selected) = (s.t("Edge color", "Colore bordi"), s.t("Selection color", "Colore selezione"));
    ui.horizontal(|ui| {
        ui.color_edit_button_srgb(&mut s.settings.values.edge_color);
        ui.label(edge);
        ui.add_space(20.0);
        ui.color_edit_button_srgb(&mut s.settings.values.selected_color);
        ui.label(selected);
    });
    ui.add_space(8.0);
    theme::title(ui, s.t("Units", "Unita'"));
    let units = [(Unit::Millimeter, s.t("Millimeters", "Millimetri")), (Unit::Inch, s.t("Inches", "Pollici"))];
    theme::segmented(ui, &mut s.settings.values.unit, &units);
    ui.add_space(8.0);
    theme::title(ui, s.t("Scanning", "Scansione"));
    let mut wait = s.settings.values.countdown_secs;
    if theme::stepper(ui, s.t("Delay before scanning (seconds, 0 = none)", "Attesa prima della scansione (secondi, 0 = nessuna)"), &mut wait, 0..=10) {
        s.settings.values.countdown_secs = wait;
    }
    let hints = s.t("Show hints in the 3D view", "Mostra suggerimenti nella vista 3D");
    ui.checkbox(&mut s.settings.values.guidance_tips, hints);
    ui.label(s.t("Folder for finished scans", "Cartella delle scansioni"));
    ui.horizontal(|ui| {
        let w = ui.available_width() - 60.0;
        ui.add(egui::TextEdit::singleline(&mut s.settings.values.saved_dir).desired_width(w).hint_text("~/Volpe_Scans"));
        if ui.button("...").clicked() {
            dialog::pick(DialogTarget::ScanFolder, DialogKind::Directory, tr("Scan Folder"), tx, ctx);
        }
    });
}

fn shortcut_table(ui: &mut Ui, s: &mut State) {
    let hint = s.t("Search a command or key", "Cerca un comando o un tasto");
    ui.add(egui::TextEdit::singleline(&mut s.shortcut_filter).hint_text(hint).desired_width(f32::INFINITY));
    ui.add_space(6.0);
    let filter = s.shortcut_filter.to_lowercase();
    let mut rows: Vec<(String, String)> = COMMANDS.iter().map(|c| (c.name(s).to_owned(), c.shortcut_text())).filter(|(_, k)| !k.is_empty()).collect();
    for (en, it, key) in [
        ("Selection tool", "Strumento selezione", "S"), ("Cut tool", "Strumento taglio", "C"),
        ("Move tool", "Strumento sposta", "T"), ("Measure tool", "Strumento misura", "M"),
        ("Start or pause a scan", "Avvia o sospendi la scansione", "Space"), ("Cancel the current action", "Annulla l'azione in corso", "Esc"),
        ("Orbit", "Ruota la vista", "Drag"), ("Pan", "Sposta la vista", "Shift+Drag"), ("Zoom", "Zoom", "Wheel"),
        ("Use the active tool", "Usa lo strumento attivo", "Ctrl+Drag"), ("Remove from selection", "Togli dalla selezione", "Alt+Drag"),
    ] {
        rows.push((s.t(en, it).to_owned(), key.to_owned()));
    }
    let weak = Theme::of(ui).weak;
    egui::Grid::new("shortcut-table").num_columns(2).striped(true).min_col_width(240.0).spacing([10.0, 8.0]).show(ui, |ui| {
        for (name, key) in rows.iter().filter(|(n, k)| n.to_lowercase().contains(&filter) || k.to_lowercase().contains(&filter)) {
            ui.label(name);
            ui.label(RichText::new(key).color(weak));
            ui.end_row();
        }
    });
}

fn guide(ui: &mut Ui, s: &mut State) {
    heading(ui, s, s.t("Guide", "Guida"));
    for (title, text) in [
        (s.t("1. Prepare", "1. Prepara"), s.t("Connect the scanner and import its calibration file from the Device menu. It is remembered for the next time.",
            "Collega lo scanner e importa il suo file di calibrazione dal menu Dispositivo. Verra' ricordato per le volte successive.")),
        (s.t("2. Scan", "2. Scansiona"), s.t("Choose Handheld for large objects or Turntable for small ones. Set the brightness so that no red appears, keep the gauge in the green band and press Scan.",
            "Scegli A mano per oggetti grandi o Piatto rotante per quelli piccoli. Regola la luminosita' finche' non compare rosso, tieni l'indicatore nella fascia verde e premi Scansiona.")),
        (s.t("3. Clean up", "3. Ripulisci"), s.t("In Edit, select unwanted areas with Ctrl+drag and delete them, or cut along a line.",
            "In Modifica, seleziona le zone indesiderate con Ctrl+trascina ed eliminale, oppure taglia lungo una linea.")),
        (s.t("4. Combine", "4. Combina"), s.t("Use Align when an object was scanned in several passes, and Orient to rest it on the floor.",
            "Usa Allinea se l'oggetto e' stato acquisito in piu' passate e Orienta per appoggiarlo a terra.")),
        (s.t("5. Process and export", "5. Elabora ed esporta"), s.t("Tick the steps you need, press Process, then export the result.",
            "Spunta i passaggi necessari, premi Elabora, poi esporta il risultato.")),
    ] {
        theme::title(ui, title);
        theme::note(ui, text);
        ui.add_space(4.0);
    }
}

fn about(ui: &mut Ui, s: &mut State) {
    heading(ui, s, "Volpe Studio");
    ui.label(format!("{} {}", s.t("Version", "Versione"), env!("CARGO_PKG_VERSION")));
    ui.label(s.t("Free software under the GNU GPL, version 3 or later.", "Software libero con licenza GNU GPL, versione 3 o successiva."));
    ui.label(s.t("Independent project, not affiliated with or endorsed by any scanner manufacturer.",
        "Progetto indipendente, non affiliato ne' approvato da alcun produttore di scanner."));
    theme::note(ui, s.t("Interface font: Source Sans 3, SIL Open Font License 1.1.", "Carattere dell'interfaccia: Source Sans 3, SIL Open Font License 1.1."));
}

fn rename(ui: &mut Ui, s: &mut State) {
    heading(ui, s, s.t("Rename project", "Rinomina progetto"));
    let edit = ui.add(egui::TextEdit::singleline(&mut s.data.rename_project).desired_width(f32::INFINITY));
    let name = s.data.rename_project.trim().replace(['\n', '\r', '\t'], " ");
    let enter = edit.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
    let (go, cancel) = buttons(ui, s, s.t("Rename", "Rinomina"), !name.is_empty());
    if (go || enter) && !name.is_empty() {
        s.rename_project(name);
        s.modal = None;
    } else if cancel {
        s.modal = None;
    }
}

fn extra_window(s: &mut State, tx: &Tx, ctx: &egui::Context) {
    let Some(extra) = s.extra else { return };
    let Some((_, (en, it))) = EXTRAS.into_iter().find(|(e, _)| *e == extra) else { return };
    let mut open = true;
    egui::Window::new(s.t(en, it)).id(egui::Id::unique(("volpe-extra", en))).open(&mut open).collapsible(false)
        .default_pos([70.0, 150.0]).default_size([460.0, 560.0]).vscroll(true).show(ctx, |ui| match extra {
            Extra::Calibration => calib::ui(ui, s, tx, ctx),
            Extra::Frames => panels::frames::ui(ui, s, tx, ctx),
            Extra::Photos => panels::photos::ui(ui, s, tx, ctx),
            Extra::FrameTools => scan::frame_tools_ui(ui, s, tx, ctx),
            Extra::DepthFusion => fuse::body(ui, s, tx, ctx),
            Extra::Inspection => measure::ui(ui, s, tx, ctx),
            Extra::Registration => align::ui(ui, s, tx, ctx),
            Extra::Engine => panels::settings::ui(ui, s),
        });
    if !open {
        s.view.frame_cloud = None;
        s.view.dirty = true;
        if let Some(f) = &mut s.frames {
            f.hide();
        }
        s.extra = None;
    }
}

/// Adds the chosen format to an export path without a known extension.
pub fn export_path(path: PathBuf, format: &str) -> PathBuf {
    let known = path.extension().and_then(|e| e.to_str()).is_some_and(|e| export::FORMATS.iter().any(|f| e.eq_ignore_ascii_case(f)));
    if known {
        return path;
    }
    let mut text = path.into_os_string();
    text.push(".");
    text.push(format);
    text.into()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn export_path_keeps_known_extensions() {
        assert_eq!(export_path("a/b.stl".into(), "ply"), PathBuf::from("a/b.stl"));
        assert_eq!(export_path("a/part.v2".into(), "obj"), PathBuf::from("a/part.v2.obj"));
    }
}

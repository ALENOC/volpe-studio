//! Application shell: startup flow, editor panels, worker message pump.

use std::sync::mpsc::{self, Receiver, Sender};

use eframe::egui;

use crate::lang::{say, tr};
use crate::dialog::DialogTarget;
use crate::state::{Modal, Pending, Phase, State, WorkerMsg};
use crate::{dialogs, panels, pnm, screens, settings, shell, theme};

pub struct VolpeApp {
    s: State,
    rx: Receiver<WorkerMsg>,
    tx: Sender<WorkerMsg>,
    smoke: bool,
    frames: u32,
    memory_checked: Option<std::time::Instant>,
}

impl VolpeApp {
    pub fn new(cc: &eframe::CreationContext<'_>, smoke: bool) -> Self {
        let path = settings::path();
        let values = settings::load(&path);
        crate::lang::set(&values.language);
        theme::install_fonts(&cc.egui_ctx, &values.language);
        theme::apply(&cc.egui_ctx, values.dark_theme);
        let (tx, rx) = mpsc::channel();
        let mut s = State::new(values, path);
        let logo = egui::ColorImage::from_rgba_unmultiplied([128, 128], crate::ICON);
        s.logo = Some(cc.egui_ctx.load_texture("volpe-logo", logo, egui::TextureOptions::LINEAR));
        panels::calib::refresh_store(&mut s);
        if smoke {
            s.phase = Phase::Workspace;
        } else {
            s.device.busy = true;
            s.device.status = tr("Probing...").into();
            let ctx = cc.egui_ctx.clone();
            crate::worker::spawn(tx.clone(), ctx, || WorkerMsg::Probe(volpe_cli::probe()));
        }
        VolpeApp { s, rx, tx, smoke, frames: 0, memory_checked: None }
    }

    fn apply(&mut self, msg: WorkerMsg, ctx: &egui::Context) {
        match msg {
            WorkerMsg::Probe(r) => {
                self.s.device.busy = false;
                match r {
                    Ok(report) => {
                        let n = report.cameras.len();
                        self.s.device.status = say("{} camera(s) found", &[&n]);
                        let auto_loaded = if self.s.calib.device_path.trim().is_empty() {
                            report.serial.as_deref().and_then(|sn| {
                                panels::calib::lookup_serial(&self.s, sn).map(|path| (sn.to_owned(), path))
                            })
                        } else {
                            None
                        };
                        self.s.device.report = Some(report);
                        if let Some((sn, path)) = auto_loaded {
                            let s_path = path.to_string_lossy().into_owned();
                            self.s.calib.device_path = s_path.clone();
                            if self.s.calib.calib_path.trim().is_empty() {
                                self.s.calib.calib_path = s_path.clone();
                            }
                            self.s.settings.values.calib_path = s_path;
                            self.s.settings.values.touch();
                            self.s.status = say("Device connected ({}) - calibration auto-loaded", &[&sn]);
                        } else {
                            self.s.status = tr("Device connected").into();
                        }
                    }
                    Err(e) => {
                        self.s.device.status = e;
                        self.s.device.report = None;
                        self.s.status = tr("No device").into();
                    }
                }
            }
            WorkerMsg::Capture(r) => {
                self.s.capture.busy = false;
                match r {
                    Ok(pairs) => {
                        self.s.capture.status = say("Saved {} pair(s)", &[&pairs.len()]);
                        self.s.capture.done = pairs;
                        self.s.capture.thumbs.clear();
                    }
                    Err(e) => self.s.capture.status = e,
                }
            }
            WorkerMsg::Scan(path, result) => {
                self.s.scan.busy = false;
                match result {
                    Ok(r) => {
                        self.s.scan.saved = Some(path);
                        self.s.scan.status = say("{} points from {} tracked frames ({} without depth, {} lost)", &[&r.points, &r.tracked, &r.no_depth, &r.lost]);
                        if r.loop_closures > 0 {
                            self.s.scan.status.push_str(&say(". {} loop constraints applied", &[&r.loop_closures]));
                        }
                        if r.colored_points > 0 {
                            self.s.scan.status.push_str(&say(". {} with camera-B observations", &[&r.colored_points]));
                        }
                    }
                    Err(e) => self.s.scan.status = e,
                }
            }
            WorkerMsg::Processed(revision, result) => {
                self.s.process.busy = false;
                match result {
                    Ok(mesh) if revision == self.s.scene_rev => {
                        self.s.process.status = say("{} vertices, {} faces", &[&mesh.vertex_count(), &mesh.faces.len()]);
                        self.s.edit_scene(Some(mesh));
                        let steps = std::mem::take(&mut self.s.process.pending_log);
                        self.s.log(steps);
                    }
                    Ok(_) => self.s.process.status = tr("The model changed while processing. Run the steps again.").into(),
                    Err(e) => self.s.process.status = e,
                }
            }
            WorkerMsg::TextureSaved(path, result) => {
                self.s.process.busy = false;
                self.s.photos.status.clear();
                let text = match result {
                    Ok(r) => {
                        self.s.process.texture_saved = Some(path);
                        format!("{} {}", self.s.t("Texture saved. Images used:", "Texture salvata. Immagini usate:"), r.views)
                    }
                    Err(e) => e,
                };
                self.s.photos.status = text.clone();
                self.s.process.status = text;
            }
            WorkerMsg::VoxelEstimated(result) => {
                self.s.fuse.busy = false;
                match result {
                    Ok(voxel) => {
                        self.s.fuse.voxel = format!("{voxel:.3}");
                        self.s.fuse.status = say("Estimated voxel size {} mm", &[&format!("{:.3}", voxel)]);
                    }
                    Err(e) => self.s.fuse.status = e,
                }
            }
            WorkerMsg::Fuse(r) => {
                self.s.fuse.busy = false;
                match r {
                    Ok(report) => {
                        self.s.fuse.status = say("Done: {} vertices, {} faces", &[&report.vertices, &report.faces]);
                        self.s.fuse.last = Some(report);
                    }
                    Err(e) => self.s.fuse.status = e,
                }
            }
            WorkerMsg::ModelLoaded(epoch, path, result) => {
                self.s.view.busy = false;
                if epoch != self.s.project_epoch {
                    return;
                }
                match result {
                    Ok(asset) => {
                        let name = path.file_stem().and_then(|part| part.to_str()).unwrap_or("Model").to_owned();
                        self.s.import_surfaces(name, asset);
                        let frames = volpe_cli::reconstruct::frames::FrameSet::companion(&path);
                        if let Some(layer) = self.s.active_layer.and_then(|i| self.s.layers.get_mut(i)) {
                            layer.frames = frames.is_file().then_some(frames);
                        }
                        self.s.log(self.s.t("Import", "Importazione"));
                    }
                    Err(e) => self.s.view.status = e,
                }
            }
            WorkerMsg::ProjectLoaded(epoch, path, result) => {
                self.s.view.busy = false;
                if epoch != self.s.project_epoch {
                    return;
                }
                match result {
                    Ok(project) => {
                        let count = project.len();
                        self.s.data.project = project.name;
                        self.s.data.project_path = path.to_string_lossy().into_owned();
                        self.s.measure.entries = project.measurements;
                        self.s.measure.section = None;
                        self.s.measure.section_polylines.clear();
                        let layers = project.objects.into_iter().map(crate::layers::Layer::from_object).collect();
                        self.s.load_layers(layers, project.groups, project.settings_text, project.view);
                        self.s.phase = Phase::Workspace;
                        self.s.mode = crate::state::WorkMode::Edit;
                        self.s.view.status = say("Project loaded: {} objects", &[&count]);
                        self.s.status = tr("Project loaded").into();
                    }
                    Err(e) => self.s.view.status = e,
                }
            }
            WorkerMsg::Exported(r) => {
                self.s.export.busy = false;
                match r {
                    Ok(_) => self.s.log(self.s.t("Export", "Esportazione")),
                    Err(e) => self.s.status = e,
                }
            }
            WorkerMsg::Calib(r) => {
                self.s.calib.calib_busy = false;
                match r {
                    Ok(c) => {
                        self.s.calib.status = say("Parsed {} camera(s)", &[&c.cameras.len()]);
                        self.s.calib.calib = Some(c);
                    }
                    Err(e) => self.s.calib.status = e,
                }
            }
            WorkerMsg::Device(r) => {
                self.s.calib.device_busy = false;
                match r {
                    Ok(lr) => {
                        let verdict = match lr.rc {
                            0 => tr("accepted"),
                            1 => tr("code rejected"),
                            _ => tr("unreadable"),
                        };
                        let mut report = format!("rc {} ({verdict})", lr.rc);
                        for m in &lr.messages {
                            report.push_str(&format!("\n{m}"));
                        }
                        if let Some(f) = &lr.file {
                            report.push_str(&format!("\npoint_size {}x{}", f.point_size.0, f.point_size.1));
                        }
                        self.s.calib.device_report = report;
                        self.s.calib.device = lr.file;
                        self.s.calib.status = tr("Validation done").into();
                    }
                    Err(e) => self.s.calib.status = e,
                }
            }
            WorkerMsg::Undistorted(r) => {
                self.s.calib.prev_busy = false;
                match r {
                    Ok((before, after)) => {
                        let load = |name: &str, img: &pnm::Pnm| {
                            let ci = egui::ColorImage::from_rgb([img.width, img.height], &img.rgb);
                            ctx.load_texture(name, ci, egui::TextureOptions::LINEAR)
                        };
                        self.s.calib.before = Some(load("undist-before", &before));
                        self.s.calib.after = Some(load("undist-after", &after));
                        self.s.calib.status = tr("Preview ready").into();
                    }
                    Err(e) => self.s.calib.status = e,
                }
            }
            WorkerMsg::DepthDecoded(r) => {
                self.s.calib.prev_busy = false;
                self.s.calib.status = match r {
                    Ok(report) => say("Saved {} depth samples", &[&report.points]),
                    Err(e) => e,
                };
            }
            WorkerMsg::AlignMoving(r) => {
                self.s.align.moving_busy = false;
                match r {
                    Ok(mesh) => {
                        self.s.align.status = say("Moving layer: {} vertices, {} faces", &[&mesh.positions.len(), &mesh.faces.len()]);
                        self.s.set_alignment_moving(mesh, None);
                    }
                    Err(e) => self.s.align.status = e,
                }
            }
            WorkerMsg::Aligned(revision, r) => {
                self.s.align.busy = false;
                if revision != self.s.scene_rev {
                    self.s.align.status = tr("The alignment layers changed. Run alignment again.").into();
                    return;
                }
                match r {
                    Ok(rep) => {
                        self.s.align.status = say("Aligned: {} matches, {} inliers, RMSE {} mm", &[&rep.matches, &rep.inliers, &format!("{:.3}", rep.rmse)]);
                        self.s.align.pose = Some(rep.pose);
                        self.s.align.rmse = rep.rmse;
                        self.s.align.matches = rep.matches;
                        self.s.align.inliers = rep.inliers;
                        self.s.view.dirty = true;
                    }
                    Err(e) => self.s.align.status = e,
                }
            }
            WorkerMsg::BatchAligned(revision, r) => {
                self.s.align.busy = false;
                if revision != self.s.scene_rev {
                    self.s.align.status = tr("The alignment layers changed. Run batch alignment again.").into();
                    return;
                }
                match r {
                    Ok((pairs, rmse, poses)) => {
                        self.s.move_layers(poses);
                        self.s.fit_layers();
                        self.s.log(self.s.t("Align", "Allineamento"));
                        self.s.align.status = format!("{} {pairs}, {} {rmse:.3} mm", self.s.t("Objects aligned:", "Oggetti allineati:"), self.s.t("mean error", "errore medio"));
                    }
                    Err(e) => self.s.align.status = e,
                }
            }
            WorkerMsg::Table(report) => panels::scan::table_report(&mut self.s, report),
            WorkerMsg::TablesFound(result) => {
                self.s.scan.table_searching = false;
                match result {
                    Ok(found) => {
                        self.s.scan.turntable_status = if found.is_empty() {
                            self.s.t("No Bluetooth device in reach.", "Nessun dispositivo Bluetooth raggiungibile.").into()
                        } else {
                            String::new()
                        };
                        self.s.scan.table_found = found;
                    }
                    Err(e) => self.s.scan.turntable_status = e,
                }
            }
            WorkerMsg::Completed(revision, result) => panels::align::completed(&mut self.s, revision, result),
            WorkerMsg::Frames(layer, result) => panels::frames::finished(&mut self.s, layer, result),
            WorkerMsg::PhotoLoaded(path, image) => panels::photos::loaded(&mut self.s, path, image, ctx),
            WorkerMsg::ScansImported(epoch, result) => {
                self.s.view.busy = false;
                if epoch != self.s.project_epoch {
                    return;
                }
                match result {
                    Ok(project) => {
                        self.s.phase = Phase::Workspace;
                        self.s.mode = crate::state::WorkMode::Edit;
                        self.s.import_scans(project);
                        let warning = std::mem::take(&mut self.s.status);
                        self.s.log(self.s.t("Import", "Importazione"));
                        if !warning.is_empty() {
                            self.s.status = warning;
                        }
                    }
                    Err(e) => self.s.status = e,
                }
            }
            WorkerMsg::TurntableStatus(r) => {
                self.s.scan.turntable_busy = false;
                self.s.scan.turntable_status = match r {
                    Ok(s) => s,
                    Err(e) => e,
                };
            }
            WorkerMsg::LanReceived(r) => {
                self.s.export.lan_busy = false;
                self.s.export.lan_status = match r {
                    Ok(rep) => {
                        let exp = rep.expected_files.map_or("?".to_string(), |n| n.to_string());
                        say("Received {}/{} files ({} bytes)", &[&rep.received_files.len(), &exp, &rep.bytes_written])
                    }
                    Err(e) => e,
                };
            }
            WorkerMsg::CalibImported(r) => {
                self.s.calib.calib_busy = false;
                match r {
                    Ok(msg) => {
                        self.s.calib.status = msg;
                        panels::calib::refresh_store(&mut self.s);
                    }
                    Err(e) => self.s.calib.status = e,
                }
            }
            WorkerMsg::DialogResult(target, res) => match res {
                Ok(None) => self.s.after_save = None,
                Err(e) => self.s.status = e,
                Ok(Some(path)) => {
                    let s_path = path.to_string_lossy().into_owned();
                    match target {
                        DialogTarget::OpenMesh => {
                            if volpe_mesh::scanproj::supported(&path) {
                                panels::open_project(&mut self.s, &self.tx, ctx, path);
                            } else {
                                panels::view3d::load(&mut self.s, &self.tx, ctx, path);
                            }
                        }
                        DialogTarget::OpenProject => {
                            panels::open_project(&mut self.s, &self.tx, ctx, path);
                        }
                        DialogTarget::SaveProject => {
                            self.s.data.project_path = s_path;
                            if panels::save_project(&mut self.s) {
                                if let Some(action) = self.s.after_save.take() {
                                    shell::proceed(&mut self.s, action, &self.tx, ctx);
                                }
                            }
                        }
                        DialogTarget::ScanOutput => self.s.scan.output = s_path,
                        DialogTarget::CaptureDir => self.s.capture.out = s_path,
                        DialogTarget::FuseOutput => self.s.fuse.output = s_path,
                        DialogTarget::ExportOutput => {
                            let path = dialogs::export_path(path, self.s.export.format);
                            panels::export::start(&mut self.s, path, &self.tx, ctx);
                        }
                        DialogTarget::Photo => panels::photos::load(&mut self.s, path, &self.tx, ctx),
                        DialogTarget::PhotoOutput => self.s.photos.output = s_path,
                        DialogTarget::ScanFolder => self.s.settings.values.saved_dir = s_path,
                        DialogTarget::McpFolder => {
                            self.s.settings.values.mcp_folder = s_path;
                            self.s.settings.values.touch();
                        }
                        DialogTarget::AlignMoving => self.s.align.moving_path = s_path,
                        DialogTarget::CalibFile => {
                            if self.s.calib.device_path.trim().is_empty() {
                                self.s.calib.device_path = s_path.clone();
                            }
                            self.s.settings.values.calib_path = s_path.clone();
                            self.s.settings.values.touch();
                            self.s.calib.calib_path = s_path;
                        }
                        DialogTarget::DeviceFile => {
                            if self.s.calib.calib_path.trim().is_empty() {
                                self.s.calib.calib_path = s_path.clone();
                            }
                            self.s.settings.values.calib_path = s_path.clone();
                            self.s.settings.values.touch();
                            self.s.calib.device_path = s_path;
                        }
                        DialogTarget::CalibPgm => self.s.calib.pgm_path = s_path,
                        DialogTarget::CalibDepth => self.s.calib.depth_path = s_path,
                        DialogTarget::MeasureCsv => {
                            self.s.measure.csv_path = s_path;
                            panels::measure::export_csv(&mut self.s);
                            self.s.status = self.s.measure.status.clone();
                        }
                        DialogTarget::TextureOutput => self.s.process.texture_out = s_path,
                        DialogTarget::ReceiveDir => self.s.export.lan_dir = s_path,
                    }
                }
            }
            WorkerMsg::WorkerPanicked(detail) => {
                self.s.clear_all_busy();
                self.s.status = say("Background task recovered from error: {}", &[&detail]);
            }
        }
    }
}

/// Solid window background: eframe's default clear color is translucent, so
/// the desktop shows through the splash/home screens on composited desktops.
fn opaque_background(visuals: &egui::Visuals) -> [f32; 4] {
    visuals.panel_fill.to_normalized_gamma_f32()
}

impl eframe::App for VolpeApp {
    fn clear_color(&self, visuals: &egui::Visuals) -> [f32; 4] {
        opaque_background(visuals)
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.frames += 1;
        if self.smoke {
            if self.frames >= 30 {
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            } else {
                // Without input events egui only repaints on demand: keep frames coming.
                ctx.request_repaint();
            }
        }
        while let Ok(msg) = self.rx.try_recv() {
            self.apply(msg, &ctx);
        }
        if self.s.settings.values.revision != self.s.settings.saved_revision && !self.s.settings.path.as_os_str().is_empty() {
            if settings::save(&self.s.settings.path, &self.s.settings.values).is_ok() {
                self.s.settings.saved_revision = self.s.settings.values.revision;
            }
        }
        panels::scan::poll(&mut self.s, &self.tx, &ctx);

        if self.s.phase == Phase::Splash {
            self.s.splash_frames += 1;
            if self.s.splash_frames >= 18 {
                self.s.phase = Phase::Home;
            }
        }

        if self.memory_checked.is_none_or(|t| t.elapsed().as_secs() >= 2) {
            self.memory_checked = Some(std::time::Instant::now());
            self.s.memory = crate::system::memory();
        }
        if ctx.input(|i| i.viewport().close_requested()) && !self.smoke
            && (self.s.modified() || panels::scan::has_unsaved_frames(&self.s))
        {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            if !matches!(self.s.modal, Some(Modal::Unsaved(_))) {
                shell::guarded(&mut self.s, Pending::Quit, &self.tx, &ctx);
            }
        }
        shell::resize_edges(ui);
        if self.s.phase == Phase::Workspace {
            shell::shortcuts(&mut self.s, &self.tx, &ctx);
            shell::title_bar(ui, &mut self.s, &self.tx);
            shell::workspace(ui, &mut self.s, &self.tx);
        } else {
            screens::show(ui, &mut self.s, &self.tx);
        }
        dialogs::show(&mut self.s, &self.tx, &ctx);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clear_color_is_opaque_in_both_themes() {
        for visuals in [egui::Visuals::dark(), egui::Visuals::light()] {
            let c = opaque_background(&visuals);
            assert_eq!(c[3], 1.0);
            let want = visuals.panel_fill.to_normalized_gamma_f32();
            assert_eq!(c, want);
        }
    }
}

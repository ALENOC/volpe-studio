//! Fox preview, countdown/live recording, turntable + accessory controls, and burst capture.

use std::{fs, path::PathBuf, sync::mpsc::Sender, time::{Duration, Instant}};

use eframe::egui;
use volpe_cli::reconstruct::{self, live::{LiveScan, Mode, PlatformState, Saved, TrackingStatus}};
use volpe_core::device::DeviceType;
use volpe_core::turntable::{AccessoryController, Course};
use volpe_device::serial::SerialTransport;
use volpe_geom::pose::Pose;
use volpe_io::Mesh;
use volpe_oneshot::fox::DEFAULT_RANGE;

use crate::lang::{say, tr};
use crate::dialog::{self, DialogKind, DialogTarget};
use crate::raster::{camera::OrbitCamera, render::{render_with, Palette, RenderOptions}};
use crate::state::{Modal, Panel, ScanMode, SettingsPage, State, WorkMode, WorkerMsg};
use crate::theme::{self, Theme};
use crate::table::{Address, Job, Kind, Link, Report};
use crate::worker;

pub struct LiveView {
    mesh: Mesh,
    camera: OrbitCamera,
    texture: Option<egui::TextureHandle>,
    size: [usize; 2],
    dirty: bool,
    was_preview: bool,
    user_orbited: bool,
    /// Model in scan coordinates and where the scanner sees it from.
    model: volpe_geom::cloud::PointCloud,
    pose: Option<Pose>,
}

/// The model as the scanner sees it now: it turns on screen like the real
/// object. Surfaces that face away are left out and the rest is shaded.
fn seen_from(model: &volpe_geom::cloud::PointCloud, pose: &Pose) -> Mesh {
    let mut cloud = volpe_geom::cloud::PointCloud::default();
    for (i, p) in model.points.iter().enumerate() {
        let point = pose.apply(p.map(f64::from));
        let normal = pose.apply_vec(model.normals.get(i).copied().unwrap_or_default().map(f64::from));
        let length = volpe_geom::linalg::norm(normal);
        let facing = if length > 0.5 { -volpe_geom::linalg::dot(normal, point) / (length * volpe_geom::linalg::norm(point).max(1e-6)) } else { 0.6 };
        if facing < -0.1 {
            continue;
        }
        let light = 0.35 + 0.65 * facing.clamp(0.0, 1.0);
        cloud.points.push(point.map(|c| c as f32));
        cloud.colors.push(model.colors.get(i).copied().unwrap_or([240, 151, 77]).map(|c| (f64::from(c) * light) as u8));
    }
    fox_display_mesh(cloud)
}

fn fox_display_mesh(cloud: volpe_geom::cloud::PointCloud) -> Mesh {
    let mut positions = Vec::with_capacity(cloud.points.len());
    let mut colors = Vec::with_capacity(cloud.points.len());
    let has_rgb = !cloud.colors.is_empty();
    for (i, &[x, y, z]) in cloud.points.iter().enumerate() {
        if !(x.is_finite() && y.is_finite() && z.is_finite()) {
            continue;
        }
        positions.push([-x, z, y]);
        if has_rgb {
            colors.push(cloud.colors[i]);
        } else {
            let t = ((z - 220.0) / 240.0).clamp(0.0, 1.0);
            let (r, g, b) = if t < 0.5 {
                let s = t * 2.0;
                (
                    (65.0 * (1.0 - s) + 95.0 * s) as u8,
                    (205.0 * (1.0 - s) + 225.0 * s) as u8,
                    (240.0 * (1.0 - s) + 120.0 * s) as u8,
                )
            } else {
                let s = (t - 0.5) * 2.0;
                (
                    (95.0 * (1.0 - s) + 245.0 * s) as u8,
                    (225.0 * (1.0 - s) + 145.0 * s) as u8,
                    (120.0 * (1.0 - s) + 65.0 * s) as u8,
                )
            };
            colors.push([r, g, b]);
        }
    }
    Mesh {
        positions,
        colors: Some(colors),
        ..Mesh::default()
    }
}

fn front_camera(points: &[[f32; 3]]) -> OrbitCamera {
    let mut camera = OrbitCamera {
        yaw: -std::f32::consts::FRAC_PI_2,
        pitch: 0.0,
        ..OrbitCamera::default()
    };
    if points.iter().all(|p| p.iter().all(|v| v.is_finite())) {
        camera.fit(points);
    } else {
        let finite: Vec<[f32; 3]> = points
            .iter()
            .copied()
            .filter(|p| p.iter().all(|v| v.is_finite()))
            .collect();
        camera.fit(&finite);
    }
    camera
}

fn default_scan_dir(chosen: &str) -> PathBuf {
    if !chosen.trim().is_empty() {
        let dir = PathBuf::from(chosen.trim());
        if fs::create_dir_all(&dir).is_ok() {
            return dir;
        }
    }
    let base = std::env::var_os("HOME")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("."));
    let dir = base.join("Volpe_Scans");
    let _ = fs::create_dir_all(&dir);
    dir
}

/// Folder that receives scans and results with a relative path.
pub fn output_folder(s: &State) -> PathBuf {
    default_scan_dir(&s.settings.values.saved_dir)
}

fn resolve_scan_output(custom: &str, folder: &str) -> PathBuf {
    let trimmed = custom.trim();
    if !trimmed.is_empty() {
        let p = PathBuf::from(trimmed);
        if let Some(parent) = p.parent() {
            if !parent.as_os_str().is_empty() {
                let _ = fs::create_dir_all(parent);
            }
        }
        if !p.exists() {
            return p;
        }
        let stem = p.file_stem().and_then(|s| s.to_str()).unwrap_or("scan");
        let dir = p.parent().filter(|d| !d.as_os_str().is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| default_scan_dir(folder));
        for n in 1..1000 {
            let candidate = dir.join(format!("{}_{}.ply", &stem, &n));
            if !candidate.exists() {
                return candidate;
            }
        }
    }
    let dir = default_scan_dir(folder);
    let raw_ts = volpe_cli::timestamp();
    let stamp: String = raw_ts
        .chars()
        .map(|c| if c.is_ascii_digit() { c } else { '_' })
        .collect();
    let compact = stamp.trim_matches('_').replace("__", "_");
    let first = dir.join(format!("scan_{}.ply", &compact));
    if !first.exists() {
        return first;
    }
    for n in 1..1000 {
        let candidate = dir.join(format!("scan_{}_{}.ply", &compact, &n));
        if !candidate.exists() {
            return candidate;
        }
    }
    first
}

pub fn poll(s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    if s.scan.countdown_active {
        let now = Instant::now();
        if let Some(prev) = s.scan.countdown_last {
            s.scan.countdown_left -= now.duration_since(prev).as_secs_f32();
        }
        s.scan.countdown_last = Some(now);
        if s.scan.countdown_left <= 0.0 {
            s.scan.countdown_active = false;
            s.scan.countdown_left = 0.0;
            s.scan.countdown_last = None;
            if let Some(live) = &s.scan.live {
                live.record();
            }
        } else {
            ctx.request_repaint_after(Duration::from_millis(50));
        }
    }
    let Some(live) = &s.scan.live else { return };
    if let Some(result) = live.result() {
        s.scan.live = None;
        s.scan.live_update = None;
        s.scan.preview = None;
        s.scan.live_view = None;
        s.scan.busy = false;
        s.scan.countdown_active = false;
        if std::mem::take(&mut s.scan.restart) {
            if s.mode != WorkMode::Edit {
                start_preview(s, ctx);
            }
            return;
        }
        match result {
            Ok(Some(saved)) => {
                let path = saved.path.clone();
                record_save(s, saved);
                if s.view.point_size < 3 {
                    s.view.point_size = 3;
                }
                s.view.spheres = true;
                s.view.dirty = true;
                super::view3d::load(s, tx, ctx, path);
                s.mode = WorkMode::Edit;
                s.set_panel(Panel::Process);
                s.log(s.t("Scan completed", "Scansione completata"));
            }
            Ok(None) => s.scan.status.clear(),
            Err(e) => {
                s.status = e.clone();
                s.scan.status = e;
            }
        }
        return;
    }
    let mut update = live.update();
    if let Some(saved) = update.saved_copy.take() {
        if s.scan.output.trim() == saved.path.to_string_lossy() {
            s.scan.output.clear();
        }
        record_save(s, saved);
    }
    if let Some(preview) = update.preview.take() {
        let mut rgb = Vec::with_capacity(preview.gray.len() * 3);
        for &v in &preview.gray {
            if v >= 250 {
                rgb.extend_from_slice(&[235, 55, 45]);
            } else {
                rgb.extend_from_slice(&[v, v, v]);
            }
        }
        let image = egui::ColorImage::from_rgb([preview.width, preview.height], &rgb);
        if let Some(texture) = &mut s.scan.preview {
            texture.set(image, egui::TextureOptions::LINEAR);
        } else {
            s.scan.preview = Some(ctx.load_texture("scan-preview", image, egui::TextureOptions::LINEAR));
        }
    }
    let turned = update.mode == Mode::Recording && update.pose.is_some()
        && s.scan.live_view.as_ref().is_some_and(|v| !v.was_preview && v.pose != update.pose);
    let arrived = update.cloud.take();
    if arrived.is_some() || turned {
        let is_preview = arrived.is_some() && update.is_preview_cloud;
        let pose = update.pose.filter(|_| !is_preview);
        let model = match arrived {
            Some(cloud) => cloud,
            None => s.scan.live_view.as_mut().map(|v| std::mem::take(&mut v.model)).unwrap_or_default(),
        };
        let mesh = match &pose {
            Some(pose) => seen_from(&model, pose),
            None => fox_display_mesh(model.clone()),
        };
        if let Some(view) = &mut s.scan.live_view {
            if view.was_preview && !is_preview {
                view.camera = front_camera(&mesh.positions);
                view.user_orbited = false;
            } else if !view.user_orbited && !mesh.positions.is_empty() {
                let target_cam = front_camera(&mesh.positions);
                let (a, desired_dist) = if is_preview {
                    (0.35f32, target_cam.dist)
                } else {
                    (0.15f32, view.camera.dist.max(target_cam.dist * 0.95))
                };
                for i in 0..3 {
                    view.camera.target[i] = view.camera.target[i] * (1.0 - a) + target_cam.target[i] * a;
                }
                view.camera.dist = view.camera.dist * (1.0 - a) + desired_dist * a;
            }
            view.mesh = mesh;
            view.dirty = true;
            view.was_preview = is_preview;
            view.model = model;
            view.pose = pose;
        } else {
            let camera = front_camera(&mesh.positions);
            s.scan.live_view = Some(LiveView {
                mesh,
                camera,
                texture: None,
                size: [0, 0],
                dirty: true,
                was_preview: is_preview,
                user_orbited: false,
                model,
                pose,
            });
        }
    }
    if s.scan.auto_brightness && update.ready && update.mode == Mode::Preview && update.camera_error.is_none() {
        let now = Instant::now();
        let cooled = s.scan.auto_bright_last.is_none_or(|t| now.duration_since(t) >= Duration::from_millis(650));
        if cooled {
            if update.overexposed_ratio > 0.04 && s.capture.level > 1 {
                s.capture.level -= 1;
                if let Some(live) = &s.scan.live {
                    let _ = live.set_brightness(s.capture.level);
                }
                s.scan.auto_bright_last = Some(now);
            } else if update.mean_luma < 45.0 && update.overexposed_ratio < 0.01 && s.capture.level < 9 {
                s.capture.level += 1;
                if let Some(live) = &s.scan.live {
                    let _ = live.set_brightness(s.capture.level);
                }
                s.scan.auto_bright_last = Some(now);
            }
        }
    }
    if update.limit_reached && !s.scan.live_update.as_ref().is_some_and(|u| u.limit_reached) {
        s.scan.status = s.t("Frame limit reached: finish the scan or raise the limit.",
            "Limite di fotogrammi raggiunto: termina la scansione o aumenta il limite.").into();
    }
    if update.background_dropped && !s.scan.live_update.as_ref().is_some_and(|u| u.background_dropped) {
        s.settings.values.ignore_background = true;
        s.settings.values.touch();
        s.scan.status = s.t("The background stands still while the object turns, so it is now left out. For a cleaner result, start over.",
            "Lo sfondo sta fermo mentre l'oggetto ruota: da ora viene escluso. Per un risultato piu' pulito, ricomincia.").into();
    }
    follow_with_table(s, update.mode);
    s.scan.live_update = Some(update);
    ctx.request_repaint_after(Duration::from_millis(33));
}

fn record_save(s: &mut State, saved: Saved) {
    let r = saved.report;
    s.scan.status = say("Saved {} points from {} frames to {} ({} recovered, {} without depth, {} lost)", &[&r.points, &r.tracked, &saved.path.display(), &r.recovered, &r.no_depth, &r.lost]);
    if r.doubled > 3 {
        s.scan.status.push_str(". ");
        s.scan.status.push_str(tr("Part of the object was recorded twice: open Device > Scan frames and press Repair scan"));
    }
    if r.loop_closures > 0 {
        s.scan.status.push_str(&say(". {} loop constraints applied", &[&r.loop_closures]));
    }
    if r.colored_points > 0 {
        s.scan.status.push_str(&say(". {} with camera-B observations", &[&r.colored_points]));
    }
    s.scan.saved = Some(saved.path);
}

fn hud_badge(s: &State) -> (&'static str, egui::Color32, String) {
    let Some(u) = &s.scan.live_update else {
        return (tr("OPENING"), egui::Color32::from_gray(160), tr("Initializing Fox cameras...").into());
    };
    let timing = if u.fps > 0.0 {
        format!("{:.1} FPS ({} ms)", u.fps, u.decode_ms)
    } else if u.decode_ms > 0 {
        format!("{} ms", u.decode_ms)
    } else {
        tr("waiting for frame").into()
    };
    match u.mode {
        Mode::Preview if !u.ready => (tr("OPENING"), egui::Color32::from_gray(160), tr("Warming up stream...").into()),
        Mode::Preview => {
            let (tag, col) = if u.frame_points > 0 {
                (tr("PREVIEW"), egui::Color32::from_rgb(80, 175, 240))
            } else {
                (tr("NO DEPTH"), egui::Color32::from_rgb(235, 165, 50))
            };
            (tag, col, say("{} pts | {}", &[&u.frame_points, &timing]))
        }
        Mode::Recording => {
            let (tag, col, hint) = match u.tracking {
                TrackingStatus::Tracking | TrackingStatus::Idle => (tr("TRACKING"), egui::Color32::from_rgb(65, 195, 100), ""),
                TrackingStatus::Recovered => (tr("RECOVERED"), egui::Color32::from_rgb(70, 200, 220), ""),
                TrackingStatus::NoDepth => (tr("NO DEPTH"), egui::Color32::from_rgb(235, 165, 50), tr(" - aim 250-400 mm or lower brightness")),
                TrackingStatus::Lost => (tr("TRACKING LOST"), egui::Color32::from_rgb(235, 65, 55), tr(" - return slowly to scanned area")),
            };
            let r = u.report;
            (tag, col, say("{} pts | {} frames | {}{}", &[&r.points, &r.tracked, &timing, &hint]))
        }
        Mode::Paused => {
            let r = u.report;
            (tr("PAUSED"), egui::Color32::from_gray(175), say("{} pts | {} frames", &[&r.points, &r.tracked]))
        }
        Mode::Saving => (tr("SAVING"), egui::Color32::from_rgb(240, 151, 77), tr("Optimizing and writing scan...").into()),
        Mode::Finished | Mode::Cancelled => (tr("CLOSING"), egui::Color32::from_gray(160), String::new()),
    }
}

fn draw_camera_pip(ui: &egui::Ui, s: &State, canvas_rect: egui::Rect) {
    let Some(tex) = &s.scan.preview else { return };
    if canvas_rect.width() < 300.0 || canvas_rect.height() < 200.0 {
        return;
    }
    let pip_w = (canvas_rect.width() * 0.25).clamp(150.0, 236.0);
    let aspect = tex.size()[1] as f32 / (tex.size()[0].max(1) as f32);
    let pip_h = pip_w * aspect;
    let footer_h = 18.0;
    let box_rect = egui::Rect::from_min_size(
        canvas_rect.min + egui::vec2(10.0, 10.0),
        egui::vec2(pip_w + 8.0, pip_h + footer_h + 6.0),
    );
    let painter = ui.painter();
    painter.rect_filled(box_rect, 6.0, egui::Color32::from_rgba_unmultiplied(16, 18, 22, 220));
    painter.rect_stroke(box_rect, 6.0, egui::Stroke::new(1.0, egui::Color32::from_gray(75)), egui::StrokeKind::Inside);

    let img_rect = egui::Rect::from_min_size(box_rect.min + egui::vec2(4.0, 4.0), egui::vec2(pip_w, pip_h));
    painter.image(
        tex.id(),
        img_rect,
        egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
        egui::Color32::WHITE,
    );
    let over = s.scan.live_update.as_ref().map_or(0.0, |u| u.overexposed_ratio);
    let (label, color) = if over > 0.05 {
        (say("OVEREXPOSED {}%", &[&format!("{:.0}", over * 100.0)]), egui::Color32::from_rgb(240, 85, 70))
    } else {
        (say("Camera A  |  Brightness {}", &[&s.capture.level]), egui::Color32::from_gray(200))
    };
    painter.text(
        egui::pos2(box_rect.min.x + 6.0, img_rect.max.y + 3.0),
        egui::Align2::LEFT_TOP,
        label,
        egui::FontId::proportional(11.0),
        color,
    );
}

fn draw_distance_gauge(ui: &egui::Ui, s: &State, canvas_rect: egui::Rect) {
    if !s.scan.distance_guide || canvas_rect.height() < 180.0 || canvas_rect.width() < 260.0 {
        return;
    }
    let dist = s.scan.live_update.as_ref().and_then(|u| u.distance_mm);
    let levels = DeviceType::Fox.distance_levels_mm().expect("Fox has distance levels");
    let opt_lo = levels[5] as f32; // 250 mm
    let opt_hi = levels[0] as f32; // 400 mm
    let (min_mm, max_mm) = (200.0f32, 500.0f32);

    let bar_w = 18.0;
    let bar_h = (canvas_rect.height() * 0.62).clamp(120.0, 320.0);
    let track = egui::Rect::from_min_size(
        egui::pos2(canvas_rect.max.x - bar_w - 18.0, canvas_rect.center().y - bar_h * 0.5),
        egui::vec2(bar_w, bar_h),
    );
    let painter = ui.painter();
    painter.rect_filled(track.expand(4.0), 6.0, egui::Color32::from_rgba_unmultiplied(16, 18, 22, 210));

    let y_for = |mm: f32| -> f32 {
        let t = ((mm - min_mm) / (max_mm - min_mm)).clamp(0.0, 1.0);
        track.min.y + t * track.height()
    };
    let y_opt_lo = y_for(opt_lo);
    let y_opt_hi = y_for(opt_hi);

    painter.rect_filled(
        egui::Rect::from_min_max(track.min, egui::pos2(track.max.x, y_opt_lo)),
        2.0,
        egui::Color32::from_rgb(200, 65, 55),
    );
    painter.rect_filled(
        egui::Rect::from_min_max(egui::pos2(track.min.x, y_opt_lo), egui::pos2(track.max.x, y_opt_hi)),
        0.0,
        egui::Color32::from_rgb(65, 185, 95),
    );
    painter.rect_filled(
        egui::Rect::from_min_max(egui::pos2(track.min.x, y_opt_hi), track.max),
        2.0,
        egui::Color32::from_rgb(225, 155, 50),
    );

    if let Some(z) = dist {
        let my = y_for(z);
        painter.rect_filled(
            egui::Rect::from_min_max(
                egui::pos2(track.min.x - 4.0, my - 2.5),
                egui::pos2(track.max.x + 4.0, my + 2.5),
            ),
            2.0,
            egui::Color32::WHITE,
        );
        let status = if z < opt_lo {
            s.t("Too close", "Troppo vicino")
        } else if z <= opt_hi {
            s.t("Good", "Giusta")
        } else {
            s.t("Too far", "Troppo lontano")
        };
        painter.text(
            egui::pos2(track.max.x + 4.0, track.min.y - 10.0),
            egui::Align2::RIGHT_BOTTOM,
            format!("{z:.0}mm {status}"),
            egui::FontId::proportional(11.0),
            egui::Color32::WHITE,
        );
    } else {
        painter.text(
            egui::pos2(track.max.x + 4.0, track.min.y - 10.0),
            egui::Align2::RIGHT_BOTTOM,
            s.t("No target", "Nessun oggetto"),
            egui::FontId::proportional(11.0),
            egui::Color32::from_gray(180),
        );
    }
}

fn draw_countdown_overlay(ui: &mut egui::Ui, s: &mut State, canvas_rect: egui::Rect) {
    if !s.scan.countdown_active {
        return;
    }
    let card = egui::Rect::from_center_size(canvas_rect.center(), egui::vec2(170.0, 108.0));
    let resp = ui.interact(card, ui.scope_id().with("scan-countdown-card"), egui::Sense::click());
    let painter = ui.painter();
    let bg = if resp.hovered() {
        egui::Color32::from_rgba_unmultiplied(210, 50, 45, 235)
    } else {
        egui::Color32::from_rgba_unmultiplied(185, 45, 40, 220)
    };
    painter.rect_filled(card, 12.0, bg);
    painter.rect_stroke(card, 12.0, egui::Stroke::new(1.5, egui::Color32::WHITE), egui::StrokeKind::Inside);
    let secs = s.scan.countdown_left.ceil().max(1.0) as u32;
    painter.text(
        card.center() - egui::vec2(0.0, 12.0),
        egui::Align2::CENTER_CENTER,
        format!("{secs}"),
        egui::FontId::proportional(44.0),
        egui::Color32::WHITE,
    );
    painter.text(
        card.center() + egui::vec2(0.0, 30.0),
        egui::Align2::CENTER_CENTER,
        tr("Click to cancel"),
        egui::FontId::proportional(12.0),
        egui::Color32::from_gray(240),
    );
    if resp.clicked() {
        s.scan.countdown_active = false;
        s.scan.countdown_last = None;
    }
}

fn begin_scan_or_countdown(s: &mut State) {
    let mode = s.scan.live_update.as_ref().map_or(Mode::Preview, |u| u.mode);
    if mode == Mode::Preview && s.settings.values.countdown_secs > 0 {
        s.scan.countdown_active = true;
        s.scan.countdown_left = s.settings.values.countdown_secs as f32;
        s.scan.countdown_last = Some(Instant::now());
    } else if let Some(live) = &s.scan.live {
        live.record();
    }
}

pub fn viewport(ui: &mut egui::Ui, s: &mut State, _tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let (badge, badge_color, detail) = hud_badge(s);

    let avail = ui.available_size();
    let canvas_size = egui::vec2(avail.x.max(64.0), avail.y.max(120.0));
    let canvas_rect = if let Some(view) = &mut s.scan.live_view {
        let dims = [(canvas_size.x as usize).clamp(64, 1600), (canvas_size.y as usize).clamp(64, 1000)];
        let response = ui.allocate_response(canvas_size, egui::Sense::click_and_drag());
        if response.double_clicked() {
            view.camera = front_camera(&view.mesh.positions);
            view.user_orbited = false;
            view.dirty = true;
        }
        if response.dragged() {
            let d = response.drag_delta();
            if ui.input(|i| i.modifiers.shift) || !response.dragged_by(egui::PointerButton::Primary) {
                view.camera.pan(d.x, d.y);
            } else {
                view.camera.orbit(d.x, d.y);
            }
            view.user_orbited = true;
            view.dirty = true;
        }
        if response.hovered() {
            let zoom = ui.input(|i| i.smooth_scroll_delta.y);
            if zoom != 0.0 {
                view.camera.zoom((-zoom * 0.001).exp());
                view.user_orbited = true;
                view.dirty = true;
            }
        }
        if view.dirty || dims != view.size || view.texture.is_none() {
            let colors = Palette {
                bg: Theme::of(ui).canvas,
                point: egui::Color32::from_rgb(240, 151, 77),
                mesh: ui.visuals().text_color(),
            };
            let opts = RenderOptions {
                point_size: if view.was_preview { 3 } else { 4 },
                spheres: true,
                ..RenderOptions::default()
            };
            let img = render_with(&view.mesh, &view.camera, dims[0], dims[1], &colors, &opts);
            if let Some(texture) = &mut view.texture {
                texture.set(img, egui::TextureOptions::LINEAR);
            } else {
                view.texture = Some(ui.ctx().load_texture("live-scan-cloud", img, egui::TextureOptions::LINEAR));
            }
            view.size = dims;
            view.dirty = false;
        }
        if let Some(texture) = &view.texture {
            ui.painter().image(texture.id(), response.rect, egui::Rect::from_min_max(
                egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0),
            ), egui::Color32::WHITE);
        }
        response.rect
    } else {
        let (rect, _) = ui.allocate_exact_size(canvas_size, egui::Sense::hover());
        let t = Theme::of(ui);
        ui.painter().rect_filled(rect, 0.0, t.canvas);
        let text = if s.scan.live.is_some() {
            s.t("Opening the cameras...", "Apertura delle fotocamere...")
        } else {
            missing_requirement(s).unwrap_or(s.t("The preview is stopped.", "L'anteprima e' ferma."))
        };
        ui.painter().text(rect.center(), egui::Align2::CENTER_CENTER, text, egui::FontId::proportional(17.0), t.weak);
        rect
    };

    if s.scan.live.is_some() {
        let t = Theme::of(ui);
        let anchor = canvas_rect.center_top() + egui::vec2(0.0, 26.0);
        let text = format!("{badge}   {detail}");
        let galley = ui.painter().layout_no_wrap(text, egui::FontId::proportional(14.0), t.text);
        let plate = egui::Rect::from_center_size(anchor, galley.size() + egui::vec2(40.0, 14.0));
        ui.painter().rect_filled(plate, 8.0, t.panel);
        ui.painter().circle_filled(plate.left_center() + egui::vec2(15.0, 0.0), 4.5, badge_color);
        ui.painter().galley(plate.min + egui::vec2(28.0, 7.0), galley, t.text);
    }
    draw_camera_pip(ui, s, canvas_rect);
    draw_distance_gauge(ui, s, canvas_rect);
    draw_countdown_overlay(ui, s, canvas_rect);

    if let Some(u) = &s.scan.live_update {
        if u.mode == Mode::Recording && u.tracking == TrackingStatus::Lost {
            let painter = ui.painter();
            painter.rect_stroke(
                canvas_rect,
                4.0,
                egui::Stroke::new(3.0, egui::Color32::from_rgb(235, 65, 55)),
                egui::StrokeKind::Inside,
            );
            let banner = egui::Rect::from_center_size(
                egui::pos2(canvas_rect.center().x, canvas_rect.min.y + 66.0),
                egui::vec2((canvas_rect.width() * 0.65).clamp(240.0, 420.0), 28.0),
            );
            painter.rect_filled(banner, 6.0, egui::Color32::from_rgba_unmultiplied(195, 45, 40, 225));
            painter.text(
                banner.center(),
                egui::Align2::CENTER_CENTER,
                tr("TRACKING LOST - point slowly back at scanned surface"),
                egui::FontId::proportional(13.0),
                egui::Color32::WHITE,
            );
        }
    }

    let mode = s.scan.live_update.as_ref().map_or(Mode::Preview, |u| u.mode);
    let can_record = s.scan.live_update.as_ref().is_some_and(|u| u.ready && u.camera_error.is_none());
    let can_save = s.scan.live_update.as_ref().is_some_and(|u| u.report.tracked >= 2);
    let mut act_start = false;
    let mut act_start_now = false;
    let mut act_cancel_cd = false;
    let mut act_pause = false;
    let mut act_complete = false;
    let mut act_save_copy = false;
    let mut act_discard = false;
    let mut act_preview = false;
    let mut act_platform = None;
    let platform = s.scan.live_update.as_ref().map_or(PlatformState::Off, |u| u.platform);
    let table = s.scan.mode == ScanMode::Table;

    let (big, small) = (egui::vec2(190.0, 46.0), egui::vec2(130.0, 46.0));
    let live = s.scan.live.is_some();
    let width = match mode {
        _ if !live => 190.0,
        Mode::Preview if s.scan.countdown_active => 330.0,
        Mode::Preview if table => 450.0,
        Mode::Preview => 190.0,
        Mode::Recording => 470.0,
        Mode::Paused => 740.0,
        _ => 0.0,
    };
    let bar = egui::Rect::from_center_size(canvas_rect.center_bottom() - egui::vec2(0.0, 42.0), egui::vec2(width, 48.0));
    ui.scope_builder(egui::UiBuilder::new().max_rect(bar).layout(egui::Layout::left_to_right(egui::Align::Center)), |ui| {
        ui.spacing_mut().item_spacing.x = 10.0;
        match mode {
            _ if !live => {
                act_preview = theme::primary(ui, s.t("Start preview", "Avvia anteprima"), big, missing_requirement(s).is_none() && !s.scan.busy).clicked();
            }
            Mode::Preview if s.scan.countdown_active => {
                act_start_now = theme::primary(ui, s.t("Start now", "Inizia subito"), big, true).clicked();
                act_cancel_cd = theme::secondary(ui, s.t("Cancel", "Annulla"), small, true).clicked();
            }
            Mode::Preview if table => {
                let wide = egui::vec2(250.0, 46.0);
                match platform {
                    PlatformState::Off => {
                        if theme::primary(ui, s.t("Recognize turntable", "Riconosci il piatto"), wide, can_record).clicked() {
                            act_platform = Some(true);
                        }
                        act_start = theme::secondary(ui, s.t("Scan all", "Scansiona tutto"), big, can_record).clicked();
                    }
                    PlatformState::Searching(done) => {
                        let text = format!("{} {:.0}%", s.t("Looking...", "Ricerca..."), done * 100.0);
                        if theme::secondary(ui, &text, wide, true).clicked() {
                            act_platform = Some(false);
                        }
                        theme::primary(ui, s.t("Scan", "Scansiona"), big, false);
                    }
                    PlatformState::Ready(_) => {
                        if theme::secondary(ui, s.t("Recognize again", "Riconosci di nuovo"), wide, true).clicked() {
                            act_platform = Some(true);
                        }
                        act_start = theme::primary(ui, s.t("Scan", "Scansiona"), big, can_record).clicked();
                    }
                }
            }
            Mode::Preview => act_start = theme::primary(ui, s.t("Scan", "Scansiona"), big, can_record).clicked(),
            Mode::Recording => {
                act_pause = theme::secondary(ui, s.t("Pause", "Pausa"), small, true).clicked();
                act_complete = theme::primary(ui, s.t("Finish", "Termina"), big, can_save).clicked();
                act_discard = theme::secondary(ui, s.t("Start over", "Ricomincia"), small, true).clicked();
            }
            Mode::Paused => {
                act_start = theme::secondary(ui, s.t("Continue", "Continua"), small, can_record).clicked();
                act_complete = theme::primary(ui, s.t("Finish", "Termina"), big, can_save).clicked();
                act_save_copy = theme::secondary(ui, s.t("Save a copy", "Salva copia"), small, can_save).clicked();
                act_discard = theme::secondary(ui, s.t("Start over", "Ricomincia"), small, true).clicked();
            }
            _ => {}
        }
    });
    if act_preview {
        start_preview(s, ctx);
    }
    if let (Some(find), Some(live)) = (act_platform, &s.scan.live) {
        if find { live.find_platform() } else { live.clear_platform() };
    }

    if act_start {
        begin_scan_or_countdown(s);
    }
    if act_start_now {
        s.scan.countdown_active = false;
        s.scan.countdown_last = None;
        if let Some(live) = &s.scan.live {
            live.record();
        }
    }
    if act_cancel_cd {
        s.scan.countdown_active = false;
        s.scan.countdown_last = None;
    }
    if act_pause {
        if let Some(live) = &s.scan.live {
            live.pause();
        }
    }
    if act_complete {
        let dest = resolve_scan_output(&s.scan.output, &s.settings.values.saved_dir);
        if let Some(live) = &s.scan.live {
            live.save(dest);
        }
    }
    if act_save_copy {
        let dest = resolve_scan_output(&s.scan.output, &s.settings.values.saved_dir);
        if let Some(live) = &s.scan.live {
            live.save_copy(dest);
        }
    }
    if act_discard {
        s.scan.countdown_active = false;
        s.scan.restart = true;
        if let Some(live) = &s.scan.live {
            live.cancel();
        }
    }
}

pub fn toggle_recording(s: &mut State) {
    if s.scan.countdown_active {
        s.scan.countdown_active = false;
        s.scan.countdown_last = None;
        if let Some(live) = &s.scan.live {
            live.record();
        }
        return;
    }
    let mode = s.scan.live_update.as_ref().map_or(Mode::Preview, |u| u.mode);
    match mode {
        Mode::Recording => {
            if let Some(live) = &s.scan.live {
                live.pause();
            }
        }
        Mode::Preview | Mode::Paused => begin_scan_or_countdown(s),
        _ => {}
    }
}

/// What still has to be set up before a preview can open, if anything.
pub fn missing_requirement(s: &State) -> Option<&'static str> {
    if s.device.report.is_none() {
        Some(s.t("No scanner found. Plug it in, then press the connection button above.",
            "Nessuno scanner trovato. Collegalo, poi premi il pulsante di connessione in alto."))
    } else if s.calib.device_path.trim().is_empty() {
        Some(s.t("Import the calibration file of this scanner from the Device menu.",
            "Importa il file di calibrazione dello scanner dal menu Dispositivo."))
    } else {
        None
    }
}

/// Opens the live preview with the options of the Adjust panel.
pub fn start_preview(s: &mut State, ctx: &egui::Context) {
    if s.scan.live.is_some() || s.scan.busy || s.capture.busy || s.device.busy || missing_requirement(s).is_some() {
        return;
    }
    s.scan.busy = true;
    s.scan.status.clear();
    s.scan.live = Some(LiveScan::start(args_from_state(s), s.capture.level));
    ctx.request_repaint();
}

/// True while recorded frames would be lost by leaving the scan.
pub fn has_unsaved_frames(s: &State) -> bool {
    s.scan.live.is_some() && s.scan.live_update.as_ref().is_some_and(|u| u.report.tracked > 0)
}

/// Switches between handheld, turntable and editing work.
pub fn enter_mode(s: &mut State, mode: WorkMode, ctx: &egui::Context) {
    if s.mode == mode {
        return;
    }
    if has_unsaved_frames(s) {
        s.status = s.t("Finish the scan or start over before leaving it.", "Termina o ricomincia la scansione prima di uscire.").into();
        return;
    }
    s.mode = mode;
    if mode == WorkMode::Edit {
        s.scan.restart = false;
        if let Some(live) = &s.scan.live {
            live.cancel();
        }
        s.set_panel(Panel::Process);
        return;
    }
    s.scan.mode = if mode == WorkMode::Table { ScanMode::Table } else { ScanMode::Easy };
    s.set_panel(Panel::Adjust);
    match &s.scan.live {
        Some(live) => {
            s.scan.restart = true;
            live.cancel();
        }
        None => start_preview(s, ctx),
    }
}

/// The Adjust panel: camera and capture options for the current scan mode.
pub fn adjust_ui(ui: &mut egui::Ui, s: &mut State) {
    let mode = s.scan.live_update.as_ref().filter(|_| s.scan.live.is_some()).map_or(Mode::Preview, |u| u.mode);
    let mut level = s.capture.level;
    if theme::stepper(ui, s.t("Brightness", "Luminosita'"), &mut level, 1..=9) {
        s.scan.auto_brightness = false;
        s.capture.level = level;
        s.settings.values.brightness = level;
        s.settings.values.touch();
        if let Some(live) = &s.scan.live {
            let _ = live.set_brightness(level);
        }
    }
    let mut sensitivity = s.settings.values.sensitivity;
    if theme::stepper(ui, s.t("Sensitivity", "Sensibilita'"), &mut sensitivity, 1..=9) {
        s.settings.values.sensitivity = sensitivity;
        s.settings.values.touch();
        if let Some(live) = &s.scan.live {
            live.set_sensitivity(sensitivity);
        }
    }
    theme::note(ui, s.t("Raise it for dark surfaces, lower it if noise appears.", "Aumentala per superfici scure, riducila se compare rumore."));
    let label = s.t("Avoid clipping automatically", "Evita la saturazione in automatico");
    ui.checkbox(&mut s.scan.auto_brightness, label);
    ui.add_space(6.0);

    let mut reopen = false;
    ui.add_enabled_ui(mode == Mode::Preview && !s.scan.countdown_active, |ui| {
        ui.label(s.t("Detail", "Dettaglio"));
        let quality = [(false, s.t("Standard", "Standard")), (true, s.t("Fine", "Fine"))];
        reopen |= theme::segmented(ui, &mut s.scan.fine, &quality);
        theme::note(ui, s.t("Fine decodes weaker areas and halves the point spacing, at a lower frame rate.",
            "Fine decodifica le zone piu' deboli e dimezza la distanza tra i punti, a frequenza ridotta."));
        ui.add_space(4.0);

        ui.label(s.t("Working range (mm)", "Distanza di lavoro (mm)"));
        ui.horizontal(|ui| {
            let v = &mut s.settings.values;
            let near = ui.add(egui::DragValue::new(&mut v.scan_near_mm).range(100.0..=600.0).speed(2.0).fixed_decimals(0));
            ui.label("-");
            let far = ui.add(egui::DragValue::new(&mut v.scan_far_mm).range(150.0..=1000.0).speed(2.0).fixed_decimals(0));
            if near.changed() || far.changed() {
                v.scan_far_mm = v.scan_far_mm.max(v.scan_near_mm + 20.0);
                v.touch();
            }
            reopen |= near.drag_stopped() || far.drag_stopped() || near.lost_focus() && !near.dragged() || far.lost_focus() && !far.dragged();
        });
        if s.scan.mode == ScanMode::Table {
            ui.horizontal(|ui| {
                ui.label(s.t("Frame limit", "Limite fotogrammi"));
                if ui.add(egui::DragValue::new(&mut s.settings.values.scan_frame_limit).range(1..=800)).changed() {
                    s.settings.values.touch();
                }
            });
        }
        ui.add_space(4.0);
        let label = s.t("Record color (camera B)", "Registra il colore (camera B)");
        if ui.checkbox(&mut s.scan.color, label).changed() {
            s.scan.texture &= s.scan.color;
            reopen = true;
        }
        let label = s.t("Follow surface texture", "Segui la texture della superficie");
        let help = s.t("Uses prints and drawings to keep flat or round objects aligned. Needs the color camera.",
            "Usa stampe e disegni per mantenere allineati oggetti piatti o rotondi. Richiede la camera a colori.");
        if ui.checkbox(&mut s.scan.texture, label).on_hover_text(help).changed() {
            s.scan.color |= s.scan.texture;
            s.settings.values.slam_mode = u32::from(s.scan.texture);
            s.settings.values.touch();
            reopen = true;
        }
        let label = s.t("Steadier stitching", "Unione piu' stabile");
        let help = s.t("Aligns every frame at double resolution, at a lower frame rate.", "Allinea ogni fotogramma a risoluzione doppia, a frequenza ridotta.");
        if ui.checkbox(&mut s.settings.values.stitching_enhancement, label).on_hover_text(help).changed() {
            s.settings.values.touch();
            reopen = true;
        }
        if s.scan.mode == ScanMode::Easy {
            let label = s.t("Ignore the background", "Ignora lo sfondo");
            let help = s.t("Keeps only the object in front. Turn it on when the scanner stands still and you turn the object.",
                "Tiene solo l'oggetto in primo piano. Attivalo quando lo scanner sta fermo e fai ruotare l'oggetto.");
            if ui.checkbox(&mut s.settings.values.ignore_background, label).on_hover_text(help).changed() {
                s.settings.values.touch();
                reopen = true;
            }
            let mut long = s.settings.values.extended_frame_limit > 0;
            let label = s.t("Long scan (up to 5000 frames)", "Scansione lunga (fino a 5000 fotogrammi)");
            if ui.checkbox(&mut long, label).changed() {
                s.settings.values.extended_frame_limit = u32::from(long);
                s.settings.values.touch();
                reopen = true;
            }
        }
    });
    if reopen {
        if let Some(live) = &s.scan.live {
            s.scan.restart = true;
            live.cancel();
        }
    }
    let label = s.t("Show distance gauge", "Mostra indicatore di distanza");
    ui.checkbox(&mut s.scan.distance_guide, label);

    if s.scan.mode == ScanMode::Table {
        ui.add_space(4.0);
        if ui.button(s.t("Turntable controls...", "Controlli piatto rotante...")).clicked() {
            s.modal = Some(Modal::Turntable);
        }
    }
    if s.scan.live.is_none() {
        if let Some(text) = missing_requirement(s) {
            theme::note(ui, text);
            if ui.button(s.t("Scanner settings...", "Impostazioni scanner...")).clicked() {
                s.modal = Some(Modal::Settings(SettingsPage::Scanner));
            }
        }
    }
    if let Some(u) = s.scan.live_update.as_ref().filter(|_| s.scan.live.is_some()) {
        if u.overexposed_ratio > 0.05 {
            let t = Theme::of(ui);
            ui.label(egui::RichText::new(s.t("Red areas are overexposed: lower the brightness.",
                "Le zone rosse sono sovraesposte: abbassa la luminosita'.")).color(t.bad));
        }
        if let Some(e) = u.camera_error.as_deref().or(u.save_error.as_deref()) {
            super::status(ui, e);
        }
    }
    super::status(ui, &s.scan.status);
}

/// One-line instructions for the current scanning state.
pub fn hint(s: &State) -> &'static str {
    if s.scan.live.is_none() {
        return s.t("Connect the scanner and import its calibration to begin.", "Collega lo scanner e importa la calibrazione per iniziare.");
    }
    match s.scan.live_update.as_ref().map_or(Mode::Preview, |u| u.mode) {
        Mode::Preview if s.scan.mode == ScanMode::Table => match s.scan.live_update.as_ref().map_or(PlatformState::Off, |u| u.platform) {
            PlatformState::Ready(_) => s.t("Turntable recognized. Put the object in the middle, then press Scan.",
                "Piatto riconosciuto. Metti l'oggetto al centro, poi premi Scansiona."),
            PlatformState::Searching(_) => s.t("Keep the scanner still and the turntable empty.",
                "Tieni fermo lo scanner e lascia vuoto il piatto."),
            PlatformState::Off => s.t("Aim the scanner at the empty turntable from its tripod, then let it be recognized. Only what stands on it will be scanned.",
                "Dal treppiede inquadra il piatto vuoto e fallo riconoscere. Verra' acquisito solo cio' che vi sta sopra."),
        },
        Mode::Preview => s.t("Aim at the object and keep the gauge in the green band, then press Scan.",
            "Inquadra l'oggetto e tieni l'indicatore nella fascia verde, poi premi Scansiona."),
        Mode::Recording => s.t("Move slowly and keep part of the scanned surface in view.",
            "Muoviti lentamente mantenendo inquadrata parte della superficie gia' acquisita."),
        Mode::Paused => s.t("Orbit to look for missing areas, then continue or finish.",
            "Ruota la vista per cercare zone mancanti, poi continua o termina."),
        _ => s.t("Saving the scan...", "Salvataggio della scansione..."),
    }
}

fn args_from_state(s: &State) -> reconstruct::Args {
    let mut range = DEFAULT_RANGE;
    let near = s.settings.values.scan_near_mm;
    let far = s.settings.values.scan_far_mm;
    if near.is_finite() && far.is_finite() && far > near + 10.0 {
        range.near = near;
        range.far = far;
    }
    reconstruct::Args {
        calibration: PathBuf::from(s.calib.device_path.trim()),
        output: resolve_scan_output(&s.scan.output, &s.settings.values.saved_dir),
        voxel: s.settings.values.tsdf_resolution.max(0.1) * if s.scan.fine { 0.5 } else { 1.0 },
        range,
        color: s.scan.color,
        options: reconstruct::Options {
            fine: s.scan.fine,
            sensitivity: s.settings.values.sensitivity,
            stitching: s.settings.values.stitching_enhancement,
            texture: s.scan.texture && s.scan.color,
            frame_limit: match s.scan.mode {
                ScanMode::Table => s.settings.values.scan_frame_limit as usize,
                ScanMode::Easy if s.settings.values.extended_frame_limit > 0 => reconstruct::EXTENDED_FRAME_LIMIT,
                ScanMode::Easy => reconstruct::DEFAULT_FRAME_LIMIT,
            },
            platform: None,
            foreground: s.scan.mode == ScanMode::Table || s.settings.values.ignore_background,
        },
    }
}

/// Burst capture, replay of saved frames and raw pair capture.
pub fn frame_tools_ui(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let idle = !s.scan.busy && !s.capture.busy && !s.device.busy;
    let calibrated = !s.calib.device_path.trim().is_empty();
    ui.add_enabled_ui(idle, |ui| {
        {
            ui.collapsing(tr("Burst scan"), |ui| {
                ui.horizontal(|ui| {
                    ui.label(tr("Frames"));
                    ui.add(egui::DragValue::new(&mut s.scan.frames).range(2..=256));
                });
                output_edit(ui, &mut s.scan.output, tx, ctx);
                let ready = calibrated && !s.scan.busy;
                if ui.add_enabled(ready, egui::Button::new(tr("Capture burst"))).clicked() {
                    let args = args_from_state(s);
                    let (frames, level) = (s.scan.frames, s.capture.level);
                    s.scan.busy = true;
                    s.scan.status = say("Capturing and reconstructing {} frames...", &[&frames]);
                    worker::spawn(tx.clone(), ctx.clone(), move || {
                        let result = reconstruct::capture(&args, frames, level);
                        WorkerMsg::Scan(args.output, result)
                    });
                }
            });
            ui.collapsing(tr("Reconstruct saved frames"), |ui| {
                ui.label(tr("Camera-A PGM or PFM paths, one per line in capture order"));
                ui.add(egui::TextEdit::multiline(&mut s.scan.replay_paths).desired_rows(4).code_editor());
                if s.scan.color {
                    ui.label(tr("Camera-B images must sit beside their paired frames as *_B.ppm."));
                }
                output_edit(ui, &mut s.scan.output, tx, ctx);
                let paths = s.scan.replay_paths.lines().map(str::trim).filter(|line| !line.is_empty());
                let ready = calibrated && paths.clone().count() >= 2 && !s.scan.busy;
                if ui.add_enabled(ready, egui::Button::new(tr("Reconstruct"))).clicked() {
                    let paths: Vec<_> = paths.map(PathBuf::from).collect();
                    let args = args_from_state(s);
                    s.scan.busy = true;
                    s.scan.status = say("Reconstructing {} saved frames...", &[&paths.len()]);
                    worker::spawn(tx.clone(), ctx.clone(), move || {
                        let result = reconstruct::replay(&args, &paths);
                        WorkerMsg::Scan(args.output, result)
                    });
                }
            });
            ui.collapsing(tr("Capture raw image pairs"), |ui| super::capture::body(ui, s, tx, ctx));
        }
    });
    super::status(ui, &s.scan.status);
    if let Some(path) = s.scan.saved.clone() {
        if ui.add_enabled(!s.view.busy, egui::Button::new(tr("Open last scan"))).clicked() {
            super::view3d::load(s, tx, ctx, path);
        }
    }
}

fn output_edit(ui: &mut egui::Ui, output: &mut String, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    ui.horizontal(|ui| {
        ui.label(tr("File"));
        let w = (ui.available_width() - 74.0).max(80.0);
        ui.add(egui::TextEdit::singleline(output).desired_width(w).hint_text(tr("Auto: ~/Volpe_Scans/scan_<timestamp>.ply")));
        if ui.button("...").clicked() {
            dialog::pick(DialogTarget::ScanOutput, DialogKind::SaveFile, tr("Scan Output PLY"), tx, ctx);
        }
    });
}

/// Course chosen for a two-axis turntable.
fn course(s: &State) -> Result<Course, String> {
    match s.scan.table_course {
        0 => Ok(Course::rings()),
        1 => Ok(Course::arcs()),
        _ => Course::parse(s.t("Custom", "Personalizzato"), &s.settings.values.turntable_course),
    }.map(|mut c| {
        (c.rotation_dps, c.tilt_dps) = (s.scan.turntable_vel_dps, s.scan.turntable_vel_dps);
        c
    })
}

/// Starts the turntable when recording starts and stops it when recording stops.
fn follow_with_table(s: &mut State, mode: Mode) {
    let before = s.scan.live_update.as_ref().map_or(Mode::Preview, |u| u.mode);
    if before == mode || s.scan.mode != ScanMode::Table || !s.scan.table_follows || !s.scan.table_ready {
        return;
    }
    let Some(link) = &s.scan.table else { return };
    if mode == Mode::Recording {
        let job = match link.kind {
            Kind::Simple => Ok(Job::Turn { degrees: 360.0, dps: s.scan.turntable_vel_dps, step: s.scan.turntable_step_deg }),
            Kind::TwoAxis => course(s).map(Job::Run),
        };
        match job {
            Ok(job) => link.send(job),
            Err(e) => s.scan.status = e,
        }
    } else if before == Mode::Recording {
        link.stop();
    }
}

/// Takes in news from the turntable connection.
pub fn table_report(s: &mut State, report: Report) {
    s.scan.table_moving = matches!(report, Report::Busy(_));
    s.scan.turntable_status = match report {
        Report::Connected => {
            s.scan.table_ready = true;
            s.t("Turntable connected", "Piatto collegato").into()
        }
        Report::Busy(text) => format!("{} {text}", s.t("Moving:", "In movimento:")),
        Report::Done(text) => format!("{} {text}", s.t("Done:", "Fatto:")),
        Report::Failed(text) => text,
        Report::Closed(text) => {
            s.scan.table = None;
            s.scan.table_ready = false;
            text
        }
    };
}

/// Turntable connection, motion, courses and accessories.
pub fn turntable_ui(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let t = Theme::of(ui);
    if s.scan.table.is_some() {
        ui.horizontal(|ui| {
            let (color, text) = if s.scan.table_ready {
                (t.ok, s.t("Turntable connected", "Piatto collegato"))
            } else {
                (t.warn, s.t("Connecting...", "Collegamento in corso..."))
            };
            ui.label(egui::RichText::new(text).color(color).font(theme::strong(16.0)));
            if ui.button(s.t("Disconnect", "Scollega")).clicked() {
                s.scan.table = None;
                s.scan.table_ready = false;
                s.scan.turntable_status.clear();
            }
        });
        if s.scan.table_ready {
            motion_ui(ui, s);
        }
    } else {
        connect_ui(ui, s, tx, ctx);
    }
    super::status(ui, &s.scan.turntable_status);
    ui.separator();
    theme::title(ui, s.t("Ring light", "Luce ad anello"));
    let port = s.scan.turntable_port.trim().to_owned();
    ui.add_enabled_ui(!port.is_empty() && !s.scan.turntable_busy && s.scan.table.is_none(), |ui| {
        ui.horizontal(|ui| {
            for (label, action) in [
                (s.t("On", "Accesa"), 0), (s.t("Off", "Spenta"), 1), (s.t("Dimmer", "Meno luce"), 2), (s.t("Brighter", "Piu' luce"), 3),
            ] {
                if ui.button(label).clicked() {
                    let port = port.clone();
                    spawn_turntable(s, tx, ctx, move || {
                        let link = SerialTransport::open(std::path::Path::new(&port), 115_200).map_err(|e| e.to_string())?;
                        let mut accessory = AccessoryController::new(link);
                        match action {
                            0 | 1 => accessory.set_gpio(1, action == 0),
                            2 => accessory.volume_down(),
                            _ => accessory.volume_up(),
                        }.map_err(|e| e.to_string())
                    });
                }
            }
        });
    });
    theme::note(ui, s.t("Works through the USB port entered above, while no turntable is connected.",
        "Funziona tramite la porta USB indicata sopra, quando nessun piatto e' collegato."));
}

fn connect_ui(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let mut open = None;
    let kinds = [(Kind::Simple, s.t("Rotation only", "Solo rotazione")), (Kind::TwoAxis, s.t("Rotation and tilt", "Rotazione e inclinazione"))];
    theme::segmented(ui, &mut s.scan.table_kind, &kinds);
    theme::title(ui, "USB");
    ui.horizontal(|ui| {
        let w = (ui.available_width() - 180.0).max(80.0);
        if ui.add(egui::TextEdit::singleline(&mut s.scan.turntable_port).desired_width(w).hint_text("/dev/ttyACM0")).changed() {
            s.settings.values.turntable_port = s.scan.turntable_port.clone();
            s.settings.values.touch();
        }
        if ui.button(s.t("Find", "Trova")).clicked() {
            match volpe_device::serial::discover() {
                Ok(ports) => match ports.first() {
                    Some(first) => s.scan.turntable_port = first.node.to_string_lossy().into_owned(),
                    None => s.scan.turntable_status = s.t("No USB serial device found.", "Nessun dispositivo seriale USB trovato.").into(),
                },
                Err(e) => s.scan.turntable_status = e.to_string(),
            }
        }
        if ui.add_enabled(!s.scan.turntable_port.trim().is_empty(), egui::Button::new(s.t("Connect", "Collega"))).clicked() {
            open = Some((Address::Serial(PathBuf::from(s.scan.turntable_port.trim())), s.scan.table_kind));
        }
    });
    theme::title(ui, "Bluetooth");
    ui.horizontal(|ui| {
        if ui.add_enabled(!s.scan.table_searching, egui::Button::new(s.t("Search devices", "Cerca dispositivi"))).clicked() {
            s.scan.table_searching = true;
            s.scan.turntable_status.clear();
            worker::spawn(tx.clone(), ctx.clone(), || {
                WorkerMsg::TablesFound(volpe_device::ble::scan(Duration::from_secs(5)).map_err(|e| e.to_string()))
            });
        }
        if s.scan.table_searching {
            ui.spinner();
        }
    });
    egui::ScrollArea::vertical().id_salt("ble-devices").max_height(150.0).show(ui, |ui| {
        for device in s.scan.table_found.clone() {
            ui.horizontal(|ui| {
                if ui.button(s.t("Connect", "Collega")).clicked() {
                    let kind = Kind::from_name(&device.name);
                    s.scan.table_kind = kind;
                    open = Some((Address::Bluetooth(device.address.clone()), kind));
                }
                ui.label(&device.name);
                let signal = device.rssi.map(|r| format!("{r} dBm")).unwrap_or_default();
                theme::note(ui, format!("{}  {signal}", device.address));
            });
        }
    });
    if let Some((address, kind)) = open {
        s.scan.turntable_status.clear();
        s.scan.table = Some(Link::open(address, kind, tx.clone(), ctx.clone()));
    }
}

fn motion_ui(ui: &mut egui::Ui, s: &mut State) {
    let kind = s.scan.table.as_ref().map_or(Kind::Simple, |l| l.kind);
    ui.horizontal(|ui| {
        ui.label(s.t("Speed", "Velocita'"));
        ui.add(egui::DragValue::new(&mut s.scan.turntable_vel_dps).range(1.0..=60.0).suffix(" deg/s"));
        if kind == Kind::Simple {
            ui.label(s.t("Pause every", "Pausa ogni"));
            ui.add(egui::DragValue::new(&mut s.scan.turntable_step_deg).range(0.0..=180.0).suffix(" deg"));
        }
    });
    let mut job = None;
    ui.horizontal_wrapped(|ui| {
        if ui.button(s.t("Full turn", "Giro completo")).clicked() {
            job = Some(Job::Turn { degrees: 360.0, dps: s.scan.turntable_vel_dps, step: s.scan.turntable_step_deg });
        }
        if kind == Kind::Simple && ui.button(s.t("One step", "Un passo")).clicked() {
            job = Some(Job::Turn { degrees: s.scan.turntable_step_deg.max(1.0), dps: s.scan.turntable_vel_dps, step: 0.0 });
        }
        if kind == Kind::TwoAxis {
            if ui.button(s.t("Level and center", "Azzera posizione")).clicked() {
                job = Some(Job::Home);
            }
            ui.add(egui::DragValue::new(&mut s.scan.table_tilt).range(-45.0..=45.0).suffix(" deg"));
            if ui.button(s.t("Tilt", "Inclina")).clicked() {
                job = Some(Job::Tilt(s.scan.table_tilt));
            }
        }
        if ui.button(s.t("Stop", "Ferma")).clicked() {
            if let Some(link) = &s.scan.table {
                link.stop();
            }
        }
    });
    if kind == Kind::TwoAxis {
        ui.label(s.t("Course", "Percorso"));
        let names = [(0, s.t("Rings", "Anelli")), (1, s.t("Arcs", "Archi")), (2, s.t("Custom", "Personalizzato"))];
        theme::segmented(ui, &mut s.scan.table_course, &names);
        if s.scan.table_course == 2 {
            if ui.add(egui::TextEdit::singleline(&mut s.settings.values.turntable_course).desired_width(f32::INFINITY)).changed() {
                s.settings.values.touch();
            }
            theme::note(ui, s.t("Stops as tilt,rotation separated by semicolons. Tilt from -45 to 45, rotation from -360 to 360.",
                "Tappe come inclinazione,rotazione separate da punto e virgola. Inclinazione da -45 a 45, rotazione da -360 a 360."));
        }
        match course(s) {
            Ok(course) => {
                if s.scan.table_course < 2 {
                    theme::note(ui, course.to_text());
                }
                if ui.button(s.t("Run the course", "Esegui il percorso")).clicked() {
                    job = Some(Job::Run(course));
                }
            }
            Err(e) => theme::note(ui, e),
        }
    }
    let label = s.t("Move while scanning", "Muovi durante la scansione");
    ui.checkbox(&mut s.scan.table_follows, label);
    if let (Some(job), Some(link)) = (job, &s.scan.table) {
        link.send(job);
    }
}

/// Presses the phone shutter at a fixed interval through the scanner bracket.
pub fn shutter_button(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let port = s.scan.turntable_port.trim().to_owned();
    let ready = !port.is_empty() && !s.scan.turntable_busy;
    if ui.add_enabled(ready, egui::Button::new(s.t("Take the photos", "Scatta le foto"))).clicked() {
        let (shots, interval) = (s.photos.shots, s.photos.interval);
        spawn_turntable(s, tx, ctx, move || {
            let link = SerialTransport::open(std::path::Path::new(&port), 115_200).map_err(|e| e.to_string())?;
            let mut accessory = AccessoryController::new(link);
            for i in 0..shots {
                if i > 0 {
                    std::thread::sleep(Duration::from_secs_f32(interval));
                }
                accessory.volume_up().map_err(|e| e.to_string())?;
            }
            Ok(format!("{shots} / {shots}"))
        });
    }
    if !ready {
        theme::note(ui, s.t("Enter the USB port of the bracket in Device > Turntable.", "Indica la porta USB della staffa in Dispositivo > Piatto rotante."));
    }
    super::status(ui, &s.scan.turntable_status);
}

fn spawn_turntable(
    s: &mut State,
    tx: &Sender<WorkerMsg>,
    ctx: &egui::Context,
    job: impl FnOnce() -> Result<String, String> + Send + 'static,
) {
    s.scan.turntable_busy = true;
    s.scan.turntable_status = tr("Communicating with controller...").into();
    worker::spawn(tx.clone(), ctx.clone(), move || WorkerMsg::TurntableStatus(job()));
}

#[cfg(test)]
mod tests {
    #[test]
    fn live_model_turns_with_the_scanner_and_hides_its_back() {
        let model = volpe_geom::cloud::PointCloud {
            points: vec![[0.0, 0.0, 290.0], [0.0, 0.0, 310.0]],
            normals: vec![[0.0, 0.0, -1.0], [0.0, 0.0, 1.0]],
            colors: vec![[200, 100, 50], [10, 20, 30]],
        };
        let front = super::seen_from(&model, &super::Pose::identity());
        assert_eq!((front.positions.len(), front.colors.unwrap()[0]), (1, [200, 100, 50]));
        // Half a turn around the object brings the other side to the front.
        let turn = super::Pose::from_rodrigues_trans([0.0, std::f64::consts::PI, 0.0], [0.0; 3]);
        let half = super::Pose { rot: turn.rot, trans: [0.0, 0.0, 600.0] };
        let back = super::seen_from(&model, &half);
        assert_eq!((back.positions.len(), back.colors.unwrap()[0]), (1, [10, 20, 30]));
        assert!((back.positions[0][1] - 290.0).abs() < 1e-3);
    }
}

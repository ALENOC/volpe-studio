//! Alignment work area: register a moving layer onto the fixed scene, either
//! pose-free (FPFH + RANSAC or 4PCS) or from hand-picked correspondences, then
//! apply the pose, merge the layers, clip with a plane or reorient the scene.

use std::path::PathBuf;
use std::sync::mpsc::Sender;

use eframe::egui;
use volpe_geom::linalg::V3;
use volpe_mesh::{split, tools};
use volpe_recon::{align, global};

use crate::lang::{say, tr};
use crate::dialog::{self, DialogKind, DialogTarget};
use crate::state::{AlignMethod, AlignReport, PickSide, State, WorkerMsg};
use crate::theme::{self, Theme};
use crate::worker;

fn num3(fields: &[String; 3]) -> Result<[f64; 3], String> {
    let mut out = [0.0; 3];
    for i in 0..3 {
        out[i] = fields[i].trim().parse::<f64>().map_err(|_| say("invalid number: {}", &[&format!("{:?}", fields[i])]))?;
    }
    Ok(out)
}

fn to_v3(p: [f32; 3]) -> V3 {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

/// Align panel: automatic registration of several objects, or matching by hand.
pub fn panel_ui(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let modes = [(false, s.t("Automatic", "Automatico")), (true, s.t("By points", "Per punti"))];
    ui.add_enabled_ui(!s.align.busy, |ui| {
        if theme::segmented(ui, &mut s.align.manual, &modes) {
            s.align.fixed_pts.clear();
            s.align.moving_pts.clear();
            s.align.status.clear();
            s.view.dirty = true;
            // With two objects there is only one possible partner.
            if let (true, [_, _], Some(i)) = (s.align.manual, &s.layers[..], s.active_layer) {
                s.stage_alignment_layer(1 - i);
                s.view.mini = Default::default();
            }
        }
        ui.add_space(4.0);
        ui.label(s.t("Reference (stays in place)", "Riferimento (resta fermo)"));
        let mut fixed = s.active_layer;
        layer_picker(ui, s, "align-reference", &mut fixed, None);
        if let Some(i) = fixed.filter(|_| fixed != s.active_layer) {
            s.select_layer(i);
        }
        if s.align.manual {
            ui.label(s.t("Object to align", "Oggetto da allineare"));
            let mut moving = s.align.moving_layer;
            layer_picker(ui, s, "align-moving", &mut moving, s.active_layer);
            if let Some(i) = moving.filter(|_| moving != s.align.moving_layer) {
                s.stage_alignment_layer(i);
                s.view.mini[1] = Default::default();
            }
            ui.add_space(4.0);
            ui.label(format!("{}: {} / {}", s.t("Marked points", "Punti segnati"), s.align.fixed_pts.len(), s.align.moving_pts.len()));
            if ui.button(s.t("Clear points", "Cancella punti")).clicked() {
                s.align.fixed_pts.clear();
                s.align.moving_pts.clear();
            }
            theme::note(ui, s.t("Mark at least three matching points, in the same order in both views.",
                "Segna almeno tre punti corrispondenti, nello stesso ordine nelle due viste."));
        } else {
            let others: Vec<_> = s.layers.iter().enumerate()
                .filter(|&(i, l)| Some(i) != s.active_layer && s.layer_visible(l)).map(|(_, l)| l.name.clone()).collect();
            ui.label(s.t("Objects that will move", "Oggetti che verranno spostati"));
            egui::Frame::new().fill(Theme::of(ui).well).corner_radius(7).inner_margin(8).show(ui, |ui| {
                ui.set_width(ui.available_width());
                if others.is_empty() {
                    theme::note(ui, s.t("Show at least two objects.", "Rendi visibili almeno due oggetti."));
                }
                for name in others {
                    ui.add(egui::Label::new(name).truncate());
                }
            });
        }
        ui.add_space(8.0);
        let label = s.t("Merge into one object", "Unisci in un solo oggetto");
        let ready = !s.mergeable().is_empty();
        if theme::secondary(ui, label, egui::vec2(ui.available_width(), 34.0), ready).clicked() {
            s.merge_visible();
            s.log(label);
            s.align.status = s.t("Merged. Use Process > Build surface to get a single surface.",
                "Uniti. Con Elabora > Crea superficie ottieni una superficie unica.").into();
        }
        ui.add_space(4.0);
        let size = egui::vec2(ui.available_width(), 34.0);
        if theme::secondary(ui, s.t("Merge from frames (best quality)", "Unisci dai fotogrammi (qualita' migliore)"), size, !super::frames::mergeable(s).is_empty()).clicked() {
            super::frames::merge(s, tx, ctx);
        }
        ui.add_space(4.0);
        if theme::secondary(ui, s.t("Fill only what the reference lacks", "Riempi solo cio' che manca al riferimento"), size, can_complete(s)).clicked() {
            complete(s, tx, ctx);
        }
        theme::note(ui, s.t("Align first, then merge the visible objects.", "Prima allinea, poi unisci gli oggetti visibili."));
    });
    super::status(ui, &s.align.status);
}

/// Whether the selected point cloud can take points of the other visible ones.
fn can_complete(s: &State) -> bool {
    let shown = s.mergeable();
    shown.len() >= 2 && shown.iter().all(|&i| s.layers[i].mesh.faces.is_empty())
}

/// Adds the missing areas of the selected object from the other visible ones.
fn complete(s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let (true, Some(main)) = (can_complete(s), s.active_layer) else { return };
    let target = s.layers[main].mesh.clone();
    let donors: Vec<_> = s.mergeable().into_iter().filter(|&i| i != main).map(|i| s.layers[i].mesh.clone()).collect();
    let revision = s.scene_rev;
    s.align.busy = true;
    s.align.status = s.t("Filling...", "Riempimento in corso...").into();
    worker::spawn(tx.clone(), ctx.clone(), move || {
        let mut mesh = target.as_ref().clone();
        let mut total = 0;
        for donor in donors {
            match volpe_cli::quality::complete(&mesh, &donor, &volpe_geom::pose::Pose::identity()) {
                Ok((next, added)) => (mesh, total) = (next, total + added),
                Err(e) => return WorkerMsg::Completed(revision, Err(e)),
            }
        }
        WorkerMsg::Completed(revision, Ok((mesh, total)))
    });
}

/// Shows a completed object and hides the ones that gave their points.
pub fn completed(s: &mut State, revision: u64, result: Result<(volpe_io::Mesh, usize), String>) {
    s.align.busy = false;
    s.align.status = match result {
        Ok(_) if revision != s.scene_rev => tr("The model changed while processing. Run the steps again.").into(),
        Ok((_, 0)) => s.t("Nothing was missing.", "Non mancava nulla.").into(),
        Ok((mesh, added)) => {
            let donors: Vec<usize> = s.mergeable().into_iter().filter(|&i| Some(i) != s.active_layer).collect();
            s.edit_scene(Some(mesh));
            donors.into_iter().for_each(|i| s.layers[i].visible = false);
            s.log(s.t("Fill missing areas", "Riempimento parti mancanti"));
            say("{} points added", &[&added])
        }
        Err(e) => crate::lang::any(&e).into_owned(),
    };
}

fn layer_picker(ui: &mut egui::Ui, s: &State, salt: &str, choice: &mut Option<usize>, skip: Option<usize>) {
    let name = choice.and_then(|i| s.layers.get(i)).map_or(s.t("Choose...", "Scegli..."), |l| l.name.as_str());
    egui::ComboBox::from_id_salt(salt).selected_text(name).width(ui.available_width()).truncate().show_ui(ui, |ui| {
        for (i, layer) in s.layers.iter().enumerate().filter(|&(i, _)| Some(i) != skip) {
            ui.selectable_value(choice, Some(i), &layer.name);
        }
    });
}

/// Whether the Align action can run with the current choices.
pub fn ready(s: &State) -> bool {
    !s.align.busy && s.scene.is_some() && if s.align.manual {
        s.align.moving_layer.is_some() && s.align.fixed_pts.len() >= 3 && s.align.fixed_pts.len() == s.align.moving_pts.len()
    } else {
        s.layers.iter().filter(|l| s.layer_visible(l)).count() >= 2
    }
}

/// Runs the Align action of the current mode.
pub fn start(s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    if !s.align.manual {
        run_batch(s, tx, ctx);
        return;
    }
    run_manual(s);
    if s.align.pose.is_some() {
        let rmse = s.align.rmse;
        apply_pose(s);
        s.align.status = format!("{} {rmse:.3} mm", s.t("Aligned, mean point error", "Allineato, errore medio dei punti"));
        s.log(s.t("Align by points", "Allineamento per punti"));
    }
}

/// Orient panel: three surface points define the new floor.
pub fn orient_ui(ui: &mut egui::Ui, s: &mut State) {
    theme::note(ui, s.t("Click three points on the face that should rest on the floor. They must not lie on one line.",
        "Fai clic su tre punti della faccia da appoggiare a terra. Non devono essere allineati."));
    ui.label(format!("{}: {}", s.t("Marked points", "Punti segnati"), s.align.fixed_pts.len()));
    ui.horizontal(|ui| {
        if ui.button(s.t("Undo point", "Togli punto")).clicked() {
            s.align.fixed_pts.pop();
        }
        if ui.button(s.t("Clear points", "Cancella punti")).clicked() {
            s.align.fixed_pts.clear();
        }
    });
    let mut up = s.align.reorient_target[2].trim().starts_with('-');
    if ui.checkbox(&mut up, s.t("Turn upside down", "Capovolgi")).changed() || s.align.reorient_target[2] == "0" {
        s.align.reorient_target = ["0".into(), "0".into(), if up { "-1" } else { "1" }.into()];
    }
    super::status(ui, &s.align.status);
}

/// Rests the marked face on the floor: its outward side ends up facing down.
pub fn apply_orientation(s: &mut State) {
    let up = !s.align.reorient_target[2].trim().starts_with('-');
    let face: Vec<V3> = s.align.fixed_pts.iter().map(|&p| to_v3(p)).collect();
    let Some(m) = s.scene.clone() else { return };
    match tools::reorient(&m, &face, [0.0, 0.0, if up { -1.0 } else { 1.0 }]) {
        Some(out) => {
            s.edit_moved(out);
            s.fit_layers();
            s.align.status.clear();
            s.log(s.t("Orient", "Orientamento"));
        }
        None => s.align.status = s.t("These points do not define a plane.", "Questi punti non definiscono un piano.").into(),
    }
}

pub fn ui(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    ui.label(tr("Register a moving layer onto the fixed scene. Load both, align, then apply or merge."));
    ui.add_space(6.0);

    ui.strong(tr("Moving layer"));
    let mut moving_layer = s.align.moving_layer;
    ui.add_enabled_ui(!s.align.busy && !s.align.moving_busy, |ui| {
        let name = moving_layer.and_then(|i| s.layers.get(i))
            .map_or(tr("Choose a project layer"), |l| l.name.as_str());
        egui::ComboBox::from_id_salt("align-project-layer").selected_text(name).show_ui(ui, |ui| {
            for (i, layer) in s.layers.iter().enumerate() {
                if Some(i) != s.active_layer {
                    ui.selectable_value(&mut moving_layer, Some(i), &layer.name);
                }
            }
        });
    });
    if let Some(i) = moving_layer.filter(|&i| Some(i) != s.align.moving_layer) {
        s.stage_alignment_layer(i);
    }
    ui.horizontal(|ui| {
        ui.add(egui::TextEdit::singleline(&mut s.align.moving_path).desired_width(150.0).hint_text("moving.ply / .obj / .stl"));
        if ui.button("...").clicked() {
            dialog::pick(DialogTarget::AlignMoving, DialogKind::OpenFile, tr("Select Moving Layer"), tx, ctx);
        }
        if ui.add_enabled(!s.align.moving_busy && !s.align.busy, egui::Button::new(tr("Load"))).clicked() {
            let p = s.align.moving_path.trim().to_string();
            if p.is_empty() {
                s.align.status = tr("Give a moving mesh path.").into();
            } else {
                s.align.moving_busy = true;
                s.align.status = tr("Loading moving layer...").into();
                let path = PathBuf::from(p);
                worker::spawn(tx.clone(), ctx.clone(), move || WorkerMsg::AlignMoving(volpe_cli::read_mesh(&path)));
            }
        }
    });
    if let Some(m) = &s.align.moving {
        ui.label(egui::RichText::new(say("{} vertices, {} faces", &[&m.positions.len(), &m.faces.len()])).weak().small());
    }
    if ui.checkbox(&mut s.align.show_moving, tr("Show moving layer in view")).changed() {
        s.view.dirty = true;
    }
    ui.add_space(8.0);
    ui.separator();

    ui.strong(tr("Auto alignment (pose-free)"));
    ui.horizontal(|ui| {
        ui.label(tr("Method"));
        egui::ComboBox::from_id_salt("volpe-align-method")
            .selected_text(s.align.method.label())
            .show_ui(ui, |ui| {
                for m in [AlignMethod::Fpfh, AlignMethod::Fourpcs] {
                    if ui.selectable_label(s.align.method == m, m.label()).clicked() {
                        s.align.method = m;
                    }
                }
            });
    });
    ui.horizontal(|ui| {
        ui.label(match s.align.method {
            AlignMethod::Fpfh => tr("Feature radius (mm)"),
            AlignMethod::Fourpcs => tr("Tolerance delta (mm)"),
        });
        ui.add(egui::TextEdit::singleline(&mut s.align.radius).desired_width(60.0));
        ui.checkbox(&mut s.align.refine, tr("ICP refine"));
    });
    let can_auto = s.scene.is_some() && s.align.moving.is_some() && !s.align.busy;
    ui.horizontal(|ui| {
        if ui.add_enabled(can_auto, egui::Button::new(tr("Align active pair"))).clicked() {
            run_auto(s, tx, ctx);
        }
        let visible_layers = s.layers.iter().filter(|l| s.layer_visible(l)).count();
        if ui.add_enabled(s.scene.is_some() && visible_layers >= 2 && !s.align.busy, egui::Button::new(tr("Batch align all visible"))).clicked() {
            run_batch(s, tx, ctx);
        }
    });
    if s.scene.is_none() || s.align.moving.is_none() {
        ui.label(egui::RichText::new(tr("Load the scene and a moving layer first.")).weak().small());
    }
    ui.add_space(8.0);
    ui.separator();

    ui.strong(tr("Manual alignment (picked points)"));
    ui.horizontal(|ui| {
        if ui.checkbox(&mut s.view.align_mode, tr("Pick")).changed() {
            if s.view.align_mode {
                s.view.select_mode = false;
                s.view.measure_mode = false;
                s.view.rotate_mode = false;
            }
        }
        ui.label(tr("Side"));
        egui::ComboBox::from_id_salt("volpe-align-side")
            .selected_text(s.align.pick_side.label())
            .show_ui(ui, |ui| {
                for side in [PickSide::Fixed, PickSide::Moving] {
                    if ui.selectable_label(s.align.pick_side == side, side.label()).clicked() {
                        s.align.pick_side = side;
                    }
                }
            });
    });
    ui.label(egui::RichText::new(say("Fixed: {}   Moving: {} (need 3+ matched pairs)", &[&s.align.fixed_pts.len(), &s.align.moving_pts.len()])).weak().small());
    ui.horizontal(|ui| {
        let can_manual = s.align.fixed_pts.len() >= 3 && s.align.fixed_pts.len() == s.align.moving_pts.len();
        if ui.add_enabled(can_manual, egui::Button::new(tr("Fit"))).clicked() {
            run_manual(s);
        }
        if ui.button(tr("Clear points")).clicked() {
            s.align.fixed_pts.clear();
            s.align.moving_pts.clear();
            s.view.dirty = true;
        }
    });
    ui.add_space(8.0);
    ui.separator();

    ui.strong(tr("Result"));
    match s.align.pose {
        Some(_) => {
            ui.label(say("RMSE {} mm   matches {}   inliers {}", &[&format!("{:.3}", s.align.rmse), &s.align.matches, &s.align.inliers]));
            ui.horizontal(|ui| {
                if ui.add_enabled(s.align.moving.is_some(), egui::Button::new(tr("Apply to moving"))).clicked() {
                    apply_pose(s);
                }
                if ui.add_enabled(s.can_merge_alignment(), egui::Button::new(tr("Merge layers")))
                    .on_disabled_hover_text(tr("Keep textured models on separate layers to preserve their atlases.")).clicked()
                {
                    merge_layers(s);
                }
                if ui.button(tr("Discard pose")).clicked() {
                    s.align.pose = None;
                    s.view.dirty = true;
                }
            });
        }
        None => {
            ui.label(egui::RichText::new(tr("No alignment computed yet.")).weak().small());
        }
    }
    ui.add_space(8.0);
    ui.separator();

    ui.strong(tr("Clip plane"));
    ui.horizontal(|ui| {
        ui.label(tr("Point"));
        for f in &mut s.align.clip_point {
            ui.add(egui::TextEdit::singleline(f).desired_width(50.0));
        }
    });
    ui.horizontal(|ui| {
        ui.label(tr("Normal"));
        for f in &mut s.align.clip_normal {
            ui.add(egui::TextEdit::singleline(f).desired_width(50.0));
        }
    });
    ui.horizontal(|ui| {
        ui.checkbox(&mut s.align.clip_positive, tr("Keep positive side"));
        ui.checkbox(&mut s.align.clip_moving, tr("Clip moving layer"));
    });
    let can_clip = if s.align.clip_moving { s.align.moving.is_some() } else { s.scene.is_some() };
    if ui.add_enabled(can_clip, egui::Button::new(tr("Clip"))).clicked() {
        clip(s);
    }
    ui.add_space(8.0);
    ui.separator();

    ui.strong(tr("Reorientate"));
    ui.label(egui::RichText::new(tr("Pick 3+ points on a face (Fixed side), set the target normal, then reorient the scene.")).weak().small());
    ui.horizontal(|ui| {
        ui.label(tr("Target normal"));
        for f in &mut s.align.reorient_target {
            ui.add(egui::TextEdit::singleline(f).desired_width(50.0));
        }
    });
    let can_reorient = s.scene.is_some() && s.align.fixed_pts.len() >= 3;
    if ui.add_enabled(can_reorient, egui::Button::new(tr("Reorient scene"))).clicked() {
        reorient(s);
    }

    super::status(ui, &s.align.status);
}

fn run_auto(s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let radius = match s.align.radius.trim().parse::<f32>() {
        Ok(r) if r > 0.0 => r,
        _ => {
            s.align.status = tr("Radius/delta must be a positive number.").into();
            return;
        }
    };
    let (Some(scene), Some(moving)) = (&s.scene, &s.align.moving) else {
        s.align.status = tr("Load the scene and a moving layer first.").into();
        return;
    };
    let src = tools::to_cloud(moving);
    let dst = tools::to_cloud(scene);
    let method = s.align.method;
    let refine = s.align.refine;
    let revision = s.scene_rev;
    s.align.busy = true;
    s.align.status = tr("Aligning...").into();
    worker::spawn(tx.clone(), ctx.clone(), move || {
        let res = match method {
            AlignMethod::Fpfh => {
                let p = global::GlobalParams { feature_radius: radius, refine, ..Default::default() };
                align::auto(&src, &dst, &p)
            }
            AlignMethod::Fourpcs => {
                let p = global::FourpcsParams { delta: radius, refine, ..Default::default() };
                global::fourpcs(&src, &dst, &p)
            }
        };
        WorkerMsg::Aligned(revision, match res {
            Some(r) => Ok(AlignReport { pose: r.pose, rmse: r.rmse, matches: r.matches, inliers: r.inliers }),
            None => Err(tr("Registration failed: too few matches or insufficient overlap.").into()),
        })
    });
}

/// Registers every other visible object onto the selected one.
pub fn run_batch(s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let Some(fixed) = s.active_layer else {
        s.status = s.t("Select the reference object first.", "Seleziona prima l'oggetto di riferimento.").into();
        return;
    };
    let target = s.layers[fixed].mesh.clone();
    let moving: Vec<_> = s.layers.iter().enumerate()
        .filter(|&(i, l)| i != fixed && s.layer_visible(l))
        .map(|(i, l)| (i, l.name.clone(), l.mesh.clone()))
        .collect();
    if moving.is_empty() || s.align.busy {
        return;
    }
    let failed = s.t("No reliable overlap found for", "Nessuna sovrapposizione affidabile per");
    let revision = s.scene_rev;
    s.align.busy = true;
    s.align.status = s.t("Aligning...", "Allineamento in corso...").into();
    worker::spawn(tx.clone(), ctx.clone(), move || {
        let target = tools::to_cloud(&target);
        let mut poses = Vec::new();
        let mut errors = Vec::new();
        for (index, name, mesh) in moving {
            let Some(found) = align::search(&tools::to_cloud(&mesh), &target) else {
                return WorkerMsg::BatchAligned(revision, Err(format!("{failed} \"{name}\".")));
            };
            errors.extend(Some(found.rmse).filter(|e| e.is_finite()));
            poses.push((index, found.pose));
        }
        let mean = errors.iter().sum::<f64>() / errors.len().max(1) as f64;
        WorkerMsg::BatchAligned(revision, Ok((poses.len(), mean, poses)))
    });
}

fn run_manual(s: &mut State) {
    if s.align.fixed_pts.len() < 3 || s.align.fixed_pts.len() != s.align.moving_pts.len() {
        s.align.status = tr("Pick at least three matched pairs (equal counts).").into();
        return;
    }
    let fixed: Vec<V3> = s.align.fixed_pts.iter().map(|&p| to_v3(p)).collect();
    let moving: Vec<V3> = s.align.moving_pts.iter().map(|&p| to_v3(p)).collect();
    match align::manual(&fixed, &moving) {
        Some(r) => {
            s.align.pose = Some(r.pose);
            s.align.rmse = r.rmse;
            s.align.matches = fixed.len();
            s.align.inliers = fixed.len();
            s.align.status = say("Manual fit: RMSE {} mm", &[&format!("{:.3}", r.rmse)]);
            s.view.dirty = true;
        }
        None => s.align.status = tr("Manual fit failed: points are degenerate (collinear).").into(),
    }
}

fn apply_pose(s: &mut State) {
    let Some(pose) = s.align.pose else { return };
    if s.align.moving.is_some() {
        s.apply_alignment_pose(pose);
        s.align.status = tr("Pose applied to the moving layer.").into();
        s.view.dirty = true;
    }
}

fn merge_layers(s: &mut State) {
    let (Some(scene), Some(moving)) = (&s.scene, &s.align.moving) else { return };
    let placed = match s.align.pose {
        Some(pose) => tools::transform(moving, &pose),
        None => moving.clone(),
    };
    let merged = tools::merge(scene, &placed);
    s.align.status = say("Merged: {} vertices, {} faces", &[&merged.positions.len(), &merged.faces.len()]);
    s.merge_alignment(merged);
}

fn clip(s: &mut State) {
    let point = match num3(&s.align.clip_point) {
        Ok(p) => [p[0] as f32, p[1] as f32, p[2] as f32],
        Err(e) => {
            s.align.status = e;
            return;
        }
    };
    let normal = match num3(&s.align.clip_normal) {
        Ok(n) => n,
        Err(e) => {
            s.align.status = e;
            return;
        }
    };
    if normal.iter().all(|&c| c == 0.0) {
        s.align.status = tr("Clip normal is zero.").into();
        return;
    }
    let normal = [normal[0] as f32, normal[1] as f32, normal[2] as f32];
    if s.align.clip_moving {
        if let Some(m) = &s.align.moving {
            let out = split::clip_with_texture(m, point, normal, s.align.clip_positive);
            s.align.status = say("Clipped moving layer: {} faces", &[&out.faces.len()]);
            s.clip_alignment_layer(out);
        }
    } else if let Some(m) = &s.scene {
        let out = split::clip_with_texture(m, point, normal, s.align.clip_positive);
        s.align.status = say("Clipped scene: {} faces", &[&out.faces.len()]);
        s.edit_scene(Some(out));
    }
    s.view.dirty = true;
}

fn reorient(s: &mut State) {
    let target = match num3(&s.align.reorient_target) {
        Ok(t) => t,
        Err(e) => {
            s.align.status = e;
            return;
        }
    };
    if target.iter().all(|&c| c == 0.0) {
        s.align.status = tr("Target normal is zero.").into();
        return;
    }
    let face: Vec<V3> = s.align.fixed_pts.iter().map(|&p| to_v3(p)).collect();
    let Some(m) = &s.scene else { return };
    match tools::reorient(m, &face, target) {
        Some(out) => {
            s.align.status = tr("Scene reoriented onto the picked face.").into();
            s.edit_moved(out);
        }
        None => s.align.status = tr("Reorient failed: picked points do not define a plane.").into(),
    }
}

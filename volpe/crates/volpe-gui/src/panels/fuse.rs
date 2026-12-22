//! TSDF fusion of PFM depth maps into a point cloud or triangle mesh.

use std::path::PathBuf;
use std::sync::mpsc::Sender;

use eframe::egui;
use volpe_cli::FuseArgs;
use volpe_tsdf::Intrinsics;

use crate::lang::{say, tr};
use crate::dialog::{self, DialogKind, DialogTarget};
use crate::state::{State, WorkerMsg};
use crate::worker;

fn num(s: &str) -> Result<f32, String> {
    s.trim().parse::<f32>().map_err(|_| say("invalid number: {}", &[&format!("{:?}", s)]))
}

pub fn body(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    ui.label(tr("Integrates gray PFM depth maps (millimetres, identity poses) into a TSDF volume."));
    ui.add_space(8.0);
    ui.add_enabled_ui(!s.fuse.busy, |ui| {
        ui.label(tr("Depth maps, one path per line:"));
        ui.add(egui::TextEdit::multiline(&mut s.fuse.paths).desired_rows(4).code_editor());
        ui.add_space(4.0);
        ui.label(tr("Camera intrinsics (pixels):"));
        ui.horizontal_wrapped(|ui| {
            for (name, val) in [("fx", &mut s.fuse.fx), ("fy", &mut s.fuse.fy), ("cx", &mut s.fuse.cx), ("cy", &mut s.fuse.cy)] {
                ui.label(name);
                ui.add(egui::TextEdit::singleline(val).desired_width(70.0));
            }
            if s.calib.calib.is_some() && ui.button(tr("From calib")).clicked() {
                if let Some(c) = s.calib.calib.as_ref().and_then(|c| c.cameras.first()) {
                    s.fuse.fx = format!("{}", c.fx);
                    s.fuse.fy = format!("{}", c.fy);
                    s.fuse.cx = format!("{}", c.cx);
                    s.fuse.cy = format!("{}", c.cy);
                }
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Voxel (mm)"));
            ui.add(egui::TextEdit::singleline(&mut s.fuse.voxel).desired_width(60.0));
            if ui.button(tr("Estimate")).clicked() {
                match depth_inputs(s) {
                    Ok((paths, k)) => {
                        s.fuse.busy = true;
                        s.fuse.status = tr("Estimating voxel size...").into();
                        worker::spawn(tx.clone(), ctx.clone(), move || {
                            WorkerMsg::VoxelEstimated(volpe_cli::estimate_fusion_voxel(&paths, k))
                        });
                    }
                    Err(e) => s.fuse.status = e,
                }
            }
            ui.label(tr("Min weight"));
            ui.add(egui::TextEdit::singleline(&mut s.fuse.min_weight).desired_width(60.0));
            ui.checkbox(&mut s.fuse.mesh, tr("Triangle mesh"));
        });
        ui.horizontal(|ui| {
            ui.label(tr("Output"));
            ui.add(egui::TextEdit::singleline(&mut s.fuse.output).desired_width(190.0));
            if ui.button("...").clicked() {
                dialog::pick(DialogTarget::FuseOutput, DialogKind::SaveFile, tr("Save Fused Mesh"), tx, ctx);
            }
        });
        if ui.button(tr("Fuse")).clicked() {
            match build_args(s) {
                Ok(args) => {
                    s.fuse.busy = true;
                    s.fuse.status = tr("Fusing...").into();
                    worker::spawn(tx.clone(), ctx.clone(), move || WorkerMsg::Fuse(volpe_cli::fuse(&args)));
                }
                Err(e) => s.fuse.status = e,
            }
        }
    });
    super::status(ui, &s.fuse.status);
    if let Some(r) = s.fuse.last {
        ui.label(say("Result: {} vertices, {} faces", &[&r.vertices, &r.faces]));
        if ui.button(tr("Load result in 3D view")).clicked() {
            let path = PathBuf::from(s.fuse.output.trim());
            super::view3d::load(s, tx, ctx, path);
        }
    }
}

fn depth_inputs(s: &State) -> Result<(Vec<PathBuf>, Intrinsics), String> {
    let depth_paths: Vec<PathBuf> = s.fuse.paths.lines().map(str::trim).filter(|l| !l.is_empty()).map(PathBuf::from).collect();
    if depth_paths.is_empty() {
        return Err(tr("no depth map path given").into());
    }
    let k = Intrinsics { fx: num(&s.fuse.fx)?, fy: num(&s.fuse.fy)?, cx: num(&s.fuse.cx)?, cy: num(&s.fuse.cy)? };
    Ok((depth_paths, k))
}

fn build_args(s: &State) -> Result<FuseArgs, String> {
    let (depth_paths, k) = depth_inputs(s)?;
    let voxel = num(&s.fuse.voxel)?;
    if voxel <= 0.0 {
        return Err(tr("voxel must be positive").into());
    }
    let output = s.fuse.output.trim();
    if output.is_empty() {
        return Err(tr("no output path given").into());
    }
    Ok(FuseArgs { depth_paths, k, voxel, min_weight: num(&s.fuse.min_weight)?, output: PathBuf::from(output), mesh: s.fuse.mesh })
}

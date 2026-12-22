//! Measurement work area: distance, angle, polyline, point-to-plane,
//! volume/area/thickness/curvature/bbox, planar section loops, CSV export.

use std::sync::mpsc::Sender;

use eframe::egui;
use volpe_core::settings::Unit;
use volpe_mesh::measure::{self, Measurement};
use volpe_mesh::{metrics, split};

use crate::lang::{say, tr};
use crate::dialog::{self, DialogKind, DialogTarget};
use crate::state::{MeasureTool, SceneSelection, SectionResult, State, WorkerMsg};

pub fn suffix(unit: Unit) -> &'static str {
    match unit {
        Unit::Millimeter => "mm",
        Unit::Inch => "in",
    }
}

/// Formats a millimetre-based quantity (length/area/volume by `dim`) in `unit`.
pub fn fmt(mm: f64, dim: u32, unit: Unit) -> String {
    let value = mm / unit.mm_per_unit().powi(dim as i32);
    let label = match dim {
        0 => "deg".to_string(),
        2 => format!("{}2", suffix(unit)),
        3 => format!("{}3", suffix(unit)),
        _ => suffix(unit).to_string(),
    };
    format!("{value:.3} {label}")
}

fn num3(fields: &[String; 3]) -> Result<[f64; 3], String> {
    let mut out = [0.0; 3];
    for i in 0..3 {
        out[i] = fields[i].trim().parse::<f64>().map_err(|_| say("invalid number: {}", &[&format!("{:?}", fields[i])]))?;
    }
    Ok(out)
}

pub fn ui(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let unit = s.settings.values.unit;
    ui.label(tr("Pick surface geometry in the 3D view (Measure mode) or analyze the whole mesh."));
    ui.add_space(6.0);

    ui.horizontal(|ui| {
        ui.label(tr("Unit"));
        egui::ComboBox::from_id_salt("volpe-measure-unit")
            .selected_text(unit.token())
            .show_ui(ui, |ui| {
                for u in [Unit::Millimeter, Unit::Inch] {
                    if ui.selectable_label(unit == u, u.token()).clicked() {
                        s.settings.values.unit = u;
                        s.settings.values.touch();
                    }
                }
            });
    });
    ui.add_space(6.0);
    ui.separator();

    ui.strong(tr("Interactive pick tool"));
    egui::ComboBox::from_id_salt("volpe-measure-tool")
        .selected_text(s.measure.tool.label())
        .show_ui(ui, |ui| {
            for t in [
                MeasureTool::Distance,
                MeasureTool::Angle,
                MeasureTool::Polyline,
                MeasureTool::PointToPlane,
            ] {
                if ui.selectable_value(&mut s.measure.tool, t, t.label()).changed() {
                    s.clear_measure();
                }
            }
        });
    match s.measure.tool {
        MeasureTool::Distance => {
            if s.view.measure_pts.len() == 2 {
                let d = measure::distance(s.view.measure_pts[0], s.view.measure_pts[1]);
                ui.label(fmt(d, 1, unit));
                if ui.button(tr("Record distance")).clicked() {
                    s.measure.entries.push(Measurement { kind: "distance".into(), value_mm: d, dim: 1, detail: "two surface points".into() });
                }
            } else {
                ui.label(egui::RichText::new(tr("Enable Measure in 3D view and click 2 points.")).weak().small());
            }
        }
        MeasureTool::Surface | MeasureTool::Area | MeasureTool::Volume => {
            ui.label(tr("Use the measure strip above the 3D view."));
        }
        MeasureTool::Angle => {
            if s.view.measure_pts.len() == 3 {
                let p: Vec<[f64; 3]> = s.view.measure_pts.iter().map(|v| v.map(f64::from)).collect();
                if let Some(deg) = measure::angle_deg(p[0], p[1], p[2]) {
                    ui.label(format!("{deg:.2} deg"));
                    if ui.button(tr("Record angle")).clicked() {
                        s.measure.entries.push(Measurement { kind: "angle".into(), value_mm: deg, dim: 0, detail: "three surface points".into() });
                    }
                } else {
                    ui.label(tr("Degenerate angle points."));
                }
            } else {
                ui.label(egui::RichText::new(tr("Enable Measure in 3D view and click 3 points (vertex second).")).weak().small());
            }
        }
        MeasureTool::Polyline => {
            if s.view.measure_pts.len() >= 2 {
                let pts: Vec<[f64; 3]> = s.view.measure_pts.iter().map(|v| v.map(f64::from)).collect();
                let len = measure::polyline_length(&pts);
                ui.label(say("{} ({} points)", &[&fmt(len, 1, unit), &s.view.measure_pts.len()]));
                if ui.button(tr("Record polyline")).clicked() {
                    s.measure.entries.push(Measurement {
                        kind: "polyline".into(),
                        value_mm: len,
                        dim: 1,
                        detail: say("{} points", &[&s.view.measure_pts.len()]),
                    });
                }
            } else {
                ui.label(egui::RichText::new(tr("Enable Measure in 3D view and click 2+ points.")).weak().small());
            }
        }
        MeasureTool::PointToPlane => {
            ui.horizontal(|ui| {
                ui.label(tr("Plane pt"));
                for f in &mut s.measure.plane_point {
                    ui.add(egui::TextEdit::singleline(f).desired_width(48.0));
                }
            });
            ui.horizontal(|ui| {
                ui.label(tr("Plane n"));
                for f in &mut s.measure.plane_normal {
                    ui.add(egui::TextEdit::singleline(f).desired_width(48.0));
                }
            });
            if let Some(&pt) = s.view.measure_pts.last() {
                if let (Ok(pp), Ok(pn)) = (num3(&s.measure.plane_point), num3(&s.measure.plane_normal)) {
                    let dist = measure::point_to_plane_distance(pt.map(f64::from), pp, pn);
                    ui.label(say("Offset: {}", &[&fmt(dist, 1, unit)]));
                    if ui.button(tr("Record plane offset")).clicked() {
                        s.measure.entries.push(Measurement { kind: "point-to-plane".into(), value_mm: dist, dim: 1, detail: "picked point to plane".into() });
                    }
                }
            }
        }
    }
    ui.add_space(6.0);
    ui.separator();

    ui.strong(tr("Whole mesh inspection"));
    match &s.scene {
        Some(mesh) => {
            let vol = split::volume(mesh);
            let area = split::surface_area(mesh);
            ui.label(say("Volume: {}", &[&fmt(vol, 3, unit)]));
            ui.label(say("Surface area: {}", &[&fmt(area, 2, unit)]));
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Record volume")).clicked() {
                    s.measure.entries.push(Measurement { kind: "volume".into(), value_mm: vol, dim: 3, detail: "whole mesh".into() });
                }
                if ui.button(tr("Record area")).clicked() {
                    s.measure.entries.push(Measurement { kind: "surface area".into(), value_mm: area, dim: 2, detail: "whole mesh".into() });
                }
                if ui.button(tr("BBox")).clicked() {
                    if let Some((lo, hi)) = measure::bounding_box(mesh) {
                        let size = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
                        s.measure.bbox = Some((lo, hi, size));
                    }
                }
                if !mesh.faces.is_empty() && ui.button(tr("Thickness")).clicked() {
                    let vals: Vec<f64> = metrics::face_thickness(mesh).into_iter().flatten().collect();
                    if !vals.is_empty() {
                        let lo = vals.iter().copied().fold(f64::INFINITY, f64::min);
                        let hi = vals.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                        let mean = vals.iter().sum::<f64>() / vals.len() as f64;
                        s.measure.thickness = Some((lo, mean, hi));
                    }
                }
                if !mesh.faces.is_empty() && ui.button(tr("Curvature")).clicked() {
                    let ks = metrics::principal_curvature(mesh);
                    if !ks.is_empty() {
                        let max_abs = ks.iter().map(|c| c.k1.abs().max(c.k2.abs())).fold(0.0f64, f64::max);
                        let mean = ks.iter().map(|c| c.mean).sum::<f64>() / ks.len() as f64;
                        s.measure.curvature = Some((mean, max_abs));
                    }
                }
            });
            if let Some((lo, hi, size)) = s.measure.bbox {
                ui.label(format!(
                    "BBox W={} D={} H={}  min=({:.1},{:.1},{:.1})",
                    fmt(size[0] as f64, 1, unit),
                    fmt(size[1] as f64, 1, unit),
                    fmt(size[2] as f64, 1, unit),
                    lo[0], lo[1], lo[2]
                ));
                let _ = hi;
            }
            if let Some((lo, mean, hi)) = s.measure.thickness {
                ui.label(say("Thickness min {} / mean {} / max {}", &[&fmt(lo, 1, unit), &fmt(mean, 1, unit), &fmt(hi, 1, unit)]));
            }
            if let Some((mean, max_abs)) = s.measure.curvature {
                ui.label(say("Mean curvature: {}   max |H|: {}", &[&format!("{:.4}", mean), &format!("{:.4}", max_abs)]));
            }
        }
        None => {
            ui.label(egui::RichText::new(tr("Load a scene to inspect whole-mesh geometry.")).weak().small());
        }
    }
    ui.add_space(6.0);
    ui.separator();

    ui.strong(tr("Planar cross-section"));
    ui.horizontal(|ui| {
        ui.label(tr("Point"));
        for f in &mut s.measure.sec_point {
            ui.add(egui::TextEdit::singleline(f).desired_width(52.0));
        }
    });
    ui.horizontal(|ui| {
        ui.label(tr("Normal"));
        for f in &mut s.measure.sec_normal {
            ui.add(egui::TextEdit::singleline(f).desired_width(52.0));
        }
    });
    ui.horizontal(|ui| {
        if ui.add_enabled(s.scene.is_some(), egui::Button::new(tr("Compute section"))).clicked() {
            match compute_section(s) {
                Ok((r, loops)) => {
                    s.measure.status = say("Section: {} loop(s), {} vertices", &[&loops.len(), &r.vertices]);
                    s.measure.section = Some(r);
                    s.measure.section_polylines = loops;
                    s.view.dirty = true;
                }
                Err(e) => {
                    s.measure.status = e;
                    s.measure.section = None;
                    s.measure.section_polylines.clear();
                    s.view.dirty = true;
                }
            }
        }
        if !s.measure.section_polylines.is_empty() && ui.button(tr("Clear overlay")).clicked() {
            s.measure.section_polylines.clear();
            s.view.dirty = true;
        }
    });
    if let Some(r) = &s.measure.section {
        ui.label(say("Section area: {}", &[&fmt(r.area_mm2, 2, unit)]));
        ui.label(say("Perimeter: {}", &[&fmt(r.perimeter_mm, 1, unit)]));
        if ui.button(tr("Record section area")).clicked() {
            s.measure.entries.push(Measurement { kind: "section area".into(), value_mm: r.area_mm2, dim: 2, detail: "planar cross-section".into() });
        }
    }
    ui.add_space(6.0);
    ui.separator();

    ui.strong(say("Recorded ({})", &[&s.measure.entries.len()]));
    if s.measure.entries.is_empty() {
        ui.label(egui::RichText::new(tr("No measurements recorded yet.")).weak().small());
    } else {
        for e in &s.measure.entries {
            ui.label(format!("{}: {}  ({})", e.kind, fmt(e.value_mm, e.dim, unit), e.detail));
        }
        if ui.button(tr("Clear log")).clicked() {
            s.measure.entries.clear();
        }
    }
    ui.add_space(6.0);
    ui.horizontal(|ui| {
        ui.label("CSV");
        ui.add(egui::TextEdit::singleline(&mut s.measure.csv_path).desired_width(130.0));
        if ui.button("...").clicked() {
            dialog::pick(DialogTarget::MeasureCsv, DialogKind::SaveFile, tr("Save Measurements CSV"), tx, ctx);
        }
        if ui.add_enabled(!s.measure.entries.is_empty(), egui::Button::new(tr("Export"))).clicked() {
            export_csv(s);
        }
    });
    super::status(ui, &s.measure.status);
}

/// Current reading of the active measure tool: kind, value, dimension and note.
pub fn reading(s: &State) -> Option<(Measurement, String)> {
    let unit = s.settings.values.unit;
    let pts: Vec<[f64; 3]> = s.view.measure_pts.iter().map(|p| p.map(f64::from)).collect();
    let make = |kind: &str, value_mm: f64, dim: u32, detail: &str| {
        let text = if dim == 0 { format!("{value_mm:.2} deg") } else { fmt(value_mm, dim, unit) };
        (Measurement { kind: kind.into(), value_mm, dim, detail: detail.into() }, text)
    };
    match s.measure.tool {
        MeasureTool::Distance if pts.len() == 2 => Some(make("distance", measure::polyline_length(&pts), 1, "straight line")),
        MeasureTool::Surface if s.view.surface_path.len() >= 2 => {
            let path: Vec<[f64; 3]> = s.view.surface_path.iter().map(|p| p.map(f64::from)).collect();
            Some(make("surface distance", measure::polyline_length(&path), 1, "along the surface"))
        }
        MeasureTool::Angle if pts.len() == 3 => measure::angle_deg(pts[0], pts[1], pts[2]).map(|deg| make("angle", deg, 0, "three points")),
        MeasureTool::Polyline if pts.len() >= 2 => Some(make("polyline", measure::polyline_length(&pts), 1, "point to point")),
        MeasureTool::Area => s.view.measured_area.map(|area| make("area", area, 2, "enclosed surface")),
        MeasureTool::Volume => {
            let mesh = s.scene.as_ref().filter(|m| !m.faces.is_empty())?;
            let (volume, area) = s.measure.solid.filter(|v| v.0 == s.scene_rev).map(|v| (v.1, v.2))
                .unwrap_or_else(|| (split::volume(mesh), split::surface_area(mesh)));
            let (mut row, text) = make("volume", volume, 3, "whole object");
            row.detail = "whole object".into();
            match s.measure.parts.as_ref().map(|p| &p.1[..]) {
                Some([part]) => {
                    row = Measurement { kind: "volume".into(), value_mm: *part, dim: 3, detail: "selected part".into() };
                    Some((row, format!("{}: {}", s.t("selected part", "parte selezionata"), fmt(*part, 3, unit))))
                }
                Some([a, b]) => {
                    row = Measurement { kind: "volume".into(), value_mm: *a, dim: 3, detail: "side A of the cut".into() };
                    Some((row, format!("A {}   B {}", fmt(*a, 3, unit), fmt(*b, 3, unit))))
                }
                _ => Some((row, format!("{text}   {} {}", s.t("surface", "superficie"), fmt(area, 2, unit)))),
            }
        }
        _ => None,
    }
}

/// Measures the selected part, or both sides of the drawn cut, when they change.
fn update_parts(s: &mut State) {
    let Some(mesh) = s.scene.clone() else { return };
    let flags = s.view.selection.as_ref().map(|sel| sel.flags());
    let count = flags.map_or(0, |f| f.iter().filter(|on| **on).count());
    let key = (s.scene_rev, s.view.cut, count);
    if s.measure.parts.as_ref().is_some_and(|p| p.0 == key) {
        return;
    }
    let values = if let Some((point, normal)) = s.view.cut {
        split::side_volumes(&mesh, point, normal).to_vec()
    } else if count > 0 {
        let faces: Vec<usize> = match &s.view.selection {
            Some(SceneSelection::Faces(on)) => (0..on.len()).filter(|&i| on[i]).collect(),
            Some(SceneSelection::Vertices(on)) => (0..mesh.faces.len()).filter(|&i| mesh.faces[i].iter().all(|&v| on[v as usize])).collect(),
            None => Vec::new(),
        };
        if faces.is_empty() { Vec::new() } else { vec![split::region_volume(&mesh, &faces)] }
    } else {
        Vec::new()
    };
    s.measure.parts = Some((key, values));
}

/// Caches the volume and area of the active object while the volume tool is on.
pub fn update_solid(s: &mut State) {
    if s.view.measure_mode && s.measure.tool == MeasureTool::Volume {
        update_parts(s);
    }
    if s.view.measure_mode && s.measure.tool == MeasureTool::Volume && s.measure.solid.is_none_or(|v| v.0 != s.scene_rev) {
        if let Some(mesh) = &s.scene {
            let closed = volpe_mesh::boundary_edges(mesh).is_empty();
            s.measure.solid = Some((s.scene_rev, split::volume(mesh), split::surface_area(mesh), closed));
        }
    }
}

fn compute_section(s: &State) -> Result<(SectionResult, Vec<Vec<[f32; 3]>>), String> {
    let mesh = s.scene.as_ref().ok_or(tr("no scene loaded"))?;
    let point = num3(&s.measure.sec_point)?;
    let normal = num3(&s.measure.sec_normal)?;
    if normal.iter().all(|&c| c == 0.0) {
        return Err(tr("section normal is zero").into());
    }
    let segs = measure::plane_section(mesh, point, normal);
    if segs.is_empty() {
        return Err(tr("plane does not cut the mesh").into());
    }
    let loops = measure::section_loops(&segs);
    let mut area_mm2 = 0.0;
    let mut perimeter_mm = 0.0;
    let mut vertices = 0;
    let mut render_loops = Vec::with_capacity(loops.len());
    for lp in &loops {
        area_mm2 += measure::polygon_area(lp);
        perimeter_mm += measure::loop_perimeter(lp);
        vertices += lp.len();
        let mut pts: Vec<[f32; 3]> = lp.iter().map(|p| [p[0] as f32, p[1] as f32, p[2] as f32]).collect();
        if let Some(&first) = pts.first() {
            pts.push(first);
        }
        render_loops.push(pts);
    }
    Ok((SectionResult { area_mm2, perimeter_mm, vertices }, render_loops))
}

pub fn export_csv(s: &mut State) {
    let path = s.measure.csv_path.trim().to_string();
    if path.is_empty() {
        s.measure.status = tr("Give a CSV path.").into();
        return;
    }
    let unit = s.settings.values.unit;
    let csv = measure::measurements_csv(&s.measure.entries, unit.mm_per_unit(), suffix(unit));
    match std::fs::write(&path, csv) {
        Ok(()) => s.measure.status = say("Exported {} measurements: {}", &[&s.measure.entries.len(), &path]),
        Err(e) => s.measure.status = say("write failed: {}", &[&e]),
    }
}

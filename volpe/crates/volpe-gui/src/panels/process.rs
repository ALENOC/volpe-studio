//! Process panel: selectable point cloud and mesh steps, transforms, and camera texturing.

use std::{path::PathBuf, sync::mpsc::Sender};

use eframe::egui;
use volpe_geom::{kdtree::KdTree, normals};
use volpe_io::Mesh;
use volpe_mesh::{connectivity, holes, repair, simplify, smooth, tools};
use volpe_recon::poisson;

use crate::lang::tr;
use crate::dialog::{self, DialogKind, DialogTarget};
use crate::state::{GapFill, State, WorkerMsg};
use crate::{theme, worker};

/// Largest hole closed by the gap step, in boundary edges.
const MAX_GAP_EDGES: usize = 2_000;

/// One entry of the processing list, in execution order.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Step {
    Backdrop,
    Noise,
    Fusion,
    Islands,
    Gaps,
    Simplify,
    Denoise,
    Texture,
}

impl Step {
    pub const CLOUD: [Step; 3] = [Step::Backdrop, Step::Noise, Step::Fusion];
    pub const MESH: [Step; 5] = [Step::Islands, Step::Gaps, Step::Simplify, Step::Denoise, Step::Texture];

    pub fn name(self, s: &State) -> &'static str {
        match self {
            Step::Backdrop => s.t("Remove background", "Rimuovi lo sfondo"),
            Step::Noise => s.t("Remove stray points", "Rimuovi punti isolati"),
            Step::Fusion => s.t("Build surface", "Crea superficie"),
            Step::Islands => s.t("Remove loose pieces", "Rimuovi parti staccate"),
            Step::Gaps => s.t("Close holes", "Chiudi fori"),
            Step::Simplify => s.t("Reduce triangles", "Riduci triangoli"),
            Step::Denoise => s.t("Smooth surface", "Leviga superficie"),
            Step::Texture => s.t("Apply photo texture", "Applica texture fotografica"),
        }
    }

    fn help(self, s: &State) -> &'static str {
        match self {
            Step::Backdrop => s.t("Keeps the main object and drops smaller parts that do not touch it.", "Tiene l'oggetto principale ed elimina le parti piu' piccole che non lo toccano."),
            Step::Noise => s.t("Drops points that sit unusually far from their neighbors.", "Elimina i punti troppo lontani dai loro vicini."),
            Step::Fusion => s.t("Turns the point cloud into a continuous triangle mesh.", "Trasforma la nuvola di punti in una mesh continua."),
            Step::Islands => s.t("Deletes fragments that are not attached to the main surface.", "Elimina i frammenti non collegati alla superficie principale."),
            Step::Gaps => s.t("Adds triangles where the surface is open.", "Aggiunge triangoli dove la superficie e' aperta."),
            Step::Simplify => s.t("Lowers the triangle count while keeping the shape.", "Riduce il numero di triangoli mantenendo la forma."),
            Step::Denoise => s.t("Evens out small ripples without shrinking the model.", "Attenua le piccole ondulazioni senza rimpicciolire il modello."),
            Step::Texture => s.t("Projects saved camera frames onto the mesh and writes a textured OBJ.", "Proietta i fotogrammi salvati sulla mesh e scrive un OBJ con texture."),
        }
    }

    fn enabled(self, s: &mut State) -> &mut bool {
        let p = &mut s.process;
        match self {
            Step::Backdrop => &mut p.main_part,
            Step::Noise => &mut p.noise,
            Step::Fusion => &mut p.fusion,
            Step::Islands => &mut p.islands,
            Step::Gaps => &mut p.repair,
            Step::Simplify => &mut p.simplify,
            Step::Denoise => &mut p.denoise,
            Step::Texture => &mut p.texture,
        }
    }

    fn slot(self) -> Option<usize> {
        match self {
            Step::Noise => Some(0),
            Step::Fusion => Some(1),
            Step::Islands | Step::Backdrop => None,
            Step::Gaps => Some(2),
            Step::Simplify => Some(3),
            Step::Denoise => Some(4),
            Step::Texture => Some(5),
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Steps {
    backdrop: bool,
    noise: Option<(usize, f64)>,
    fusion: Option<Fusion>,
    islands: bool,
    gaps: Option<GapFill>,
    smooth: Option<(usize, f64, f64)>,
    target_faces: Option<usize>,
}

#[derive(Clone, Copy)]
struct Fusion {
    cells: usize,
    samples: f64,
    trim: f64,
    island_ratio: f64,
}

/// Steps that will run on the selected object: cloud steps only apply to point
/// clouds, and mesh steps only once there is a surface.
pub fn planned(s: &State) -> Vec<Step> {
    let Some(mesh) = &s.scene else { return Vec::new() };
    let p = &s.process;
    let cloud = mesh.faces.is_empty();
    let surface = !cloud || p.fusion;
    [
        (Step::Backdrop, cloud && p.main_part), (Step::Noise, cloud && p.noise), (Step::Fusion, cloud && p.fusion),
        (Step::Islands, surface && p.islands), (Step::Gaps, surface && p.repair),
        (Step::Simplify, surface && p.simplify), (Step::Denoise, surface && p.denoise),
        (Step::Texture, !cloud && p.texture),
    ].into_iter().filter_map(|(step, on)| on.then_some(step)).collect()
}

/// Runs `steps` on the selected object in the background.
pub fn start(s: &mut State, steps: &[Step], tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    if s.process.busy || steps.is_empty() {
        return;
    }
    let Some(scene) = s.scene.clone() else {
        s.status = s.t("Select an object first.", "Seleziona prima un oggetto.").into();
        return;
    };
    let has = |step| steps.contains(&step);
    if has(Step::Texture) {
        if steps.len() > 1 {
            s.process.status = s.t("Run the photo texture on its own, after the other steps.",
                "Applica la texture da sola, dopo gli altri passaggi.").into();
        } else {
            bake(s, tx, ctx);
        }
        return;
    }
    let (p, cfg) = (&s.process, &s.settings.values);
    let plan = Steps {
        backdrop: has(Step::Backdrop),
        noise: has(Step::Noise).then_some((p.noise_neighbors, p.noise_deviation)),
        fusion: has(Step::Fusion).then_some(Fusion {
            cells: p.fusion_cells,
            samples: f64::from(cfg.poisson_samples_per_node).clamp(1.0, 10.0),
            trim: f64::from(cfg.poisson_trim_value).max(0.0),
            island_ratio: f64::from(cfg.poisson_island_area_ratio).max(0.0),
        }),
        islands: has(Step::Islands),
        gaps: has(Step::Gaps).then_some(p.gap),
        smooth: has(Step::Denoise).then_some((
            p.smooth_iters.max(1),
            f64::from(cfg.smooth_param1).clamp(0.01, 0.99),
            -f64::from(cfg.smooth_param2).clamp(0.01, 0.99),
        )),
        target_faces: has(Step::Simplify).then_some(p.target_faces),
    };
    let names: Vec<_> = steps.iter().map(|step| step.name(s)).collect();
    s.process.pending_log = names.join(", ");
    let revision = s.scene_rev;
    s.process.busy = true;
    s.process.status = s.t("Processing...", "Elaborazione in corso...").into();
    worker::spawn(tx.clone(), ctx.clone(), move || {
        WorkerMsg::Processed(revision, apply(scene.as_ref().clone(), plan))
    });
}

pub fn ui(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let faces = s.scene.as_ref().map(|m| m.faces.len());
    ui.add_enabled_ui(!s.process.busy, |ui| {
        theme::title(ui, s.t("Point cloud", "Nuvola di punti"));
        for step in Step::CLOUD {
            row(ui, s, step, faces.is_none_or(|n| n == 0), tx, ctx);
        }
        ui.add_space(4.0);
        ui.separator();
        theme::title(ui, s.t("Mesh", "Mesh"));
        for step in Step::MESH {
            let usable = match step {
                Step::Texture => faces.is_none_or(|n| n > 0),
                _ => faces != Some(0) || s.process.fusion,
            };
            row(ui, s, step, usable, tx, ctx);
        }
    });
    super::status(ui, &s.process.status);
    if let Some(path) = s.process.texture_saved.clone() {
        if ui.add_enabled(!s.view.busy, egui::Button::new(s.t("Open the textured model", "Apri il modello con texture"))).clicked() {
            super::view3d::load(s, tx, ctx, path);
        }
    }
}

fn row(ui: &mut egui::Ui, s: &mut State, step: Step, usable: bool, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    ui.add_enabled_ui(usable, |ui| {
        ui.horizontal(|ui| {
            let (name, help) = (step.name(s), step.help(s));
            ui.checkbox(step.enabled(s), name).on_hover_text(help);
            if let Some(slot) = step.slot() {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let open = &mut s.process.open[slot];
                    let (rect, resp) = ui.allocate_exact_size(egui::vec2(22.0, 22.0), egui::Sense::click());
                    let t = theme::Theme::of(ui);
                    let color = if resp.hovered() { t.text } else { t.weak };
                    let c = rect.center();
                    let d = if *open { -2.5 } else { 2.5 };
                    ui.painter().line_segment([c + egui::vec2(-5.0, -d), c + egui::vec2(0.0, d)], egui::Stroke::new(1.6, color));
                    ui.painter().line_segment([c + egui::vec2(0.0, d), c + egui::vec2(5.0, -d)], egui::Stroke::new(1.6, color));
                    if resp.clicked() {
                        *open = !*open;
                    }
                });
            }
        });
        if step.slot().is_some_and(|slot| s.process.open[slot]) {
            egui::Frame::new().inner_margin(egui::Margin { left: 24, right: 0, top: 0, bottom: 6 }).show(ui, |ui| options(ui, s, step, tx, ctx));
        }
    });
}

fn options(ui: &mut egui::Ui, s: &mut State, step: Step, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    match step {
        Step::Noise => {
            let (neighbors, spread) = (s.t("Neighbors compared", "Vicini confrontati"), s.t("Allowed deviation", "Deviazione ammessa"));
            field(ui, neighbors, egui::DragValue::new(&mut s.process.noise_neighbors).range(4..=200));
            field(ui, spread, egui::DragValue::new(&mut s.process.noise_deviation).range(0.1..=10.0).speed(0.05).fixed_decimals(1));
        }
        Step::Fusion => {
            theme::note(ui, s.t("Surface detail", "Dettaglio della superficie"));
            let labels = [(64, s.t("Draft", "Bozza")), (96, s.t("Standard", "Standard")), (160, s.t("Fine", "Fine")), (256, s.t("Finest", "Massimo"))];
            theme::segmented(ui, &mut s.process.fusion_cells, &labels);
        }
        Step::Gaps => {
            let labels = [
                (GapFill::Flat, s.t("Flat", "Piatto")), (GapFill::Domed, s.t("Domed", "A cupola")), (GapFill::Smooth, s.t("Blended", "Raccordato")),
            ];
            theme::segmented(ui, &mut s.process.gap, &labels);
        }
        Step::Simplify => {
            let label = s.t("Target triangles", "Triangoli finali");
            field(ui, label, egui::DragValue::new(&mut s.process.target_faces).range(4..=20_000_000).speed(500));
            if let Some(count) = s.scene.as_ref().map(|m| m.faces.len()).filter(|&n| n > 32) {
                ui.horizontal(|ui| {
                    for (text, part) in [("75%", 0.75), ("50%", 0.5), ("25%", 0.25)] {
                        if ui.small_button(text).clicked() {
                            s.process.target_faces = (count as f64 * part) as usize;
                        }
                    }
                });
            }
        }
        Step::Denoise => {
            let modes = [(false, s.t("Preset", "Predefinito")), (true, s.t("Custom", "Personalizzato"))];
            theme::segmented(ui, &mut s.process.denoise_custom, &modes);
            if s.process.denoise_custom {
                let label = s.t("Passes (1 to 50)", "Passaggi (da 1 a 50)");
                field(ui, label, egui::DragValue::new(&mut s.process.smooth_iters).range(1..=50));
            } else {
                let labels = [(5, s.t("Light", "Leggero")), (10, s.t("Medium", "Medio")), (20, s.t("Strong", "Forte"))];
                theme::segmented(ui, &mut s.process.smooth_iters, &labels);
            }
        }
        Step::Texture => texture_options(ui, s, tx, ctx),
        Step::Islands | Step::Backdrop => {}
    }
}

fn field(ui: &mut egui::Ui, label: &str, value: egui::DragValue<'_>) {
    ui.horizontal(|ui| {
        ui.label(label);
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.add_sized([88.0, 24.0], value));
    });
}

fn texture_options(ui: &mut egui::Ui, s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    theme::note(ui, s.t("Camera-A frames in capture order, one path per line. The model must keep its original scan position.",
        "Fotogrammi della camera A in ordine di acquisizione, uno per riga. Il modello deve mantenere la posizione di scansione."));
    ui.add(egui::TextEdit::multiline(&mut s.scan.replay_paths).desired_rows(3).desired_width(f32::INFINITY));
    ui.horizontal(|ui| {
        ui.label(s.t("Folder", "Cartella"));
        let w = (ui.available_width() - 46.0).max(80.0);
        ui.add(egui::TextEdit::singleline(&mut s.process.texture_out).desired_width(w));
        if ui.button("...").clicked() {
            dialog::pick(DialogTarget::TextureOutput, DialogKind::Directory, tr("Texture Output Folder"), tx, ctx);
        }
    });
}

fn bake(s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context) {
    let frames: Vec<_> = s.scan.replay_paths.lines().map(str::trim).filter(|line| !line.is_empty()).map(PathBuf::from).collect();
    let problem = if s.calib.device_path.trim().is_empty() {
        Some(s.t("Import the scanner calibration first.", "Importa prima la calibrazione dello scanner."))
    } else if frames.len() < 2 || s.process.texture_out.trim().is_empty() {
        Some(s.t("Open the texture options and give at least two frames and a folder.",
            "Apri le opzioni della texture e indica almeno due fotogrammi e una cartella."))
    } else {
        None
    };
    if let Some(problem) = problem {
        s.process.status = problem.into();
        s.process.open[5] = true;
        return;
    }
    let Some(mesh) = s.scene.clone().filter(|m| !m.faces.is_empty()) else { return };
    let args = volpe_cli::reconstruct::Args {
        calibration: PathBuf::from(s.calib.device_path.trim()),
        output: super::scan::output_folder(s).join(s.process.texture_out.trim()),
        voxel: 1.0,
        range: volpe_oneshot::fox::DEFAULT_RANGE,
        color: true,
        options: Default::default(),
    };
    s.process.busy = true;
    s.process.status = s.t("Projecting camera frames...", "Proiezione dei fotogrammi...").into();
    worker::spawn(tx.clone(), ctx.clone(), move || {
        let result = volpe_cli::reconstruct::texture::bake(&args, &mesh, &frames);
        WorkerMsg::TextureSaved(args.output.join("model.obj"), result)
    });
}

/// Numeric transforms and one-click repairs of the selected object.
pub fn transform_ui(ui: &mut egui::Ui, s: &mut State) {
    let Some(scene) = s.scene.clone() else {
        theme::note(ui, s.t("Select an object first.", "Seleziona prima un oggetto."));
        return;
    };
    let (turn, shift) = (s.t("Rotate X Y Z (deg)", "Ruota X Y Z (gradi)"), s.t("Shift X Y Z (mm)", "Sposta X Y Z (mm)"));
    for (label, values, speed) in [(turn, &mut s.process.move_deg, 1.0), (shift, &mut s.process.move_mm, 0.5)] {
        ui.horizontal(|ui| {
            for v in values {
                ui.add(egui::DragValue::new(v).speed(speed));
            }
            ui.label(label);
        });
    }
    let mut result = None;
    ui.horizontal_wrapped(|ui| {
        if ui.button(s.t("Apply transform", "Applica trasformazione")).clicked() {
            result = Some((tools::transform_6axis(&scene, s.process.move_mm, s.process.move_deg), s.t("Transform", "Trasformazione")));
        }
        if ui.button(s.t("Drop to floor", "Appoggia a terra")).clicked() {
            result = Some((tools::drop_to_floor(&scene), s.t("Drop to floor", "Appoggio a terra")));
        }
        for (normal, name) in [([1.0, 0.0, 0.0], "X"), ([0.0, 1.0, 0.0], "Y"), ([0.0, 0.0, 1.0], "Z")] {
            if ui.button(format!("{} {name}", s.t("Mirror", "Specchia"))).clicked() {
                result = Some((tools::mirror(&scene, normal), s.t("Mirror", "Specchio")));
            }
        }
        if ui.button(s.t("Weld duplicates", "Salda duplicati")).clicked() {
            let mut out = scene.as_ref().clone();
            repair::weld(&mut out, 1e-4);
            result = Some((out, s.t("Weld duplicates", "Saldatura duplicati")));
        }
        if !scene.faces.is_empty() && ui.button(s.t("Flip faces", "Inverti facce")).clicked() {
            let mut out = scene.as_ref().clone();
            out.faces.iter_mut().for_each(|f| f.swap(1, 2));
            volpe_mesh::normals::compute(&mut out);
            result = Some((out, s.t("Flip faces", "Inversione facce")));
        }
    });
    if let Some((mesh, label)) = result {
        s.edit_moved(mesh);
        s.log(label);
    }
}

fn apply(mut mesh: Mesh, steps: Steps) -> Result<Mesh, String> {
    mesh.validate().map_err(|e| e.to_string())?;
    if mesh.positions.is_empty() || mesh.positions.iter().flatten().any(|v| !v.is_finite()) {
        return Err(tr("The model must contain finite vertex positions.").into());
    }
    if mesh.uvs.is_some() && (steps.noise.is_some() || steps.fusion.is_some() || steps.target_faces.is_some()) {
        return Err(tr("These selected steps require a model without UV coordinates.").into());
    }
    if steps.backdrop {
        volpe_cli::quality::keep_main(&mut mesh, 0.2);
    }
    if let Some((neighbors, deviation)) = steps.noise {
        if !mesh.faces.is_empty() {
            return Err(tr("Statistical outlier removal requires a point cloud.").into());
        }
        let cloud = volpe_geom::filters::statistical_outlier_removal(&tools::to_cloud(&mesh), neighbors, deviation);
        mesh.positions = cloud.points;
        mesh.normals = mesh.normals.map(|_| cloud.normals);
        mesh.colors = mesh.colors.map(|_| cloud.colors);
    }
    if let Some(fusion) = steps.fusion {
        if !mesh.faces.is_empty() || mesh.positions.len() < 12 {
            return Err(tr("Poisson reconstruction requires a point cloud with at least 12 samples.").into());
        }
        let mut cloud = tools::to_cloud(&mesh);
        if mesh.normals.is_none() || cloud.normals.iter().any(|n| n.iter().any(|v| !v.is_finite()) || *n == [0.0; 3]) {
            cloud.normals = normals::estimate_normals(&cloud, 12);
            normals::orient_normals(&mut cloud, 12);
        }
        let points: Vec<_> = cloud.points.iter().map(|p| p.map(f64::from)).collect();
        let oriented: Vec<_> = cloud.normals.iter().map(|n| n.map(f64::from)).collect();
        let params = poisson::PoissonParams {
            resolution: fusion.cells.clamp(16, 256),
            samples_per_node: fusion.samples,
            trim_value: fusion.trim,
            ..poisson::PoissonParams::default()
        };
        let out = poisson::reconstruct(&points, &oriented, &params);
        if out.triangles.is_empty() {
            return Err(tr("Poisson reconstruction did not find a surface.").into());
        }
        let colors = transfer_colors(&mesh, &out.vertices);
        mesh = Mesh { positions: out.vertices, faces: out.triangles, colors, ..Mesh::default() };
        if fusion.island_ratio > 0.0 {
            connectivity::remove_small_islands(&mut mesh, fusion.island_ratio);
        }
        volpe_mesh::normals::compute(&mut mesh);
    }
    if (steps.islands || steps.gaps.is_some() || steps.smooth.is_some() || steps.target_faces.is_some())
        && mesh.faces.is_empty()
    {
        return Err(tr("The selected mesh operations require a triangle mesh.").into());
    }
    if steps.islands {
        connectivity::remove_small_islands(&mut mesh, 0.01);
    }
    if let Some(kind) = steps.gaps {
        let filled = match kind {
            GapFill::Flat => holes::fill(&mut mesh, MAX_GAP_EDGES),
            GapFill::Domed => holes::fill_curved(&mut mesh, MAX_GAP_EDGES),
            GapFill::Smooth => holes::fill_smooth(&mut mesh, MAX_GAP_EDGES),
        };
        if filled > 0 {
            volpe_mesh::normals::compute(&mut mesh);
        }
    }
    if let Some(target) = steps.target_faces {
        if mesh.faces.len() > target {
            let mut out = simplify::quadric(&mesh, target);
            if out.faces.is_empty() {
                return Err(tr("Simplification removed the surface. Increase the target face count.").into());
            }
            out.colors = transfer_colors(&mesh, &out.positions);
            volpe_mesh::normals::compute(&mut out);
            mesh = out;
        }
    }
    if let Some((passes, lambda, mu)) = steps.smooth {
        smooth::taubin_pinned(&mut mesh, passes, lambda, mu, true);
        volpe_mesh::normals::compute(&mut mesh);
    }
    mesh.validate().map_err(|e| e.to_string())?;
    Ok(mesh)
}

fn transfer_colors(source: &Mesh, points: &[[f32; 3]]) -> Option<Vec<[u8; 3]>> {
    let colors = source.colors.as_ref()?;
    let tree = KdTree::new(&source.positions);
    points.iter().map(|&p| tree.nearest(p).map(|i| colors[i])).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn processing_repairs_a_mesh_with_vertex_colors() {
        let colors = vec![[255, 0, 0]; 4];
        let mesh = Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            faces: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2]],
            colors: Some(colors.clone()),
            ..Mesh::default()
        };
        let steps = Steps { gaps: Some(GapFill::Flat), ..Steps::default() };
        let output = apply(mesh, steps).unwrap();
        assert_eq!(output.faces.len(), 4);
        assert_eq!(output.colors, Some(colors));
        assert!(volpe_mesh::boundary_edges(&output).is_empty());
    }

    #[test]
    fn plan_skips_cloud_steps_on_a_mesh() {
        let mut s = State::new(crate::settings::Settings::default(), PathBuf::new());
        assert!(planned(&s).is_empty());
        let mut mesh = Mesh { positions: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], ..Mesh::default() };
        s.add_layer("Cloud".into(), mesh.clone(), None);
        assert!(planned(&s) == [Step::Noise, Step::Fusion, Step::Islands]);
        mesh.faces.push([0, 1, 2]);
        s.add_layer("Mesh".into(), mesh, None);
        assert!(planned(&s) == [Step::Islands]);
    }
}

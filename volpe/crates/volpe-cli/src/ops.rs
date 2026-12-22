//! High-level mesh inspection, processing, alignment, and measurement workflows.

use std::path::{Path, PathBuf};

use volpe_geom::{kdtree::KdTree, linalg::V3, normals};
use volpe_io::Mesh;
use volpe_mesh::{boundary_edges, connectivity, holes, measure, metrics, repair, simplify, smooth, split, tools};
use volpe_recon::{align, global, poisson};

use crate::{quality, read_mesh, reconstruct::{frames, repair as rescue}, write_mesh, MeshReport};

/// Summary metrics for an input mesh or point cloud.
#[derive(Debug, Clone)]
pub struct InfoReport {
    pub vertices: usize,
    pub faces: usize,
    pub has_normals: bool,
    pub has_colors: bool,
    pub has_uvs: bool,
    pub bbox_min: Option<[f32; 3]>,
    pub bbox_max: Option<[f32; 3]>,
    pub surface_area_mm2: f64,
    pub volume_mm3: f64,
    pub boundary_edges: usize,
}

/// Inspects a mesh or point cloud file on disk.
pub fn inspect_mesh(path: &Path) -> Result<InfoReport, String> {
    let m = read_mesh(path)?;
    let bbox = measure::bounding_box(&m);
    let boundary = if m.faces.is_empty() { 0 } else { boundary_edges(&m).len() };
    Ok(InfoReport {
        vertices: m.vertex_count(),
        faces: m.faces.len(),
        has_normals: m.normals.is_some(),
        has_colors: m.colors.is_some(),
        has_uvs: m.uvs.is_some(),
        bbox_min: bbox.map(|(lo, _)| lo),
        bbox_max: bbox.map(|(_, hi)| hi),
        surface_area_mm2: split::surface_area(&m),
        volume_mm3: split::volume(&m),
        boundary_edges: boundary,
    })
}

/// Arguments for [`process_mesh`].
#[derive(Debug, Clone)]
pub struct ProcessArgs {
    pub input: PathBuf,
    pub output: PathBuf,
    pub outliers: bool,
    pub poisson: bool,
    /// Surface grid cells along the longest side, `None` for the default.
    pub detail: Option<usize>,
    pub islands_ratio: Option<f64>,
    pub fill_holes: Option<usize>,
    pub curved_holes: bool,
    pub smooth_iters: Option<usize>,
    pub pin_boundary: bool,
    pub simplify_faces: Option<usize>,
    pub drop_floor: bool,
    pub weld_tol: Option<f64>,
}

/// Runs the headless mesh/point processing pipeline and writes `args.output`.
pub fn process_mesh(args: &ProcessArgs) -> Result<MeshReport, String> {
    let mut mesh = read_mesh(&args.input)?;
    mesh.validate().map_err(|e| e.to_string())?;
    if mesh.positions.is_empty() || mesh.positions.iter().flatten().any(|v| !v.is_finite()) {
        return Err("mesh contains empty or non-finite positions".into());
    }
    if let Some(tol) = args.weld_tol {
        if !tol.is_finite() || tol < 0.0 {
            return Err("weld tolerance must be non-negative and finite".into());
        }
        repair::weld(&mut mesh, tol);
    }
    if args.outliers {
        if !mesh.faces.is_empty() {
            return Err("outlier filtering requires a point cloud (no faces)".into());
        }
        let cloud = volpe_geom::filters::statistical_outlier_removal(&tools::to_cloud(&mesh), 16, 2.0);
        mesh.positions = cloud.points;
        mesh.normals = mesh.normals.map(|_| cloud.normals);
        mesh.colors = mesh.colors.map(|_| cloud.colors);
    }
    if args.poisson {
        if !mesh.faces.is_empty() || mesh.positions.len() < 12 {
            return Err("Poisson reconstruction requires a point cloud with >= 12 points".into());
        }
        let mut cloud = tools::to_cloud(&mesh);
        if mesh.normals.is_none() || cloud.normals.iter().any(|n| n.iter().any(|v| !v.is_finite()) || *n == [0.0; 3]) {
            cloud.normals = normals::estimate_normals(&cloud, 12);
            normals::orient_normals(&mut cloud, 12);
        }
        let pts: Vec<V3> = cloud.points.iter().map(|p| p.map(f64::from)).collect();
        let nrms: Vec<V3> = cloud.normals.iter().map(|n| n.map(f64::from)).collect();
        let mut params = poisson::PoissonParams::default();
        if let Some(cells) = args.detail {
            if !(16..=384).contains(&cells) {
                return Err("surface detail must be between 16 and 384".into());
            }
            params.resolution = cells;
        }
        let out = poisson::reconstruct(&pts, &nrms, &params);
        if out.triangles.is_empty() {
            return Err(match args.detail {
                Some(cells) if cells > 128 => "no surface: the grid is too large for this object, use a lower detail".into(),
                _ => "Poisson reconstruction produced no surface".into(),
            });
        }
        let colors = mesh.colors.as_ref().map(|src_cols| {
            let tree = KdTree::new(&mesh.positions);
            out.vertices.iter().map(|&p| tree.nearest(p).map_or([200, 200, 200], |i| src_cols[i])).collect()
        });
        mesh = Mesh { positions: out.vertices, faces: out.triangles, colors, ..Mesh::default() };
        volpe_mesh::normals::compute(&mut mesh);
    }
    if (args.islands_ratio.is_some() || args.fill_holes.is_some() || args.smooth_iters.is_some() || args.simplify_faces.is_some())
        && mesh.faces.is_empty()
    {
        return Err("triangle mesh operations require faces".into());
    }
    if let Some(ratio) = args.islands_ratio {
        if !ratio.is_finite() || ratio < 0.0 {
            return Err("island ratio must be finite and non-negative".into());
        }
        connectivity::remove_small_islands(&mut mesh, ratio);
    }
    if let Some(max_edges) = args.fill_holes {
        if max_edges < 3 {
            return Err("fill-holes max edges must be >= 3".into());
        }
        let filled = if args.curved_holes {
            holes::fill_curved(&mut mesh, max_edges)
        } else {
            holes::fill(&mut mesh, max_edges)
        };
        if filled > 0 {
            volpe_mesh::normals::compute(&mut mesh);
        }
    }
    if let Some(iters) = args.smooth_iters {
        smooth::taubin_pinned(&mut mesh, iters, 0.33, -0.34, args.pin_boundary);
        volpe_mesh::normals::compute(&mut mesh);
    }
    if let Some(target) = args.simplify_faces {
        if target < 4 {
            return Err("simplify target faces must be >= 4".into());
        }
        if mesh.faces.len() > target {
            let src_cols = mesh.colors.clone();
            let mut out = simplify::quadric(&mesh, target);
            if out.faces.is_empty() {
                return Err("simplification removed all faces".into());
            }
            if let Some(cols) = src_cols {
                let tree = KdTree::new(&mesh.positions);
                out.colors = Some(out.positions.iter().map(|&p| tree.nearest(p).map_or([200, 200, 200], |i| cols[i])).collect());
            }
            volpe_mesh::normals::compute(&mut out);
            mesh = out;
        }
    }
    if args.drop_floor {
        mesh = tools::drop_to_floor(&mesh);
    }
    mesh.validate().map_err(|e| e.to_string())?;
    write_mesh(&args.output, &mesh)?;
    Ok(MeshReport { vertices: mesh.vertex_count(), faces: mesh.faces.len() })
}

/// Examines a scan or model file, with its stored frames when they lie beside it.
pub fn check_scan(path: &Path) -> Result<quality::Check, String> {
    let mesh = read_mesh(path)?;
    let frames = frames::FrameSet::companion(path);
    let poses = if frames.exists() && frames != path { rescue::stored_poses(&frames).ok() } else { None };
    Ok(quality::check(&mesh, poses.as_deref()))
}

/// Accepts a scan file or its frame file and returns the latter.
fn frames_of(path: &Path) -> Result<PathBuf, String> {
    let frames = frames::FrameSet::companion(path);
    if frames.is_file() { Ok(frames) } else { Err(format!("{}: no stored frames beside this scan", path.display())) }
}

/// Repairs a doubled scan or combines several scans of one object, writing the
/// points and their frames.
pub fn repair_scans(scans: &[PathBuf], voxel: Option<f32>, output: &Path, progress: &dyn Fn(f32)) -> Result<rescue::Repaired, String> {
    if crate::ext(output) != "ply" {
        return Err("the output must be a .ply file".into());
    }
    let sources = scans.iter().map(|p| Ok(rescue::Source { frames: frames_of(p)?, place: None })).collect::<Result<Vec<_>, String>>()?;
    let beside = frames::FrameSet::companion(output);
    if sources.iter().any(|s| s.frames == beside) {
        return Err("the output would replace the frames of an original scan".into());
    }
    let done = rescue::repair(&sources, voxel, progress)?;
    done.save(output)?;
    Ok(done)
}

/// Fills only the missing areas of `main` with points of `donor`. Returns the
/// points added.
pub fn complete_scan(main: &Path, donor: &Path, output: &Path) -> Result<usize, String> {
    let (a, b) = (read_mesh(main)?, read_mesh(donor)?);
    let motion = align::search(&tools::to_cloud(&b), &tools::to_cloud(&a)).ok_or("no reliable overlap found between the scans")?.pose;
    let (mesh, added) = quality::complete(&a, &b, &motion)?;
    write_mesh(output, &mesh)?;
    Ok(added)
}

/// Removes background and loose pieces: parts smaller than `share` of the
/// largest one. Returns the points or triangles removed.
pub fn clean_scan(input: &Path, output: &Path, share: f64) -> Result<usize, String> {
    if !(0.0..=1.0).contains(&share) {
        return Err("the share must be between 0 and 1".into());
    }
    let mut mesh = read_mesh(input)?;
    let removed = quality::keep_main(&mut mesh, share);
    write_mesh(output, &mesh)?;
    Ok(removed)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AlignMethodCli {
    Fpfh,
    Fourpcs,
}

/// Arguments for [`align_meshes`].
#[derive(Debug, Clone)]
pub struct AlignArgs {
    pub fixed: PathBuf,
    pub moving: PathBuf,
    pub method: AlignMethodCli,
    pub radius: f32,
    pub refine: bool,
    pub output: Option<PathBuf>,
    pub merge: bool,
}

/// Registration outcome returned by [`align_meshes`].
#[derive(Debug, Clone)]
pub struct AlignReportCli {
    pub rmse: f64,
    pub matches: usize,
    pub inliers: usize,
    pub rotation_axis_angle: [f64; 3],
    pub translation: [f64; 3],
    pub written_vertices: usize,
    pub written_faces: usize,
}

/// Registers `moving` onto `fixed` via FPFH+RANSAC or 4PCS (+ optional ICP refine).
pub fn align_meshes(args: &AlignArgs) -> Result<AlignReportCli, String> {
    if !args.radius.is_finite() || args.radius <= 0.0 {
        return Err("alignment radius/delta must be finite and positive".into());
    }
    let fixed_mesh = read_mesh(&args.fixed)?;
    let moving_mesh = read_mesh(&args.moving)?;
    let dst = tools::to_cloud(&fixed_mesh);
    let src = tools::to_cloud(&moving_mesh);
    let res = match args.method {
        AlignMethodCli::Fpfh => {
            let p = global::GlobalParams { feature_radius: args.radius, refine: args.refine, ..Default::default() };
            align::auto(&src, &dst, &p)
        }
        AlignMethodCli::Fourpcs => {
            let p = global::FourpcsParams { delta: args.radius, refine: args.refine, ..Default::default() };
            global::fourpcs(&src, &dst, &p)
        }
    }
    .ok_or_else(|| "registration failed: insufficient geometric matches".to_string())?;

    let mut written_vertices = 0;
    let mut written_faces = 0;
    if let Some(out_path) = &args.output {
        let placed = tools::transform(&moving_mesh, &res.pose);
        let final_mesh = if args.merge {
            tools::merge(&fixed_mesh, &placed)
        } else {
            placed
        };
        written_vertices = final_mesh.vertex_count();
        written_faces = final_mesh.faces.len();
        write_mesh(out_path, &final_mesh)?;
    }

    Ok(AlignReportCli {
        rmse: res.rmse,
        matches: res.matches,
        inliers: res.inliers,
        rotation_axis_angle: res.pose.to_rodrigues_trans().0,
        translation: res.pose.trans,
        written_vertices,
        written_faces,
    })
}

/// Arguments for [`measure_mesh`].
#[derive(Debug, Clone)]
pub struct MeasureArgs {
    pub input: PathBuf,
    pub section_plane: Option<([f64; 3], [f64; 3])>,
    pub thickness: bool,
    pub curvature: bool,
}

/// Inspection measurements computed by [`measure_mesh`].
#[derive(Debug, Clone)]
pub struct MeasureReport {
    pub surface_area_mm2: f64,
    pub volume_mm3: f64,
    pub bbox_min: Option<[f32; 3]>,
    pub bbox_max: Option<[f32; 3]>,
    pub section_loops: Option<usize>,
    pub section_area_mm2: Option<f64>,
    pub section_perimeter_mm: Option<f64>,
    pub thickness_min_max_mean: Option<(f64, f64, f64)>,
    pub curvature_mean_max_abs: Option<(f64, f64)>,
}

/// Measures whole-mesh geometry, planar cross-section, thickness, and curvature.
pub fn measure_mesh(args: &MeasureArgs) -> Result<MeasureReport, String> {
    let mesh = read_mesh(&args.input)?;
    let bbox = measure::bounding_box(&mesh);
    let mut section_loops = None;
    let mut section_area_mm2 = None;
    let mut section_perimeter_mm = None;
    if let Some((pt, nrm)) = args.section_plane {
        if nrm.iter().all(|&c| c == 0.0) || !pt.iter().chain(&nrm).all(|v| v.is_finite()) {
            return Err("invalid section plane".into());
        }
        let segs = measure::plane_section(&mesh, pt, nrm);
        let loops = measure::section_loops(&segs);
        let area: f64 = loops.iter().map(|lp| measure::polygon_area(lp)).sum();
        let perim: f64 = loops.iter().map(|lp| measure::loop_perimeter(lp)).sum();
        section_loops = Some(loops.len());
        section_area_mm2 = Some(area);
        section_perimeter_mm = Some(perim);
    }
    let thickness_min_max_mean = if args.thickness && !mesh.faces.is_empty() {
        let vals: Vec<f64> = metrics::face_thickness(&mesh).into_iter().flatten().collect();
        if vals.is_empty() {
            None
        } else {
            let lo = vals.iter().copied().fold(f64::INFINITY, f64::min);
            let hi = vals.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let mean = vals.iter().sum::<f64>() / vals.len() as f64;
            Some((lo, hi, mean))
        }
    } else {
        None
    };
    let curvature_mean_max_abs = if args.curvature && !mesh.faces.is_empty() {
        let ks = metrics::principal_curvature(&mesh);
        if ks.is_empty() {
            None
        } else {
            let max_abs = ks.iter().map(|c| c.k1.abs().max(c.k2.abs())).fold(0.0f64, f64::max);
            let mean = ks.iter().map(|c| c.mean).sum::<f64>() / ks.len() as f64;
            Some((mean, max_abs))
        }
    } else {
        None
    };
    Ok(MeasureReport {
        surface_area_mm2: split::surface_area(&mesh),
        volume_mm3: split::volume(&mesh),
        bbox_min: bbox.map(|(lo, _)| lo),
        bbox_max: bbox.map(|(_, hi)| hi),
        section_loops,
        section_area_mm2,
        section_perimeter_mm,
        thickness_min_max_mean,
        curvature_mean_max_abs,
    })
}

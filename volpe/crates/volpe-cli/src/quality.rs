//! How good a scan is, and simple ways to clean and complete it.

use std::collections::{HashMap, HashSet};

use volpe_geom::{kdtree::KdTree, linalg::{self, V3}, pose::Pose};
use volpe_io::Mesh;
use volpe_mesh::{select, tools};

/// Points looked at when a figure is only estimated.
const PROBES: usize = 6000;

/// Groups points that are connected through cells of the given size.
pub fn parts(points: &[[f32; 3]], cell: f32) -> Vec<Vec<usize>> {
    let mut cells: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
    for (i, p) in points.iter().enumerate() {
        cells.entry(p.map(|c| (c / cell).floor() as i32)).or_default().push(i);
    }
    let mut starts: Vec<[i32; 3]> = cells.keys().copied().collect();
    starts.sort_unstable();
    let mut found = Vec::new();
    for start in starts {
        let Some(mut part) = cells.remove(&start) else { continue };
        let mut open = vec![start];
        while let Some([x, y, z]) = open.pop() {
            for i in 0..27 {
                let next = [x + i % 3 - 1, y + i / 3 % 3 - 1, z + i / 9 - 1];
                if let Some(more) = cells.remove(&next) {
                    part.extend(more);
                    open.push(next);
                }
            }
        }
        found.push(part);
    }
    found
}

fn wide(p: [f32; 3]) -> V3 {
    p.map(f64::from)
}

/// Typical distance between neighboring points.
pub fn spacing(points: &[[f32; 3]]) -> f32 {
    let tree = KdTree::new(points);
    let mut gaps: Vec<f64> = points.iter().step_by(points.len().div_ceil(500).max(1)).filter_map(|&p| {
        let near = tree.k_nearest(p, 5);
        near.iter().map(|&i| linalg::dist(wide(points[i]), wide(p))).max_by(f64::total_cmp)
    }).collect();
    if gaps.is_empty() {
        return 1.0;
    }
    gaps.sort_by(f64::total_cmp);
    (gaps[gaps.len() / 2] as f32).max(1e-3)
}

/// Share of the surface that has a second, parallel layer 2 to 9 mm away and
/// facing the same way: the mark of an object recorded twice. Real walls do
/// not count, because their two sides face opposite ways.
pub fn doubled(mesh: &Mesh) -> Option<f64> {
    let normals = mesh.normals.as_ref().filter(|n| n.len() == mesh.positions.len())?;
    if mesh.positions.len() < 200 {
        return None;
    }
    let reach = f64::from(spacing(&mesh.positions) * 1.2).max(0.8);
    let tree = KdTree::new(&mesh.positions);
    let probes: Vec<usize> = (0..mesh.positions.len()).step_by(mesh.positions.len().div_ceil(PROBES)).collect();
    let hits = probes.iter().filter(|&&i| {
        let (p, n) = (wide(mesh.positions[i]), wide(normals[i]));
        (2..=9).flat_map(|d| [f64::from(d), -f64::from(d)]).any(|d| {
            let q = linalg::add(p, linalg::scale(n, d)).map(|c| c as f32);
            tree.nearest_within(q, reach).is_some_and(|j| linalg::dot(n, wide(normals[j])) > 0.9)
        })
    }).count();
    Some(hits as f64 / probes.len() as f64)
}

/// Keeps the connected parts that hold at least `share` of the largest one:
/// background, fingers and specks around the object go. Returns how many
/// points or triangles were removed.
pub fn keep_main(mesh: &mut Mesh, share: f64) -> usize {
    if mesh.positions.is_empty() {
        return 0;
    }
    if !mesh.faces.is_empty() {
        let before = mesh.faces.len();
        let regions = volpe_mesh::connectivity::regions(mesh);
        let areas: Vec<f64> = regions.iter().map(|r| volpe_mesh::connectivity::area(mesh, r)).collect();
        let largest = areas.iter().copied().fold(0.0, f64::max);
        let faces: Vec<usize> = regions.into_iter().zip(areas).filter(|(_, a)| *a >= share * largest).flat_map(|(r, _)| r).collect();
        *mesh = volpe_mesh::connectivity::submesh(mesh, &faces);
        return before - mesh.faces.len();
    }
    let found = parts(&mesh.positions, 2.0 * spacing(&mesh.positions));
    let largest = found.iter().map(Vec::len).max().unwrap_or(0);
    let mut keep = vec![false; mesh.positions.len()];
    for part in found.into_iter().filter(|p| p.len() as f64 >= share * largest as f64) {
        part.into_iter().for_each(|i| keep[i] = true);
    }
    let removed = keep.iter().filter(|k| !**k).count();
    if removed > 0 {
        *mesh = select::extract(mesh, &keep);
    }
    removed
}

/// Adds to `main` only what it lacks, taken from `donor`. Both are point
/// clouds; `motion` places the donor on the main scan. The donor bends slightly
/// near the seam so that no step remains. Returns the points added.
pub fn complete(main: &Mesh, donor: &Mesh, motion: &Pose) -> Result<(Mesh, usize), String> {
    if !main.faces.is_empty() || !donor.faces.is_empty() {
        return Err("both scans must be point clouds, before a surface is built".into());
    }
    let (Some(normals), Some(donor_normals)) = (&main.normals, &donor.normals) else {
        return Err("both scans need surface directions (normals)".into());
    };
    if main.positions.len() < 100 || donor.positions.len() < 100 {
        return Err("the scans hold too few points".into());
    }
    let placed = tools::transform(donor, motion);
    let gap = f64::from(spacing(&main.positions).max(spacing(&donor.positions))) * 1.3;
    let tree = KdTree::new(&main.positions);
    let turned: Vec<V3> = donor_normals.iter().map(|&n| motion.apply_vec(wide(n))).collect();
    let near: Vec<Option<usize>> = placed.positions.iter().map(|&p| tree.nearest_within(p, gap.max(2.5))).collect();
    // Where both scans saw the surface, how far apart are they?
    let (mut spots, mut misses, mut tones) = (Vec::new(), Vec::new(), Vec::new());
    let light = |c: [u8; 3]| c.iter().map(|&v| f64::from(v)).sum::<f64>();
    for (i, hit) in near.iter().enumerate() {
        let Some(j) = *hit else { continue };
        let n = wide(normals[j]);
        if linalg::dot(n, turned[i]) < 0.7 {
            continue;
        }
        spots.push(placed.positions[i]);
        misses.push(linalg::scale(n, linalg::dot(linalg::sub(wide(main.positions[j]), wide(placed.positions[i])), n)));
        if let (Some(a), Some(b)) = (&main.colors, &donor.colors) {
            if light(b[i]) > 24.0 {
                tones.push(light(a[j]) / light(b[i]));
            }
        }
    }
    if (spots.len() as f64) < 0.10 * placed.positions.len() as f64 {
        return Err("the scans hardly overlap: align them first".into());
    }
    tones.sort_by(f64::total_cmp);
    let tone = tones.get(tones.len() / 2).copied().unwrap_or(1.0);
    let seam = KdTree::new(&spots);
    let mut keep = vec![false; placed.positions.len()];
    let mut added = placed.clone();
    for i in 0..placed.positions.len() {
        let p = placed.positions[i];
        let around = seam.k_nearest(p, 24);
        let distance = around.iter().map(|&j| linalg::dist(wide(spots[j]), wide(p))).fold(f64::INFINITY, f64::min);
        let (mut sum, mut total) = ([0.0; 3], 1e-9);
        for &j in &around {
            let w = (-((linalg::dist(wide(spots[j]), wide(p)) - distance) / 4.0).powi(2)).exp();
            sum = linalg::add(sum, linalg::scale(misses[j], w));
            total += w;
        }
        let fade = (-(distance / 15.0).powi(2)).exp();
        let q = linalg::add(wide(p), linalg::scale(sum, fade / total)).map(|c| c as f32);
        added.positions[i] = q;
        keep[i] = tree.nearest_within(q, gap).is_none();
    }
    if let Some(colors) = &mut added.colors {
        colors.iter_mut().flatten().for_each(|v| *v = (f64::from(*v) * tone).round().clamp(0.0, 255.0) as u8);
    }
    let mut patch = select::extract(&added, &keep);
    // Small leftovers are noise along the seam.
    let mut solid = vec![false; patch.positions.len()];
    for part in parts(&patch.positions, 2.0 * gap as f32).into_iter().filter(|p| p.len() >= 40) {
        part.into_iter().for_each(|i| solid[i] = true);
    }
    patch = select::extract(&patch, &solid);
    let count = patch.positions.len();
    Ok((if count == 0 { main.clone() } else { tools::merge(main, &patch) }, count))
}

/// What [`check`] found.
#[derive(Debug, Clone, Default)]
pub struct Check {
    pub points: usize,
    pub triangles: usize,
    pub size_mm: [f32; 3],
    /// Typical distance between points, in millimetres.
    pub spacing_mm: f32,
    /// Share of the surface recorded twice, when it can be told.
    pub doubled: Option<f64>,
    /// Connected parts besides the main one, and their share of the scan.
    pub loose_parts: usize,
    pub loose_share: f64,
    /// Open edges of a surface.
    pub open_edges: usize,
    /// Stored frames and sudden jumps between them.
    pub frames: Option<(usize, usize)>,
    pub advice: Vec<Advice>,
}

/// What to do next.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Advice {
    Repair,
    ScanAgain,
    RemoveLoose,
    CloseHoles,
    MoveSlower,
    Good,
}

impl Advice {
    pub fn text(self) -> &'static str {
        match self {
            Self::Repair => "part of the object was recorded twice: repair the scan",
            Self::ScanAgain => "part of the object was recorded twice and no frames are stored: scan it again",
            Self::RemoveLoose => "background or loose pieces are left: remove them",
            Self::CloseHoles => "the surface is open: complete it with another scan or close the holes",
            Self::MoveSlower => "the scan was made with quick movements: move slower next time",
            Self::Good => "nothing to correct",
        }
    }
}

/// Examines a scan or model, with the poses of its stored frames when there are any.
pub fn check(mesh: &Mesh, poses: Option<&[Pose]>) -> Check {
    let mut out = Check { points: mesh.positions.len(), triangles: mesh.faces.len(), ..Check::default() };
    if mesh.positions.is_empty() {
        return out;
    }
    if let Some((lo, hi)) = volpe_mesh::measure::bounding_box(mesh) {
        out.size_mm = std::array::from_fn(|i| hi[i] - lo[i]);
    }
    out.spacing_mm = spacing(&mesh.positions);
    out.doubled = doubled(mesh);
    let groups = parts(&mesh.positions, 2.0 * out.spacing_mm);
    let largest = groups.iter().map(Vec::len).max().unwrap_or(0);
    let seen: HashSet<usize> = groups.iter().map(Vec::len).filter(|n| *n < largest).collect();
    out.loose_parts = if seen.is_empty() { 0 } else { groups.iter().filter(|g| g.len() < largest && g.len() >= 10).count() };
    out.loose_share = 1.0 - largest as f64 / mesh.positions.len() as f64;
    if !mesh.faces.is_empty() {
        out.open_edges = volpe_mesh::boundary_edges(mesh).len();
    }
    out.frames = poses.map(|p| (p.len(), crate::reconstruct::repair::jumps(p).len()));
    if out.doubled.is_some_and(|d| d > 0.03) {
        out.advice.push(if poses.is_some() { Advice::Repair } else { Advice::ScanAgain });
    }
    if out.loose_share > 0.01 {
        out.advice.push(Advice::RemoveLoose);
    }
    if out.open_edges > 0 {
        out.advice.push(Advice::CloseHoles);
    }
    if out.frames.is_some_and(|(n, jumps)| jumps * 20 > n) {
        out.advice.push(Advice::MoveSlower);
    }
    if out.advice.is_empty() {
        out.advice.push(Advice::Good);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Upper half of a ball, `cut` leaves out what lies beyond it along x.
    fn dome(radius: f32, cut: f32) -> Mesh {
        let mut mesh = Mesh { normals: Some(Vec::new()), ..Mesh::default() };
        for i in 0..160 {
            for j in 0..60 {
                let (a, b) = (i as f32 * std::f32::consts::TAU / 160.0, j as f32 * std::f32::consts::FRAC_PI_2 / 60.0);
                let n = [b.sin() * a.cos(), b.sin() * a.sin(), b.cos()];
                if n[0] * radius < cut {
                    mesh.positions.push(n.map(|c| c * radius));
                    mesh.normals.as_mut().unwrap().push(n);
                }
            }
        }
        mesh
    }

    #[test]
    fn a_second_layer_is_noticed_and_a_wall_is_not() {
        let one = dome(40.0, 99.0);
        assert!(doubled(&one).unwrap() < 0.01);
        let two = tools::merge(&one, &dome(44.0, 99.0));
        assert!(doubled(&two).unwrap() > 0.9);
        let mut inside = dome(37.0, 99.0);
        inside.normals.as_mut().unwrap().iter_mut().flatten().for_each(|c| *c = -*c);
        assert!(doubled(&tools::merge(&one, &inside)).unwrap() < 0.01);
    }

    #[test]
    fn only_the_missing_side_is_added() {
        let (main, donor) = (dome(40.0, 10.0), dome(40.0, 99.0));
        let away = Pose::from_rodrigues_trans([0.0, 0.0, 0.4], [30.0, 5.0, 1.0]);
        let moved = tools::transform(&donor, &away);
        let (full, added) = complete(&main, &moved, &away.inverse()).unwrap();
        let missing = donor.positions.iter().filter(|p| p[0] >= 10.0).count();
        assert!(added > missing * 8 / 10 && added <= missing, "{added} of {missing}");
        assert!(doubled(&full).unwrap() < 0.02);
        assert!(complete(&main, &donor, &Pose::from_rodrigues_trans([0.0; 3], [500.0, 0.0, 0.0])).is_err());
    }

    #[test]
    fn the_background_goes_and_the_object_stays() {
        let mut mesh = dome(40.0, 99.0);
        let count = mesh.positions.len();
        let far = tools::transform(&dome(9.0, 99.0), &Pose::from_rodrigues_trans([0.0; 3], [120.0, 0.0, 0.0]));
        let far = select::extract(&far, &(0..far.positions.len()).map(|i| i % 9 == 0).collect::<Vec<_>>());
        mesh = tools::merge(&mesh, &far);
        assert!(check(&mesh, None).advice.contains(&Advice::RemoveLoose));
        assert_eq!(keep_main(&mut mesh, 0.2), far.positions.len());
        assert_eq!(mesh.positions.len(), count);
    }
}

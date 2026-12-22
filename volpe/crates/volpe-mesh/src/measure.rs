//! Measurement on triangle meshes for Volpe Studio.
//!
//! Ray/triangle picking (Moller-Trumbore), nearest ray/mesh hit, point-to-point
//! distance, planar cross-section segments and closed-polygon area. Volume and
//! surface area live in `split`. Hand-rolled on `volpe-geom`; no external deps.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

use volpe_geom::linalg::{self, V3};
use volpe_io::Mesh;

/// A ray hit: distance along the ray, face index and the hit point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hit {
    /// Parametric distance along the (unnormalized) ray direction.
    pub t: f64,
    /// Index of the intersected face.
    pub face: usize,
    /// World-space intersection point.
    pub point: V3,
}

fn v3(p: [f32; 3]) -> V3 {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

/// Moller-Trumbore ray/triangle intersection. Returns the parametric distance
/// `t >= 0` along `dir` where the ray meets the triangle, or `None` when parallel
/// or outside. `dir` need not be normalized; `t` is in units of `dir`.
pub fn ray_triangle(orig: V3, dir: V3, a: V3, b: V3, c: V3) -> Option<f64> {
    let e1 = linalg::sub(b, a);
    let e2 = linalg::sub(c, a);
    let pvec = linalg::cross(dir, e2);
    let det = linalg::dot(e1, pvec);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv = 1.0 / det;
    let tvec = linalg::sub(orig, a);
    let u = linalg::dot(tvec, pvec) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let qvec = linalg::cross(tvec, e1);
    let v = linalg::dot(dir, qvec) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = linalg::dot(e2, qvec) * inv;
    if t >= 0.0 {
        Some(t)
    } else {
        None
    }
}

/// Nearest forward ray/mesh intersection over all faces, or `None` when the ray
/// misses. Back faces are hit too (no culling), so closed surfaces pick the
/// entry point.
pub fn ray_mesh(orig: V3, dir: V3, mesh: &Mesh) -> Option<Hit> {
    let mut best: Option<Hit> = None;
    for (fi, f) in mesh.faces.iter().enumerate() {
        let a = v3(mesh.positions[f[0] as usize]);
        let b = v3(mesh.positions[f[1] as usize]);
        let c = v3(mesh.positions[f[2] as usize]);
        if let Some(t) = ray_triangle(orig, dir, a, b, c) {
            if best.map(|h| t < h.t).unwrap_or(true) {
                best = Some(Hit { t, face: fi, point: linalg::add(orig, linalg::scale(dir, t)) });
            }
        }
    }
    best
}

/// Euclidean distance between two mesh-space points.
pub fn distance(a: [f32; 3], b: [f32; 3]) -> f64 {
    linalg::dist(v3(a), v3(b))
}

/// Cross-section of a mesh by a plane: one segment per face that straddles the
/// plane, as pairs of world points. Segments chain into the section polyline.
pub fn plane_section(mesh: &Mesh, point: V3, normal: V3) -> Vec<[V3; 2]> {
    let n = linalg::normalize(normal);
    let signed = |p: V3| linalg::dot(linalg::sub(p, point), n);
    let mut out = Vec::new();
    for f in &mesh.faces {
        let p = [v3(mesh.positions[f[0] as usize]), v3(mesh.positions[f[1] as usize]), v3(mesh.positions[f[2] as usize])];
        let d = [signed(p[0]), signed(p[1]), signed(p[2])];
        let mut pts = Vec::new();
        for k in 0..3 {
            let (i, j) = (k, (k + 1) % 3);
            if (d[i] > 0.0 && d[j] < 0.0) || (d[i] < 0.0 && d[j] > 0.0) {
                let t = d[i] / (d[i] - d[j]);
                pts.push(linalg::add(p[i], linalg::scale(linalg::sub(p[j], p[i]), t)));
            } else if d[i] == 0.0 {
                pts.push(p[i]);
            }
        }
        pts.dedup_by(|a, b| linalg::dist(*a, *b) < 1e-9);
        if pts.len() >= 2 {
            out.push([pts[0], pts[1]]);
        }
    }
    out
}

/// Area of a closed planar polygon via Newell's method: half the magnitude of
/// the summed edge cross products. Vertices are ordered around the loop. Works
/// for any plane orientation; near-planar loops give the projected area.
pub fn polygon_area(loop_pts: &[V3]) -> f64 {
    if loop_pts.len() < 3 {
        return 0.0;
    }
    let mut nx = 0.0;
    let mut ny = 0.0;
    let mut nz = 0.0;
    for i in 0..loop_pts.len() {
        let a = loop_pts[i];
        let b = loop_pts[(i + 1) % loop_pts.len()];
        nx += (a[1] - b[1]) * (a[2] + b[2]);
        ny += (a[2] - b[2]) * (a[0] + b[0]);
        nz += (a[0] - b[0]) * (a[1] + b[1]);
    }
    0.5 * (nx * nx + ny * ny + nz * nz).sqrt()
}

/// Chains unordered cross-section segments into one ordered polyline loop by
/// matching shared endpoints within a small tolerance. Greedy walk from the
/// first segment; returns the open chain when the segments do not close. The
/// duplicated closing vertex is dropped so the result feeds `polygon_area`.
pub fn section_loop(segs: &[[V3; 2]]) -> Vec<V3> {
    if segs.is_empty() {
        return Vec::new();
    }
    let eps = 1e-6;
    let mut used = vec![false; segs.len()];
    let mut pts = vec![segs[0][0], segs[0][1]];
    used[0] = true;
    loop {
        let tail = *pts.last().unwrap();
        let mut found = false;
        for i in 0..segs.len() {
            if used[i] {
                continue;
            }
            let [a, b] = segs[i];
            if linalg::dist(tail, a) < eps {
                pts.push(b);
                used[i] = true;
                found = true;
                break;
            }
            if linalg::dist(tail, b) < eps {
                pts.push(a);
                used[i] = true;
                found = true;
                break;
            }
        }
        if !found {
            break;
        }
    }
    if pts.len() > 1 && linalg::dist(pts[0], *pts.last().unwrap()) < eps {
        pts.pop();
    }
    pts
}

/// Chains unordered cross-section segments into all connected polyline loops (or open chains).
pub fn section_loops(segs: &[[V3; 2]]) -> Vec<Vec<V3>> {
    if segs.is_empty() {
        return Vec::new();
    }
    let eps = 1e-6;
    let mut used = vec![false; segs.len()];
    let mut loops = Vec::new();
    for start in 0..segs.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let mut pts = vec![segs[start][0], segs[start][1]];
        loop {
            let tail = *pts.last().unwrap();
            let mut found = false;
            for i in 0..segs.len() {
                if used[i] {
                    continue;
                }
                let [a, b] = segs[i];
                if linalg::dist(tail, a) < eps {
                    pts.push(b);
                    used[i] = true;
                    found = true;
                    break;
                }
                if linalg::dist(tail, b) < eps {
                    pts.push(a);
                    used[i] = true;
                    found = true;
                    break;
                }
            }
            if !found {
                break;
            }
        }
        if pts.len() > 1 && linalg::dist(pts[0], *pts.last().unwrap()) < eps {
            pts.pop();
        }
        loops.push(pts);
    }
    loops
}

/// Shortest path along the surface between two surface points, restricted to the
/// cut made by the plane that contains both points and the `up` direction (usually
/// the surface normal between them). Returns the ordered polyline including both
/// endpoints, or `None` when the cut does not connect them.
pub fn surface_path(mesh: &Mesh, a: V3, b: V3, up: V3) -> Option<Vec<V3>> {
    let chord = linalg::sub(b, a);
    let normal = linalg::cross(chord, up);
    if linalg::norm2(chord) < 1e-18 || linalg::norm2(normal) < 1e-18 {
        return None;
    }
    let segs = plane_section(mesh, a, normal);
    let mut ids: HashMap<[i64; 3], usize> = HashMap::new();
    let mut nodes: Vec<V3> = Vec::new();
    let mut links: Vec<Vec<usize>> = Vec::new();
    let mut edges = Vec::with_capacity(segs.len());
    for seg in &segs {
        let mut pair = [0usize; 2];
        for (slot, p) in pair.iter_mut().zip(seg) {
            let key = p.map(|c| (c * 1e4).round() as i64);
            *slot = *ids.entry(key).or_insert_with(|| {
                nodes.push(*p);
                links.push(Vec::new());
                nodes.len() - 1
            });
        }
        if pair[0] != pair[1] {
            links[pair[0]].push(pair[1]);
            links[pair[1]].push(pair[0]);
            edges.push(pair);
        }
    }
    let nearest_edge = |p: V3| {
        edges.iter().min_by(|x, y| {
            segment_distance(p, nodes[x[0]], nodes[x[1]]).total_cmp(&segment_distance(p, nodes[y[0]], nodes[y[1]]))
        }).copied()
    };
    let (start_edge, end_edge) = (nearest_edge(a)?, nearest_edge(b)?);
    if start_edge == end_edge {
        return Some(vec![a, b]);
    }
    // Dijkstra over the cut polyline, entered from `a` and left towards `b`.
    let mut dist = vec![f64::INFINITY; nodes.len()];
    let mut prev = vec![usize::MAX; nodes.len()];
    let mut heap = BinaryHeap::new();
    for i in start_edge {
        dist[i] = linalg::dist(a, nodes[i]);
        heap.push(Reverse((OrdF64(dist[i]), i)));
    }
    while let Some(Reverse((OrdF64(d), i))) = heap.pop() {
        if d > dist[i] {
            continue;
        }
        for &j in &links[i] {
            let next = d + linalg::dist(nodes[i], nodes[j]);
            if next < dist[j] {
                dist[j] = next;
                prev[j] = i;
                heap.push(Reverse((OrdF64(next), j)));
            }
        }
    }
    let exit = end_edge.into_iter()
        .min_by(|&i, &j| (dist[i] + linalg::dist(nodes[i], b)).total_cmp(&(dist[j] + linalg::dist(nodes[j], b))))
        .filter(|&i| dist[i].is_finite())?;
    let mut path = vec![b];
    let mut at = exit;
    while at != usize::MAX {
        path.push(nodes[at]);
        at = prev[at];
    }
    path.push(a);
    path.reverse();
    Some(path)
}

fn segment_distance(p: V3, a: V3, b: V3) -> f64 {
    let ab = linalg::sub(b, a);
    let len2 = linalg::norm2(ab);
    let t = if len2 > 0.0 { (linalg::dot(linalg::sub(p, a), ab) / len2).clamp(0.0, 1.0) } else { 0.0 };
    linalg::dist(p, linalg::add(a, linalg::scale(ab, t)))
}

#[derive(PartialEq)]
struct OrdF64(f64);
impl Eq for OrdF64 {}
impl PartialOrd for OrdF64 {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for OrdF64 {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

/// Sum of segment lengths along an open polyline.
pub fn polyline_length(pts: &[V3]) -> f64 {
    pts.windows(2).map(|w| linalg::dist(w[0], w[1])).sum()
}

/// Interior angle at `vertex` (in degrees, `[0, 180]`) between rays to `a` and `b`.
pub fn angle_deg(a: V3, vertex: V3, b: V3) -> Option<f64> {
    let u = linalg::sub(a, vertex);
    let v = linalg::sub(b, vertex);
    let lu = linalg::norm(u);
    let lv = linalg::norm(v);
    if lu < 1e-12 || lv < 1e-12 {
        return None;
    }
    let cos = (linalg::dot(u, v) / (lu * lv)).clamp(-1.0, 1.0);
    Some(cos.acos().to_degrees())
}

/// Axis-aligned bounding box `(min, max)` over finite vertex positions, or `None` if empty.
pub fn bounding_box(mesh: &Mesh) -> Option<([f32; 3], [f32; 3])> {
    let mut lo = [f32::INFINITY; 3];
    let mut hi = [f32::NEG_INFINITY; 3];
    let mut any = false;
    for &p in &mesh.positions {
        if !p.iter().all(|v| v.is_finite()) {
            continue;
        }
        any = true;
        for a in 0..3 {
            lo[a] = lo[a].min(p[a]);
            hi[a] = hi[a].max(p[a]);
        }
    }
    any.then_some((lo, hi))
}

/// Unsigned perpendicular distance from point `p` to plane `(plane_pt, plane_normal)`.
pub fn point_to_plane_distance(p: V3, plane_pt: V3, plane_normal: V3) -> f64 {
    let len = linalg::norm(plane_normal);
    if len < 1e-12 {
        return 0.0;
    }
    linalg::dot(linalg::sub(p, plane_pt), linalg::scale(plane_normal, 1.0 / len)).abs()
}

/// Perimeter of a closed loop: summed edge lengths including the closing edge.
pub fn loop_perimeter(loop_pts: &[V3]) -> f64 {
    if loop_pts.len() < 2 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..loop_pts.len() {
        sum += linalg::dist(loop_pts[i], loop_pts[(i + 1) % loop_pts.len()]);
    }
    sum
}

/// One recorded measurement. `value_mm` is in millimetres raised to `dim`
/// (1 = length, 2 = area, 3 = volume); `detail` is a free-text annotation.
#[derive(Debug, Clone, PartialEq)]
pub struct Measurement {
    pub kind: String,
    pub value_mm: f64,
    pub dim: u32,
    pub detail: String,
}

fn csv_field(s: &str) -> String {
    if s.contains(',') || s.contains('"') || s.contains('\n') {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_string()
    }
}

fn unit_label(suffix: &str, dim: u32) -> String {
    match dim {
        0 => "deg".to_string(),
        2 => format!("{suffix}2"),
        3 => format!("{suffix}3"),
        _ => suffix.to_string(),
    }
}

/// Renders measurements as CSV: `kind,value,unit,detail`. Values are converted
/// from millimetres by `mm_per_unit` raised to the measurement dimension, so an
/// inch export divides lengths by 25.4, areas by 25.4^2 and volumes by 25.4^3.
pub fn measurements_csv(rows: &[Measurement], mm_per_unit: f64, suffix: &str) -> String {
    let mut out = String::from("kind,value,unit,detail\n");
    for r in rows {
        let scale = mm_per_unit.powi(r.dim as i32);
        let value = if scale > 0.0 { r.value_mm / scale } else { r.value_mm };
        out.push_str(&format!(
            "{},{:.6},{},{}\n",
            csv_field(&r.kind),
            value,
            unit_label(suffix, r.dim),
            csv_field(&r.detail)
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quad() -> Mesh {
        // unit square in the z=0 plane, two triangles
        Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 1, 2], [0, 2, 3]],
        }
    }

    #[test]
    fn ray_hits_triangle() {
        let t = ray_triangle([0.25, 0.25, 1.0], [0.0, 0.0, -1.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        assert!(t.is_some());
        assert!((t.unwrap() - 1.0).abs() < 1e-9);
    }

    #[test]
    fn ray_misses_outside() {
        assert!(ray_triangle([2.0, 2.0, 1.0], [0.0, 0.0, -1.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]).is_none());
    }

    #[test]
    fn ray_parallel_is_none() {
        assert!(ray_triangle([0.25, 0.25, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]).is_none());
    }

    #[test]
    fn ray_mesh_picks_nearest() {
        let m = quad();
        let hit = ray_mesh([0.5, 0.5, 2.0], [0.0, 0.0, -1.0], &m).expect("hit");
        assert!((hit.t - 2.0).abs() < 1e-9);
        assert!((hit.point[2]).abs() < 1e-9);
        assert!(ray_mesh([0.5, 0.5, 2.0], [0.0, 0.0, 1.0], &m).is_none());
    }

    #[test]
    fn distance_matches() {
        assert!((distance([0.0, 0.0, 0.0], [3.0, 4.0, 0.0]) - 5.0).abs() < 1e-9);
    }

    #[test]
    fn plane_section_of_square() {
        let m = quad();
        // vertical plane x=0.5 cuts the square into a segment along y
        let segs = plane_section(&m, [0.5, 0.0, 0.0], [1.0, 0.0, 0.0]);
        assert!(!segs.is_empty());
        for s in &segs {
            assert!((s[0][0] - 0.5).abs() < 1e-9);
            assert!((s[1][0] - 0.5).abs() < 1e-9);
        }
    }

    #[test]
    fn polygon_area_unit_square() {
        let sq = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]];
        assert!((polygon_area(&sq) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn polygon_area_other_plane() {
        // unit square in the y-z plane (x=0): Newell handles any orientation
        let sq = [[0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 1.0, 1.0], [0.0, 0.0, 1.0]];
        assert!((polygon_area(&sq) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn section_loop_chains_unordered_segments() {
        // four edges of a unit square, shuffled and with flipped endpoints
        let segs = [
            [[1.0, 0.0, 0.0], [1.0, 1.0, 0.0]],
            [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            [[0.0, 1.0, 0.0], [0.0, 0.0, 0.0]],
            [[1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
        ];
        let lp = section_loop(&segs);
        assert_eq!(lp.len(), 4);
        assert!((polygon_area(&lp) - 1.0).abs() < 1e-9);
        assert!((loop_perimeter(&lp) - 4.0).abs() < 1e-9);
    }

    #[test]
    fn section_loop_empty_and_open() {
        assert!(section_loop(&[]).is_empty());
        // two segments that do not close stay an open chain of 3 points
        let segs = [[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], [[1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]];
        assert_eq!(section_loop(&segs).len(), 3);
    }

    #[test]
    fn csv_converts_units_by_dimension() {
        let rows = [
            Measurement { kind: "distance".into(), value_mm: 25.4, dim: 1, detail: "a,b".into() },
            Measurement { kind: "area".into(), value_mm: 25.4 * 25.4, dim: 2, detail: String::new() },
            Measurement { kind: "volume".into(), value_mm: 25.4f64.powi(3), dim: 3, detail: "say \"hi\"".into() },
        ];
        let csv = measurements_csv(&rows, 25.4, "in");
        let lines: Vec<&str> = csv.lines().collect();
        assert_eq!(lines[0], "kind,value,unit,detail");
        assert_eq!(lines[1], "distance,1.000000,in,\"a,b\"");
        assert_eq!(lines[2], "area,1.000000,in2,");
        assert_eq!(lines[3], "volume,1.000000,in3,\"say \"\"hi\"\"\"");
        // millimetre export keeps the raw values
        let mm = measurements_csv(&rows[..1], 1.0, "mm");
        assert!(mm.contains("distance,25.400000,mm,"));
        // angles are never scaled by the length unit
        let angle = Measurement { kind: "angle".into(), value_mm: 90.0, dim: 0, detail: String::new() };
        assert!(measurements_csv(&[angle], 25.4, "in").contains("angle,90.000000,deg,"));
    }

    #[test]
    fn surface_path_goes_over_a_cube_edge() {
        // Unit cube: from the middle of the top face to the middle of the +X face.
        let positions = (0..8).map(|i| [(i & 1) as f32, (i >> 1 & 1) as f32, (i >> 2 & 1) as f32]).collect();
        let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        let faces = quads.iter().flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]).collect();
        let cube = Mesh { positions, faces, ..Mesh::default() };
        let (a, b) = ([0.5, 0.45, 1.0], [1.0, 0.45, 0.5]);
        let path = surface_path(&cube, a, b, [1.0, 0.0, 1.0]).unwrap();
        assert!((polyline_length(&path) - 1.0).abs() < 1e-3, "{path:?}");
        assert_eq!((path[0], *path.last().unwrap()), (a, b));
        assert!(surface_path(&cube, a, a, [0.0, 0.0, 1.0]).is_none());
    }
}

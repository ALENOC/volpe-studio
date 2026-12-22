//! Hole filling by minimum-perimeter polygon triangulation and curved patch fairing.

use crate::boundary_loops;
use volpe_geom::linalg::{self, V3};
use volpe_io::Mesh;

fn v(p: [f32; 3]) -> V3 {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

/// Optimal minimum-perimeter triangulation (Klincsek DP) of a closed vertex loop.
fn min_perimeter_tris(mesh: &Mesh, loop_v: &[usize]) -> Vec<[u32; 3]> {
    let n = loop_v.len();
    if n < 3 {
        return Vec::new();
    }
    if n == 3 {
        return vec![[loop_v[0] as u32, loop_v[1] as u32, loop_v[2] as u32]];
    }
    if n > 256 {
        let root = loop_v[0] as u32;
        return (1..n - 1)
            .map(|k| [root, loop_v[k] as u32, loop_v[k + 1] as u32])
            .collect();
    }
    let pts: Vec<V3> = loop_v.iter().map(|&i| v(mesh.positions[i])).collect();
    let mut dp = vec![vec![0.0f64; n]; n];
    let mut split = vec![vec![0usize; n]; n];
    for len in 2..n {
        for i in 0..n - len {
            let j = i + len;
            let mut best = f64::INFINITY;
            let mut best_k = i + 1;
            let chord = linalg::dist(pts[i], pts[j]);
            for k in (i + 1)..j {
                let area = 0.5 * linalg::norm(linalg::cross(linalg::sub(pts[k], pts[i]), linalg::sub(pts[j], pts[i])));
                let cost = dp[i][k] + dp[k][j] + chord + 0.01 * area;
                if cost < best {
                    best = cost;
                    best_k = k;
                }
            }
            dp[i][j] = best;
            split[i][j] = best_k;
        }
    }
    let mut tris = Vec::with_capacity(n - 2);
    let mut stack = vec![(0usize, n - 1)];
    while let Some((i, j)) = stack.pop() {
        if j <= i + 1 {
            continue;
        }
        let k = split[i][j];
        tris.push([loop_v[i] as u32, loop_v[k] as u32, loop_v[j] as u32]);
        stack.push((i, k));
        stack.push((k, j));
    }
    tris
}

/// Fills every boundary loop of at most `max_edges` edges with minimum-perimeter
/// triangulation matching the surface half-edge orientation. Returns the number
/// of triangles added.
pub fn fill(mesh: &mut Mesh, max_edges: usize) -> usize {
    let loops = boundary_loops(mesh);
    let mut added = 0;
    for loop_v in loops {
        if loop_v.len() > max_edges || loop_v.len() < 3 {
            continue;
        }
        let tris = min_perimeter_tris(mesh, &loop_v);
        added += tris.len();
        mesh.faces.extend(tris);
    }
    added
}

/// Fills every boundary loop of at most `max_edges` edges with a curved cap:
/// loops of 4+ edges insert a smooth center vertex displaced along adjacent
/// surface normals to blend curvature with surrounding geometry.
pub fn fill_curved(mesh: &mut Mesh, max_edges: usize) -> usize {
    let loops = boundary_loops(mesh);
    if loops.is_empty() {
        return 0;
    }
    let vnorms = crate::normals::angle_weighted(mesh);
    let mut added = 0;
    for loop_v in loops {
        let n = loop_v.len();
        if n > max_edges || n < 3 {
            continue;
        }
        if n == 3 {
            mesh.faces.push([loop_v[0] as u32, loop_v[1] as u32, loop_v[2] as u32]);
            added += 1;
            continue;
        }
        let mut center = [0.0f64; 3];
        let mut avg_n = [0.0f64; 3];
        for &vi in &loop_v {
            center = linalg::add(center, v(mesh.positions[vi]));
            if vi < vnorms.len() {
                avg_n = linalg::add(avg_n, v(vnorms[vi]));
            }
        }
        center = linalg::scale(center, 1.0 / n as f64);
        let avg_n = linalg::normalize(avg_n);
        // Hermite-like chord dome offset from inward-tilted boundary normals
        let mut dome = 0.0f64;
        for &vi in &loop_v {
            let rad = linalg::sub(center, v(mesh.positions[vi]));
            if vi < vnorms.len() {
                let vn = v(vnorms[vi]);
                dome += linalg::dot(vn, rad);
            }
        }
        dome = (dome * 0.5) / n as f64;
        let p_center = linalg::add(center, linalg::scale(avg_n, dome));
        let ci = mesh.positions.len() as u32;
        mesh.positions.push([p_center[0] as f32, p_center[1] as f32, p_center[2] as f32]);
        if let Some(ns) = mesh.normals.as_mut() {
            ns.push([avg_n[0] as f32, avg_n[1] as f32, avg_n[2] as f32]);
        }
        if let Some(cs) = mesh.colors.as_mut() {
            let mut sum_c = [0u32; 3];
            for &vi in &loop_v {
                for ch in 0..3 {
                    sum_c[ch] += u32::from(cs[vi][ch]);
                }
            }
            cs.push([(sum_c[0] / n as u32) as u8, (sum_c[1] / n as u32) as u8, (sum_c[2] / n as u32) as u8]);
        }
        if let Some(us) = mesh.uvs.as_mut() {
            let mut sum_uv = [0.0f64; 2];
            for &vi in &loop_v {
                sum_uv[0] += f64::from(us[vi][0]);
                sum_uv[1] += f64::from(us[vi][1]);
            }
            us.push([(sum_uv[0] / n as f64) as f32, (sum_uv[1] / n as f64) as f32]);
        }
        for k in 0..n {
            let a = loop_v[k] as u32;
            let b = loop_v[(k + 1) % n] as u32;
            mesh.faces.push([ci, a, b]);
            added += 1;
        }
    }
    added
}

/// Fills every boundary loop of at most `max_edges` edges with concentric rings
/// that leave the rim along the surrounding surface and meet in a domed center.
/// Denser and smoother than `fill_curved`; textured meshes use `fill_curved`.
pub fn fill_smooth(mesh: &mut Mesh, max_edges: usize) -> usize {
    if mesh.uvs.is_some() {
        return fill_curved(mesh, max_edges);
    }
    let vnorms = crate::normals::angle_weighted(mesh);
    let mut added = 0;
    for rim in boundary_loops(mesh) {
        let n = rim.len();
        if n < 3 || n > max_edges {
            continue;
        }
        let pts: Vec<V3> = rim.iter().map(|&i| v(mesh.positions[i])).collect();
        let inv = 1.0 / n as f64;
        let center = linalg::scale(pts.iter().fold([0.0; 3], |s, &p| linalg::add(s, p)), inv);
        let up = linalg::normalize(rim.iter().fold([0.0; 3], |s, &i| linalg::add(s, v(vnorms[i]))));
        // Slope of the surface at the rim, towards the center, as height per unit run.
        let mut slope = 0.0;
        for (p, &i) in pts.iter().zip(&rim) {
            let inward = linalg::sub(center, *p);
            let run = linalg::norm(inward).max(1e-12);
            let (nv, dir) = (v(vnorms[i]), linalg::scale(inward, 1.0 / run));
            slope -= linalg::dot(nv, dir) / linalg::dot(nv, up).max(0.2) * run;
        }
        let dome = 0.5 * slope * inv;
        let rings = (n / 6).clamp(1, 24);
        let color = mesh.colors.as_ref().map(|cs| {
            let mut sum = [0usize; 3];
            for &i in &rim {
                for (s, &c) in sum.iter_mut().zip(&cs[i]) {
                    *s += usize::from(c);
                }
            }
            sum.map(|s| (s / n) as u8)
        });
        let push = |mesh: &mut Mesh, p: V3| {
            mesh.positions.push(p.map(|c| c as f32));
            if let Some(ns) = &mut mesh.normals {
                ns.push(up.map(|c| c as f32));
            }
            if let (Some(cs), Some(c)) = (&mut mesh.colors, color) {
                cs.push(c);
            }
            (mesh.positions.len() - 1) as u32
        };
        let mut outer: Vec<u32> = rim.iter().map(|&i| i as u32).collect();
        for ring in 1..rings {
            let t = ring as f64 / rings as f64;
            let lift = linalg::scale(up, dome * (1.0 - (1.0 - t) * (1.0 - t)));
            let inner: Vec<u32> = pts.iter().map(|&p| {
                let flat = linalg::add(linalg::scale(p, 1.0 - t), linalg::scale(center, t));
                push(mesh, linalg::add(flat, lift))
            }).collect();
            for k in 0..n {
                let j = (k + 1) % n;
                mesh.faces.push([outer[k], outer[j], inner[k]]);
                mesh.faces.push([outer[j], inner[j], inner[k]]);
            }
            added += 2 * n;
            outer = inner;
        }
        let tip = push(mesh, linalg::add(center, linalg::scale(up, dome)));
        for k in 0..n {
            mesh.faces.push([tip, outer[k], outer[(k + 1) % n]]);
        }
        added += n;
    }
    added
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boundary_edges;

    fn tetra() -> Mesh {
        Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        }
    }

    #[test]
    fn fills_single_triangle_hole() {
        let mut m = tetra();
        m.faces.pop();
        assert_eq!(boundary_edges(&m).len(), 3);
        let added = fill(&mut m, 8);
        assert_eq!(added, 1);
        assert_eq!(m.faces.len(), 4);
        assert!(boundary_edges(&m).is_empty());
        assert!(m.validate().is_ok());
    }

    #[test]
    fn max_edges_limits_filling() {
        let mut m = tetra();
        m.faces.pop();
        let added = fill(&mut m, 2);
        assert_eq!(added, 0);
        assert_eq!(m.faces.len(), 3);
    }

    #[test]
    fn closed_mesh_unchanged() {
        let mut m = tetra();
        let added = fill(&mut m, 8);
        assert_eq!(added, 0);
        assert_eq!(m.faces.len(), 4);
    }

    /// Sphere of radius 10 without its polar cap (`ring` latitude rows removed).
    fn open_sphere(ring: usize) -> Mesh {
        let (n, m) = (48u32, 24u32);
        let mut positions = Vec::new();
        for j in 0..=m {
            let b = std::f64::consts::PI * f64::from(j) / f64::from(m);
            for i in 0..n {
                let a = std::f64::consts::TAU * f64::from(i) / f64::from(n);
                positions.push([(10.0 * b.sin() * a.cos()) as f32, (10.0 * b.sin() * a.sin()) as f32, (10.0 * b.cos()) as f32]);
            }
        }
        let mut faces = Vec::new();
        for j in ring as u32..m - 1 {
            for i in 0..n {
                let (p, q) = (j * n + i, j * n + (i + 1) % n);
                faces.push([p, p + n, q]);
                faces.push([q, p + n, q + n]);
            }
        }
        // Close the south side with a fan so that only the north hole is open.
        let pole = positions.len() as u32;
        positions.push([0.0, 0.0, -10.0]);
        for i in 0..n {
            faces.push([(m - 1) * n + i, pole, (m - 1) * n + (i + 1) % n]);
        }
        Mesh { positions, faces, ..Mesh::default() }
    }

    #[test]
    fn smooth_fill_follows_the_sphere() {
        let mut m = open_sphere(4);
        assert_eq!(boundary_edges(&m).len(), 48);
        let before = m.positions.len();
        assert!(fill_smooth(&mut m, 1000) > 48);
        assert!(boundary_edges(&m).is_empty());
        assert!(m.validate().is_ok());
        for p in &m.positions[before..] {
            let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
            assert!((r - 10.0).abs() < 0.4, "radius {r}");
        }
    }
}

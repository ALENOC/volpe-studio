//! Sampling: area-weighted random points on a mesh surface, and voxel-grid
//! downsampling of a point cloud. Deterministic (no external RNG).

use std::collections::HashMap;
use volpe_io::Mesh;

fn v3(p: [f32; 3]) -> [f64; 3] {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// A small deterministic linear congruential generator in [0, 1).
struct Lcg(u64);

impl Lcg {
    fn next_f64(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 11) as f64) / ((1u64 << 53) as f64)
    }
}

/// `count` points sampled uniformly over the mesh surface, weighted by triangle
/// area. `seed` makes the result reproducible. Returns an empty vector for an
/// empty mesh or a non-positive count.
pub fn sample_mesh(mesh: &Mesh, count: usize, seed: u64) -> Vec<[f32; 3]> {
    if count == 0 || mesh.faces.is_empty() {
        return Vec::new();
    }
    let mut areas = Vec::with_capacity(mesh.faces.len());
    let mut total = 0.0;
    for f in &mesh.faces {
        let a = v3(mesh.positions[f[0] as usize]);
        let b = v3(mesh.positions[f[1] as usize]);
        let c = v3(mesh.positions[f[2] as usize]);
        let cr = cross(sub(b, a), sub(c, a));
        let area = 0.5 * (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
        areas.push(area);
        total += area;
    }
    if total <= 0.0 {
        return Vec::new();
    }
    // cumulative distribution for binary search
    let mut cdf = Vec::with_capacity(areas.len());
    let mut acc = 0.0;
    for a in &areas {
        acc += a / total;
        cdf.push(acc);
    }
    let mut rng = Lcg(seed);
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        let r = rng.next_f64();
        let fi = cdf.partition_point(|&c| c < r).min(mesh.faces.len() - 1);
        let f = mesh.faces[fi];
        let a = v3(mesh.positions[f[0] as usize]);
        let b = v3(mesh.positions[f[1] as usize]);
        let c = v3(mesh.positions[f[2] as usize]);
        let mut u = rng.next_f64();
        let mut v = rng.next_f64();
        if u + v > 1.0 {
            u = 1.0 - u;
            v = 1.0 - v;
        }
        let p = [a[0] + u * (b[0] - a[0]) + v * (c[0] - a[0]), a[1] + u * (b[1] - a[1]) + v * (c[1] - a[1]), a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2])];
        out.push([p[0] as f32, p[1] as f32, p[2] as f32]);
    }
    out
}

/// Voxel-grid downsampling of a point cloud: each occupied cell of side `voxel`
/// contributes the centroid of its points. A non-positive voxel returns a copy.
pub fn sample_points(points: &[[f32; 3]], voxel: f64) -> Vec<[f32; 3]> {
    if voxel <= 0.0 {
        return points.to_vec();
    }
    let inv = 1.0 / voxel;
    let mut cells: HashMap<(i64, i64, i64), ([f64; 3], usize)> = HashMap::new();
    for p in points {
        let key = ((p[0] as f64 * inv).floor() as i64, (p[1] as f64 * inv).floor() as i64, (p[2] as f64 * inv).floor() as i64);
        let e = cells.entry(key).or_insert(([0.0; 3], 0));
        e.0[0] += p[0] as f64;
        e.0[1] += p[1] as f64;
        e.0[2] += p[2] as f64;
        e.1 += 1;
    }
    let mut keys: Vec<_> = cells.keys().copied().collect();
    keys.sort_unstable();
    keys.into_iter()
        .map(|k| {
            let (sum, n) = cells[&k];
            let n = n as f64;
            [(sum[0] / n) as f32, (sum[1] / n) as f32, (sum[2] / n) as f32]
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quad() -> Mesh {
        Mesh {
            positions: vec![[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [2.0, 2.0, 0.0], [0.0, 2.0, 0.0]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 1, 2], [0, 2, 3]],
        }
    }

    #[test]
    fn sample_count_and_bounds() {
        let m = quad();
        let pts = sample_mesh(&m, 500, 42);
        assert_eq!(pts.len(), 500);
        for p in &pts {
            assert!(p[0] >= -1e-5 && p[0] <= 2.0 + 1e-5);
            assert!(p[1] >= -1e-5 && p[1] <= 2.0 + 1e-5);
            assert!(p[2].abs() < 1e-5);
        }
    }

    #[test]
    fn sample_is_deterministic() {
        let m = quad();
        assert_eq!(sample_mesh(&m, 50, 7), sample_mesh(&m, 50, 7));
    }

    #[test]
    fn voxel_downsample_reduces() {
        let mut pts = Vec::new();
        for i in 0..10 {
            for j in 0..10 {
                pts.push([i as f32 * 0.1, j as f32 * 0.1, 0.0]);
            }
        }
        let out = sample_points(&pts, 0.5);
        assert!(out.len() < pts.len());
        assert!(!out.is_empty());
    }

    #[test]
    fn empty_inputs() {
        let m = Mesh { positions: vec![], normals: None, colors: None, uvs: None, faces: vec![] };
        assert!(sample_mesh(&m, 10, 1).is_empty());
        assert!(sample_points(&[], 1.0).is_empty());
    }
}

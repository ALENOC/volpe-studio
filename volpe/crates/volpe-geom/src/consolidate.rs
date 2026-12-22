//! Point-cloud consolidation: position smoothing, normal-directed smoothing,
//! overlap detection between two clouds and a per-point isolation score.
//! Hand-rolled on the 3D kd-tree; no external dependencies.

use crate::cloud::PointCloud;
use crate::kdtree::KdTree;
use crate::linalg::{self, V3};

fn v3(p: [f32; 3]) -> V3 {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

fn f32v(p: V3) -> [f32; 3] {
    [p[0] as f32, p[1] as f32, p[2] as f32]
}

/// Laplacian position smoothing: each iteration replaces every point with the
/// mean of its `k` nearest neighbors (itself included). Normals and colors are
/// carried along unchanged. More iterations give a stronger effect.
pub fn smooth_geometry(cloud: &PointCloud, k: usize, iterations: usize) -> PointCloud {
    let n = cloud.len();
    if n == 0 || k == 0 || iterations == 0 {
        return cloud.clone();
    }
    let k = k.min(n);
    let mut out = cloud.clone();
    for _ in 0..iterations {
        let tree = KdTree::new(&out.points);
        let mut next = out.points.clone();
        for i in 0..n {
            let nbrs = tree.k_nearest(out.points[i], k);
            if nbrs.is_empty() {
                continue;
            }
            let mut acc = [0.0f64; 3];
            for &j in &nbrs {
                for a in 0..3 {
                    acc[a] += f64::from(out.points[j][a]);
                }
            }
            let c = nbrs.len() as f64;
            next[i] = [(acc[0] / c) as f32, (acc[1] / c) as f32, (acc[2] / c) as f32];
        }
        out.points = next;
    }
    out
}

/// Smoothing restricted to the normal direction: each point moves along its own
/// normal by the mean signed offset of its `k` nearest neighbors, so tangential
/// spacing is preserved and only height noise is removed. Requires per-point
/// normals; without them the cloud is returned unchanged.
pub fn smooth_geometry_by_normal(cloud: &PointCloud, k: usize, iterations: usize) -> PointCloud {
    let n = cloud.len();
    if n == 0 || k == 0 || iterations == 0 || !cloud.has_normals() {
        return cloud.clone();
    }
    let k = k.min(n);
    let mut out = cloud.clone();
    for _ in 0..iterations {
        let tree = KdTree::new(&out.points);
        let mut next = out.points.clone();
        for i in 0..n {
            let ni = v3(out.normals[i]);
            let pi = v3(out.points[i]);
            let nbrs = tree.k_nearest(out.points[i], k);
            let mut s = 0.0;
            let mut c = 0;
            for &j in &nbrs {
                if j != i {
                    s += linalg::dot(linalg::sub(v3(out.points[j]), pi), ni);
                    c += 1;
                }
            }
            if c > 0 {
                next[i] = f32v(linalg::add(pi, linalg::scale(ni, s / c as f64)));
            }
        }
        out.points = next;
    }
    out
}

/// Indices of points in `a` that lie within `radius` of at least one point of
/// `b`: the overlapping region of two clouds or patches. Empty when either cloud
/// is empty or `radius` is not positive.
pub fn detect_overlap(a: &PointCloud, b: &PointCloud, radius: f32) -> Vec<usize> {
    if a.is_empty() || b.is_empty() || radius <= 0.0 {
        return Vec::new();
    }
    let tree = KdTree::new(&b.points);
    (0..a.len()).filter(|&i| !tree.radius(a.points[i], radius).is_empty()).collect()
}

/// Per-point isolation score: the mean distance to the `k` nearest other points.
/// Larger values mark sparse, isolated points; dense regions score low. A cloud
/// with a single point (or `k == 0`) scores zero everywhere.
pub fn calculate_isolation(cloud: &PointCloud, k: usize) -> Vec<f64> {
    let n = cloud.len();
    if n == 0 {
        return Vec::new();
    }
    if k == 0 || n == 1 {
        return vec![0.0; n];
    }
    let tree = KdTree::new(&cloud.points);
    let k = k.min(n - 1);
    let mut out = vec![0.0; n];
    for i in 0..n {
        let nbrs = tree.k_nearest(cloud.points[i], k + 1);
        let mut s = 0.0;
        let mut c = 0;
        for &j in &nbrs {
            if j != i {
                s += linalg::dist(v3(cloud.points[i]), v3(cloud.points[j]));
                c += 1;
            }
        }
        out[i] = if c > 0 { s / c as f64 } else { 0.0 };
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid() -> PointCloud {
        let mut pts = Vec::new();
        for x in 0..10 {
            for y in 0..10 {
                pts.push([x as f32, y as f32, 0.0]);
            }
        }
        let mut c = PointCloud::new(pts);
        c.normals = vec![[0.0, 0.0, 1.0]; c.len()];
        c.colors = vec![[10, 20, 30]; c.len()];
        c
    }

    #[test]
    fn smooth_reduces_spike() {
        let mut c = grid();
        c.points[55][2] = 5.0;
        let out = smooth_geometry(&c, 9, 2);
        assert_eq!(out.len(), c.len());
        assert!(out.points[55][2] < 5.0 && out.points[55][2] > 0.0);
        assert!(out.has_normals() && out.has_colors());
    }

    #[test]
    fn smooth_noop_without_iterations() {
        let c = grid();
        assert_eq!(smooth_geometry(&c, 9, 0), c);
    }

    #[test]
    fn smooth_by_normal_keeps_tangential() {
        let mut c = grid();
        c.points[55][2] = 5.0;
        let out = smooth_geometry_by_normal(&c, 9, 3);
        // x and y never move: motion is along the +z normal only
        for i in 0..c.len() {
            assert!((out.points[i][0] - c.points[i][0]).abs() < 1e-6);
            assert!((out.points[i][1] - c.points[i][1]).abs() < 1e-6);
        }
        assert!(out.points[55][2] < 5.0 && out.points[55][2] >= 0.0);
    }

    #[test]
    fn smooth_by_normal_without_normals_is_noop() {
        let c = PointCloud::new(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]);
        assert_eq!(smooth_geometry_by_normal(&c, 2, 3), c);
    }

    #[test]
    fn overlap_finds_shared_region() {
        let a = PointCloud::new((0..10).map(|x| [x as f32, 0.0, 0.0]).collect());
        let b = PointCloud::new((5..15).map(|x| [x as f32, 0.0, 0.0]).collect());
        let idx = detect_overlap(&a, &b, 0.5);
        // a points at x = 5..9 overlap b
        assert_eq!(idx, vec![5, 6, 7, 8, 9]);
        assert!(detect_overlap(&a, &b, 0.0).is_empty());
    }

    #[test]
    fn isolation_flags_outlier() {
        let mut c = grid();
        c.points.push([1000.0, 1000.0, 1000.0]);
        let iso = calculate_isolation(&c, 4);
        let outlier = iso[c.len() - 1];
        let dense_max = iso[..c.len() - 1].iter().cloned().fold(0.0, f64::max);
        assert!(outlier > 100.0 * dense_max.max(1.0));
    }
}

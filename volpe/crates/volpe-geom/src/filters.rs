//! Point-cloud filters. Each takes a cloud and returns a new cloud, carrying
//! normals and colors along when present.

use std::collections::HashMap;

use crate::cloud::PointCloud;
use crate::kdtree::KdTree;
use crate::linalg;

/// Builds a cloud from the selected indices, copying matching attributes.
fn subset(cloud: &PointCloud, keep: &[usize]) -> PointCloud {
    let mut out = PointCloud {
        points: keep.iter().map(|&i| cloud.points[i]).collect(),
        normals: Vec::new(),
        colors: Vec::new(),
    };
    if cloud.has_normals() {
        out.normals = keep.iter().map(|&i| cloud.normals[i]).collect();
    }
    if cloud.has_colors() {
        out.colors = keep.iter().map(|&i| cloud.colors[i]).collect();
    }
    out
}

/// Downsamples by averaging the points inside each cubic voxel of side `leaf`.
/// Normals are averaged and renormalized; colors are averaged.
pub fn voxel_grid_filter(cloud: &PointCloud, leaf: f32) -> PointCloud {
    if !leaf.is_finite() || leaf <= 0.0 || cloud.is_empty() {
        return cloud.clone();
    }
    let has_n = cloud.has_normals();
    let has_c = cloud.has_colors();
    let inv = 1.0 / f64::from(leaf);
    let mut cells: HashMap<[i64; 3], (usize, [f64; 3], [f64; 3], [f64; 3])> = HashMap::new();
    for (i, p) in cloud.points.iter().enumerate() {
        if !p.iter().all(|v| v.is_finite()) {
            continue;
        }
        let kx = (f64::from(p[0]) * inv).floor();
        let ky = (f64::from(p[1]) * inv).floor();
        let kz = (f64::from(p[2]) * inv).floor();
        if kx.abs() > (i64::MAX / 2) as f64 || ky.abs() > (i64::MAX / 2) as f64 || kz.abs() > (i64::MAX / 2) as f64 {
            continue;
        }
        let key = [kx as i64, ky as i64, kz as i64];
        let e = cells.entry(key).or_insert((0, [0.0; 3], [0.0; 3], [0.0; 3]));
        e.0 += 1;
        for a in 0..3 {
            e.1[a] += f64::from(p[a]);
            if has_n {
                e.2[a] += f64::from(cloud.normals[i][a]);
            }
            if has_c {
                e.3[a] += f64::from(cloud.colors[i][a]);
            }
        }
    }
    let mut keys: Vec<[i64; 3]> = cells.keys().copied().collect();
    keys.sort_unstable();
    let mut out = PointCloud::default();
    for key in keys {
        let (count, sp, sn, sc) = cells[&key];
        let n = count as f64;
        out.points.push([(sp[0] / n) as f32, (sp[1] / n) as f32, (sp[2] / n) as f32]);
        if has_n {
            let nv = linalg::normalize([sn[0], sn[1], sn[2]]);
            out.normals.push([nv[0] as f32, nv[1] as f32, nv[2] as f32]);
        }
        if has_c {
            out.colors.push([(sc[0] / n) as u8, (sc[1] / n) as u8, (sc[2] / n) as u8]);
        }
    }
    out
}

/// Removes points whose mean distance to their `k` nearest neighbors exceeds
/// `mean + std_mul * stddev` over the whole cloud.
pub fn statistical_outlier_removal(cloud: &PointCloud, k: usize, std_mul: f64) -> PointCloud {
    let n = cloud.len();
    if n == 0 || k == 0 {
        return cloud.clone();
    }
    let tree = KdTree::new(&cloud.points);
    let k = k.min(n - 1).max(1);
    let mut mean_d = vec![0.0f64; n];
    for i in 0..n {
        let nbrs = tree.k_nearest(cloud.points[i], k + 1);
        let mut s = 0.0;
        let mut c = 0;
        for &j in &nbrs {
            if j != i {
                s += linalg::dist(
                    [f64::from(cloud.points[i][0]), f64::from(cloud.points[i][1]), f64::from(cloud.points[i][2])],
                    [f64::from(cloud.points[j][0]), f64::from(cloud.points[j][1]), f64::from(cloud.points[j][2])],
                );
                c += 1;
            }
        }
        mean_d[i] = if c > 0 { s / c as f64 } else { 0.0 };
    }
    let global = mean_d.iter().sum::<f64>() / n as f64;
    let var = mean_d.iter().map(|d| (d - global) * (d - global)).sum::<f64>() / n as f64;
    let thresh = global + std_mul * var.sqrt();
    let keep: Vec<usize> = (0..n).filter(|&i| mean_d[i] <= thresh).collect();
    subset(cloud, &keep)
}

/// Keeps points that have at least `min_neighbors` other points within `radius`.
pub fn radius_outlier_removal(cloud: &PointCloud, radius: f32, min_neighbors: usize) -> PointCloud {
    if cloud.is_empty() {
        return cloud.clone();
    }
    let tree = KdTree::new(&cloud.points);
    let keep: Vec<usize> = (0..cloud.len())
        .filter(|&i| {
            let found = tree.radius(cloud.points[i], radius);
            found.iter().filter(|&&j| j != i).count() >= min_neighbors
        })
        .collect();
    subset(cloud, &keep)
}

/// Smooths positions with a Gaussian-weighted average over the `k` nearest
/// neighbors (weight `exp(-d^2 / (2 sigma^2))`). Normals and colors are kept.
pub fn gaussian_filter(cloud: &PointCloud, sigma: f32, k: usize) -> PointCloud {
    let n = cloud.len();
    if n == 0 || sigma <= 0.0 || k == 0 {
        return cloud.clone();
    }
    let tree = KdTree::new(&cloud.points);
    let k = k.min(n);
    let inv = 1.0 / (2.0 * f64::from(sigma) * f64::from(sigma));
    let mut out = cloud.clone();
    for i in 0..n {
        let nbrs = tree.k_nearest(cloud.points[i], k);
        let mut acc = [0.0f64; 3];
        let mut wsum = 0.0f64;
        for &j in &nbrs {
            let d = linalg::dist(
                [f64::from(cloud.points[i][0]), f64::from(cloud.points[i][1]), f64::from(cloud.points[i][2])],
                [f64::from(cloud.points[j][0]), f64::from(cloud.points[j][1]), f64::from(cloud.points[j][2])],
            );
            let w = (-d * d * inv).exp();
            wsum += w;
            for a in 0..3 {
                acc[a] += w * f64::from(cloud.points[j][a]);
            }
        }
        if wsum > 0.0 {
            out.points[i] = [(acc[0] / wsum) as f32, (acc[1] / wsum) as f32, (acc[2] / wsum) as f32];
        }
    }
    out
}

/// Removes duplicate points: a point is dropped when an earlier kept point lies
/// within `eps`.
pub fn duplicate_removal(cloud: &PointCloud, eps: f32) -> PointCloud {
    if cloud.is_empty() || !eps.is_finite() || eps <= 0.0 {
        return cloud.clone();
    }
    let cell_size = f64::from(eps);
    let inv = 1.0 / cell_size;
    let eps2 = cell_size * cell_size;
    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    let mut kept: Vec<[f32; 3]> = Vec::new();
    let mut keep_idx = Vec::new();
    for (i, p) in cloud.points.iter().enumerate() {
        if !p.iter().all(|v| v.is_finite()) {
            continue;
        }
        let kx = (f64::from(p[0]) * inv).floor() as i64;
        let ky = (f64::from(p[1]) * inv).floor() as i64;
        let kz = (f64::from(p[2]) * inv).floor() as i64;
        let mut dup = false;
        'search: for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(bucket) = grid.get(&(kx + dx, ky + dy, kz + dz)) {
                        for &j in bucket {
                            let q = kept[j];
                            let ddx = f64::from(p[0]) - f64::from(q[0]);
                            let ddy = f64::from(p[1]) - f64::from(q[1]);
                            let ddz = f64::from(p[2]) - f64::from(q[2]);
                            if ddx * ddx + ddy * ddy + ddz * ddz <= eps2 {
                                dup = true;
                                break 'search;
                            }
                        }
                    }
                }
            }
        }
        if !dup {
            let kept_id = kept.len();
            kept.push(*p);
            keep_idx.push(i);
            grid.entry((kx, ky, kz)).or_default().push(kept_id);
        }
    }
    subset(cloud, &keep_idx)
}

/// Removes points farther than `max_dist` from the cloud centroid.
pub fn centroid_distance_filter(cloud: &PointCloud, max_dist: f32) -> PointCloud {
    let Some(c) = cloud.centroid() else { return cloud.clone() };
    let md = f64::from(max_dist);
    let keep: Vec<usize> = (0..cloud.len())
        .filter(|&i| {
            linalg::dist(
                [f64::from(cloud.points[i][0]), f64::from(cloud.points[i][1]), f64::from(cloud.points[i][2])],
                [f64::from(c[0]), f64::from(c[1]), f64::from(c[2])],
            ) <= md
        })
        .collect();
    subset(cloud, &keep)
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
    fn voxel_downsamples() {
        let c = grid();
        let out = voxel_grid_filter(&c, 2.0);
        assert!(out.len() < c.len());
        assert!(out.len() >= 25);
        assert!(out.has_normals() && out.has_colors());
        for n in &out.normals {
            assert!((n[2] - 1.0).abs() < 1e-5);
        }
    }

    #[test]
    fn statistical_removes_far_point() {
        let mut c = grid();
        c.points.push([1000.0, 1000.0, 1000.0]);
        c.normals.push([0.0, 0.0, 1.0]);
        c.colors.push([0, 0, 0]);
        let out = statistical_outlier_removal(&c, 4, 1.0);
        assert_eq!(out.len(), 100);
        assert!(out.points.iter().all(|p| p[0] < 100.0));
    }

    #[test]
    fn radius_removes_isolated() {
        let mut c = grid();
        c.points.push([500.0, 500.0, 500.0]);
        c.normals.push([0.0, 0.0, 1.0]);
        c.colors.push([0, 0, 0]);
        let out = radius_outlier_removal(&c, 1.5, 2);
        assert_eq!(out.len(), 100);
    }

    #[test]
    fn gaussian_smooths_spike() {
        let mut c = grid();
        c.points[55][2] = 5.0; // spike
        let out = gaussian_filter(&c, 1.0, 9);
        assert!(out.points[55][2] < 5.0);
        assert!(out.points[55][2] > 0.0);
        assert_eq!(out.len(), c.len());
    }

    #[test]
    fn duplicate_removal_collapses() {
        let mut c = PointCloud::new(vec![[0.0, 0.0, 0.0], [0.0001, 0.0, 0.0], [1.0, 0.0, 0.0]]);
        c.colors = vec![[1, 2, 3]; 3];
        let out = duplicate_removal(&c, 0.01);
        assert_eq!(out.len(), 2);
        assert!(out.has_colors());
    }

    #[test]
    fn centroid_distance_trims() {
        let mut c = grid();
        c.points.push([100.0, 100.0, 0.0]);
        c.normals.push([0.0, 0.0, 1.0]);
        c.colors.push([0, 0, 0]);
        let out = centroid_distance_filter(&c, 20.0);
        assert_eq!(out.len(), 100);
    }
}

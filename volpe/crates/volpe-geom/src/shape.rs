//! Local shape descriptors: SHOT and a compact LFSH-style histogram.
//!
//! SHOT builds a repeatable local reference frame from the weighted covariance
//! of the neighborhood, splits the support sphere into azimuth/elevation/radial
//! volumes and histograms the cosine between each neighbor normal and the frame
//! axis. LFSH here is a lightweight normal-referenced shape histogram (radial
//! distance against direction cosine), a compact rotation-invariant alternative.
//! Both are translation and rotation invariant. Hand-rolled; no dependencies.

use crate::cloud::PointCloud;
use crate::kdtree::KdTree;
use crate::linalg::{self, V3};

/// Default normal-angle bins for SHOT (32 volumes x 11 = 352 values).
pub const DEFAULT_SHOT_BINS: usize = 11;
/// Default bins per axis for LFSH (8 x 8 = 64 values).
pub const DEFAULT_LFSH_BINS: usize = 8;

const AZIMUTH: usize = 8;
const ELEVATION: usize = 2;
const RADIAL: usize = 2;

fn to_f64(p: [f32; 3]) -> V3 {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

fn bin_unit(x: f64, bins: usize) -> usize {
    let t = ((x + 1.0) * 0.5 * bins as f64).floor();
    (t as isize).clamp(0, bins as isize - 1) as usize
}

fn bin_frac(x: f64, bins: usize) -> usize {
    let t = (x * bins as f64).floor();
    (t as isize).clamp(0, bins as isize - 1) as usize
}

fn bin_angle(x: f64, bins: usize) -> usize {
    let pi = std::f64::consts::PI;
    let t = ((x + pi) / (2.0 * pi) * bins as f64).floor();
    (t as isize).clamp(0, bins as isize - 1) as usize
}

/// A repeatable local frame `(x, y, z)` at point `i`: `z` is the surface-normal
/// direction (smallest covariance eigenvector), `x` the dominant tangent. Signs
/// are disambiguated from the local geometry so the frame rotates with the cloud.
fn local_frame(cloud: &PointCloud, i: usize, nbrs: &[usize], radius: f64) -> Option<[V3; 3]> {
    let p = to_f64(cloud.points[i]);
    let mut cov = [[0.0; 3]; 3];
    let mut mean_n = [0.0; 3];
    let mut count = 0.0;
    for &j in nbrs {
        if j == i {
            continue;
        }
        let d = linalg::sub(to_f64(cloud.points[j]), p);
        let dist = linalg::norm(d);
        if dist > radius || dist < 1e-9 {
            continue;
        }
        let w = radius - dist;
        for a in 0..3 {
            for b in 0..3 {
                cov[a][b] += w * d[a] * d[b];
            }
            mean_n[a] += w * f64::from(cloud.normals[j][a]);
        }
        count += w;
    }
    if count < 1e-9 {
        return None;
    }
    let (_vals, vecs) = linalg::sym3_eigen(&cov);
    let mut z = linalg::normalize([vecs[0][0], vecs[1][0], vecs[2][0]]);
    let mut x = linalg::normalize([vecs[0][2], vecs[1][2], vecs[2][2]]);
    // orient z along the mean neighbor normal
    if linalg::dot(z, mean_n) < 0.0 {
        z = linalg::scale(z, -1.0);
    }
    // orient x toward the majority of neighbors
    let mut pos = 0.0;
    let mut neg = 0.0;
    for &j in nbrs {
        if j == i {
            continue;
        }
        let d = linalg::sub(to_f64(cloud.points[j]), p);
        let s = linalg::dot(x, d);
        if s > 0.0 {
            pos += 1.0;
        } else if s < 0.0 {
            neg += 1.0;
        }
    }
    if neg > pos {
        x = linalg::scale(x, -1.0);
    }
    let y = linalg::normalize(linalg::cross(z, x));
    let x = linalg::normalize(linalg::cross(y, z));
    Some([x, y, z])
}

fn normalize_l2(h: &mut [f32]) {
    let sum: f64 = h.iter().map(|&v| f64::from(v) * f64::from(v)).sum();
    if sum > 1e-12 {
        let inv = (1.0 / sum.sqrt()) as f32;
        for v in h.iter_mut() {
            *v *= inv;
        }
    }
}

/// SHOT descriptor per point: `32 * bins` values, L2-normalized. Points without
/// normals or without a usable neighborhood get an all-zero descriptor. `bins`
/// (the normal-angle resolution) is clamped to at least 1.
pub fn shot(cloud: &PointCloud, radius: f32, bins: usize) -> Vec<Vec<f32>> {
    let n = cloud.points.len();
    let bins = bins.max(1);
    let volumes = AZIMUTH * ELEVATION * RADIAL;
    let dim = volumes * bins;
    let mut out = vec![vec![0.0f32; dim]; n];
    if n == 0 || !cloud.has_normals() {
        return out;
    }
    let r = f64::from(radius);
    let tree = KdTree::new(&cloud.points);
    for i in 0..n {
        let nbrs = tree.radius(cloud.points[i], radius);
        let Some([x, y, z]) = local_frame(cloud, i, &nbrs, r) else { continue };
        let p = to_f64(cloud.points[i]);
        let hist = &mut out[i];
        for &j in &nbrs {
            if j == i {
                continue;
            }
            let d = linalg::sub(to_f64(cloud.points[j]), p);
            let dist = linalg::norm(d);
            if dist > r || dist < 1e-9 {
                continue;
            }
            let dx = linalg::dot(x, d);
            let dy = linalg::dot(y, d);
            let dz = linalg::dot(z, d);
            let az = bin_angle(dy.atan2(dx), AZIMUTH);
            let el = if dz >= 0.0 { 1 } else { 0 };
            let ra = bin_frac(dist / r, RADIAL);
            let vol = (ra * ELEVATION + el) * AZIMUTH + az;
            let cos_n = linalg::dot(to_f64(cloud.normals[j]), z).clamp(-1.0, 1.0);
            let w = (r - dist) as f32;
            hist[vol * bins + bin_unit(cos_n, bins)] += w;
        }
        normalize_l2(hist);
    }
    out
}

/// LFSH-style descriptor per point: `bins * bins` values, L2-normalized. A 2D
/// histogram of radial distance against the cosine of the direction to each
/// neighbor measured from the point normal. Rotation and translation invariant.
/// Points without normals or neighbors get an all-zero descriptor.
pub fn lfsh(cloud: &PointCloud, radius: f32, bins: usize) -> Vec<Vec<f32>> {
    let n = cloud.points.len();
    let bins = bins.max(1);
    let dim = bins * bins;
    let mut out = vec![vec![0.0f32; dim]; n];
    if n == 0 || !cloud.has_normals() {
        return out;
    }
    let r = f64::from(radius);
    let tree = KdTree::new(&cloud.points);
    for i in 0..n {
        let p = to_f64(cloud.points[i]);
        let ni = linalg::normalize(to_f64(cloud.normals[i]));
        let nbrs = tree.radius(cloud.points[i], radius);
        let hist = &mut out[i];
        for &j in &nbrs {
            if j == i {
                continue;
            }
            let d = linalg::sub(to_f64(cloud.points[j]), p);
            let dist = linalg::norm(d);
            if dist > r || dist < 1e-9 {
                continue;
            }
            let cos_dir = linalg::dot(ni, linalg::scale(d, 1.0 / dist)).clamp(-1.0, 1.0);
            let w = (r - dist) as f32;
            hist[bin_frac(dist / r, bins) * bins + bin_unit(cos_dir, bins)] += w;
        }
        normalize_l2(hist);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fpfh::{feature_distance, match_features};
    use crate::normals;

    fn bumpy_cloud() -> PointCloud {
        let mut s = 246813579u64;
        let mut next = || {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((s >> 33) as f64 / (1u64 << 31) as f64) - 0.5
        };
        let mut pts = Vec::new();
        for i in 0..10 {
            for j in 0..10 {
                let x = i as f32 + 0.35 * next() as f32;
                let y = j as f32 + 0.35 * next() as f32;
                let z = 0.6 * (x * 0.7).sin() * (y * 0.5).cos() + 0.2 * ((i * j) % 4) as f32;
                pts.push([x, y, z]);
            }
        }
        let mut c = PointCloud::new(pts);
        c.normals = normals::estimate_normals(&c, 10);
        normals::orient_normals(&mut c, 10);
        c
    }

    fn rigid(c: &PointCloud, axis: V3, angle: f64, t: V3) -> PointCloud {
        let r = linalg::quat_to_mat3(linalg::quat_from_axis_angle(axis, angle));
        let mut m = PointCloud::default();
        m.points = c.points.iter().map(|&p| {
            let q = linalg::add(linalg::mat3_vec(&r, to_f64(p)), t);
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        m.normals = c.normals.iter().map(|&nn| {
            let q = linalg::mat3_vec(&r, to_f64(nn));
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        m
    }

    #[test]
    fn empty_and_no_normals() {
        let empty = PointCloud::default();
        assert!(shot(&empty, 2.0, DEFAULT_SHOT_BINS).is_empty());
        assert!(lfsh(&empty, 2.0, DEFAULT_LFSH_BINS).is_empty());
        let c = PointCloud::new(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]);
        let s = shot(&c, 2.0, DEFAULT_SHOT_BINS);
        assert!(s.iter().all(|h| h.iter().all(|&v| v == 0.0)));
    }

    #[test]
    fn shot_dimension_and_norm() {
        let c = bumpy_cloud();
        let s = shot(&c, 2.5, DEFAULT_SHOT_BINS);
        for h in &s {
            assert_eq!(h.len(), 32 * DEFAULT_SHOT_BINS);
            let n: f32 = h.iter().map(|&v| v * v).sum();
            assert!(n > 0.0 && (n - 1.0).abs() < 1e-3, "norm {n}");
        }
    }

    #[test]
    fn lfsh_dimension_and_norm() {
        let c = bumpy_cloud();
        let s = lfsh(&c, 2.5, DEFAULT_LFSH_BINS);
        for h in &s {
            assert_eq!(h.len(), DEFAULT_LFSH_BINS * DEFAULT_LFSH_BINS);
            let n: f32 = h.iter().map(|&v| v * v).sum();
            assert!(n > 0.0 && (n - 1.0).abs() < 1e-3, "norm {n}");
        }
    }

    #[test]
    fn shot_rigid_invariant() {
        let c = bumpy_cloud();
        let s0 = shot(&c, 2.5, DEFAULT_SHOT_BINS);
        let m = rigid(&c, [0.3, 1.0, 0.2], 0.6, [10.0, -4.0, 3.0]);
        let s1 = shot(&m, 2.5, DEFAULT_SHOT_BINS);
        // the local frame is repeatable for most points; near-symmetric
        // neighborhoods can flip the tangent axis, so require a strong majority
        let stable = (0..c.len()).filter(|&i| feature_distance(&s0[i], &s1[i]) < 0.05).count();
        assert!(stable as f32 / c.len() as f32 > 0.85, "stable {stable}/{}", c.len());
    }

    #[test]
    fn lfsh_rigid_invariant() {
        let c = bumpy_cloud();
        let s0 = lfsh(&c, 2.5, DEFAULT_LFSH_BINS);
        let m = rigid(&c, [0.0, 0.0, 1.0], 0.7, [5.0, 2.0, -1.0]);
        let s1 = lfsh(&m, 2.5, DEFAULT_LFSH_BINS);
        for i in 0..c.len() {
            let d = feature_distance(&s0[i], &s1[i]);
            assert!(d < 1e-3, "point {i} distance {d}");
        }
    }

    #[test]
    fn shot_matching_recovers_correspondence() {
        let c = bumpy_cloud();
        let s0 = shot(&c, 2.5, DEFAULT_SHOT_BINS);
        let m = rigid(&c, [0.3, 1.0, 0.2], 0.5, [0.0, 0.0, 0.0]);
        let s1 = shot(&m, 2.5, DEFAULT_SHOT_BINS);
        let matches = match_features(&s0, &s1, 0.1);
        let correct = matches.iter().filter(|mm| mm.source == mm.target).count();
        assert!(matches.len() >= 20, "too few matches: {}", matches.len());
        assert!(correct as f32 / matches.len() as f32 > 0.8, "correct {correct}/{}", matches.len());
    }
}

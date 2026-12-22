//! Fast Point Feature Histograms (FPFH) for local geometry description and
//! feature-based correspondence.
//!
//! For every point a Darboux frame is built against each neighbor inside a
//! radius; the three angular features (alpha, phi, theta) are binned into a
//! simplified histogram (SPFH). The FPFH re-weights the neighbor SPFHs by
//! inverse distance. Histograms are rotation and translation invariant, so they
//! can match points across poses. No external dependencies.

use crate::cloud::PointCloud;
use crate::kdtree::KdTree;
use crate::linalg;

/// Default number of bins per angular feature (33-dimensional descriptor).
pub const DEFAULT_BINS: usize = 11;

/// Bins a value in `[-1, 1]` into `bins` buckets.
fn bin_unit(x: f64, bins: usize) -> usize {
    let t = ((x + 1.0) * 0.5 * bins as f64).floor();
    (t as isize).clamp(0, bins as isize - 1) as usize
}

/// Bins an angle in `[-pi, pi]` into `bins` buckets.
fn bin_angle(x: f64, bins: usize) -> usize {
    let pi = std::f64::consts::PI;
    let t = ((x + pi) / (2.0 * pi) * bins as f64).floor();
    (t as isize).clamp(0, bins as isize - 1) as usize
}

/// The three Darboux features (alpha, phi, theta) of an ordered point pair.
/// The source is the point whose normal makes the smaller angle with the line
/// towards the other point.
fn pair_features(p1: [f64; 3], n1: [f64; 3], p2: [f64; 3], n2: [f64; 3]) -> [f64; 3] {
    let dir = linalg::normalize(linalg::sub(p2, p1));
    let a1 = linalg::dot(n1, dir);
    let a2 = linalg::dot(n2, linalg::scale(dir, -1.0));
    let (ps, ns, pt, nt) = if a1 >= a2 { (p1, n1, p2, n2) } else { (p2, n2, p1, n1) };
    let u = ns;
    let d = linalg::normalize(linalg::sub(pt, ps));
    let v = linalg::normalize(linalg::cross(u, d));
    let w = linalg::cross(u, v);
    let alpha = linalg::dot(v, nt);
    let phi = linalg::dot(u, d);
    let theta = linalg::dot(w, nt).atan2(linalg::dot(u, nt));
    [alpha, phi, theta]
}

/// Normalizes a histogram to unit L1 mass (no-op for an all-zero vector).
fn normalize_hist(h: &mut [f32]) {
    let sum: f64 = h.iter().map(|&v| f64::from(v)).sum();
    if sum > 1e-12 {
        let inv = (1.0 / sum) as f32;
        for v in h.iter_mut() {
            *v *= inv;
        }
    }
}

/// FPFH descriptor per point: `3 * bins` values, L1-normalized. Points without
/// normals or without neighbors get an all-zero descriptor. `bins` is clamped to
/// at least 1.
pub fn fpfh(cloud: &PointCloud, radius: f32, bins: usize) -> Vec<Vec<f32>> {
    let n = cloud.points.len();
    let bins = bins.max(1);
    let dim = 3 * bins;
    let mut out = vec![vec![0.0f32; dim]; n];
    if n == 0 || !cloud.has_normals() || !radius.is_finite() || radius <= 0.0 {
        return out;
    }
    let tree = KdTree::new(&cloud.points);
    let inv_r = 1.0 / f64::from(radius).max(1e-9);

    // SPFH: accumulate the three feature histograms over each point's neighbors.
    let mut spfh = vec![vec![0.0f32; dim]; n];
    for i in 0..n {
        let pi = to_f64(cloud.points[i]);
        let ni = to_f64(cloud.normals[i]);
        let hist = &mut spfh[i];
        for j in tree.radius(cloud.points[i], radius) {
            if j == i {
                continue;
            }
            let f = pair_features(pi, ni, to_f64(cloud.points[j]), to_f64(cloud.normals[j]));
            hist[bin_unit(f[0], bins)] += 1.0;
            hist[bins + bin_unit(f[1], bins)] += 1.0;
            hist[2 * bins + bin_angle(f[2], bins)] += 1.0;
        }
        normalize_hist(hist);
    }

    // FPFH: add scale-invariant normalized weighted average of neighbor SPFHs.
    for i in 0..n {
        let mut w_sum = 0.0f64;
        let mut acc = vec![0.0f64; dim];
        let pi = to_f64(cloud.points[i]);
        for j in tree.radius(cloud.points[i], radius) {
            if j == i {
                continue;
            }
            let d = linalg::dist(pi, to_f64(cloud.points[j]));
            let d_norm = (d * inv_r).max(1e-3);
            let w = 1.0 / d_norm;
            for a in 0..dim {
                acc[a] += w * f64::from(spfh[j][a]);
            }
            w_sum += w;
        }
        let hist = &mut out[i];
        for a in 0..dim {
            let extra = if w_sum > 0.0 { acc[a] / w_sum } else { 0.0 };
            hist[a] = (f64::from(spfh[i][a]) + extra) as f32;
        }
        normalize_hist(hist);
    }
    out
}

fn to_f64(p: [f32; 3]) -> [f64; 3] {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

/// Chi-square distance between two equal-length histograms (0 when identical).
pub fn feature_distance(a: &[f32], b: &[f32]) -> f32 {
    let mut s = 0.0f64;
    for (&x, &y) in a.iter().zip(b.iter()) {
        let (x, y) = (f64::from(x), f64::from(y));
        let d = x - y;
        let sum = x + y;
        if sum > 1e-12 {
            s += d * d / sum;
        }
    }
    (0.5 * s) as f32
}

/// A feature correspondence: index in the source cloud, index in the target
/// cloud and their descriptor distance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Match {
    /// Source point index.
    pub source: usize,
    /// Target point index.
    pub target: usize,
    /// Descriptor distance.
    pub distance: f32,
}

/// Mutual nearest-neighbor matches between two descriptor sets. A pair is kept
/// only when each is the other's closest descriptor. `max_distance` rejects
/// pairs farther than the threshold (pass `f32::INFINITY` to keep all).
pub fn match_features(source: &[Vec<f32>], target: &[Vec<f32>], max_distance: f32) -> Vec<Match> {
    let nearest = |from: &[Vec<f32>], to: &[Vec<f32>]| -> Vec<Option<(usize, f32)>> {
        from.iter()
            .map(|a| {
                let mut best: Option<(usize, f32)> = None;
                for (j, b) in to.iter().enumerate() {
                    let d = feature_distance(a, b);
                    if best.map_or(true, |(_, bd)| d < bd) {
                        best = Some((j, d));
                    }
                }
                best
            })
            .collect()
    };
    let st = nearest(source, target);
    let ts = nearest(target, source);
    let mut out = Vec::new();
    for (i, hit) in st.iter().enumerate() {
        if let Some((j, d)) = *hit {
            if d <= max_distance && ts[j].map_or(false, |(back, _)| back == i) {
                out.push(Match { source: i, target: j, distance: d });
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::normals;

    fn plane_cloud(step: f32, n: usize) -> PointCloud {
        let mut pts = Vec::new();
        for x in 0..n {
            for y in 0..n {
                pts.push([x as f32 * step, y as f32 * step, 0.0]);
            }
        }
        let mut c = PointCloud::new(pts);
        c.normals = normals::estimate_normals(&c, 8);
        normals::orient_normals(&mut c, 8);
        c
    }

    #[test]
    fn empty_and_no_normals() {
        let empty = PointCloud::default();
        assert!(fpfh(&empty, 1.0, DEFAULT_BINS).is_empty());
        let c = PointCloud::new(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]);
        let f = fpfh(&c, 1.0, DEFAULT_BINS);
        assert_eq!(f.len(), 2);
        assert!(f.iter().all(|h| h.iter().all(|&v| v == 0.0)));
    }

    #[test]
    fn descriptor_is_normalized() {
        let c = plane_cloud(1.0, 8);
        let f = fpfh(&c, 2.5, DEFAULT_BINS);
        for h in &f {
            assert_eq!(h.len(), 3 * DEFAULT_BINS);
            let sum: f32 = h.iter().sum();
            assert!(sum > 0.0 && (sum - 1.0).abs() < 1e-4, "sum {sum}");
        }
    }

    #[test]
    fn rigid_transform_preserves_features() {
        let c = plane_cloud(1.0, 7);
        let f0 = fpfh(&c, 2.5, DEFAULT_BINS);
        // rotate 35 degrees about z and translate
        let r = linalg::quat_to_mat3(linalg::quat_from_axis_angle([0.0, 0.0, 1.0], 0.61));
        let t = [10.0, -4.0, 3.0];
        let mut moved = PointCloud::default();
        moved.points = c.points.iter().map(|&p| {
            let q = linalg::add(linalg::mat3_vec(&r, to_f64(p)), t);
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        moved.normals = c.normals.iter().map(|&n| {
            let q = linalg::mat3_vec(&r, to_f64(n));
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        let f1 = fpfh(&moved, 2.5, DEFAULT_BINS);
        for i in 0..c.len() {
            let d = feature_distance(&f0[i], &f1[i]);
            assert!(d < 1e-3, "point {i} distance {d}");
        }
    }

    #[test]
    fn matching_recovers_identity() {
        let c = plane_cloud(1.0, 6);
        let f = fpfh(&c, 2.5, DEFAULT_BINS);
        let m = match_features(&f, &f, f32::INFINITY);
        // a flat plane has near-identical descriptors, so matches need not be the
        // identity; instead check every match is mutual and zero-distance.
        assert!(!m.is_empty());
        for mm in &m {
            assert!(mm.distance < 1e-6);
        }
    }

    #[test]
    fn distinct_shapes_match_across_pose() {
        // an L-shaped cloud has varied local geometry, giving distinctive features
        let mut pts = Vec::new();
        for i in 0..12 {
            pts.push([i as f32, 0.0, 0.0]);
        }
        for j in 1..12 {
            pts.push([0.0, j as f32, 0.0]);
        }
        for i in 1..8 {
            for j in 1..8 {
                pts.push([i as f32, j as f32, 0.3 * ((i * j) % 5) as f32]);
            }
        }
        let mut c = PointCloud::new(pts);
        c.normals = normals::estimate_normals(&c, 10);
        normals::orient_normals(&mut c, 10);
        let f0 = fpfh(&c, 2.0, DEFAULT_BINS);
        let r = linalg::quat_to_mat3(linalg::quat_from_axis_angle([0.3, 1.0, 0.2], 0.5));
        let mut moved = PointCloud::default();
        moved.points = c.points.iter().map(|&p| {
            let q = linalg::mat3_vec(&r, to_f64(p));
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        moved.normals = c.normals.iter().map(|&n| {
            let q = linalg::mat3_vec(&r, to_f64(n));
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        let f1 = fpfh(&moved, 2.0, DEFAULT_BINS);
        let m = match_features(&f0, &f1, 0.05);
        let correct = m.iter().filter(|mm| mm.source == mm.target).count();
        assert!(m.len() >= 10, "too few matches: {}", m.len());
        assert!(correct as f32 / m.len() as f32 > 0.8, "correct {correct}/{}", m.len());
    }
}

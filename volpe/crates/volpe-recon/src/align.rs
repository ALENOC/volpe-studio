//! Point-cloud alignment for Volpe Studio.
//!
//! Two entry points mirroring the alignment workflow: `manual` fits a rigid
//! transform from user-picked correspondences (three or more) and reports the
//! residual RMSE so the caller can judge the fit; `auto` registers two clouds
//! without an initial pose via FPFH features, robust fitting and ICP refinement.
//! Hand-rolled on `volpe-geom`; no external deps.

use crate::icp::{self, IcpParams};
use crate::ransac::{self, RansacParams};
use volpe_geom::cloud::PointCloud;
use volpe_geom::kdtree::KdTree;
use volpe_geom::linalg::{self, V3};
use volpe_geom::normals;
use volpe_geom::pose::Pose;

pub use crate::global::{register as auto, GlobalParams, GlobalResult};

/// Outcome of a manual correspondence alignment.
#[derive(Debug, Clone, Copy)]
pub struct ManualResult {
    /// Transform mapping the moving points onto the fixed points.
    pub pose: Pose,
    /// Root-mean-square residual after alignment (millimetres).
    pub rmse: f64,
}

/// Fits a rigid transform from `moving` onto `fixed` using matched
/// correspondences (equal length, at least three non-collinear pairs). Returns
/// the transform and its residual RMSE, or `None` when the fit is degenerate.
pub fn manual(fixed: &[V3], moving: &[V3]) -> Option<ManualResult> {
    if fixed.len() < 3 || fixed.len() != moving.len() {
        return None;
    }
    let pose = ransac::absolute_orientation(moving, fixed)?;
    let mut sum = 0.0;
    for i in 0..fixed.len() {
        let d = linalg::sub(pose.apply(moving[i]), fixed[i]);
        sum += linalg::dot(d, d);
    }
    let rmse = (sum / fixed.len() as f64).sqrt();
    Some(ManualResult { pose, rmse })
}

/// Points kept per cloud while comparing candidate poses.
const PROBE_POINTS: usize = 1200;
/// Overlap share that ends the search early.
const GOOD_OVERLAP: f64 = 0.9;
/// Smallest overlap share accepted as an alignment.
const MIN_OVERLAP: f64 = 0.25;

/// Registers `source` onto `target` without a starting pose or a size hint.
///
/// Feature matches at three scales relative to the object, then a sweep of
/// starting orientations, each refined on a subsample. The pose that brings the
/// largest share of the source onto the target wins and is refined on all points.
/// `None` when less than a quarter of the source finds the target.
pub fn search(source: &PointCloud, target: &PointCloud) -> Option<GlobalResult> {
    let (source, target) = (with_normals(source)?, with_normals(target)?);
    let size = extent(&source).max(extent(&target));
    if !(size > 0.0) {
        return None;
    }
    let probe = subsample(&source.points, PROBE_POINTS);
    let step = target.points.len().div_ceil(4 * PROBE_POINTS).max(1);
    let near: Vec<V3> = target.points.iter().step_by(step).map(|&p| to_v3(p)).collect();
    let near_normals: Vec<V3> = target.normals.iter().step_by(step).map(|&p| to_v3(p)).collect();
    let tree = KdTree::new(&target.points);
    // A sampled surface point is at most about one sample spacing away from the target samples.
    let spacing = size / (target.points.len() as f64).sqrt();
    let tolerance = (size * 0.008).max(spacing * 0.75);
    let overlap = |pose: &Pose| {
        let hits = probe.iter().filter(|&&p| {
            let q = pose.apply(p);
            tree.nearest(q.map(|c| c as f32)).is_some_and(|i| linalg::dist(q, to_v3(target.points[i])) <= tolerance)
        }).count();
        hits as f64 / probe.len() as f64
    };
    let mut best: Option<(f64, Pose, usize, usize)> = None;
    let mut consider = |start: Pose, reach: f64, matches: usize, inliers: usize| {
        let icp = IcpParams { dist_thresh: size * reach, max_iter: 30, ..IcpParams::default() };
        let pose = icp::point_to_plane(&probe, &near, &near_normals, start, &icp).pose;
        let score = overlap(&pose);
        if best.as_ref().is_none_or(|b| score > b.0) {
            best = Some((score, pose, matches, inliers));
        }
        best.as_ref().is_some_and(|b| b.0 >= GOOD_OVERLAP)
    };
    let mut done = false;
    for scale in [0.05, 0.1, 0.18] {
        let params = GlobalParams {
            feature_radius: (size * scale) as f32,
            match_thresh: 0.2,
            ransac: RansacParams { iterations: 2000, thresh: size * scale * 0.5, min_inliers: 6 },
            refine: false,
            ..GlobalParams::default()
        };
        if let Some(r) = auto(&source, &target, &params) {
            done = consider(r.pose, 0.1, r.matches, r.inliers);
            if done {
                break;
            }
        }
    }
    if !done {
        let (from, to) = (centroid(&source), centroid(&target));
        for turn in starting_turns() {
            let trans = linalg::sub(to, linalg::mat3_vec(&turn, from));
            if consider(Pose::from_rt(turn, trans), 0.2, 0, 0) {
                break;
            }
        }
    }
    let (score, pose, matches, inliers) = best?;
    if score < MIN_OVERLAP {
        return None;
    }
    let all = |points: &[[f32; 3]]| points.iter().map(|&p| to_v3(p)).collect::<Vec<_>>();
    let icp = IcpParams { dist_thresh: size * 0.03, ..IcpParams::default() };
    let fine = icp::point_to_plane(&all(&source.points), &all(&target.points), &all(&target.normals), pose, &icp);
    let (pose, rmse, used) = if overlap(&fine.pose) + 0.02 >= score { (fine.pose, fine.rmse, fine.inliers) } else { (pose, f64::NAN, inliers) };
    Some(GlobalResult { pose, matches: matches.max(used), inliers: used, rmse })
}

/// Axis-aligned orientations, each also turned by 45 degrees around the vertical.
fn starting_turns() -> Vec<linalg::Mat3> {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
    let tilts = [[0.0; 3], [PI, 0.0, 0.0], [FRAC_PI_2, 0.0, 0.0], [-FRAC_PI_2, 0.0, 0.0], [0.0, FRAC_PI_2, 0.0], [0.0, -FRAC_PI_2, 0.0]];
    tilts.iter().flat_map(|&tilt| (0..8).map(move |i| {
        let spin = linalg::rodrigues_to_mat3([0.0, 0.0, f64::from(i) * FRAC_PI_4]);
        linalg::mat3_mul(&spin, &linalg::rodrigues_to_mat3(tilt))
    })).collect()
}

fn to_v3(p: [f32; 3]) -> V3 {
    p.map(f64::from)
}

fn centroid(cloud: &PointCloud) -> V3 {
    let sum = cloud.points.iter().fold([0.0; 3], |s, &p| linalg::add(s, to_v3(p)));
    linalg::scale(sum, 1.0 / cloud.points.len().max(1) as f64)
}

/// Bounding box diagonal.
fn extent(cloud: &PointCloud) -> f64 {
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for &p in &cloud.points {
        for i in 0..3 {
            lo[i] = lo[i].min(f64::from(p[i]));
            hi[i] = hi[i].max(f64::from(p[i]));
        }
    }
    linalg::dist(lo, hi)
}

fn subsample(points: &[[f32; 3]], keep: usize) -> Vec<V3> {
    points.iter().step_by(points.len().div_ceil(keep).max(1)).map(|&p| to_v3(p)).collect()
}

/// Copy with finite points and usable normals, estimated when they are missing.
fn with_normals(cloud: &PointCloud) -> Option<PointCloud> {
    if cloud.points.len() < 12 || cloud.points.iter().flatten().any(|c| !c.is_finite()) {
        return None;
    }
    let mut out = cloud.clone();
    let usable = out.normals.len() == out.points.len() && out.normals.iter().filter(|n| **n == [0.0; 3]).count() * 10 < out.points.len();
    if !usable {
        out.normals = normals::estimate_normals(&out, 12);
        normals::orient_normals(&mut out, 12);
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Vec<V3> {
        vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0], [5.0, 5.0, 2.0]]
    }

    #[test]
    fn manual_recovers_known_pose() {
        let fixed = sample();
        let truth = Pose::from_rodrigues_trans([0.1, 0.2, 0.3], [10.0, -5.0, 3.0]);
        let inv = truth.inverse();
        let moving: Vec<V3> = fixed.iter().map(|&p| inv.apply(p)).collect();
        let r = manual(&fixed, &moving).expect("manual align");
        assert!(r.rmse < 1e-6, "rmse {}", r.rmse);
        for i in 0..fixed.len() {
            let a = r.pose.apply(moving[i]);
            assert!(linalg::dist(a, fixed[i]) < 1e-6);
        }
    }

    #[test]
    fn manual_rejects_bad_input() {
        let p = sample();
        assert!(manual(&p[..2], &p[..2]).is_none());
        assert!(manual(&p[..3], &p[..4]).is_none());
        // collinear correspondences do not constrain the rotation
        let line = vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
        assert!(manual(&line, &line).is_none());
    }

    #[test]
    fn manual_rmse_reports_noise() {
        let fixed = sample();
        let mut moving = fixed.clone();
        moving[0][0] += 1.0; // perturb one correspondence
        let r = manual(&fixed, &moving).expect("manual align");
        assert!(r.rmse > 0.0);
    }

    fn shape() -> PointCloud {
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
        c
    }

    #[test]
    fn auto_registers_moved_cloud() {
        let src = shape();
        let truth = Pose::from_rodrigues_trans([0.08, 0.4, 0.12], [6.0, -3.0, 2.0]);
        let mut dst = PointCloud::default();
        dst.points = src.points.iter().map(|&p| {
            let q = truth.apply([f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]);
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        dst.normals = src.normals.iter().map(|&n| {
            let q = truth.apply_vec([f64::from(n[0]), f64::from(n[1]), f64::from(n[2])]);
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        let p = GlobalParams { feature_radius: 2.0, match_thresh: 0.05, ..Default::default() };
        let r = auto(&src, &dst, &p).expect("auto align");
        let mut max_err = 0.0f64;
        for &q in &src.points {
            let a = r.pose.apply([f64::from(q[0]), f64::from(q[1]), f64::from(q[2])]);
            let b = truth.apply([f64::from(q[0]), f64::from(q[1]), f64::from(q[2])]);
            max_err = max_err.max(linalg::dist(a, b));
        }
        assert!(max_err < 0.5, "max error {max_err}");
    }

    /// Lumpy closed surface without rotational symmetry, `size` across, no normals.
    fn lump(size: f64) -> PointCloud {
        let mut points = Vec::new();
        for j in 1..40 {
            let b = std::f64::consts::PI * f64::from(j) / 40.0;
            for i in 0..60 {
                let a = std::f64::consts::TAU * f64::from(i) / 60.0;
                let r = 0.5 + 0.09 * (3.0 * a).sin() * b.sin() + 0.07 * (a + 0.4).cos() * b.sin() + 0.06 * (2.0 * b).cos();
                let p = [r * b.sin() * a.cos(), 0.8 * r * b.sin() * a.sin(), 1.2 * r * b.cos()];
                points.push(p.map(|c| (c * size) as f32));
            }
        }
        PointCloud::new(points)
    }

    #[test]
    fn search_recovers_poses_at_any_scale() {
        for (size, turn) in [(80.0, [0.0, 0.0, 0.44]), (900.0, [0.5, -1.2, 2.0]), (6.0, [2.6, 0.3, 0.0])] {
            let target = lump(size);
            let truth = Pose::from_rodrigues_trans(turn, [size * 0.3, -size * 0.1, size * 0.2]);
            let inverse = truth.inverse();
            let source = PointCloud::new(target.points.iter().map(|&p| inverse.apply(to_v3(p)).map(|c| c as f32)).collect());
            let found = search(&source, &target).expect("alignment");
            let worst = source.points.iter().zip(&target.points)
                .map(|(&s, &t)| linalg::dist(found.pose.apply(to_v3(s)), to_v3(t))).fold(0.0, f64::max);
            assert!(worst < size * 0.01, "size {size}: worst point error {worst}");
        }
    }

    #[test]
    fn search_rejects_unrelated_shapes() {
        let line = PointCloud::new((0..200).map(|i| [i as f32, 0.0, 0.0]).collect());
        assert!(search(&line, &lump(20.0)).is_none());
    }
}

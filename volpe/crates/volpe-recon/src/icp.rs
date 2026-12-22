//! Iterative closest point registration: point-to-plane on clouds, projective
//! on depth frames, and a coarse-to-fine pyramid.

use crate::linsolve;
use crate::vmap::Frame;
use volpe_geom::kdtree::KdTree;
use volpe_geom::linalg::{self, IcpSystem as Step, V3};
use volpe_geom::pose::Pose;

/// ICP stopping and rejection parameters.
#[derive(Debug, Clone, Copy)]
pub struct IcpParams {
    /// Maximum iterations per level.
    pub max_iter: usize,
    /// Reject correspondences farther than this (millimetres).
    pub dist_thresh: f64,
    /// Stop when the incremental motion norm drops below this.
    pub tol: f64,
}

impl Default for IcpParams {
    fn default() -> Self {
        IcpParams { max_iter: 40, dist_thresh: 50.0, tol: 1e-6 }
    }
}

/// Outcome of a registration.
#[derive(Debug, Clone, Copy)]
pub struct IcpResult {
    /// Transform mapping source points onto the target.
    pub pose: Pose,
    /// Root-mean-square point-to-plane residual of the last iteration.
    pub rmse: f64,
    /// Iterations run.
    pub iterations: usize,
    /// Correspondences used in the last iteration.
    pub inliers: usize,
}

/// Point-to-plane ICP of a source cloud onto a target cloud with known normals.
/// Returns the transform mapping source points onto the target.
pub fn point_to_plane(
    source: &[V3],
    target: &[V3],
    target_normals: &[V3],
    init: Pose,
    p: &IcpParams,
) -> IcpResult {
    let target_f32: Vec<[f32; 3]> = target.iter().map(|q| [q[0] as f32, q[1] as f32, q[2] as f32]).collect();
    let tree = KdTree::new(&target_f32);
    let mut pose = init;
    let mut rmse = f64::INFINITY;
    let mut inliers = 0;
    let mut iterations = 0;
    for it in 0..p.max_iter {
        iterations = it + 1;
        let mut step = Step::new();
        for &s in source {
            let ps = pose.apply(s);
            let Some(idx) = tree.nearest([ps[0] as f32, ps[1] as f32, ps[2] as f32]) else { continue };
            let n = target_normals[idx];
            if linalg::norm2(n) < 0.25 {
                continue;
            }
            let d = linalg::sub(ps, target[idx]);
            if linalg::norm(d) > p.dist_thresh {
                continue;
            }
            let r_plane = linalg::dot(d, n).abs();
            let huber_delta = (p.dist_thresh * 0.25).max(1e-6);
            let w = if r_plane <= huber_delta { 1.0 } else { (huber_delta / r_plane).sqrt() };
            let ps_w = linalg::add(target[idx], linalg::scale(d, w));
            step.add(ps_w, target[idx], n);
        }
        inliers = step.count();
        let count = step.count();
        let err = step.error();
        let Some((next, motion)) = solve_step(step, &pose) else { break };
        rmse = if count > 0 { (err / count as f64).sqrt() } else { f64::INFINITY };
        pose = next;
        if motion < p.tol {
            break;
        }
    }
    IcpResult { pose, rmse, iterations, inliers }
}

/// Projective point-to-plane ICP: associates source pixels to target pixels by
/// projection. `init` maps source-camera points into the target camera frame.
pub fn projective(source: &Frame, target: &Frame, init: Pose, p: &IcpParams) -> IcpResult {
    let mut pose = init;
    let mut rmse = f64::INFINITY;
    let mut inliers = 0;
    let mut iterations = 0;
    for it in 0..p.max_iter {
        iterations = it + 1;
        let mut step = Step::new();
        for i in 0..source.vertices.len() {
            if !source.valid[i] {
                continue;
            }
            let ps = pose.apply(source.vertices[i]);
            let Some(j) = target.project(ps) else { continue };
            if !target.valid[j] {
                continue;
            }
            let n = target.normals[j];
            if linalg::norm2(n) < 0.25 {
                continue;
            }
            let sn = pose.apply_vec(source.normals[i]);
            if linalg::norm2(sn) >= 0.25 && linalg::dot(sn, n) < 0.2 {
                continue;
            }
            let d = linalg::sub(ps, target.vertices[j]);
            if linalg::norm(d) > p.dist_thresh {
                continue;
            }
            let r_plane = linalg::dot(d, n).abs();
            let huber_delta = (p.dist_thresh * 0.25).max(1e-6);
            let w = if r_plane <= huber_delta { 1.0 } else { (huber_delta / r_plane).sqrt() };
            let ps_w = linalg::add(target.vertices[j], linalg::scale(d, w));
            step.add(ps_w, target.vertices[j], n);
        }
        inliers = step.count();
        let count = step.count();
        let err = step.error();
        let Some((next, motion)) = solve_step(step, &pose) else { break };
        rmse = if count > 0 { (err / count as f64).sqrt() } else { f64::INFINITY };
        pose = next;
        if motion < p.tol {
            break;
        }
    }
    IcpResult { pose, rmse, iterations, inliers }
}

/// Solves the accumulated step and returns the updated pose plus motion norm.
fn solve_step(step: Step, pose: &Pose) -> Option<(Pose, f64)> {
    if step.count() < 6 {
        return None;
    }
    let mut a: Vec<Vec<f64>> = step.matrix().iter().map(|r| r.to_vec()).collect();
    for i in 0..6 {
        a[i][i] += 1e-6 * (a[i][i].abs() + 1.0);
    }
    let x = linsolve::solve(&a, step.rhs())?;
    let inc = Pose::from_rodrigues_trans([x[0], x[1], x[2]], [x[3], x[4], x[5]]);
    let motion = linalg::norm([x[0], x[1], x[2]]) + linalg::norm([x[3], x[4], x[5]]);
    Some((inc.compose(pose), motion))
}

/// Coarse-to-fine projective ICP over a pyramid of `levels` downsampled frames
/// (factor 2 per level). The distance threshold widens at coarser levels.
pub fn pyramid(source: &Frame, target: &Frame, init: Pose, levels: usize, p: &IcpParams) -> IcpResult {
    let mut src_levels = vec![source.clone()];
    let mut tgt_levels = vec![target.clone()];
    for _ in 1..levels.max(1) {
        let s = src_levels.last().unwrap().downsample(2);
        let t = tgt_levels.last().unwrap().downsample(2);
        if s.width < 4 || s.height < 4 {
            break;
        }
        src_levels.push(s);
        tgt_levels.push(t);
    }
    let mut pose = init;
    let mut last = IcpResult { pose, rmse: f64::INFINITY, iterations: 0, inliers: 0 };
    for level in (0..src_levels.len()).rev() {
        let scale = (1usize << level) as f64;
        let lp = IcpParams { dist_thresh: p.dist_thresh * scale, ..*p };
        last = projective(&src_levels[level], &tgt_levels[level], pose, &lp);
        pose = last.pose;
    }
    last
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vmap::Intrinsics;

    fn close(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    /// A curved surface sampled as a cloud with analytic normals. Curvature makes
    /// all six degrees of freedom observable for point-to-plane ICP (a flat plane
    /// would leave tangential motion unconstrained).
    fn surface_cloud(w: usize, h: usize) -> (Vec<V3>, Vec<V3>) {
        let mut pts = Vec::new();
        let mut nrm = Vec::new();
        for v in 0..h {
            for u in 0..w {
                let x = u as f64 - w as f64 / 2.0;
                let y = v as f64 - h as f64 / 2.0;
                let z = 300.0 + 0.02 * x * x + 0.015 * y * y;
                pts.push([x, y, z]);
                // surface z = f(x,y); normal toward the camera is (fx, fy, -1)
                nrm.push(linalg::normalize([0.04 * x, 0.03 * y, -1.0]));
            }
        }
        (pts, nrm)
    }

    #[test]
    fn point_to_plane_recovers_transform() {
        let (target, normals) = surface_cloud(40, 30);
        let truth = Pose::from_rodrigues_trans([0.02, -0.03, 0.05], [4.0, -3.0, 6.0]);
        let source: Vec<V3> = target.iter().map(|&q| truth.inverse().apply(q)).collect();
        let p = IcpParams { max_iter: 60, dist_thresh: 40.0, tol: 1e-9 };
        let res = point_to_plane(&source, &target, &normals, Pose::identity(), &p);
        for &s in &source[..50] {
            let got = res.pose.apply(s);
            let want = truth.apply(s);
            for i in 0..3 {
                assert!(close(got[i], want[i], 0.5), "got {got:?} want {want:?}");
            }
        }
        assert!(res.rmse < 0.5, "rmse {}", res.rmse);
    }

    #[test]
    fn projective_recovers_transform() {
        let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
        let (w, h) = (64, 48);
        // target: a gently curved surface so projection is well constrained
        let mut depth = vec![0.0f32; w * h];
        for v in 0..h {
            for u in 0..w {
                let x = u as f64 - 32.0;
                let y = v as f64 - 24.0;
                depth[v * w + u] = (300.0 + 0.02 * x * x + 0.015 * y * y) as f32;
            }
        }
        let target = Frame::from_depth(&depth, w, h, k);
        let truth = Pose::from_rodrigues_trans([0.01, 0.02, -0.03], [3.0, 2.0, 4.0]);
        // source: the same surface with vertices moved by the inverse transform,
        // so registering source onto target must recover `truth`
        let mut source = target.clone();
        let inv = truth.inverse();
        for i in 0..source.vertices.len() {
            if source.valid[i] {
                source.vertices[i] = inv.apply(source.vertices[i]);
            }
        }
        let p = IcpParams { max_iter: 80, dist_thresh: 60.0, tol: 1e-9 };
        let res = projective(&source, &target, Pose::identity(), &p);
        // the recovered pose should map source vertices close to the target surface
        let mut worst = 0.0f64;
        for i in 0..source.vertices.len() {
            if !source.valid[i] {
                continue;
            }
            let ps = res.pose.apply(source.vertices[i]);
            if let Some(j) = target.project(ps) {
                if target.valid[j] {
                    let d = linalg::norm(linalg::sub(ps, target.vertices[j]));
                    worst = worst.max(d);
                }
            }
        }
        assert!(worst < 3.0, "worst residual {worst}");
    }

    #[test]
    fn pyramid_matches_fine() {
        let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
        let (w, h) = (64, 48);
        let mut depth = vec![0.0f32; w * h];
        for v in 0..h {
            for u in 0..w {
                let x = u as f64 - 32.0;
                let y = v as f64 - 24.0;
                depth[v * w + u] = (300.0 + 0.02 * x * x + 0.015 * y * y) as f32;
            }
        }
        let target = Frame::from_depth(&depth, w, h, k);
        let truth = Pose::from_rodrigues_trans([0.0, 0.0, 0.04], [5.0, -4.0, 3.0]);
        let source = Frame::from_depth(&depth, w, h, k);
        // shift source vertices by the inverse truth so registration must recover it
        let mut shifted = source.clone();
        let inv = truth.inverse();
        for i in 0..shifted.vertices.len() {
            if shifted.valid[i] {
                shifted.vertices[i] = inv.apply(shifted.vertices[i]);
            }
        }
        let p = IcpParams { max_iter: 60, dist_thresh: 40.0, tol: 1e-9 };
        let res = pyramid(&shifted, &target, Pose::identity(), 3, &p);
        let probe = [10.0, -8.0, 300.0];
        let got = res.pose.apply(probe);
        let want = truth.apply(probe);
        for i in 0..3 {
            assert!(close(got[i], want[i], 2.0), "got {got:?} want {want:?}");
        }
    }
}

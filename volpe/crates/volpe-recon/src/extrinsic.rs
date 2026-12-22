//! Texture-to-mesh extrinsic refinement for Volpe Studio.
//!
//! Refines a camera pose so known 3D points reproject onto their observed 2D
//! image locations: Gauss-Newton on the reprojection error with a left-multiply
//! twist parameterization and backtracking line search. This is the
//! extrinsic-optimization core of texture registration; the 3D-2D
//! correspondences come from feature matching (`volpe-mesh::features`) or manual
//! picking. Hand-rolled on `volpe-geom`; the 6x6 normal equations are solved with
//! [`crate::linsolve`]. No external dependencies.

use crate::linsolve;
use volpe_geom::linalg::{self, V3};
use volpe_geom::pose::Pose;
use volpe_tsdf::Intrinsics;

/// Pinhole projection of a world point under `pose`, in pixels. The caller
/// guarantees the point is in front of the camera (`z > 0`).
fn project(k: &Intrinsics, pose: &Pose, p: V3) -> [f64; 2] {
    let pc = pose.apply(p);
    let (fx, fy, cx, cy) = (f64::from(k.fx), f64::from(k.fy), f64::from(k.cx), f64::from(k.cy));
    [fx * pc[0] / pc[2] + cx, fy * pc[1] / pc[2] + cy]
}

/// Root-mean-square reprojection error (pixels) of `points` against `obs` under
/// `pose`. Only correspondences in front of the camera are counted; returns
/// infinity when none is valid. `points` and `obs` are paired by index.
pub fn reprojection_rmse(k: &Intrinsics, pose: &Pose, points: &[V3], obs: &[[f64; 2]]) -> f64 {
    let n = points.len().min(obs.len());
    let mut sum = 0.0;
    let mut used = 0usize;
    for i in 0..n {
        let pc = pose.apply(points[i]);
        if pc[2] <= 1e-9 {
            continue;
        }
        let uv = project(k, pose, points[i]);
        let du = uv[0] - obs[i][0];
        let dv = uv[1] - obs[i][1];
        sum += du * du + dv * dv;
        used += 1;
    }
    if used == 0 {
        return f64::INFINITY;
    }
    (sum / used as f64).sqrt()
}

/// Outcome of an extrinsic refinement.
#[derive(Debug, Clone, Copy)]
pub struct ExtrinsicResult {
    /// Refined world-to-camera pose.
    pub pose: Pose,
    /// Final reprojection RMSE in pixels.
    pub rmse: f64,
    /// Gauss-Newton steps actually accepted.
    pub iterations: usize,
}

/// Refines `initial` so `points` reproject onto `obs`, minimizing reprojection
/// error. Each step builds the 6x6 Gauss-Newton normal equations from the
/// analytic Jacobian of a left-multiply twist (rotation `w`, translation `v`),
/// solves `H xi = -J^T e`, and accepts the step only if a backtracking line
/// search reduces the RMSE. Needs at least 3 equal-length correspondences;
/// returns `None` otherwise. Points behind the camera are skipped per step.
pub fn refine(
    k: &Intrinsics,
    points: &[V3],
    obs: &[[f64; 2]],
    initial: &Pose,
    iters: usize,
) -> Option<ExtrinsicResult> {
    if points.len() < 3 || points.len() != obs.len() {
        return None;
    }
    let (fx, fy, cx, cy) = (f64::from(k.fx), f64::from(k.fy), f64::from(k.cx), f64::from(k.cy));
    let mut pose = *initial;
    let mut best = reprojection_rmse(k, &pose, points, obs);
    let mut steps = 0usize;
    for _ in 0..iters {
        let mut h = vec![vec![0.0f64; 6]; 6];
        let mut g = vec![0.0f64; 6];
        let mut used = 0usize;
        for i in 0..points.len() {
            let pc = pose.apply(points[i]);
            let z = pc[2];
            if z <= 1e-9 {
                continue;
            }
            let (x, y) = (pc[0], pc[1]);
            let u = fx * x / z + cx;
            let v = fy * y / z + cy;
            let eu = u - obs[i][0];
            let ev = v - obs[i][1];
            let fxz = fx / z;
            let fyz = fy / z;
            let fxz2 = fx / (z * z);
            let fyz2 = fy / (z * z);
            // Jacobian of (u, v) w.r.t. the left twist [w0, w1, w2, v0, v1, v2].
            let ju = [-fxz2 * x * y, fx + fxz2 * x * x, -fxz * y, fxz, 0.0, -fxz2 * x];
            let jv = [-fy - fyz2 * y * y, fyz2 * y * x, fyz * x, 0.0, fyz, -fyz2 * y];
            for a in 0..6 {
                g[a] += ju[a] * eu + jv[a] * ev;
                for b in 0..6 {
                    h[a][b] += ju[a] * ju[b] + jv[a] * jv[b];
                }
            }
            used += 1;
        }
        if used < 3 {
            break;
        }
        for a in 0..6 {
            h[a][a] += 1e-8 * (h[a][a].abs() + 1.0);
        }
        let neg: Vec<f64> = g.iter().map(|v| -v).collect();
        let xi = match linsolve::solve(&h, &neg) {
            Some(x) => x,
            None => break,
        };
        let w = [xi[0], xi[1], xi[2]];
        let t = [xi[3], xi[4], xi[5]];
        let mut step = 1.0;
        let mut accepted = false;
        let in_front_count = |pose_c: &Pose| -> usize {
            points.iter().filter(|&&p| pose_c.apply(p)[2] > 1e-9).count()
        };
        let base_in_front = in_front_count(&pose);
        for _ in 0..16 {
            let delta = Pose::from_rodrigues_trans(linalg::scale(w, step), linalg::scale(t, step));
            let cand = delta.compose(&pose);
            if in_front_count(&cand) < base_in_front.min(3) {
                step *= 0.5;
                continue;
            }
            let e = reprojection_rmse(k, &cand, points, obs);
            if e < best {
                pose = cand;
                best = e;
                accepted = true;
                break;
            }
            step *= 0.5;
        }
        if !accepted {
            break;
        }
        steps += 1;
        if best < 1e-10 {
            break;
        }
    }
    Some(ExtrinsicResult { pose, rmse: best, iterations: steps })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn intrinsics() -> Intrinsics {
        Intrinsics { fx: 500.0, fy: 500.0, cx: 320.0, cy: 240.0 }
    }

    fn scene() -> Vec<V3> {
        let mut pts = Vec::new();
        for ix in -1..=1 {
            for iy in -1..=1 {
                for iz in 0..2 {
                    pts.push([f64::from(ix) * 0.6, f64::from(iy) * 0.5, 3.0 + f64::from(iz)]);
                }
            }
        }
        pts
    }

    fn observations(k: &Intrinsics, pose: &Pose, pts: &[V3]) -> Vec<[f64; 2]> {
        pts.iter().map(|&p| project(k, pose, p)).collect()
    }

    #[test]
    fn rmse_zero_at_true_pose() {
        let k = intrinsics();
        let pts = scene();
        let truth = Pose::from_rodrigues_trans([0.05, -0.03, 0.08], [0.2, -0.1, 0.4]);
        let obs = observations(&k, &truth, &pts);
        assert!(reprojection_rmse(&k, &truth, &pts, &obs) < 1e-9);
    }

    #[test]
    fn refine_recovers_perturbed_pose() {
        let k = intrinsics();
        let pts = scene();
        let truth = Pose::from_rodrigues_trans([0.05, -0.03, 0.08], [0.2, -0.1, 0.4]);
        let obs = observations(&k, &truth, &pts);
        let initial = Pose::from_rodrigues_trans([0.12, 0.04, -0.05], [0.35, 0.05, 0.2]);
        let before = reprojection_rmse(&k, &initial, &pts, &obs);
        let res = refine(&k, &pts, &obs, &initial, 60).expect("refine");
        assert!(res.rmse < 1e-3, "rmse {} too large", res.rmse);
        assert!(res.rmse < before);
        assert!(res.iterations >= 1);
        for &p in &pts {
            let a = truth.apply(p);
            let b = res.pose.apply(p);
            for i in 0..3 {
                assert!((a[i] - b[i]).abs() < 1e-3, "pose mismatch at {p:?}");
            }
        }
    }

    #[test]
    fn refine_identity_start_stays_optimal() {
        let k = intrinsics();
        let pts = scene();
        let truth = Pose::from_rodrigues_trans([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        let obs = observations(&k, &truth, &pts);
        let res = refine(&k, &pts, &obs, &truth, 30).expect("refine");
        assert!(res.rmse < 1e-9);
    }

    #[test]
    fn refine_rejects_bad_input() {
        let k = intrinsics();
        let pts = vec![[0.0, 0.0, 3.0], [1.0, 0.0, 3.0]];
        let obs = vec![[320.0, 240.0], [480.0, 240.0]];
        assert!(refine(&k, &pts, &obs, &Pose::identity(), 10).is_none());
        let pts3 = vec![[0.0, 0.0, 3.0], [1.0, 0.0, 3.0], [0.0, 1.0, 3.0]];
        assert!(refine(&k, &pts3, &obs, &Pose::identity(), 10).is_none());
    }
}

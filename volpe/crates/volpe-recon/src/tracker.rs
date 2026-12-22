//! Feature-based tracking and bundle adjustment for Volpe Studio.
//!
//! The feature-based alternative to the RGBD fusion path: a sparse map of 3D
//! points observed by keyframe cameras. New points are triangulated from two
//! views, a moving camera is localized against the map by reprojection
//! refinement (PnP), and the whole map is refined by a gauge-fixed
//! Schur-complement bundle adjustment. Hand-rolled on `volpe-geom`; the dense
//! normal equations are solved with [`crate::linsolve`] and pose localization
//! reuses [`crate::extrinsic`]. No external dependencies.

use crate::extrinsic;
use crate::linsolve;
use volpe_geom::linalg::{self, V3};
use volpe_geom::pose::Pose;
use volpe_tsdf::Intrinsics;

/// Pinhole projection of a world point under `pose`, in pixels.
fn project(k: &Intrinsics, pose: &Pose, p: V3) -> [f64; 2] {
    let pc = pose.apply(p);
    let (fx, fy, cx, cy) = (f64::from(k.fx), f64::from(k.fy), f64::from(k.cx), f64::from(k.cy));
    [fx * pc[0] / pc[2] + cx, fy * pc[1] / pc[2] + cy]
}

/// Triangulates a 3D point from its pixel observations in two posed views.
///
/// Each observation defines a world-space ray from the camera centre through the
/// pixel; the point is the least-squares midpoint of the two rays (the closest
/// points of two skew lines). Returns `None` when the rays are near parallel or
/// the intersection lies behind either camera.
/// Triangulates a 3D point from pixel observations in two calibrated cameras with distinct intrinsics.
pub fn triangulate_two_cam(
    ka: &Intrinsics,
    pa: &Pose,
    ua: [f64; 2],
    kb: &Intrinsics,
    pb: &Pose,
    ub: [f64; 2],
) -> Option<V3> {
    let (fxa, fya, cxa, cya) = (f64::from(ka.fx), f64::from(ka.fy), f64::from(ka.cx), f64::from(ka.cy));
    let (fxb, fyb, cxb, cyb) = (f64::from(kb.fx), f64::from(kb.fy), f64::from(kb.cx), f64::from(kb.cy));
    let ia = pa.inverse();
    let ib = pb.inverse();
    let oa = ia.apply([0.0, 0.0, 0.0]);
    let ob = ib.apply([0.0, 0.0, 0.0]);
    let da = linalg::normalize(ia.apply_vec([(ua[0] - cxa) / fxa, (ua[1] - cya) / fya, 1.0]));
    let db = linalg::normalize(ib.apply_vec([(ub[0] - cxb) / fxb, (ub[1] - cyb) / fyb, 1.0]));
    let w = linalg::sub(oa, ob);
    let b = linalg::dot(da, db);
    let d = linalg::dot(da, w);
    let e = linalg::dot(db, w);
    let denom = 1.0 - b * b;
    if denom.abs() < 1e-12 {
        return None;
    }
    let sa = (b * e - d) / denom;
    let sb = (e - b * d) / denom;
    if sa <= 0.0 || sb <= 0.0 {
        return None;
    }
    let qa = linalg::add(oa, linalg::scale(da, sa));
    let qb = linalg::add(ob, linalg::scale(db, sb));
    Some(linalg::scale(linalg::add(qa, qb), 0.5))
}

/// Triangulates a 3D point from its pixel observations in two posed views sharing `k`.
pub fn triangulate(
    k: &Intrinsics,
    pa: &Pose,
    ua: [f64; 2],
    pb: &Pose,
    ub: [f64; 2],
) -> Option<V3> {
    triangulate_two_cam(k, pa, ua, k, pb, ub)
}

/// One keyframe observation of one map point at a pixel location.
#[derive(Debug, Clone, Copy)]
pub struct Observation {
    /// Index into the keyframe pose list.
    pub frame: usize,
    /// Index into the map point list.
    pub point: usize,
    /// Observed pixel location.
    pub uv: [f64; 2],
}

/// Total squared reprojection error over the observations in front of the camera.
fn cost(k: &Intrinsics, poses: &[Pose], points: &[V3], obs: &[Observation]) -> f64 {
    let mut sum = 0.0;
    for o in obs {
        if o.frame >= poses.len() || o.point >= points.len() {
            continue;
        }
        let pc = poses[o.frame].apply(points[o.point]);
        if pc[2] <= 1e-9 {
            continue;
        }
        let uv = project(k, &poses[o.frame], points[o.point]);
        let du = uv[0] - o.uv[0];
        let dv = uv[1] - o.uv[1];
        sum += du * du + dv * dv;
    }
    sum
}

/// Inverts a 3x3 matrix by solving `a * x = e_i` for each unit column.
fn inv3(a: &[[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let mut out = [[0.0f64; 3]; 3];
    for col in 0..3 {
        let rhs = [
            if col == 0 { 1.0 } else { 0.0 },
            if col == 1 { 1.0 } else { 0.0 },
            if col == 2 { 1.0 } else { 0.0 },
        ];
        let x = linsolve::solve(&a.iter().map(|r| r.to_vec()).collect::<Vec<_>>(), &rhs)?;
        for row in 0..3 {
            out[row][col] = x[row];
        }
    }
    Some(out)
}

/// Jointly refines keyframe `poses` and map `points` to minimize reprojection
/// error against `obs`, by Gauss-Newton with a Schur complement that
/// marginalizes the points. The first pose is held fixed to remove the six-fold
/// rigid gauge freedom, and the depth of the first map point is held to anchor
/// the remaining scale gauge. Each step is accepted only if a backtracking line
/// search reduces the total squared error. Returns the final cost. Needs at
/// least two poses and one point; otherwise returns the unchanged cost.
pub fn bundle_adjust(
    k: &Intrinsics,
    poses: &mut [Pose],
    points: &mut [V3],
    obs: &[Observation],
    iters: usize,
) -> f64 {
    let m = poses.len();
    let n = points.len();
    if m < 2 || n == 0 {
        return cost(k, poses, points, obs);
    }
    let (fx, fy, cx, cy) = (f64::from(k.fx), f64::from(k.fy), f64::from(k.cx), f64::from(k.cy));
    let free = m - 1;
    let mut best = cost(k, poses, points, obs);
    let mut lambda = 1e-3f64;
    for _ in 0..iters {
        let mut hff = vec![[[0.0f64; 6]; 6]; m];
        let mut bf = vec![[0.0f64; 6]; m];
        let mut hpp = vec![[[0.0f64; 3]; 3]; n];
        let mut bp = vec![[0.0f64; 3]; n];
        // Per point: the frames observing it and the 6x3 cross block Jf^T Jp.
        let mut cross: Vec<Vec<(usize, [[f64; 3]; 6])>> = vec![Vec::new(); n];
        let mut used = 0usize;
        for o in obs {
            if o.frame >= m || o.point >= n {
                continue;
            }
            let pose = &poses[o.frame];
            let pc = pose.apply(points[o.point]);
            let z = pc[2];
            if z <= 1e-9 {
                continue;
            }
            let (x, y) = (pc[0], pc[1]);
            let u = fx * x / z + cx;
            let v = fy * y / z + cy;
            let eu = u - o.uv[0];
            let ev = v - o.uv[1];
            let fxz = fx / z;
            let fyz = fy / z;
            let fxz2 = fx / (z * z);
            let fyz2 = fy / (z * z);
            let ju = [-fxz2 * x * y, fx + fxz2 * x * x, -fxz * y, fxz, 0.0, -fxz2 * x];
            let jv = [-fy - fyz2 * y * y, fyz2 * y * x, fyz * x, 0.0, fyz, -fyz2 * y];
            let r = &pose.rot;
            let mut jp = [[0.0f64; 3]; 2];
            for b in 0..3 {
                jp[0][b] = fxz * r[0][b] - fxz2 * x * r[2][b];
                jp[1][b] = fyz * r[1][b] - fyz2 * y * r[2][b];
            }
            let f = o.frame;
            let p = o.point;
            let mut hfp = [[0.0f64; 3]; 6];
            for a in 0..6 {
                bf[f][a] += ju[a] * eu + jv[a] * ev;
                for b in 0..6 {
                    hff[f][a][b] += ju[a] * ju[b] + jv[a] * jv[b];
                }
                for b in 0..3 {
                    hfp[a][b] = ju[a] * jp[0][b] + jv[a] * jp[1][b];
                }
            }
            for a in 0..3 {
                bp[p][a] += jp[0][a] * eu + jp[1][a] * ev;
                for b in 0..3 {
                    hpp[p][a][b] += jp[0][a] * jp[0][b] + jp[1][a] * jp[1][b];
                }
            }
            cross[p].push((f, hfp));
            used += 1;
        }
        if used < 6 {
            break;
        }
        // Fix the scale gauge. Holding pose 0 removes the six rigid degrees of
        // freedom, but a global scaling of points and camera centers about
        // camera 0 still leaves every reprojection unchanged. Anchor the scale
        // by holding the depth of the first map point at its current value:
        // decouple its z from the point block and from the pose cross blocks.
        for a in 0..3 {
            hpp[0][2][a] = 0.0;
            hpp[0][a][2] = 0.0;
        }
        hpp[0][2][2] = 1.0;
        bp[0][2] = 0.0;
        for entry in &mut cross[0] {
            for a in 0..6 {
                entry.1[a][2] = 0.0;
            }
        }
        // Levenberg-Marquardt: damp the reduced system, retry with a larger
        // lambda when a step fails to reduce the cost.
        let dim = 6 * free;
        let mut accepted = false;
        for _ in 0..12 {
            // Damped point-block inverses (kept consistent with the Schur use).
            let mut hpp_inv = vec![[[0.0f64; 3]; 3]; n];
            let mut ok = true;
            for p in 0..n {
                let mut hd = hpp[p];
                for a in 0..3 {
                    hd[a][a] += lambda * (hpp[p][a][a].abs() + 1e-6);
                }
                match inv3(&hd) {
                    Some(v) => hpp_inv[p] = v,
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            if !ok {
                lambda *= 5.0;
                continue;
            }
            // Schur complement over the free poses (1..m).
            let mut s = vec![vec![0.0f64; dim]; dim];
            let mut rhs = vec![0.0f64; dim];
            for f in 1..m {
                let base = 6 * (f - 1);
                for a in 0..6 {
                    rhs[base + a] = -bf[f][a];
                    for b in 0..6 {
                        s[base + a][base + b] += hff[f][a][b];
                    }
                    s[base + a][base + a] += lambda * (hff[f][a][a].abs() + 1e-6);
                }
            }
            for p in 0..n {
                let inv = &hpp_inv[p];
                let mut tmp: Vec<(usize, [[f64; 3]; 6])> = Vec::new();
                for &(f, ref hfp) in &cross[p] {
                    if f == 0 {
                        continue;
                    }
                    let mut t = [[0.0f64; 3]; 6];
                    for a in 0..6 {
                        for c in 0..3 {
                            let mut acc = 0.0;
                            for d in 0..3 {
                                acc += hfp[a][d] * inv[d][c];
                            }
                            t[a][c] = acc;
                        }
                    }
                    let base = 6 * (f - 1);
                    for a in 0..6 {
                        let mut acc = 0.0;
                        for c in 0..3 {
                            acc += t[a][c] * bp[p][c];
                        }
                        rhs[base + a] += acc;
                    }
                    tmp.push((f, t));
                }
                for &(f, ref tf) in &tmp {
                    let bf_base = 6 * (f - 1);
                    for &(g, ref hfp_g) in &cross[p] {
                        if g == 0 {
                            continue;
                        }
                        let bg_base = 6 * (g - 1);
                        for a in 0..6 {
                            for b in 0..6 {
                                let mut acc = 0.0;
                                for c in 0..3 {
                                    acc += tf[a][c] * hfp_g[b][c];
                                }
                                s[bf_base + a][bg_base + b] -= acc;
                            }
                        }
                    }
                }
            }
            let dx = match linsolve::solve(&s, &rhs) {
                Some(x) => x,
                None => {
                    lambda *= 5.0;
                    continue;
                }
            };
            let mut dpose = vec![[0.0f64; 6]; m];
            for f in 1..m {
                let base = 6 * (f - 1);
                for a in 0..6 {
                    dpose[f][a] = dx[base + a];
                }
            }
            let mut dpoint = vec![[0.0f64; 3]; n];
            for p in 0..n {
                let mut accum = [-bp[p][0], -bp[p][1], -bp[p][2]];
                for &(f, ref hfp) in &cross[p] {
                    for c in 0..3 {
                        let mut acc = 0.0;
                        for a in 0..6 {
                            acc += hfp[a][c] * dpose[f][a];
                        }
                        accum[c] -= acc;
                    }
                }
                let inv = &hpp_inv[p];
                for a in 0..3 {
                    let mut acc = 0.0;
                    for c in 0..3 {
                        acc += inv[a][c] * accum[c];
                    }
                    dpoint[p][a] = acc;
                }
            }
            let mut np = poses.to_vec();
            let mut nq = points.to_vec();
            for f in 1..m {
                let w = [dpose[f][0], dpose[f][1], dpose[f][2]];
                let t = [dpose[f][3], dpose[f][4], dpose[f][5]];
                np[f] = Pose::from_rodrigues_trans(w, t).compose(&poses[f]);
            }
            for p in 0..n {
                for a in 0..3 {
                    nq[p][a] += dpoint[p][a];
                }
            }
            let c = cost(k, &np, &nq, obs);
            if c < best {
                poses.copy_from_slice(&np);
                points.copy_from_slice(&nq);
                best = c;
                lambda = (lambda / 3.0).max(1e-12);
                accepted = true;
                break;
            }
            lambda *= 5.0;
        }
        if !accepted || best < 1e-12 {
            break;
        }
    }
    best
}

/// Keyframe insertion policy: request a new keyframe when tracking is weak
/// (fewer than `min_tracked` map points matched) or the matched count has dropped
/// below `ratio` times the previous keyframe's count.
pub fn need_keyframe(tracked_now: usize, tracked_prev: usize, min_tracked: usize, ratio: f64) -> bool {
    if tracked_now < min_tracked {
        return true;
    }
    tracked_prev > 0 && (tracked_now as f64) < ratio * (tracked_prev as f64)
}

/// Tuning for a feature-tracking session.
#[derive(Debug, Clone)]
pub struct TrackerParams {
    /// Gauss-Newton iterations for pose localization (PnP).
    pub pnp_iters: usize,
    /// Gauss-Newton iterations for bundle adjustment.
    pub ba_iters: usize,
    /// Minimum matched map points to consider tracking healthy.
    pub min_tracked: usize,
    /// Matched-count drop ratio that triggers a new keyframe.
    pub keyframe_ratio: f64,
}

impl Default for TrackerParams {
    fn default() -> Self {
        TrackerParams { pnp_iters: 60, ba_iters: 30, min_tracked: 8, keyframe_ratio: 0.9 }
    }
}

/// A sparse feature map: keyframe cameras, 3D map points and their observations.
///
/// New points are triangulated from two keyframes, a moving camera is localized
/// against the map by reprojection refinement, and [`Tracker::optimize`] runs a
/// gauge-fixed bundle adjustment over the whole map.
pub struct Tracker {
    k: Intrinsics,
    /// Keyframe world-to-camera poses.
    pub poses: Vec<Pose>,
    /// Map point positions in world coordinates.
    pub points: Vec<V3>,
    /// All keyframe observations of map points.
    pub obs: Vec<Observation>,
    /// Session tuning.
    pub params: TrackerParams,
}

impl Tracker {
    /// An empty map with the given intrinsics and tuning.
    pub fn new(k: Intrinsics, params: TrackerParams) -> Self {
        Tracker { k, poses: Vec::new(), points: Vec::new(), obs: Vec::new(), params }
    }

    /// Appends a keyframe pose and returns its frame index.
    pub fn add_keyframe(&mut self, pose: Pose) -> usize {
        self.poses.push(pose);
        self.poses.len() - 1
    }

    /// Records that keyframe `frame` sees map point `point` at `uv`.
    pub fn observe(&mut self, frame: usize, point: usize, uv: [f64; 2]) {
        self.obs.push(Observation { frame, point, uv });
    }

    /// Triangulates a new map point from pixel matches in two existing keyframes,
    /// appends it with both observations, and returns its point index. `None`
    /// when the rays do not intersect in front of both cameras.
    pub fn triangulate(&mut self, fa: usize, ua: [f64; 2], fb: usize, ub: [f64; 2]) -> Option<usize> {
        let p = triangulate(&self.k, &self.poses[fa], ua, &self.poses[fb], ub)?;
        let id = self.points.len();
        self.points.push(p);
        self.obs.push(Observation { frame: fa, point: id, uv: ua });
        self.obs.push(Observation { frame: fb, point: id, uv: ub });
        Some(id)
    }

    /// Localizes a camera against the map from `(map point, pixel)` matches and a
    /// motion-model `initial` pose, by reprojection refinement. `None` when fewer
    /// than three matches are supplied.
    pub fn track(&self, matched: &[(usize, [f64; 2])], initial: &Pose) -> Option<Pose> {
        if matched.len() < 3 {
            return None;
        }
        let pts: Vec<V3> = matched.iter().map(|&(id, _)| self.points[id]).collect();
        let obs: Vec<[f64; 2]> = matched.iter().map(|&(_, uv)| uv).collect();
        extrinsic::refine(&self.k, &pts, &obs, initial, self.params.pnp_iters).map(|r| r.pose)
    }

    /// Runs bundle adjustment over all keyframes and map points. Returns the
    /// final total squared reprojection error.
    pub fn optimize(&mut self) -> f64 {
        bundle_adjust(&self.k, &mut self.poses, &mut self.points, &self.obs, self.params.ba_iters)
    }

    /// Root-mean-square reprojection error over the current map.
    pub fn rmse(&self) -> f64 {
        let mut sum = 0.0;
        let mut used = 0usize;
        for o in &self.obs {
            let pc = self.poses[o.frame].apply(self.points[o.point]);
            if pc[2] <= 1e-9 {
                continue;
            }
            let uv = project(&self.k, &self.poses[o.frame], self.points[o.point]);
            let du = uv[0] - o.uv[0];
            let dv = uv[1] - o.uv[1];
            sum += du * du + dv * dv;
            used += 1;
        }
        if used == 0 {
            return f64::INFINITY;
        }
        (sum / used as f64).sqrt()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn intrinsics() -> Intrinsics {
        Intrinsics { fx: 500.0, fy: 500.0, cx: 320.0, cy: 240.0 }
    }

    fn scene() -> Vec<V3> {
        let mut pts = Vec::new();
        for ix in -1i32..=1 {
            for iy in -1i32..=1 {
                for iz in 0i32..=2 {
                    pts.push([
                        f64::from(ix) * 0.5,
                        f64::from(iy) * 0.5,
                        3.5 + f64::from(iz) * 0.8 + 0.1 * f64::from(ix * iy),
                    ]);
                }
            }
        }
        pts
    }

    #[test]
    fn triangulate_recovers_point() {
        let k = intrinsics();
        let pa = Pose::identity();
        let pb = Pose::from_rodrigues_trans([0.0, 0.05, 0.0], [0.5, 0.0, 0.0]);
        let truth = [0.3, -0.2, 4.5];
        let ua = project(&k, &pa, truth);
        let ub = project(&k, &pb, truth);
        let p = triangulate(&k, &pa, ua, &pb, ub).expect("triangulate");
        for i in 0..3 {
            assert!((p[i] - truth[i]).abs() < 1e-6, "axis {i}: {} vs {}", p[i], truth[i]);
        }
    }

    #[test]
    fn triangulate_parallel_rays_none() {
        let k = intrinsics();
        let pa = Pose::identity();
        let pb = Pose::from_rodrigues_trans([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        let uv = [320.0, 240.0];
        assert!(triangulate(&k, &pa, uv, &pb, uv).is_none());
    }

    /// World-to-camera pose of a camera at `c` looking at `target`, up = +y.
    fn look_at(c: V3, target: V3) -> Pose {
        let f = linalg::normalize(linalg::sub(target, c));
        let r = linalg::normalize(linalg::cross([0.0, 1.0, 0.0], f));
        let u = linalg::cross(f, r);
        let rot = [r, u, f];
        let trans = linalg::scale(linalg::mat3_vec(&rot, c), -1.0);
        Pose::from_rt(rot, trans)
    }

    #[test]
    fn bundle_adjust_recovers_structure_and_motion() {
        let k = intrinsics();
        // Irregular cloud with real depth spread, viewed by convergent cameras
        // placed around it: strong triangulation angles make structure and
        // motion observable once pose 0 fixes the rigid gauge and the held
        // depth of point 0 anchors the scale gauge.
        let target = [0.0, 0.0, 4.5];
        let mut truth_pts = Vec::new();
        for ix in -1i32..=1 {
            for iy in -1i32..=1 {
                for iz in 0i32..=2 {
                    let (x, y, z) = (f64::from(ix), f64::from(iy), f64::from(iz));
                    truth_pts.push([
                        x * 1.1 + 0.15 * y,
                        y * 0.9 - 0.1 * z,
                        3.5 + z * 0.9 + 0.2 * x * y + 0.12 * x * z,
                    ]);
                }
            }
        }
        let truth_poses = vec![
            look_at([0.0, 0.0, 0.0], target),
            look_at([2.6, 0.9, 0.4], target),
            look_at([-2.3, -1.1, 0.7], target),
            look_at([0.8, 2.4, -0.6], target),
            look_at([-1.0, 0.5, 2.2], target),
        ];
        let mut obs = Vec::new();
        for (f, pose) in truth_poses.iter().enumerate() {
            for (p, &pt) in truth_pts.iter().enumerate() {
                let pc = pose.apply(pt);
                if pc[2] <= 0.1 {
                    continue;
                }
                obs.push(Observation { frame: f, point: p, uv: project(&k, pose, pt) });
            }
        }
        // Perturb everything except the gauge anchors: pose 0 (rigid gauge)
        // and point 0, whose held depth fixes the scale gauge at truth.
        let mut poses = truth_poses.clone();
        for f in 1..poses.len() {
            let (r, t) = poses[f].to_rodrigues_trans();
            poses[f] = Pose::from_rodrigues_trans(
                [r[0] + 0.02, r[1] - 0.03, r[2] + 0.015],
                [t[0] + 0.08, t[1] - 0.06, t[2] + 0.05],
            );
        }
        let mut points = truth_pts.clone();
        for (i, p) in points.iter_mut().enumerate().skip(1) {
            let j = 0.01 * f64::from(i as i32 % 5 - 2);
            p[0] += 0.05 + j;
            p[1] -= 0.04 - j;
            p[2] += 0.06 + 0.5 * j;
        }
        let before = cost(&k, &poses, &points, &obs);
        let after = bundle_adjust(&k, &mut poses, &mut points, &obs, 60);
        assert!(after < before * 1e-4, "cost {after} not reduced from {before}");
        for f in 1..poses.len() {
            for &pt in &truth_pts {
                let a = truth_poses[f].apply(pt);
                let b = poses[f].apply(pt);
                for i in 0..3 {
                    assert!((a[i] - b[i]).abs() < 1e-3, "pose {f} axis {i}");
                }
            }
        }
        for (p, &tp) in truth_pts.iter().enumerate() {
            for i in 0..3 {
                assert!((points[p][i] - tp[i]).abs() < 1e-3, "point {p} axis {i}");
            }
        }
    }

    #[test]
    fn bundle_adjust_single_pose_noop() {
        let k = intrinsics();
        let mut poses = vec![Pose::identity()];
        let mut points = vec![[0.0, 0.0, 4.0]];
        let obs = vec![Observation { frame: 0, point: 0, uv: [320.0, 240.0] }];
        let c = bundle_adjust(&k, &mut poses, &mut points, &obs, 10);
        assert!(c < 1e-12);
    }

    #[test]
    fn keyframe_policy() {
        assert!(need_keyframe(3, 20, 8, 0.9));
        assert!(need_keyframe(15, 20, 8, 0.9));
        assert!(!need_keyframe(19, 20, 8, 0.9));
        assert!(!need_keyframe(20, 0, 8, 0.9));
    }

    #[test]
    fn tracker_bootstrap_track_optimize() {
        let k = intrinsics();
        let truth_pts = scene();
        let p0 = Pose::identity();
        let p1 = Pose::from_rodrigues_trans([0.0, 0.05, 0.0], [0.5, 0.0, 0.0]);
        let p2 = Pose::from_rodrigues_trans([0.0, 0.1, 0.02], [1.0, 0.05, 0.0]);
        let mut t = Tracker::new(k, TrackerParams::default());
        let f0 = t.add_keyframe(p0);
        let f1 = t.add_keyframe(p1);
        // Bootstrap the map by triangulating from the first two views.
        let mut ids = Vec::new();
        for &pt in &truth_pts {
            let ua = project(&k, &p0, pt);
            let ub = project(&k, &p1, pt);
            ids.push(t.triangulate(f0, ua, f1, ub).expect("triangulate"));
        }
        // Localize a third camera against the map from a perturbed guess.
        let matched: Vec<(usize, [f64; 2])> =
            ids.iter().map(|&id| (id, project(&k, &p2, truth_pts[id]))).collect();
        let guess = Pose::from_rodrigues_trans([0.0, 0.13, 0.0], [1.15, -0.05, 0.0]);
        let tracked = t.track(&matched, &guess).expect("track");
        for &pt in &truth_pts {
            let a = p2.apply(pt);
            let b = tracked.apply(pt);
            for i in 0..3 {
                assert!((a[i] - b[i]).abs() < 1e-3, "track axis {i}");
            }
        }
        let f2 = t.add_keyframe(tracked);
        for (i, &id) in ids.iter().enumerate() {
            t.observe(f2, id, project(&k, &p2, truth_pts[i]));
        }
        let before = t.rmse();
        t.optimize();
        assert!(t.rmse() <= before + 1e-9);
        assert!(t.rmse() < 1e-3, "rmse {}", t.rmse());
    }

    #[test]
    fn track_rejects_too_few_matches() {
        let k = intrinsics();
        let mut t = Tracker::new(k, TrackerParams::default());
        t.add_keyframe(Pose::identity());
        t.points.push([0.0, 0.0, 4.0]);
        t.points.push([0.4, 0.0, 4.0]);
        let matched = vec![(0, [320.0, 240.0]), (1, [370.0, 240.0])];
        assert!(t.track(&matched, &Pose::identity()).is_none());
    }
}

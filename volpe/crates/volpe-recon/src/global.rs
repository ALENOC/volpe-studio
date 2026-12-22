//! Global (pose-free) registration: FPFH feature correspondences feed a robust
//! RANSAC rigid fit, optionally refined by point-to-plane ICP.

use crate::icp::{self, IcpParams};
use crate::ransac::{self, RansacParams};
use volpe_geom::cloud::PointCloud;
use volpe_geom::filters;
use volpe_geom::fpfh;
use volpe_geom::kdtree::KdTree;
use volpe_geom::linalg::{self, V3};
use volpe_geom::pose::Pose;

/// Parameters of the global registration pipeline.
#[derive(Debug, Clone, Copy)]
pub struct GlobalParams {
    /// FPFH neighborhood radius (millimetres).
    pub feature_radius: f32,
    /// Bins per angular feature.
    pub bins: usize,
    /// Maximum descriptor distance for a feature match.
    pub match_thresh: f32,
    /// Robust fit parameters.
    pub ransac: RansacParams,
    /// Refine the robust fit with point-to-plane ICP.
    pub refine: bool,
    /// ICP parameters used when refining.
    pub icp: IcpParams,
}

impl Default for GlobalParams {
    fn default() -> Self {
        GlobalParams {
            feature_radius: 5.0,
            bins: fpfh::DEFAULT_BINS,
            match_thresh: 0.1,
            ransac: RansacParams::default(),
            refine: true,
            icp: IcpParams::default(),
        }
    }
}

/// Outcome of a global registration.
#[derive(Debug, Clone, Copy)]
pub struct GlobalResult {
    /// Transform mapping source points onto the target.
    pub pose: Pose,
    /// Number of feature correspondences found.
    pub matches: usize,
    /// RANSAC inliers among the correspondences.
    pub inliers: usize,
    /// Final point-to-plane RMSE when refined, else the RANSAC inlier RMSE.
    pub rmse: f64,
}

fn to_v3(p: [f32; 3]) -> V3 {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

/// Registers `source` onto `target` without an initial pose. Both clouds must
/// carry normals. Returns `None` when fewer than three feature matches survive.
pub fn register(source: &PointCloud, target: &PointCloud, p: &GlobalParams) -> Option<GlobalResult> {
    if !source.has_normals() || !target.has_normals() {
        return None;
    }
    let voxel = (p.feature_radius * 0.5).max(0.1);
    let src_ds = if source.points.len() > 2000 {
        let d = filters::voxel_grid_filter(source, voxel);
        if d.points.len() >= 12 { Some(d) } else { None }
    } else {
        None
    };
    let tgt_ds = if target.points.len() > 2000 {
        let d = filters::voxel_grid_filter(target, voxel);
        if d.points.len() >= 12 { Some(d) } else { None }
    } else {
        None
    };
    let src_feat = src_ds.as_ref().unwrap_or(source);
    let tgt_feat = tgt_ds.as_ref().unwrap_or(target);
    let fs = fpfh::fpfh(src_feat, p.feature_radius, p.bins);
    let ft = fpfh::fpfh(tgt_feat, p.feature_radius, p.bins);
    let matches = fpfh::match_features(&fs, &ft, p.match_thresh);
    if matches.len() < 3 {
        return None;
    }
    let src: Vec<V3> = matches.iter().map(|m| to_v3(src_feat.points[m.source])).collect();
    let dst: Vec<V3> = matches.iter().map(|m| to_v3(tgt_feat.points[m.target])).collect();
    let fit = ransac::estimate(&src, &dst, &p.ransac)?;
    let inliers = fit.inliers.len();

    if p.refine {
        let s: Vec<V3> = source.points.iter().map(|&q| to_v3(q)).collect();
        let t: Vec<V3> = target.points.iter().map(|&q| to_v3(q)).collect();
        let tn: Vec<V3> = target.normals.iter().map(|&q| to_v3(q)).collect();
        let refined = icp::point_to_plane(&s, &t, &tn, fit.pose, &p.icp);
        return Some(GlobalResult { pose: refined.pose, matches: matches.len(), inliers, rmse: refined.rmse });
    }

    let mut err = 0.0;
    for &i in &fit.inliers {
        let d = linalg::sub(fit.pose.apply(src[i]), dst[i]);
        err += linalg::dot(d, d);
    }
    let rmse = if inliers > 0 { (err / inliers as f64).sqrt() } else { f64::INFINITY };
    Some(GlobalResult { pose: fit.pose, matches: matches.len(), inliers, rmse })
}

/// Parameters of 4PCS (4-point congruent sets) global registration.
#[derive(Debug, Clone, Copy)]
pub struct FourpcsParams {
    /// Congruence and overlap tolerance (millimetres).
    pub delta: f32,
    /// Minimum fraction of source points that must overlap the target.
    pub min_overlap: f32,
    /// Refine the best congruent fit with point-to-plane ICP.
    pub refine: bool,
    /// ICP parameters used when refining.
    pub icp: IcpParams,
}

impl Default for FourpcsParams {
    fn default() -> Self {
        FourpcsParams { delta: 1.0, min_overlap: 0.3, refine: true, icp: IcpParams::default() }
    }
}

fn to_f32(p: V3) -> [f32; 3] {
    [p[0] as f32, p[1] as f32, p[2] as f32]
}

/// Picks a wide, near-planar base quadrilateral from the source: the diameter
/// pair plus the two points furthest to either side of that line. Ordered so the
/// diagonals are (0,2) and (1,3).
fn select_base(pts: &[[f32; 3]]) -> Option<[V3; 4]> {
    let n = pts.len();
    if n < 4 {
        return None;
    }
    let p: Vec<V3> = pts.iter().map(|&x| to_v3(x)).collect();
    let mut c = [0.0; 3];
    for &q in &p {
        c = linalg::add(c, q);
    }
    c = linalg::scale(c, 1.0 / n as f64);
    let mut b0 = 0;
    let mut far = -1.0;
    for i in 0..n {
        let d = linalg::norm(linalg::sub(p[i], c));
        if d > far {
            far = d;
            b0 = i;
        }
    }
    let mut b2 = 0;
    let mut far = -1.0;
    for i in 0..n {
        let d = linalg::norm(linalg::sub(p[i], p[b0]));
        if d > far {
            far = d;
            b2 = i;
        }
    }
    let dir = linalg::sub(p[b2], p[b0]);
    if linalg::norm(dir) < 1e-9 {
        return None;
    }
    let axis = if dir[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let refv = linalg::cross(dir, axis);
    let mut b1 = 0;
    let mut b3 = 0;
    let mut hi = f64::NEG_INFINITY;
    let mut lo = f64::INFINITY;
    for i in 0..n {
        let side = linalg::dot(linalg::cross(dir, linalg::sub(p[i], p[b0])), refv);
        if side > hi {
            hi = side;
            b1 = i;
        }
        if side < lo {
            lo = side;
            b3 = i;
        }
    }
    let idx = [b0, b1, b2, b3];
    for a in 0..4 {
        for b in (a + 1)..4 {
            if idx[a] == idx[b] {
                return None;
            }
        }
    }
    Some([p[b0], p[b1], p[b2], p[b3]])
}

/// Intersection ratios of the two diagonals of a coplanar base quad: `r1` along
/// diagonal (0,2), `r2` along diagonal (1,3). `None` when the diagonals are
/// parallel or do not cross strictly inside both segments.
fn quad_ratios(b: &[V3; 4]) -> Option<(f64, f64)> {
    let d1 = linalg::sub(b[2], b[0]);
    let d2 = linalg::sub(b[3], b[1]);
    let nrm = linalg::cross(d1, d2);
    let nn = linalg::dot(nrm, nrm);
    if nn < 1e-12 {
        return None;
    }
    let w = linalg::sub(b[1], b[0]);
    let r1 = linalg::dot(linalg::cross(w, d2), nrm) / nn;
    let r2 = linalg::dot(linalg::cross(w, d1), nrm) / nn;
    if !(0.02..=0.98).contains(&r1) || !(0.02..=0.98).contains(&r2) {
        return None;
    }
    Some((r1, r2))
}

/// Pose-free registration by 4-point congruent sets. A wide base quad is taken
/// from the source; pairs of target points whose lengths match the base
/// diagonals generate affine-invariant intermediate points, and coinciding
/// intermediate points reveal congruent quads. Each candidate rigid fit is
/// scored by source/target overlap and the best is optionally ICP-refined.
/// Returns `None` when no congruent set reaches the overlap threshold.
fn select_bases(pts: &[[f32; 3]]) -> Vec<[V3; 4]> {
    let mut bases = Vec::new();
    if let Some(b) = select_base(pts) {
        bases.push(b);
    }
    let n = pts.len();
    if n >= 8 {
        for start in [n / 4, n / 2, (3 * n) / 4] {
            let mut b0 = start;
            let p0 = to_v3(pts[b0]);
            let mut b2 = 0;
            let mut far = -1.0;
            for (i, &pt) in pts.iter().enumerate() {
                let d = linalg::norm(linalg::sub(to_v3(pt), p0));
                if d > far {
                    far = d;
                    b2 = i;
                }
            }
            let dir = linalg::sub(to_v3(pts[b2]), p0);
            if linalg::norm(dir) < 1e-9 {
                continue;
            }
            let axis = if dir[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
            let refv = linalg::cross(dir, axis);
            let (mut b1, mut b3) = (0, 0);
            let (mut hi, mut lo) = (f64::NEG_INFINITY, f64::INFINITY);
            for (i, &pt) in pts.iter().enumerate() {
                let side = linalg::dot(linalg::cross(dir, linalg::sub(to_v3(pt), p0)), refv);
                if side > hi { hi = side; b1 = i; }
                if side < lo { lo = side; b3 = i; }
            }
            // Also try midpoint-offset anchor so b0 isn't purely identical
            b0 = b0.min(n - 1);
            let idx = [b0, b1, b2, b3];
            let distinct = (0..4).all(|a| (a + 1..4).all(|b| idx[a] != idx[b]));
            if distinct {
                bases.push([to_v3(pts[b0]), to_v3(pts[b1]), to_v3(pts[b2]), to_v3(pts[b3])]);
            }
        }
    }
    bases
}

pub fn fourpcs(source: &PointCloud, target: &PointCloud, p: &FourpcsParams) -> Option<GlobalResult> {
    if source.points.len() < 4 || target.points.len() < 4 {
        return None;
    }
    let delta = p.delta.max(1e-3);
    let src_ds = if source.points.len() > 2000 {
        let d = filters::voxel_grid_filter(source, delta * 2.0);
        if d.points.len() >= 12 { Some(d) } else { None }
    } else {
        None
    };
    let tgt_ds = if target.points.len() > 2000 {
        let d = filters::voxel_grid_filter(target, delta * 2.0);
        if d.points.len() >= 12 { Some(d) } else { None }
    } else {
        None
    };
    let src_work = src_ds.as_ref().unwrap_or(source);
    let tgt_work = tgt_ds.as_ref().unwrap_or(target);

    let bases = select_bases(&src_work.points);
    if bases.is_empty() {
        return None;
    }
    let q: Vec<V3> = tgt_work.points.iter().map(|&x| to_v3(x)).collect();
    let n = q.len();
    let tree = KdTree::new(&tgt_work.points);
    let src: Vec<V3> = src_work.points.iter().map(|&x| to_v3(x)).collect();

    let mut best_pose: Option<Pose> = None;
    let mut best_count = 0usize;
    let need = ((src.len() as f32) * p.min_overlap).ceil() as usize;

    for base in bases {
        let Some((r1, r2)) = quad_ratios(&base) else { continue };
        let l1 = linalg::norm(linalg::sub(base[2], base[0])) as f32;
        let l2 = linalg::norm(linalg::sub(base[3], base[1])) as f32;

        let mut inter: Vec<[f32; 3]> = Vec::new();
        let mut inter_pair: Vec<(usize, usize)> = Vec::new();
        for i in 0..n {
            for j in tree.radius(tgt_work.points[i], l1 + delta) {
                if j <= i {
                    continue;
                }
                let d = linalg::norm(linalg::sub(q[j], q[i])) as f32;
                if (d - l1).abs() > delta {
                    continue;
                }
                let e = linalg::add(q[i], linalg::scale(linalg::sub(q[j], q[i]), r1));
                inter.push(to_f32(e));
                inter_pair.push((i, j));
                let e = linalg::add(q[j], linalg::scale(linalg::sub(q[i], q[j]), r1));
                inter.push(to_f32(e));
                inter_pair.push((j, i));
            }
        }
        if inter.is_empty() {
            continue;
        }
        let inter_tree = KdTree::new(&inter);
        for i in 0..n {
            for j in tree.radius(tgt_work.points[i], l2 + delta) {
                if j <= i {
                    continue;
                }
                let d = linalg::norm(linalg::sub(q[j], q[i])) as f32;
                if (d - l2).abs() > delta {
                    continue;
                }
                let cands = [
                    (linalg::add(q[i], linalg::scale(linalg::sub(q[j], q[i]), r2)), i, j),
                    (linalg::add(q[j], linalg::scale(linalg::sub(q[i], q[j]), r2)), j, i),
                ];
                for (e, b1, b3) in cands {
                    let Some(k) = inter_tree.nearest(to_f32(e)) else { continue };
                    if linalg::norm(linalg::sub(to_v3(inter[k]), e)) > f64::from(delta) {
                        continue;
                    }
                    let (b0, b2) = inter_pair[k];
                    let dst = [q[b0], q[b1], q[b2], q[b3]];
                    let Some(pose) = ransac::absolute_orientation(&base, &dst) else { continue };
                    let mut count = 0;
                    for &s in &src {
                        let w = pose.apply(s);
                        if !tree.radius(to_f32(w), delta).is_empty() {
                            count += 1;
                        }
                    }
                    if count > best_count {
                        best_count = count;
                        best_pose = Some(pose);
                    }
                }
            }
        }
        if best_count >= need.max(4) {
            break;
        }
    }
    let pose = best_pose?;
    if best_count < need.max(4) {
        return None;
    }

    let full_src: Vec<V3> = source.points.iter().map(|&x| to_v3(x)).collect();
    let full_tgt: Vec<V3> = target.points.iter().map(|&x| to_v3(x)).collect();
    if p.refine && source.has_normals() && target.has_normals() {
        let tn: Vec<V3> = target.normals.iter().map(|&x| to_v3(x)).collect();
        let refined = icp::point_to_plane(&full_src, &full_tgt, &tn, pose, &p.icp);
        return Some(GlobalResult { pose: refined.pose, matches: best_count, inliers: best_count, rmse: refined.rmse });
    }
    let mut err = 0.0;
    for &s in &src {
        let w = pose.apply(s);
        if let Some(k) = tree.nearest(to_f32(w)) {
            err += linalg::dot(linalg::sub(w, q[k]), linalg::sub(w, q[k]));
        }
    }
    let rmse = (err / src.len() as f64).sqrt();
    Some(GlobalResult { pose, matches: best_count, inliers: best_count, rmse })
}

#[cfg(test)]
mod tests {
    use super::*;
    use volpe_geom::normals;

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

    fn moved(c: &PointCloud, pose: &Pose) -> PointCloud {
        let mut out = PointCloud::default();
        out.points = c.points.iter().map(|&p| {
            let q = pose.apply(to_v3(p));
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        out.normals = c.normals.iter().map(|&n| {
            let q = pose.apply_vec(to_v3(n));
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        out
    }

    #[test]
    fn recovers_known_pose() {
        let src = shape();
        let truth = Pose::from_rt(
            linalg::quat_to_mat3(linalg::quat_from_axis_angle([0.2, 1.0, 0.3], 0.4)),
            [6.0, -3.0, 2.0],
        );
        let dst = moved(&src, &truth);
        let p = GlobalParams { feature_radius: 2.0, match_thresh: 0.05, ..Default::default() };
        let r = register(&src, &dst, &p).expect("registration");
        assert!(r.matches >= 10);
        // recovered pose should map source points onto the target
        let mut max_err = 0.0f64;
        for &q in &src.points {
            let a = r.pose.apply(to_v3(q));
            let b = truth.apply(to_v3(q));
            max_err = max_err.max(linalg::norm(linalg::sub(a, b)));
        }
        assert!(max_err < 0.5, "max error {max_err}");
    }

    #[test]
    fn no_normals_is_none() {
        let c = PointCloud::new(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]);
        assert!(register(&c, &c, &GlobalParams::default()).is_none());
    }

    #[test]
    fn fourpcs_recovers_known_pose() {
        let src = shape();
        let truth = Pose::from_rt(
            linalg::quat_to_mat3(linalg::quat_from_axis_angle([0.2, 1.0, 0.3], 0.4)),
            [6.0, -3.0, 2.0],
        );
        let dst = moved(&src, &truth);
        let p = FourpcsParams { delta: 1.0, ..Default::default() };
        let r = fourpcs(&src, &dst, &p).expect("4pcs registration");
        let mut max_err = 0.0f64;
        for &q in &src.points {
            let a = r.pose.apply(to_v3(q));
            let b = truth.apply(to_v3(q));
            max_err = max_err.max(linalg::norm(linalg::sub(a, b)));
        }
        assert!(max_err < 0.5, "max error {max_err}");
        assert!(r.inliers >= src.points.len() / 2, "inliers {}", r.inliers);
    }

    #[test]
    fn fourpcs_without_refine_still_aligns() {
        let src = shape();
        let truth = Pose::from_rodrigues_trans([0.0, 0.0, 0.2], [3.0, -2.0, 1.0]);
        let dst = moved(&src, &truth);
        let p = FourpcsParams { delta: 1.0, refine: false, ..Default::default() };
        let r = fourpcs(&src, &dst, &p).expect("4pcs registration");
        assert!(r.rmse < 1.0, "rmse {}", r.rmse);
    }

    #[test]
    fn fourpcs_too_few_points_none() {
        let c = PointCloud::new(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]);
        assert!(fourpcs(&c, &c, &FourpcsParams::default()).is_none());
    }
}

//! Robust absolute orientation: Horn's closed-form rigid fit plus RANSAC.

use volpe_geom::linalg::{self, sym4_eigen, V3};
use volpe_geom::pose::Pose;

/// RANSAC parameters.
#[derive(Debug, Clone, Copy)]
pub struct RansacParams {
    /// Number of random minimal samples to try.
    pub iterations: usize,
    /// Inlier residual threshold (millimetres).
    pub thresh: f64,
    /// Minimum inliers required for a valid fit.
    pub min_inliers: usize,
}

impl Default for RansacParams {
    fn default() -> Self {
        RansacParams { iterations: 200, thresh: 2.0, min_inliers: 6 }
    }
}

/// A robust rigid fit and the correspondences it explains.
#[derive(Debug, Clone)]
pub struct RansacResult {
    /// Transform mapping source points onto destination points.
    pub pose: Pose,
    /// Indices of the inlier correspondences.
    pub inliers: Vec<usize>,
}

/// Closed-form rigid transform mapping `src` onto `dst` (Horn's quaternion
/// method). Needs at least three non-collinear correspondences; `None` when the
/// fit is degenerate.
pub fn absolute_orientation(src: &[V3], dst: &[V3]) -> Option<Pose> {
    if src.len() < 3 || src.len() != dst.len() {
        return None;
    }
    let n = src.len() as f64;
    let mut cp = [0.0; 3];
    let mut cq = [0.0; 3];
    for i in 0..src.len() {
        cp = linalg::add(cp, src[i]);
        cq = linalg::add(cq, dst[i]);
    }
    cp = linalg::scale(cp, 1.0 / n);
    cq = linalg::scale(cq, 1.0 / n);
    let mut m = [[0.0; 3]; 3];
    let mut cpp = [[0.0; 3]; 3];
    for i in 0..src.len() {
        let p = linalg::sub(src[i], cp);
        let q = linalg::sub(dst[i], cq);
        for a in 0..3 {
            for b in 0..3 {
                m[a][b] += p[a] * q[b];
                cpp[a][b] += p[a] * p[b];
            }
        }
    }
    // collinear source points do not constrain the rotation about their line
    let (spread, _) = linalg::sym3_eigen(&cpp);
    if spread[1] < 1e-9 * spread[2].max(1e-12) {
        return None;
    }
    let (sxx, sxy, sxz) = (m[0][0], m[0][1], m[0][2]);
    let (syx, syy, syz) = (m[1][0], m[1][1], m[1][2]);
    let (szx, szy, szz) = (m[2][0], m[2][1], m[2][2]);
    let big_n = [
        [sxx + syy + szz, syz - szy, szx - sxz, sxy - syx],
        [syz - szy, sxx - syy - szz, sxy + syx, szx + sxz],
        [szx - sxz, sxy + syx, -sxx + syy - szz, syz + szy],
        [sxy - syx, szx + sxz, syz + szy, -sxx - syy + szz],
    ];
    let (values, vectors) = sym4_eigen(&big_n);
    if values[3].abs() < 1e-12 {
        return None;
    }
    let q = [vectors[0][3], vectors[1][3], vectors[2][3], vectors[3][3]];
    let rot = linalg::quat_to_mat3(q);
    let trans = linalg::sub(cq, linalg::mat3_vec(&rot, cp));
    Some(Pose::from_rt(rot, trans))
}

/// Deterministic linear congruential generator for reproducible sampling.
struct Lcg(u64);

impl Lcg {
    fn next_usize(&mut self, bound: usize) -> usize {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 33) as usize) % bound
    }
}

/// Robustly estimates the rigid transform from `src` to `dst` despite outliers.
/// Samples minimal triplets, keeps the consensus set, then refits on all inliers.
pub fn estimate(src: &[V3], dst: &[V3], p: &RansacParams) -> Option<RansacResult> {
    if src.len() < 3 || src.len() != dst.len() {
        return None;
    }
    let n = src.len();
    let mut rng = Lcg(0x9E3779B97F4A7C15);
    let mut best: Vec<usize> = Vec::new();
    for _ in 0..p.iterations {
        let a = rng.next_usize(n);
        let mut b = rng.next_usize(n);
        let mut c = rng.next_usize(n);
        if b == a {
            b = (b + 1) % n;
        }
        if c == a || c == b {
            c = (c + 1) % n;
        }
        if a == b || a == c || b == c {
            continue;
        }
        let s = [src[a], src[b], src[c]];
        let d = [dst[a], dst[b], dst[c]];
        let Some(pose) = absolute_orientation(&s, &d) else { continue };
        let mut inliers = Vec::new();
        for i in 0..n {
            let r = linalg::norm(linalg::sub(pose.apply(src[i]), dst[i]));
            if r < p.thresh {
                inliers.push(i);
            }
        }
        if inliers.len() > best.len() {
            best = inliers;
        }
    }
    if best.len() < p.min_inliers.max(3) {
        return None;
    }
    let s: Vec<V3> = best.iter().map(|&i| src[i]).collect();
    let d: Vec<V3> = best.iter().map(|&i| dst[i]).collect();
    let pose = absolute_orientation(&s, &d)?;
    Some(RansacResult { pose, inliers: best })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    fn sample_points(n: usize) -> Vec<V3> {
        let mut s = 42u64;
        let mut next = || {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((s >> 33) as f64 / (1u64 << 31) as f64) * 100.0 - 50.0
        };
        (0..n).map(|_| [next(), next(), next() + 200.0]).collect()
    }

    #[test]
    fn horn_recovers_exact() {
        let src = sample_points(20);
        let truth = Pose::from_rodrigues_trans([0.3, -0.2, 0.5], [10.0, -5.0, 7.0]);
        let dst: Vec<V3> = src.iter().map(|&p| truth.apply(p)).collect();
        let fit = absolute_orientation(&src, &dst).unwrap();
        for &p in &src {
            let got = fit.apply(p);
            let want = truth.apply(p);
            for i in 0..3 {
                assert!(close(got[i], want[i], 1e-6), "got {got:?} want {want:?}");
            }
        }
    }

    #[test]
    fn ransac_rejects_outliers() {
        let src = sample_points(60);
        let truth = Pose::from_rodrigues_trans([0.1, 0.2, -0.3], [5.0, 3.0, -4.0]);
        let mut dst: Vec<V3> = src.iter().map(|&p| truth.apply(p)).collect();
        // corrupt 15 correspondences with large offsets
        for i in (0..60).step_by(4) {
            dst[i] = linalg::add(dst[i], [30.0, -25.0, 40.0]);
        }
        let p = RansacParams { iterations: 400, thresh: 1.0, min_inliers: 10 };
        let res = estimate(&src, &dst, &p).unwrap();
        for &p0 in &src {
            let got = res.pose.apply(p0);
            let want = truth.apply(p0);
            for i in 0..3 {
                assert!(close(got[i], want[i], 1e-3), "got {got:?} want {want:?}");
            }
        }
        // the corrupted indices must not be inliers
        for i in (0..60).step_by(4) {
            assert!(!res.inliers.contains(&i), "outlier {i} kept");
        }
        assert!(res.inliers.len() >= 40);
    }

    #[test]
    fn degenerate_returns_none() {
        assert!(absolute_orientation(&[[0.0; 3], [1.0, 0.0, 0.0]], &[[0.0; 3], [1.0, 0.0, 0.0]]).is_none());
        let collinear = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
        assert!(absolute_orientation(&collinear, &collinear).is_none());
    }
}

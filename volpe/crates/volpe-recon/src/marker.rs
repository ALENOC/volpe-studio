//! Circular marker detection and stereo marker 3D for Volpe Studio.
//!
//! Marker-assisted scanning families place retro-reflective circular targets on
//! or around the object. This module finds those targets in a grayscale image,
//! refines their centres, and triangulates matched left/right targets into 3D
//! points that seed marker-based registration. Hand-rolled on `volpe-geom`;
//! stereo triangulation reuses [`crate::tracker::triangulate`]. No external
//! dependencies.
//!
//! Detection is a bright-blob pipeline: threshold, 8-connected components, then
//! a second-moment ellipse fit with area, aspect and circularity gates. The
//! eccentricity correction is a first-order perspective model (the projected
//! centre of a tilted circle is offset from its ellipse centroid); real-target
//! validation on hardware is pending.

use crate::tracker;
use volpe_geom::linalg::{self, Mat3, V3};
use volpe_geom::pose::Pose;
use volpe_tsdf::Intrinsics;

/// One detected circular target.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Marker {
    /// Sub-pixel ellipse centre `(x, y)` in pixels.
    pub center: [f64; 2],
    /// Semi-major and semi-minor axes in pixels (`axes[0] >= axes[1]`).
    pub axes: [f64; 2],
    /// Orientation of the major axis in radians, measured from +x.
    pub angle: f64,
    /// Component area in pixels.
    pub area: f64,
}

impl Marker {
    /// Axis ratio `minor / major` in `(0, 1]`; 1 is a perfect circle.
    pub fn circularity(&self) -> f64 {
        if self.axes[0] <= 0.0 {
            0.0
        } else {
            self.axes[1] / self.axes[0]
        }
    }
}

/// Gates for bright circular-target detection.
#[derive(Debug, Clone, Copy)]
pub struct CircleConfig {
    /// Gray cutoff in `[0, 1]`; pixels at or above are foreground.
    pub threshold: f32,
    /// Minimum component area in pixels.
    pub min_area: f64,
    /// Maximum component area in pixels.
    pub max_area: f64,
    /// Minimum axis ratio `minor / major` (rejects elongated blobs).
    pub min_circularity: f64,
    /// Maximum axis ratio `major / minor`.
    pub max_aspect: f64,
}

impl Default for CircleConfig {
    fn default() -> Self {
        CircleConfig {
            threshold: 0.5,
            min_area: 12.0,
            max_area: 20000.0,
            min_circularity: 0.55,
            max_aspect: 2.5,
        }
    }
}

/// Detects bright circular targets in a grayscale image (values in `[0, 1]`).
///
/// Returns markers sorted by descending area. Elongated, tiny or oversized
/// blobs are rejected by the configuration gates.
pub fn extract_markers(gray: &[f32], w: usize, h: usize, cfg: &CircleConfig) -> Vec<Marker> {
    let mut out = Vec::new();
    if w == 0 || h == 0 || gray.len() != w * h {
        return out;
    }
    let mut label = vec![0i32; w * h];
    let mut stack: Vec<usize> = Vec::new();
    let mut next = 1i32;
    for start in 0..w * h {
        if gray[start] < cfg.threshold || label[start] != 0 {
            continue;
        }
        let id = next;
        next += 1;
        label[start] = id;
        stack.push(start);
        let mut sum_x = 0.0;
        let mut sum_y = 0.0;
        let mut pts: Vec<(f64, f64)> = Vec::new();
        while let Some(p) = stack.pop() {
            let x = (p % w) as f64;
            let y = (p / w) as f64;
            sum_x += x;
            sum_y += y;
            pts.push((x, y));
            let px = p % w;
            let py = p / w;
            for dy in -1i32..=1 {
                for dx in -1i32..=1 {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let nx = px as i32 + dx;
                    let ny = py as i32 + dy;
                    if nx < 0 || ny < 0 || nx >= w as i32 || ny >= h as i32 {
                        continue;
                    }
                    let q = ny as usize * w + nx as usize;
                    if label[q] == 0 && gray[q] >= cfg.threshold {
                        label[q] = id;
                        stack.push(q);
                    }
                }
            }
        }
        let n = pts.len() as f64;
        if n < cfg.min_area || n > cfg.max_area {
            continue;
        }
        let cx = sum_x / n;
        let cy = sum_y / n;
        let (mut mu20, mut mu02, mut mu11) = (0.0, 0.0, 0.0);
        for &(x, y) in &pts {
            let dx = x - cx;
            let dy = y - cy;
            mu20 += dx * dx;
            mu02 += dy * dy;
            mu11 += dx * dy;
        }
        mu20 /= n;
        mu02 /= n;
        mu11 /= n;
        let tr = mu20 + mu02;
        let det = mu20 * mu02 - mu11 * mu11;
        let disc = (tr * tr / 4.0 - det).max(0.0).sqrt();
        let l1 = tr / 2.0 + disc;
        let l2 = (tr / 2.0 - disc).max(0.0);
        // A uniform filled ellipse has variance a^2/4 along each principal axis.
        let a = 2.0 * l1.max(0.0).sqrt();
        let b = 2.0 * l2.sqrt();
        if a <= 0.0 {
            continue;
        }
        let circ = b / a;
        if circ < cfg.min_circularity || a / b.max(1e-9) > cfg.max_aspect {
            continue;
        }
        let angle = 0.5 * (2.0 * mu11).atan2(mu20 - mu02);
        out.push(Marker { center: [cx, cy], axes: [a, b], angle, area: n });
    }
    out.sort_by(|p, q| q.area.partial_cmp(&p.area).unwrap_or(std::cmp::Ordering::Equal));
    out
}

/// First-order perspective eccentricity correction of a target centre.
///
/// A tilted circle projects to an ellipse whose centroid is displaced from the
/// projection of the true circle centre, along the foreshortened (minor) axis
/// and away from the principal point. To second order in the target radius over
/// distance the shift magnitude is `b / (2 f) * sqrt(a^2 - b^2)`; this subtracts
/// it, moving the centre back toward the principal point. A fronto-parallel
/// circle (`a == b`) is returned unchanged. `f` is the focal length in pixels.
pub fn correct_eccentricity(
    center: [f64; 2],
    axes: [f64; 2],
    angle: f64,
    f: f64,
    principal: [f64; 2],
) -> [f64; 2] {
    let a = axes[0].max(axes[1]);
    let b = axes[0].min(axes[1]);
    if a <= b || f <= 0.0 {
        return center;
    }
    let mag = b / (2.0 * f) * (a * a - b * b).sqrt();
    // Minor axis is perpendicular to the major-axis orientation.
    let minor = [-(angle.sin()), angle.cos()];
    let radial = [center[0] - principal[0], center[1] - principal[1]];
    let outward = radial[0] * minor[0] + radial[1] * minor[1];
    let sign = if outward >= 0.0 { 1.0 } else { -1.0 };
    [center[0] - sign * mag * minor[0], center[1] - sign * mag * minor[1]]
}

/// Brown-Conrady lens distortion coefficients.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Distortion {
    /// Radial coefficients.
    pub k1: f64,
    /// Radial coefficients.
    pub k2: f64,
    /// Radial coefficients.
    pub k3: f64,
    /// Tangential coefficients.
    pub p1: f64,
    /// Tangential coefficients.
    pub p2: f64,
}

/// Applies forward distortion to a normalized (undistorted) point.
pub fn distort_point(x: f64, y: f64, d: &Distortion) -> [f64; 2] {
    let r2 = x * x + y * y;
    let radial = 1.0 + d.k1 * r2 + d.k2 * r2 * r2 + d.k3 * r2 * r2 * r2;
    let dx = 2.0 * d.p1 * x * y + d.p2 * (r2 + 2.0 * x * x);
    let dy = d.p1 * (r2 + 2.0 * y * y) + 2.0 * d.p2 * x * y;
    [x * radial + dx, y * radial + dy]
}

/// Inverts lens distortion on pixel centres by fixed-point iteration.
///
/// `k` supplies the focal length and principal point used to normalize and
/// re-pixel the coordinates. Returns undistorted pixel centres.
pub fn undistort_points(pts: &[[f64; 2]], k: &Intrinsics, d: &Distortion) -> Vec<[f64; 2]> {
    let (fx, fy, cx, cy) = (f64::from(k.fx), f64::from(k.fy), f64::from(k.cx), f64::from(k.cy));
    pts.iter()
        .map(|p| {
            let xd = (p[0] - cx) / fx;
            let yd = (p[1] - cy) / fy;
            let (mut x, mut y) = (xd, yd);
            for _ in 0..20 {
                let r2 = x * x + y * y;
                let radial = 1.0 + d.k1 * r2 + d.k2 * r2 * r2 + d.k3 * r2 * r2 * r2;
                if radial.abs() < 1e-6 || !radial.is_finite() {
                    break;
                }
                let dx = 2.0 * d.p1 * x * y + d.p2 * (r2 + 2.0 * x * x);
                let dy = d.p1 * (r2 + 2.0 * y * y) + 2.0 * d.p2 * x * y;
                let nx = (xd - dx) / radial;
                let ny = (yd - dy) / radial;
                let err = (nx - x).abs() + (ny - y).abs();
                x = nx;
                y = ny;
                if err < 1e-12 {
                    break;
                }
            }
            [x * fx + cx, y * fy + cy]
        })
        .collect()
}

fn intrinsic_matrix(k: &Intrinsics) -> Mat3 {
    [
        [f64::from(k.fx), 0.0, f64::from(k.cx)],
        [0.0, f64::from(k.fy), f64::from(k.cy)],
        [0.0, 0.0, 1.0],
    ]
}

fn skew(t: V3) -> Mat3 {
    [[0.0, -t[2], t[1]], [t[2], 0.0, -t[0]], [-t[1], t[0], 0.0]]
}

/// Fundamental matrix relating two posed cameras (`x_b^T F x_a = 0`).
///
/// Built from the relative pose `b * a^-1` as `F = Kb^-T [t]_x R Ka^-1`.
pub fn foundation_matrix(ka: &Intrinsics, pa: &Pose, kb: &Intrinsics, pb: &Pose) -> Mat3 {
    let ra_t = linalg::mat3_transpose(&pa.rot);
    let r = linalg::mat3_mul(&pb.rot, &ra_t);
    let t = linalg::sub(pb.trans, linalg::mat3_vec(&r, pa.trans));
    let e = linalg::mat3_mul(&skew(t), &r);
    let ka_inv = linalg::mat3_inverse(&intrinsic_matrix(ka)).unwrap_or(linalg::mat3_identity());
    let kb_inv = linalg::mat3_inverse(&intrinsic_matrix(kb)).unwrap_or(linalg::mat3_identity());
    let kb_inv_t = linalg::mat3_transpose(&kb_inv);
    let e_ka = linalg::mat3_mul(&e, &ka_inv);
    linalg::mat3_mul(&kb_inv_t, &e_ka)
}

/// Sampson-style epipolar distance of a right point to the line `F * x_a`.
pub fn epipolar_distance(f: &Mat3, xa: [f64; 2], xb: [f64; 2]) -> f64 {
    let l = linalg::mat3_vec(f, [xa[0], xa[1], 1.0]);
    let num = (l[0] * xb[0] + l[1] * xb[1] + l[2]).abs();
    let den = (l[0] * l[0] + l[1] * l[1]).sqrt();
    if den < 1e-12 {
        f64::INFINITY
    } else {
        num / den
    }
}

/// Matches left/right markers by epipolar proximity and triangulates them.
///
/// Matching is mutual nearest under the epipolar distance gate `max_dist`
/// (pixels). Each accepted pair is triangulated with [`tracker::triangulate`];
/// pairs whose rays are parallel or behind a camera are dropped. Returns the
/// matched index pairs and their 3D points in the world frame of the poses.
pub fn stereo_marker_3d(
    left: &[Marker],
    right: &[Marker],
    ka: &Intrinsics,
    pa: &Pose,
    kb: &Intrinsics,
    pb: &Pose,
    max_dist: f64,
) -> (Vec<(usize, usize)>, Vec<V3>) {
    let f = foundation_matrix(ka, pa, kb, pb);
    let mut best_for_left: Vec<Option<(usize, f64)>> = vec![None; left.len()];
    let mut best_for_right: Vec<Option<(usize, f64)>> = vec![None; right.len()];
    for (i, lm) in left.iter().enumerate() {
        for (j, rm) in right.iter().enumerate() {
            let d = epipolar_distance(&f, lm.center, rm.center);
            if d > max_dist {
                continue;
            }
            if best_for_left[i].map_or(true, |(_, bd)| d < bd) {
                best_for_left[i] = Some((j, d));
            }
            if best_for_right[j].map_or(true, |(_, bd)| d < bd) {
                best_for_right[j] = Some((i, d));
            }
        }
    }
    let mut pairs = Vec::new();
    let mut points = Vec::new();
    for (i, bl) in best_for_left.iter().enumerate() {
        if let Some((j, _)) = bl {
            if matches!(best_for_right[*j], Some((bi, _)) if bi == i) {
                if let Some(p) =
                    tracker::triangulate_two_cam(ka, pa, left[i].center, kb, pb, right[*j].center)
                {
                    pairs.push((i, *j));
                    points.push(p);
                }
            }
        }
    }
    (pairs, points)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn render_disks(w: usize, h: usize, disks: &[(f64, f64, f64)]) -> Vec<f32> {
        let mut g = vec![0.0f32; w * h];
        for y in 0..h {
            for x in 0..w {
                for &(cx, cy, r) in disks {
                    let dx = x as f64 - cx;
                    let dy = y as f64 - cy;
                    if dx * dx + dy * dy <= r * r {
                        g[y * w + x] = 1.0;
                    }
                }
            }
        }
        g
    }

    #[test]
    fn detects_bright_disks() {
        let disks = [(40.0, 30.0, 8.0), (120.0, 90.0, 10.0), (200.0, 150.0, 6.0)];
        let g = render_disks(256, 200, &disks);
        let m = extract_markers(&g, 256, 200, &CircleConfig::default());
        assert_eq!(m.len(), 3);
        for &(cx, cy, r) in &disks {
            let hit = m
                .iter()
                .find(|mk| (mk.center[0] - cx).abs() < 1.0 && (mk.center[1] - cy).abs() < 1.0)
                .expect("disk centre recovered");
            assert!((hit.axes[0] - r).abs() < 1.0, "radius {}", hit.axes[0]);
            assert!(hit.circularity() > 0.9);
        }
    }

    #[test]
    fn rejects_elongated_and_small() {
        // A thin bar (low circularity) and a tiny dot (below min_area).
        let mut g = vec![0.0f32; 128 * 128];
        for y in 60..64 {
            for x in 20..100 {
                g[y * 128 + x] = 1.0;
            }
        }
        g[10 * 128 + 10] = 1.0;
        g[10 * 128 + 11] = 1.0;
        let m = extract_markers(&g, 128, 128, &CircleConfig::default());
        assert!(m.is_empty(), "got {} markers", m.len());
    }

    #[test]
    fn eccentricity_zero_for_circle() {
        let c = [410.0, 305.0];
        let out = correct_eccentricity(c, [10.0, 10.0], 0.3, 800.0, [400.0, 300.0]);
        assert_eq!(out, c);
    }

    #[test]
    fn eccentricity_shifts_toward_principal() {
        let f = 800.0;
        let principal = [400.0, 300.0];
        // Major axis along x, minor along y; centre above the principal point.
        let center = [400.0, 320.0];
        let axes = [20.0, 12.0];
        let out = correct_eccentricity(center, axes, 0.0, f, principal);
        let mag = 12.0 / (2.0 * f) * (20.0f64 * 20.0 - 12.0 * 12.0).sqrt();
        // Minor axis is +y; outward radial is +y, so correction moves -y (toward).
        assert!((out[0] - 400.0).abs() < 1e-9);
        assert!((out[1] - (320.0 - mag)).abs() < 1e-9);
        assert!(out[1] < center[1]);
    }

    #[test]
    fn undistort_round_trip() {
        let k = Intrinsics { fx: 700.0, fy: 700.0, cx: 320.0, cy: 240.0 };
        let d = Distortion { k1: -0.12, k2: 0.05, k3: 0.0, p1: 0.001, p2: -0.002 };
        let truth = [[300.0, 220.0], [400.0, 300.0], [150.0, 100.0]];
        let distorted: Vec<[f64; 2]> = truth
            .iter()
            .map(|p| {
                let n = distort_point((p[0] - 320.0) / 700.0, (p[1] - 240.0) / 700.0, &d);
                [n[0] * 700.0 + 320.0, n[1] * 700.0 + 240.0]
            })
            .collect();
        let back = undistort_points(&distorted, &k, &d);
        for (b, t) in back.iter().zip(truth.iter()) {
            assert!((b[0] - t[0]).abs() < 1e-6 && (b[1] - t[1]).abs() < 1e-6);
        }
    }

    fn project(k: &Intrinsics, pose: &Pose, p: V3) -> [f64; 2] {
        let pc = pose.apply(p);
        [
            f64::from(k.fx) * pc[0] / pc[2] + f64::from(k.cx),
            f64::from(k.fy) * pc[1] / pc[2] + f64::from(k.cy),
        ]
    }

    #[test]
    fn fundamental_epipolar_constraint() {
        let k = Intrinsics { fx: 600.0, fy: 600.0, cx: 320.0, cy: 240.0 };
        let pa = Pose::identity();
        let pb = Pose::from_rt(linalg::mat3_identity(), [0.2, 0.0, 0.0]);
        let f = foundation_matrix(&k, &pa, &k, &pb);
        for p in [[0.1, 0.05, 2.0], [-0.3, 0.2, 3.0], [0.0, -0.1, 1.5]] {
            let xa = project(&k, &pa, p);
            let xb = project(&k, &pb, p);
            assert!(epipolar_distance(&f, xa, xb) < 1e-6);
        }
    }

    #[test]
    fn stereo_marker_3d_recovers_points() {
        let k = Intrinsics { fx: 600.0, fy: 600.0, cx: 320.0, cy: 240.0 };
        let pa = Pose::identity();
        let pb = Pose::from_rt(linalg::mat3_identity(), [0.25, 0.0, 0.0]);
        let world = [[0.1, 0.05, 2.0], [-0.2, 0.15, 2.5], [0.3, -0.1, 3.0], [0.0, 0.0, 1.8]];
        let mk = |uv: [f64; 2]| Marker { center: uv, axes: [5.0, 5.0], angle: 0.0, area: 80.0 };
        let left: Vec<Marker> = world.iter().map(|&p| mk(project(&k, &pa, p))).collect();
        let right: Vec<Marker> = world.iter().map(|&p| mk(project(&k, &pb, p))).collect();
        let (pairs, pts) = stereo_marker_3d(&left, &right, &k, &pa, &k, &pb, 1.0);
        assert_eq!(pairs.len(), world.len());
        assert_eq!(pts.len(), world.len());
        for (i, j) in pairs {
            assert_eq!(i, j);
            let err = linalg::dist(pts[i], world[i]);
            assert!(err < 1e-6, "point {} err {}", i, err);
        }
    }
}

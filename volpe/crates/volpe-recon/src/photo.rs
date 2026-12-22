//! Placement of an ordinary photo around a model from matching points.
//!
//! The lens is unknown, so the focal length is recovered together with the
//! position. Pixels are taken as square with the optical axis at the image center.

use volpe_geom::{linalg::{self, V3}, pose::Pose};
use volpe_tsdf::Intrinsics;

use crate::{extrinsic, linsolve};

/// Fewest matching points that define position and focal length.
pub const MIN_POINTS: usize = 6;

/// A photo placed in model coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PhotoPose {
    /// Focal length in pixels.
    pub focal: f64,
    /// Model-to-camera pose.
    pub pose: Pose,
    /// Mean distance between marked and projected points, in pixels.
    pub rmse: f64,
}

fn lens(focal: f64, size: [usize; 2]) -> Intrinsics {
    Intrinsics { fx: focal as f32, fy: focal as f32, cx: size[0] as f32 * 0.5, cy: size[1] as f32 * 0.5 }
}

/// Finds where a photo of `size` pixels was taken from. `points` are on the
/// model and `pixels` the matching places in the photo, in the same order.
pub fn locate(points: &[V3], pixels: &[[f64; 2]], size: [usize; 2]) -> Option<PhotoPose> {
    if points.len() < MIN_POINTS || points.len() != pixels.len() || size.contains(&0)
        || points.iter().flatten().chain(pixels.iter().flatten()).any(|v| !v.is_finite())
    {
        return None;
    }
    let long = size[0].max(size[1]) as f64;
    let focal_ok = |f: f64| (0.3 * long..=12.0 * long).contains(&f);
    let mut best: Option<PhotoPose> = None;
    let mut consider = |start: Pose, focal: f64| {
        if let Some(found) = polish(points, pixels, size, start, focal).filter(|p| focal_ok(p.focal)) {
            if best.is_none_or(|b| found.rmse < b.rmse) {
                best = Some(found);
            }
        }
        best.map_or(f64::INFINITY, |b| b.rmse)
    };
    let error = match direct(points, pixels, size).filter(|p| focal_ok(p.1)) {
        Some((pose, focal)) => consider(pose, focal),
        None => f64::INFINITY,
    };
    if error > 0.004 * long {
        // Flat or noisy point sets: try views from all around at a usual focal length.
        let center = linalg::scale(points.iter().fold([0.0; 3], |s, &p| linalg::add(s, p)), 1.0 / points.len() as f64);
        let radius = points.iter().map(|&p| linalg::dist(p, center)).fold(0.0, f64::max).max(1e-6);
        let spread = pixels.iter().map(|p| (p[0] - pixels[0][0]).hypot(p[1] - pixels[0][1])).fold(0.0, f64::max).max(1.0);
        let focal = 0.9 * long;
        let distance = 2.0 * radius * focal / spread;
        for turn in 0..8 {
            for tilt in [-1.0, -0.4, 0.3, 1.0] {
                for roll in 0..4 {
                    let r = |v: V3| linalg::rodrigues_to_mat3(v);
                    let rot = linalg::mat3_mul(&r([0.0, 0.0, f64::from(roll) * std::f64::consts::FRAC_PI_2]),
                        &linalg::mat3_mul(&r([std::f64::consts::FRAC_PI_2 + tilt, 0.0, 0.0]), &r([0.0, 0.0, f64::from(turn) * std::f64::consts::FRAC_PI_4])));
                    let trans = linalg::sub([0.0, 0.0, distance], linalg::mat3_vec(&rot, center));
                    consider(Pose::from_rt(rot, trans), focal);
                }
            }
        }
    }
    best.filter(|b| points.iter().all(|&p| b.pose.apply(p)[2] > 0.0))
}

/// Alternates pose refinement with a shrinking search over the focal length.
fn polish(points: &[V3], pixels: &[[f64; 2]], size: [usize; 2], start: Pose, focal: f64) -> Option<PhotoPose> {
    let fit = |pose: &Pose, focal: f64| {
        extrinsic::refine(&lens(focal, size), points, pixels, pose, 25)
            .filter(|r| r.rmse.is_finite()).map(|r| PhotoPose { focal, pose: r.pose, rmse: r.rmse })
    };
    let mut best = fit(&start, focal)?;
    let mut step: f64 = 1.25;
    while step > 1.0005 {
        let around = [best.focal * step, best.focal / step].into_iter().filter_map(|f| {
            // Keep the picture size while the focal length changes.
            let mut guess = best.pose;
            guess.trans[2] *= f / best.focal;
            fit(&guess, f)
        }).min_by(|a, b| a.rmse.total_cmp(&b.rmse));
        match around {
            Some(next) if next.rmse < best.rmse * 0.9999 => best = next,
            _ => step = step.sqrt(),
        }
    }
    Some(best)
}

/// Linear solution of the projection matrix, split into focal length and pose.
fn direct(points: &[V3], pixels: &[[f64; 2]], size: [usize; 2]) -> Option<(Pose, f64)> {
    let center = linalg::scale(points.iter().fold([0.0; 3], |s, &p| linalg::add(s, p)), 1.0 / points.len() as f64);
    let scale = points.iter().map(|&p| linalg::dist(p, center)).sum::<f64>() / points.len() as f64;
    let unit = size[0].max(size[1]) as f64 * 0.5;
    if scale < 1e-9 {
        return None;
    }
    let mut normal = vec![vec![0.0; 12]; 12];
    for (&p, uv) in points.iter().zip(pixels) {
        let q = linalg::scale(linalg::sub(p, center), 1.0 / scale);
        let h = [q[0], q[1], q[2], 1.0];
        let (u, v) = ((uv[0] - size[0] as f64 * 0.5) / unit, (uv[1] - size[1] as f64 * 0.5) / unit);
        for (offset, value) in [(0, u), (4, v)] {
            let mut row = [0.0; 12];
            for i in 0..4 {
                row[offset + i] = h[i];
                row[8 + i] = -value * h[i];
            }
            for a in 0..12 {
                for b in 0..12 {
                    normal[a][b] += row[a] * row[b];
                }
            }
        }
    }
    let trace: f64 = (0..12).map(|i| normal[i][i]).sum();
    for (i, row) in normal.iter_mut().enumerate() {
        row[i] += trace * 1e-12;
    }
    // Inverse iteration converges to the direction the equations leave free.
    let mut m = vec![1.0; 12];
    for _ in 0..30 {
        m = linsolve::solve(&normal, &m)?;
        let len = m.iter().map(|v| v * v).sum::<f64>().sqrt();
        if !(len > 0.0) || !len.is_finite() {
            return None;
        }
        m.iter_mut().for_each(|v| *v /= len);
    }
    let row = |r: usize| [m[r * 4], m[r * 4 + 1], m[r * 4 + 2]];
    let depth = linalg::norm(row(2));
    if depth < 1e-12 {
        return None;
    }
    let sign = if points.iter().map(|&p| {
        let q = linalg::scale(linalg::sub(p, center), 1.0 / scale);
        linalg::dot(row(2), q) + m[11]
    }).sum::<f64>() < 0.0 { -1.0 } else { 1.0 };
    let k = sign / depth;
    let focal = 0.5 * (linalg::norm(row(0)) + linalg::norm(row(1))) / depth;
    if !(focal > 1e-6) {
        return None;
    }
    let rot = linalg::mat3_orthonormalize(&[
        linalg::scale(row(0), k / focal), linalg::scale(row(1), k / focal), linalg::scale(row(2), k),
    ]);
    if linalg::mat3_det(&rot) < 0.5 {
        return None;
    }
    let t = [m[3] * k / focal, m[7] * k / focal, m[11] * k];
    let trans = linalg::sub(linalg::scale(t, scale), linalg::mat3_vec(&rot, center));
    Some((Pose::from_rt(rot, trans), focal * unit))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn shot(points: &[V3], pose: &Pose, focal: f64, size: [usize; 2], noise: f64) -> Vec<[f64; 2]> {
        points.iter().enumerate().map(|(i, &p)| {
            let c = pose.apply(p);
            let e = |k: usize| noise * (((i * 37 + k * 11) % 21) as f64 / 10.0 - 1.0);
            [focal * c[0] / c[2] + size[0] as f64 * 0.5 + e(1), focal * c[1] / c[2] + size[1] as f64 * 0.5 + e(2)]
        }).collect()
    }

    const POINTS: [V3; 8] = [
        [-40.0, -30.0, 0.0], [42.0, -28.0, 5.0], [38.0, 33.0, 12.0], [-35.0, 30.0, 20.0],
        [0.0, 0.0, 45.0], [15.0, -20.0, 30.0], [-20.0, 12.0, 38.0], [25.0, 18.0, 8.0],
    ];

    #[test]
    fn finds_camera_and_focal_length() {
        for (turn, focal, size) in [([1.9, 0.2, -0.3], 1800.0, [2000, 1500]), ([0.3, 2.2, 0.4], 3900.0, [1500, 2000])] {
            let mut truth = Pose::from_rodrigues_trans(turn, [0.0; 3]);
            truth.trans = linalg::sub([12.0, -8.0, 420.0], truth.apply([0.0, 0.0, 20.0]));
            let found = locate(&POINTS, &shot(&POINTS, &truth, focal, size, 0.0), size).unwrap();
            assert!(found.rmse < 0.05, "rmse {}", found.rmse);
            assert!((found.focal / focal - 1.0).abs() < 0.01, "focal {}", found.focal);
            let noisy = locate(&POINTS, &shot(&POINTS, &truth, focal, size, 3.0), size).unwrap();
            assert!(noisy.rmse < 4.0, "rmse {}", noisy.rmse);
        }
    }

    #[test]
    fn flat_targets_still_line_up() {
        let flat: Vec<V3> = POINTS.iter().map(|p| [p[0], p[1], 0.0]).collect();
        let mut truth = Pose::from_rodrigues_trans([2.3, 0.4, 0.2], [0.0; 3]);
        truth.trans = [5.0, 3.0, 300.0];
        let size = [1600, 1200];
        let found = locate(&flat, &shot(&flat, &truth, 1500.0, size, 0.0), size).unwrap();
        assert!(found.rmse < 1.0, "rmse {}", found.rmse);
        assert!(locate(&flat[..5], &shot(&flat[..5], &truth, 1500.0, size, 0.0), size).is_none());
    }
}

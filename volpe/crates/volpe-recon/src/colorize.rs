//! Point coloring from a texture (RGB) camera.
//!
//! Depth points are projected into the RGB camera with its intrinsics and
//! world-to-camera pose, then the color image is sampled bilinearly at the
//! projected pixel. Hand-rolled on `volpe-geom`; no external dependencies.

use crate::vmap::Intrinsics;
use volpe_geom::linalg::V3;
use volpe_geom::pose::Pose;

/// Projects a world point to fractional pixel coordinates in the RGB camera.
/// `pose` maps world points into the camera frame (+Z forward). `None` when the
/// point is behind the image plane.
pub fn project_to_uv(k: &Intrinsics, pose: &Pose, p: V3) -> Option<(f64, f64)> {
    let pc = pose.apply(p);
    if pc[2] <= 1e-9 {
        return None;
    }
    Some((k.fx * pc[0] / pc[2] + k.cx, k.fy * pc[1] / pc[2] + k.cy))
}

/// Bilinear sample of an 8-bit RGB image (row major, 3 channels) at fractional
/// pixel `(u, v)`, clamped to the image border.
pub fn sample_rgb(rgb: &[u8], width: usize, height: usize, u: f64, v: f64) -> [u8; 3] {
    if width == 0 || height == 0 || rgb.len() < width * height * 3 {
        return [0, 0, 0];
    }
    let u = u.clamp(0.0, (width - 1) as f64);
    let v = v.clamp(0.0, (height - 1) as f64);
    let x0 = u.floor() as usize;
    let y0 = v.floor() as usize;
    let x1 = (x0 + 1).min(width - 1);
    let y1 = (y0 + 1).min(height - 1);
    let fx = u - x0 as f64;
    let fy = v - y0 as f64;
    let px = |x: usize, y: usize| {
        let i = (y * width + x) * 3;
        [f64::from(rgb[i]), f64::from(rgb[i + 1]), f64::from(rgb[i + 2])]
    };
    let (c00, c10, c01, c11) = (px(x0, y0), px(x1, y0), px(x0, y1), px(x1, y1));
    let mut out = [0u8; 3];
    for c in 0..3 {
        let top = c00[c] * (1.0 - fx) + c10[c] * fx;
        let bot = c01[c] * (1.0 - fx) + c11[c] * fx;
        out[c] = (top * (1.0 - fy) + bot * fy).round().clamp(0.0, 255.0) as u8;
    }
    out
}

/// Colors world points from an RGB camera. For each point, projects into the
/// camera and samples `rgb` (8-bit, row major, `width * height * 3`). Returns
/// `None` for points behind the camera or outside the sensor, `Some(color)`
/// otherwise. The color image must have `width * height * 3` samples.
pub fn colorize_points(
    points: &[V3],
    k: &Intrinsics,
    pose: &Pose,
    rgb: &[u8],
    width: usize,
    height: usize,
) -> Vec<Option<[u8; 3]>> {
    if width == 0 || height == 0 || rgb.len() < width * height * 3 {
        return vec![None; points.len()];
    }
    points
        .iter()
        .map(|&p| {
            let (u, v) = project_to_uv(k, pose, p)?;
            if u < 0.0 || v < 0.0 || u >= width as f64 || v >= height as f64 {
                return None;
            }
            Some(sample_rgb(rgb, width, height, u, v))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn k() -> Intrinsics {
        Intrinsics { fx: 100.0, fy: 100.0, cx: 50.0, cy: 50.0 }
    }

    /// 4x4 image whose red channel ramps with x, green with y, blue constant.
    fn ramp() -> Vec<u8> {
        let mut v = Vec::new();
        for y in 0..4 {
            for x in 0..4 {
                v.extend_from_slice(&[(x * 80) as u8, (y * 80) as u8, 40]);
            }
        }
        v
    }

    #[test]
    fn optical_axis_projects_to_principal_point() {
        let uv = project_to_uv(&k(), &Pose::identity(), [0.0, 0.0, 200.0]).unwrap();
        assert!((uv.0 - 50.0).abs() < 1e-9 && (uv.1 - 50.0).abs() < 1e-9);
        assert_eq!(project_to_uv(&k(), &Pose::identity(), [0.0, 0.0, -1.0]), None);
    }

    #[test]
    fn bilinear_sample_matches_ramp() {
        let rgb = ramp();
        // pixel (1.5, 0.5): red = 1.5*80 = 120, green = 0.5*80 = 40, blue 40
        let c = sample_rgb(&rgb, 4, 4, 1.5, 0.5);
        assert_eq!(c, [120, 40, 40]);
        // integer pixel is exact
        assert_eq!(sample_rgb(&rgb, 4, 4, 2.0, 3.0), [160, 240, 40]);
    }

    #[test]
    fn colorize_center_and_off_image() {
        let rgb = ramp();
        let pts = vec![[0.0, 0.0, 200.0], [1e6, 0.0, 1.0], [0.0, 0.0, -5.0]];
        let out = colorize_points(&pts, &k(), &Pose::identity(), &rgb, 4, 4);
        // principal point (50,50) is far outside a 4x4 image -> None
        assert_eq!(out[0], None);
        assert_eq!(out[1], None);
        assert_eq!(out[2], None);
    }

    #[test]
    fn colorize_with_matching_intrinsics() {
        // intrinsics matched to the 4x4 ramp so the axis hits pixel (1.5,1.5)
        let kk = Intrinsics { fx: 100.0, fy: 100.0, cx: 1.5, cy: 1.5 };
        let rgb = ramp();
        let out = colorize_points(&[[0.0, 0.0, 200.0]], &kk, &Pose::identity(), &rgb, 4, 4);
        assert_eq!(out[0], Some([120, 120, 40]));
    }

    #[test]
    fn extrinsics_shift_projection() {
        // camera centered at world x=+1: a world point at x=1 lands on the axis
        let pose = Pose::from_rt(volpe_geom::linalg::mat3_identity(), [-1.0, 0.0, 0.0]);
        let kk = Intrinsics { fx: 100.0, fy: 100.0, cx: 1.5, cy: 1.5 };
        let out = colorize_points(&[[1.0, 0.0, 200.0]], &kk, &pose, &ramp(), 4, 4);
        assert_eq!(out[0], Some([120, 120, 40]));
    }

    #[test]
    fn border_sample_is_clamped() {
        let rgb = ramp();
        assert_eq!(sample_rgb(&rgb, 4, 4, -10.0, -10.0), [0, 0, 40]);
        assert_eq!(sample_rgb(&rgb, 4, 4, 99.0, 99.0), [240, 240, 40]);
    }
}

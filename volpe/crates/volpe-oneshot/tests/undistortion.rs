//! Checks the undistortion map against the lens model in double precision.

use volpe_oneshot::device::RawCameraLine;
use volpe_oneshot::undistort::{build_map, remap_gray, Intrinsics};

const W: usize = 1280;
const H: usize = 720;

fn line(values: &[f32]) -> RawCameraLine {
    let mut line = [0f32; 15];
    line[..values.len()].copy_from_slice(values);
    RawCameraLine(line)
}

#[test]
fn the_map_follows_the_lens_model() {
    for lens in [
        [1000.0, 1000.0, 640.0, 360.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [2676.6, 2675.8, 672.6, 330.1, -0.12, 0.31, 0.0008, -0.0011, -0.4],
        [1000.0, 1010.0, 600.0, 380.0, 0.1, -0.2, 0.001, 0.002, 0.05],
    ] {
        let map = build_map(&Intrinsics::from_line(&line(&lens)), W, H);
        let [fx, fy, cx, cy, k1, k2, p1, p2, k3] = lens.map(f64::from);
        for (u, v) in [(0, 0), (1279, 719), (640, 360), (17, 500), (1100, 40)] {
            let (x, y) = ((u as f64 - cx) / fx, (v as f64 - cy) / fy);
            let r2 = x * x + y * y;
            let radial = 1.0 + k1 * r2 + k2 * r2.powi(2) + k3 * r2.powi(3);
            let want = [
                (x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)) * fx + cx,
                (y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y) * fy + cy,
            ];
            let i = v * W + u;
            assert!((f64::from(map.x[i]) - want[0]).abs() < 1e-2 && (f64::from(map.y[i]) - want[1]).abs() < 1e-2, "({u},{v})");
        }
    }
}

#[test]
fn a_perfect_lens_keeps_the_image() {
    let image: Vec<u8> = (0..W * H).map(|i| ((i % W) * 7 + (i / W) * 13) as u8).collect();
    let still = build_map(&Intrinsics::from_line(&line(&[1000.0, 1000.0, 640.0, 360.0])), W, H);
    let same = remap_gray(&image, &still);
    for v in 2..H - 2 {
        for i in v * W + 2..(v + 1) * W - 2 {
            // Resampling rounds down.
            assert!(same[i].abs_diff(image[i]) <= 1);
        }
    }
}

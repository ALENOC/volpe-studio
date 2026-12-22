//! Texture camera observations for calibrated Fox points.

use std::{fs::File, io::BufReader, path::Path};

use volpe_geom::pose::Pose;
use volpe_io::image;
use volpe_oneshot::{device::DeviceFile, undistort::Intrinsics};
use volpe_recon::colorize::sample_rgb;


/// Camera-B pixels in the orientation recorded alongside camera A.
pub(super) struct ColorFrame {
    width: usize,
    height: usize,
    rgb: Vec<u8>,
}

impl ColorFrame {
    pub(super) fn read(path: &Path) -> Result<Self, String> {
        let file = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let image = image::read(BufReader::new(file)).map_err(|e| format!("{}: {e}", path.display()))?;
        if (image.width, image.height, image.channels, image.maxval) != (1280, 720, 3, 255) {
            return Err(format!("{}: expected a camera-B 1280x720 RGB image", path.display()));
        }
        let rgb = image.samples.into_iter().map(|value| value as u8).collect();
        Ok(Self { width: image.width, height: image.height, rgb })
    }

    pub(super) fn from_capture(frame: volpe_device::Frame) -> Result<Self, String> {
        if (frame.width, frame.height, frame.channels) != (1280, 720, 3) {
            return Err("expected a camera-B 1280x720 RGB image".into());
        }
        let mut rgb = frame.data;
        for pixel in rgb.chunks_exact_mut(3) {
            pixel.swap(0, 2);
        }
        Ok(Self { width: frame.width, height: frame.height, rgb })
    }
}

/// Camera B intrinsics, distortion and transform from camera A.
pub(super) struct CameraB {
    pub(super) lens: Intrinsics,
    pub(super) from_a: Pose,
}

impl ColorFrame {
    pub(super) fn undistort(self, map: &volpe_oneshot::undistort::Map) -> volpe_mesh::texture::Image {
        let mut out = volpe_mesh::texture::Image::new(self.width, self.height);
        for i in 0..self.width * self.height {
            let (u, v) = (f64::from(map.x[i]), f64::from(map.y[i]));
            if u >= 0.0 && u < self.width as f64 && v >= 0.0 && v < self.height as f64 {
                let color = sample_rgb(&self.rgb, self.width, self.height, u, v);
                out.rgb[3 * i..3 * i + 3].copy_from_slice(&color);
            }
        }
        out
    }
}

impl CameraB {
    pub(super) fn new(calibration: &DeviceFile) -> Result<Self, String> {
        let block = &calibration.cameras[1];
        let lens = Intrinsics::from_line(block);
        if lens.fx <= 0.0 || lens.fy <= 0.0 || block.0.iter().any(|v| !v.is_finite()) {
            return Err("invalid camera-B calibration".into());
        }
        let m = block.0.map(f64::from);
        let from_a = Pose::from_rodrigues_trans([m[9], m[10], m[11]], [m[12], m[13], m[14]]);
        Ok(Self { lens, from_a })
    }

    fn project(&self, point: [f32; 3], frame: &ColorFrame) -> Option<(f64, f64, f64)> {
        let p = self.from_a.apply(point.map(f64::from));
        if p[2] <= 0.0 {
            return None;
        }
        let u = (p[0] / p[2]) as f32 * self.lens.fx + self.lens.cx;
        let v = (p[1] / p[2]) as f32 * self.lens.fy + self.lens.cy;
        let (u, v) = self.lens.distort(u, v);
        if !(0.0..frame.width as f32).contains(&u) || !(0.0..frame.height as f32).contains(&v) {
            return None;
        }
        Some((f64::from(u), f64::from(v), p[2]))
    }

    pub(super) fn colors(&self, points: &[[f32; 3]], frame: &ColorFrame) -> Vec<Option<[u8; 3]>> {
        // Keep the nearest measured surface in each small camera-B region.
        // Sparse input provides no evidence about occluders between samples.
        const CELL_SIZE: usize = 4;
        let cols = frame.width.div_ceil(CELL_SIZE);
        let rows = frame.height.div_ceil(CELL_SIZE);
        let cell = |u: f64, v: f64| (v as usize / CELL_SIZE) * cols + u as usize / CELL_SIZE;
        let projection: Vec<_> = points.iter().map(|&p| self.project(p, frame)).collect();
        let mut closest = vec![f64::INFINITY; cols * rows];
        for &(u, v, z) in projection.iter().flatten() {
            let i = cell(u, v);
            closest[i] = closest[i].min(z);
        }
        projection.into_iter().map(|entry| {
            let (u, v, z) = entry?;
            (z <= closest[cell(u, v)] + 5.0).then(|| sample_rgb(&frame.rgb, frame.width, frame.height, u, v))
        }).collect()
    }
}

pub(super) fn companion(path: &Path) -> Result<ColorFrame, String> {
    let a = path.file_stem().and_then(|stem| stem.to_str()).and_then(|stem| stem.strip_suffix("_A"))
        .ok_or_else(|| format!("{}: expected a capture name ending in _A", path.display()))?;
    ColorFrame::read(&path.with_file_name(format!("{a}_B.ppm")))
}

#[cfg(test)]
mod tests {
    use super::*;
    use volpe_oneshot::device::RawCameraLine;

    #[test]
    fn projects_with_calibration_and_rejects_occluded_points() {
        let lens = Intrinsics::from_line(&RawCameraLine([
            100.0, 100.0, 6.0, 6.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        ]));
        let camera = CameraB { lens, from_a: Pose::from_rodrigues_trans([0.0; 3], [2.0, 0.0, 0.0]) };
        let rgb = (0..16).flat_map(|y| (0..16).flat_map(move |x| [x as u8, y as u8, 24])).collect();
        let image = ColorFrame { width: 16, height: 16, rgb };
        let points = [[-2.0, 0.0, 100.0], [-2.0, 0.0, 200.0], [999.0, 0.0, 100.0]];
        assert_eq!(camera.colors(&points, &image), [Some([6, 6, 24]), None, None]);
    }
}

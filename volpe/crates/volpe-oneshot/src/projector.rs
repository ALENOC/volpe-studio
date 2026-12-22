//! Calibrated Fox triangulation for points with known projector columns.

use volpe_geom::pose::Pose;

use crate::{decode::ScanRange, device::DeviceFile, undistort::Intrinsics};

/// Point camera and projector models in the point camera coordinate frame.
#[derive(Debug, Clone, Copy)]
pub struct FoxGeometry {
    camera: Intrinsics,
    projector: Intrinsics,
    camera_to_projector: Pose,
    pitch: f64,
    columns: usize,
}

impl FoxGeometry {
    /// Reads the point camera, projector and column spacing from a Fox calibration.
    pub fn from_device(file: &DeviceFile) -> Option<Self> {
        file.code.fox_symbols()?;
        let camera = Intrinsics::from_line(&file.cameras[0]);
        let projector = Intrinsics::from_line(&file.cameras[2]);
        let pitch = f64::from(file.rgb_size.0) / 2.0;
        if !(camera.fx > 0.0 && camera.fy > 0.0 && projector.fx > 0.0 && projector.fy > 0.0
            && pitch.is_finite() && pitch > 0.0)
            || [file.cameras[0], file.cameras[2]]
                .iter()
                .flat_map(|line| line.0)
                .any(|value| !value.is_finite())
        {
            return None;
        }
        let model = file.cameras[2].0.map(f64::from);
        let camera_to_projector = Pose::from_rodrigues_trans(
            [model[9], model[10], model[11]],
            [model[12], model[13], model[14]],
        );
        Some(Self { camera, projector, camera_to_projector, pitch, columns: file.code.cols })
    }

    /// Intersects a ray with a projector column within a finite positive depth range.
    ///
    /// The input `pixel` is in the undistorted point camera image. The output
    /// is in point camera coordinates, in millimetres. Use a range in which the
    /// ray stays in front of the projector and crosses the column at most once.
    pub fn triangulate(
        &self,
        pixel: [f32; 2],
        column: usize,
        range: ScanRange,
    ) -> Option<[f32; 3]> {
        let (mut near, mut far) = (f64::from(range.near), f64::from(range.far));
        if column >= self.columns || !(near > 0.0 && far > near && far.is_finite())
            || !pixel.iter().all(|coordinate| coordinate.is_finite())
        {
            return None;
        }
        let ray = self.ray(pixel);
        let projector_ray = self.camera_to_projector.apply_vec(ray);
        let target = self.pitch * column as f64;
        let error = |depth: f64| {
            let point: [f64; 3] = std::array::from_fn(|axis| {
                projector_ray[axis] * depth + self.camera_to_projector.trans[axis]
            });
            self.project(point).map(|uv| f64::from(uv[0]) - target)
        };
        let mut a = error(near)?;
        let b = error(far)?;
        if (a == 0.0 && b == 0.0) || a * b > 0.0 {
            return None;
        }
        let point = |depth: f64| ray.map(|axis| (axis * depth) as f32);
        if a == 0.0 || b == 0.0 {
            return Some(point(if a == 0.0 { near } else { far }));
        }
        for _ in 0..28 {
            let middle = (near + far) * 0.5;
            let m = error(middle)?;
            if m == 0.0 {
                return Some(point(middle));
            }
            if m.is_sign_positive() == a.is_sign_positive() {
                near = middle;
                a = m;
            } else {
                far = middle;
            }
        }
        Some(point((near + far) * 0.5))
    }

    pub(crate) fn camera(&self) -> &Intrinsics {
        &self.camera
    }

    pub(crate) fn projector(&self) -> &Intrinsics {
        &self.projector
    }

    pub(crate) fn camera_to_projector(&self) -> Pose {
        self.camera_to_projector
    }

    #[allow(dead_code)]
    pub(crate) fn column_pitch(&self) -> f64 {
        self.pitch
    }

    pub(crate) fn projector_origin(&self) -> [f32; 3] {
        self.camera_to_projector.inverse().trans.map(|v| v as f32)
    }

    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) fn projector_pixel(&self, pixel: [f32; 2], depth: f32) -> Option<[f32; 2]> {
        let point = self.ray(pixel).map(|axis| axis * f64::from(depth));
        self.project(self.camera_to_projector.apply(point))
    }

    fn ray(&self, pixel: [f32; 2]) -> [f64; 3] {
        [
            f64::from(pixel[0] - self.camera.cx) / f64::from(self.camera.fx),
            f64::from(pixel[1] - self.camera.cy) / f64::from(self.camera.fy),
            1.0,
        ]
    }

    fn project(&self, point: [f64; 3]) -> Option<[f32; 2]> {
        if point[2] <= 0.0 {
            return None;
        }
        let u = (point[0] / point[2]) as f32 * self.projector.fx + self.projector.cx;
        let v = (point[1] / point[2]) as f32 * self.projector.fy + self.projector.cy;
        let (u, v) = self.projector.distort(u, v);
        (u.is_finite() && v.is_finite()).then_some([u, v])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::RawCameraLine;

    #[test]
    fn triangulates_projector_column_within_range() {
        let lens = Intrinsics::from_line(&RawCameraLine([
            1000.0, 1000.0, 640.0, 360.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        ]));
        let geometry = FoxGeometry {
            camera: lens,
            projector: lens,
            camera_to_projector: Pose::from_rodrigues_trans([0.0; 3], [50.0, 0.0, 0.0]),
            pitch: 5.0,
            columns: 246,
        };
        let pixel = [640.0, 360.0];
        let point = geometry.triangulate(pixel, 153, ScanRange::new(200.0, 600.0)).unwrap();
        assert_eq!(point, [0.0, 0.0, 400.0]);
        assert!(geometry.triangulate(pixel, 153, ScanRange::new(200.0, 300.0)).is_none());
    }
}

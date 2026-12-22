//! Orbit camera with hand-written 4x4 math (world is Z up).

const DEG: f32 = std::f32::consts::PI / 180.0;

/// Projection mode of the orbit camera.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Projection {
    /// Perspective divide (farther objects appear smaller).
    #[default]
    Perspective,
    /// Orthographic (parallel) projection, sized by distance and field of view.
    Orthographic,
}

/// Orbit camera: yaw/pitch around a target point, distance, vertical field of view.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrbitCamera {
    pub yaw: f32,
    pub pitch: f32,
    pub dist: f32,
    pub target: [f32; 3],
    pub fov_y: f32,
    pub projection: Projection,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        OrbitCamera { yaw: 45.0 * DEG, pitch: 30.0 * DEG, dist: 300.0, target: [0.0; 3], fov_y: 45.0 * DEG, projection: Projection::Perspective }
    }
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn norm(a: [f32; 3]) -> [f32; 3] {
    let l = dot(a, a).sqrt();
    if l < 1e-12 {
        return [0.0, 0.0, 1.0];
    }
    [a[0] / l, a[1] / l, a[2] / l]
}

fn mul4(a: &[[f32; 4]; 4], b: &[[f32; 4]; 4]) -> [[f32; 4]; 4] {
    let mut out = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            let mut s = 0.0;
            for k in 0..4 {
                s += a[i][k] * b[k][j];
            }
            out[i][j] = s;
        }
    }
    out
}

impl OrbitCamera {
    /// Camera position in world coordinates.
    pub fn eye(&self) -> [f32; 3] {
        let cp = self.pitch.cos();
        let d = [cp * self.yaw.cos(), cp * self.yaw.sin(), self.pitch.sin()];
        [self.target[0] + self.dist * d[0], self.target[1] + self.dist * d[1], self.target[2] + self.dist * d[2]]
    }

    /// Combined view-projection matrix for the given aspect ratio (width / height).
    pub fn view_proj(&self, aspect: f32) -> [[f32; 4]; 4] {
        let eye = self.eye();
        let f = norm(sub(self.target, eye));
        let r = norm(cross(f, [0.0, 0.0, 1.0]));
        let u = cross(r, f);
        let view = [
            [r[0], r[1], r[2], -dot(r, eye)],
            [u[0], u[1], u[2], -dot(u, eye)],
            [-f[0], -f[1], -f[2], dot(f, eye)],
            [0.0, 0.0, 0.0, 1.0],
        ];
        let t = 1.0 / (self.fov_y * 0.5).tan();
        let near = (self.dist * 0.001).max(0.01);
        let far = self.dist * 100.0 + 1000.0;
        let proj = match self.projection {
            Projection::Perspective => [
                [t / aspect, 0.0, 0.0, 0.0],
                [0.0, t, 0.0, 0.0],
                [0.0, 0.0, (far + near) / (near - far), 2.0 * far * near / (near - far)],
                [0.0, 0.0, -1.0, 0.0],
            ],
            Projection::Orthographic => {
                let half_h = (self.dist * (self.fov_y * 0.5).tan()).max(1e-6);
                let half_w = (half_h * aspect).max(1e-6);
                [
                    [1.0 / half_w, 0.0, 0.0, 0.0],
                    [0.0, 1.0 / half_h, 0.0, 0.0],
                    [0.0, 0.0, -2.0 / (far - near), -(far + near) / (far - near)],
                    [0.0, 0.0, 0.0, 1.0],
                ]
            }
        };
        mul4(&proj, &view)
    }

    /// Centers and frames a set of points.
    pub fn fit(&mut self, points: &[[f32; 3]]) {
        if points.is_empty() {
            return;
        }
        let mut min = [f32::MAX; 3];
        let mut max = [f32::MIN; 3];
        for p in points {
            for i in 0..3 {
                min[i] = min[i].min(p[i]);
                max[i] = max[i].max(p[i]);
            }
        }
        self.target = [(min[0] + max[0]) * 0.5, (min[1] + max[1]) * 0.5, (min[2] + max[2]) * 0.5];
        let d = sub(max, min);
        let radius = 0.5 * dot(d, d).sqrt();
        self.dist = (radius / (self.fov_y * 0.5).tan() * 1.3).max(1.0);
    }

    /// Rotates by screen deltas (pixels).
    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.yaw -= dx * 0.01;
        self.pitch = (self.pitch + dy * 0.01).clamp(-89.0 * DEG, 89.0 * DEG);
    }

    /// Zooms by a multiplicative factor.
    pub fn zoom(&mut self, factor: f32) {
        self.dist = (self.dist * factor).clamp(0.1, 1.0e7);
    }

    /// Moves the target in the view plane (screen deltas in pixels).
    pub fn pan(&mut self, dx: f32, dy: f32) {
        let eye = self.eye();
        let f = norm(sub(self.target, eye));
        let r = norm(cross(f, [0.0, 0.0, 1.0]));
        let u = cross(r, f);
        let s = self.dist * 0.0015;
        for i in 0..3 {
            self.target[i] += (-dx * r[i] + dy * u[i]) * s;
        }
    }
}

/// Projects a world point to pixel coordinates and a normalized depth (clip
/// z / w, increasing with distance, used as the z-buffer key). `None` when the
/// point is behind the camera.
pub fn project(vp: &[[f32; 4]; 4], p: [f32; 3], width: f32, height: f32) -> Option<(f32, f32, f32)> {
    let x = vp[0][0] * p[0] + vp[0][1] * p[1] + vp[0][2] * p[2] + vp[0][3];
    let y = vp[1][0] * p[0] + vp[1][1] * p[1] + vp[1][2] * p[2] + vp[1][3];
    let z = vp[2][0] * p[0] + vp[2][1] * p[1] + vp[2][2] * p[2] + vp[2][3];
    let w = vp[3][0] * p[0] + vp[3][1] * p[1] + vp[3][2] * p[2] + vp[3][3];
    if w <= 1e-6 {
        return None;
    }
    Some(((x / w * 0.5 + 0.5) * width, (0.5 - y / w * 0.5) * height, z / w))
}

/// Camera right and up unit vectors in world coordinates (the screen axes).
pub fn screen_axes(cam: &OrbitCamera) -> ([f32; 3], [f32; 3]) {
    let eye = cam.eye();
    let f = norm(sub(cam.target, eye));
    let r = norm(cross(f, [0.0, 0.0, 1.0]));
    let u = cross(r, f);
    (r, u)
}

/// Builds a world-space ray through a pixel, returning (origin, direction).
/// `px`,`py` are pixel coordinates from the top-left of a `width` x `height`
/// image. Perspective rays start at the eye; orthographic rays start on the
/// view plane and share the forward direction. Used for click-to-pick.
pub fn pick_ray(cam: &OrbitCamera, px: f32, py: f32, width: f32, height: f32) -> ([f32; 3], [f32; 3]) {
    let eye = cam.eye();
    let f = norm(sub(cam.target, eye));
    let r = norm(cross(f, [0.0, 0.0, 1.0]));
    let u = cross(r, f);
    let ndc_x = (px / width) * 2.0 - 1.0;
    let ndc_y = 1.0 - (py / height) * 2.0;
    let aspect = width / height;
    let t = (cam.fov_y * 0.5).tan();
    match cam.projection {
        Projection::Perspective => {
            let dir = norm([
                f[0] + r[0] * ndc_x * aspect * t + u[0] * ndc_y * t,
                f[1] + r[1] * ndc_x * aspect * t + u[1] * ndc_y * t,
                f[2] + r[2] * ndc_x * aspect * t + u[2] * ndc_y * t,
            ]);
            (eye, dir)
        }
        Projection::Orthographic => {
            let half_h = (cam.dist * t).max(1e-6);
            let half_w = (half_h * aspect).max(1e-6);
            let origin = [
                eye[0] + r[0] * ndc_x * half_w + u[0] * ndc_y * half_h,
                eye[1] + r[1] * ndc_x * half_w + u[1] * ndc_y * half_h,
                eye[2] + r[2] * ndc_x * half_w + u[2] * ndc_y * half_h,
            ];
            (origin, f)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn target_projects_to_center() {
        let cam = OrbitCamera::default();
        let vp = cam.view_proj(1.0);
        let (x, y, depth) = project(&vp, cam.target, 100.0, 100.0).unwrap();
        assert!((x - 50.0).abs() < 0.01 && (y - 50.0).abs() < 0.01);
        assert!(depth > 0.0 && depth < 1.0, "depth {depth}");
    }

    #[test]
    fn behind_camera_is_none() {
        let cam = OrbitCamera::default();
        let vp = cam.view_proj(1.0);
        let eye = cam.eye();
        let behind = [eye[0] * 2.0 - cam.target[0], eye[1] * 2.0 - cam.target[1], eye[2] * 2.0 - cam.target[2]];
        assert!(project(&vp, behind, 100.0, 100.0).is_none());
    }

    #[test]
    fn nearer_point_has_smaller_depth() {
        let mut cam = OrbitCamera { yaw: 0.0, pitch: 0.0, ..Default::default() };
        cam.target = [0.0; 3];
        let vp = cam.view_proj(1.0);
        let (_, _, wa) = project(&vp, [10.0, 0.0, 0.0], 100.0, 100.0).unwrap();
        let (_, _, wb) = project(&vp, [-10.0, 0.0, 0.0], 100.0, 100.0).unwrap();
        assert!(wa < wb);
    }

    #[test]
    fn fit_frames_points() {
        let mut cam = OrbitCamera::default();
        let pts = [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [0.0, 100.0, 0.0]];
        cam.fit(&pts);
        assert!((cam.target[0] - 50.0).abs() < 0.01);
        let vp = cam.view_proj(1.0);
        for p in pts {
            let (x, y, _) = project(&vp, p, 100.0, 100.0).unwrap();
            assert!((0.0..=100.0).contains(&x) && (0.0..=100.0).contains(&y));
        }
    }

    #[test]
    fn ortho_target_projects_to_center() {
        let cam = OrbitCamera { projection: Projection::Orthographic, ..Default::default() };
        let vp = cam.view_proj(1.0);
        let (x, y, depth) = project(&vp, cam.target, 100.0, 100.0).unwrap();
        assert!((x - 50.0).abs() < 0.01 && (y - 50.0).abs() < 0.01);
        assert!(depth > -1.0 && depth < 1.0, "depth {depth}");
    }

    #[test]
    fn ortho_has_no_perspective_scale() {
        let cam = OrbitCamera { yaw: 0.0, pitch: 0.0, projection: Projection::Orthographic, ..Default::default() };
        let vp = cam.view_proj(1.0);
        // same lateral (y) offset at two depths (x): identical screen x under ortho
        let (xa, _, da) = project(&vp, [50.0, 10.0, 0.0], 100.0, 100.0).unwrap();
        let (xb, _, db) = project(&vp, [-50.0, 10.0, 0.0], 100.0, 100.0).unwrap();
        assert!((xa - xb).abs() < 0.01, "xa {xa} xb {xb}");
        assert!(da < db, "nearer point must have smaller depth");
    }

    #[test]
    fn perspective_scales_with_depth() {
        let cam = OrbitCamera { yaw: 0.0, pitch: 0.0, projection: Projection::Perspective, ..Default::default() };
        let vp = cam.view_proj(1.0);
        let (xa, _, _) = project(&vp, [50.0, 10.0, 0.0], 100.0, 100.0).unwrap();
        let (xb, _, _) = project(&vp, [-50.0, 10.0, 0.0], 100.0, 100.0).unwrap();
        // nearer point spreads wider on screen for the same lateral offset
        assert!((xa - 50.0).abs() > (xb - 50.0).abs(), "xa {xa} xb {xb}");
    }

    #[test]
    fn pick_ray_center_is_forward() {
        let cam = OrbitCamera::default();
        let (origin, dir) = pick_ray(&cam, 50.0, 50.0, 100.0, 100.0);
        let eye = cam.eye();
        assert!((origin[0] - eye[0]).abs() < 1e-4);
        let f = norm(sub(cam.target, eye));
        assert!((dir[0] - f[0]).abs() < 1e-4 && (dir[1] - f[1]).abs() < 1e-4 && (dir[2] - f[2]).abs() < 1e-4);
    }

    #[test]
    fn pick_ray_round_trips_through_project() {
        let cam = OrbitCamera::default();
        let vp = cam.view_proj(1.0);
        let (px, py) = (70.0, 30.0);
        let (o, d) = pick_ray(&cam, px, py, 100.0, 100.0);
        let p = [o[0] + d[0] * cam.dist, o[1] + d[1] * cam.dist, o[2] + d[2] * cam.dist];
        let (sx, sy, _) = project(&vp, p, 100.0, 100.0).unwrap();
        assert!((sx - px).abs() < 0.1 && (sy - py).abs() < 0.1, "sx {sx} sy {sy}");
    }

    #[test]
    fn pick_ray_ortho_origin_shifts_with_pixel() {
        let cam = OrbitCamera { projection: Projection::Orthographic, ..Default::default() };
        let (o0, d0) = pick_ray(&cam, 50.0, 50.0, 100.0, 100.0);
        let (o1, d1) = pick_ray(&cam, 80.0, 50.0, 100.0, 100.0);
        assert!((d0[0] - d1[0]).abs() < 1e-5 && (d0[1] - d1[1]).abs() < 1e-5);
        assert!((o0[0] - o1[0]).abs() + (o0[1] - o1[1]).abs() > 1e-3);
    }

    #[test]
    fn screen_axes_front_view() {
        let cam = OrbitCamera { yaw: 0.0, pitch: 0.0, dist: 100.0, target: [0.0; 3], ..Default::default() };
        let (r, u) = screen_axes(&cam);
        assert!((r[0]).abs() < 1e-5 && (r[1] - 1.0).abs() < 1e-5 && (r[2]).abs() < 1e-5);
        assert!((u[0]).abs() < 1e-5 && (u[1]).abs() < 1e-5 && (u[2] - 1.0).abs() < 1e-5);
    }

    #[test]
    fn pick_ray_hits_mesh_surface() {
        // camera on +x looking at the origin; a triangle in the x=0 plane
        let cam = OrbitCamera { yaw: 0.0, pitch: 0.0, dist: 100.0, target: [0.0; 3], ..Default::default() };
        let (o, d) = pick_ray(&cam, 50.0, 50.0, 100.0, 100.0);
        let mesh = volpe_io::Mesh {
            positions: vec![[0.0, -10.0, -10.0], [0.0, 10.0, -10.0], [0.0, 0.0, 10.0]],
            faces: vec![[0, 1, 2]],
            ..Default::default()
        };
        let orig = [o[0] as f64, o[1] as f64, o[2] as f64];
        let dir = [d[0] as f64, d[1] as f64, d[2] as f64];
        let hit = volpe_mesh::measure::ray_mesh(orig, dir, &mesh).unwrap();
        assert!(hit.point[0].abs() < 1e-6);
        assert!(hit.point[1].abs() < 1e-6 && hit.point[2].abs() < 1e-6);
    }
}

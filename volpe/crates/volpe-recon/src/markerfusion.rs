//! Marker-anchored fusion and laser-sheet triangulation for Volpe Studio.
//!
//! Two registration paths that use circular targets as anchors instead of dense
//! geometry alone: marker-based RGBD fusion (sparse 3D target correspondences
//! give a robust rigid pose between frames, then the dense scans are merged) and
//! laser-line fusion (a calibrated light sheet, planar or curved, triangulates
//! each camera ray into a 3D point; markers register the sheets across poses).
//! Hand-rolled on `volpe-geom`; rigid fitting reuses [`crate::ransac`]. No
//! external dependencies. Real-target / real-laser hardware validation pending.

use crate::ransac;
use volpe_geom::cloud::PointCloud;
use volpe_geom::linalg::{self, Mat4, V3};
use volpe_geom::pose::Pose;

/// A calibrated laser light sheet as a plane `normal . X + d = 0`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LightPlane {
    /// Unit plane normal.
    pub normal: V3,
    /// Signed offset.
    pub d: f64,
}

impl LightPlane {
    /// Plane from a normal and offset; the normal is normalized.
    pub fn new(normal: V3, d: f64) -> Self {
        let len = linalg::norm(normal);
        if len < 1e-12 {
            return LightPlane { normal: [0.0, 0.0, 1.0], d };
        }
        LightPlane { normal: linalg::scale(normal, 1.0 / len), d: d / len }
    }

    /// Plane from a row-major 4x4 pose: the image of the local `z = 0` plane.
    ///
    /// The normal is the pose's local +z axis in world coordinates and the plane
    /// passes through the pose origin.
    pub fn from_matrix4d(m: &Mat4) -> Self {
        let normal = [m[0][2], m[1][2], m[2][2]];
        let point = [m[0][3], m[1][3], m[2][3]];
        let d = -linalg::dot(normal, point);
        LightPlane::new(normal, d)
    }

    /// Rescales the equation so the normal is unit length.
    pub fn normalize(&mut self) {
        *self = LightPlane::new(self.normal, self.d);
    }

    /// Signed distance of a point from the plane.
    pub fn distance(&self, p: V3) -> f64 {
        linalg::dot(self.normal, p) + self.d
    }

    /// Intersects a ray `origin + t * dir` with the plane (`t > 0`).
    ///
    /// Returns `None` for a ray parallel to the plane or pointing away from it.
    pub fn intersect(&self, origin: V3, dir: V3) -> Option<V3> {
        let denom = linalg::dot(self.normal, dir);
        if denom.abs() < 1e-12 {
            return None;
        }
        let t = -self.distance(origin) / denom;
        if t <= 1e-9 {
            return None;
        }
        Some(linalg::add(origin, linalg::scale(dir, t)))
    }
}

/// A general quadric surface `F(x, y, z) = 0` for a curved laser sheet.
///
/// Coefficients order: `x^2, y^2, z^2, xy, xz, yz, x, y, z, 1`. A plane is the
/// degenerate case with only the linear terms set.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuadraticSurface {
    /// Ten quadric coefficients.
    pub c: [f64; 10],
}

impl QuadraticSurface {
    /// Evaluates the quadric at a point.
    pub fn eval(&self, p: V3) -> f64 {
        let [x, y, z] = p;
        let c = &self.c;
        c[0] * x * x
            + c[1] * y * y
            + c[2] * z * z
            + c[3] * x * y
            + c[4] * x * z
            + c[5] * y * z
            + c[6] * x
            + c[7] * y
            + c[8] * z
            + c[9]
    }

    /// Degenerate quadric equivalent to a plane.
    pub fn from_plane(plane: &LightPlane) -> Self {
        let mut c = [0.0; 10];
        c[6] = plane.normal[0];
        c[7] = plane.normal[1];
        c[8] = plane.normal[2];
        c[9] = plane.d;
        QuadraticSurface { c }
    }

    /// Nearest forward intersection of a ray with the quadric (`t > 0`).
    ///
    /// Substituting `origin + t * dir` gives a quadratic in `t`; the smallest
    /// positive root is returned. Handles the degenerate linear (planar) case.
    pub fn intersect(&self, origin: V3, dir: V3) -> Option<V3> {
        let [ox, oy, oz] = origin;
        let [dx, dy, dz] = dir;
        let c = &self.c;
        let a = c[0] * dx * dx
            + c[1] * dy * dy
            + c[2] * dz * dz
            + c[3] * dx * dy
            + c[4] * dx * dz
            + c[5] * dy * dz;
        let b = 2.0 * (c[0] * ox * dx + c[1] * oy * dy + c[2] * oz * dz)
            + c[3] * (ox * dy + oy * dx)
            + c[4] * (ox * dz + oz * dx)
            + c[5] * (oy * dz + oz * dy)
            + c[6] * dx
            + c[7] * dy
            + c[8] * dz;
        let cc = self.eval(origin);
        let roots: Vec<f64> = if a.abs() < 1e-12 {
            if b.abs() < 1e-12 {
                return None;
            }
            vec![-cc / b]
        } else {
            let disc = b * b - 4.0 * a * cc;
            if disc < 0.0 {
                return None;
            }
            let s = disc.sqrt();
            vec![(-b - s) / (2.0 * a), (-b + s) / (2.0 * a)]
        };
        let t = roots
            .into_iter()
            .filter(|&t| t > 1e-9)
            .fold(f64::INFINITY, f64::min);
        if t.is_finite() {
            Some(linalg::add(origin, linalg::scale(dir, t)))
        } else {
            None
        }
    }
}

/// One scan frame: sparse 3D target centres plus dense scan points, both in the
/// frame's local coordinates.
#[derive(Debug, Clone)]
pub struct MarkerFrame {
    /// Detected 3D marker centres.
    pub markers: Vec<V3>,
    /// Dense scan points.
    pub points: Vec<V3>,
}

/// Result of fusing frames into the first frame's coordinate system.
#[derive(Debug, Clone)]
pub struct FusionResult {
    /// Frame-to-base rigid poses (`poses[0]` is identity).
    pub poses: Vec<Pose>,
    /// Merged registered point cloud.
    pub cloud: PointCloud,
}

/// Rigid pose mapping `moving` markers onto `base` markers from index pairs.
///
/// Each pair is `(base_index, moving_index)`. With `robust` set, a RANSAC fit
/// rejects mismatched pairs; otherwise a closed-form fit uses all pairs. Needs
/// at least three non-collinear correspondences.
pub fn marker_pose(
    base: &[V3],
    moving: &[V3],
    pairs: &[(usize, usize)],
    robust: bool,
) -> Option<Pose> {
    if pairs.len() < 3 {
        return None;
    }
    let src: Vec<V3> = pairs.iter().map(|&(_, j)| moving[j]).collect();
    let dst: Vec<V3> = pairs.iter().map(|&(i, _)| base[i]).collect();
    if robust {
        ransac::estimate(&src, &dst, &ransac::RansacParams::default()).map(|r| r.pose)
    } else {
        ransac::absolute_orientation(&src, &dst)
    }
}

/// Mutual nearest-neighbour marker correspondences within a distance gate.
///
/// Useful when frames are already roughly aligned (small turntable steps or a
/// coarse pose); returns `(base_index, moving_index)` pairs.
pub fn match_markers(base: &[V3], moving: &[V3], gate: f64) -> Vec<(usize, usize)> {
    let mut best_base: Vec<Option<(usize, f64)>> = vec![None; base.len()];
    let mut best_moving: Vec<Option<(usize, f64)>> = vec![None; moving.len()];
    for (i, b) in base.iter().enumerate() {
        for (j, m) in moving.iter().enumerate() {
            let d = linalg::dist(*b, *m);
            if d > gate {
                continue;
            }
            if best_base[i].map_or(true, |(_, bd)| d < bd) {
                best_base[i] = Some((j, d));
            }
            if best_moving[j].map_or(true, |(_, bd)| d < bd) {
                best_moving[j] = Some((i, d));
            }
        }
    }
    let mut pairs = Vec::new();
    for (i, bb) in best_base.iter().enumerate() {
        if let Some((j, _)) = bb {
            if matches!(best_moving[*j], Some((bi, _)) if bi == i) {
                pairs.push((i, *j));
            }
        }
    }
    pairs
}

/// Fuses frames into the first frame's frame using marker correspondences.
///
/// `pairs_per_frame[k]` holds `(base_marker, frame_marker)` index pairs relating
/// `frames[k + 1]` to `frames[0]`. Each non-base frame is registered by its
/// markers and its dense points are transformed into the base frame and merged.
/// Returns `None` if any frame cannot be registered.
pub fn fuse(
    frames: &[MarkerFrame],
    pairs_per_frame: &[Vec<(usize, usize)>],
    robust: bool,
) -> Option<FusionResult> {
    if frames.is_empty() || pairs_per_frame.len() != frames.len() - 1 {
        return None;
    }
    let base = &frames[0];
    let mut poses = vec![Pose::identity()];
    let mut merged: Vec<[f32; 3]> = base.points.iter().map(|&p| to_f32(p)).collect();
    for (k, frame) in frames.iter().enumerate().skip(1) {
        let pose = marker_pose(&base.markers, &frame.markers, &pairs_per_frame[k - 1], robust)?;
        for &p in &frame.points {
            merged.push(to_f32(pose.apply(p)));
        }
        poses.push(pose);
    }
    Some(FusionResult { poses, cloud: PointCloud::new(merged) })
}

fn to_f32(p: V3) -> [f32; 3] {
    [p[0] as f32, p[1] as f32, p[2] as f32]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn light_plane_from_matrix_and_intersect() {
        // Plane z = 2 (normal +z, offset -2), pose translated to z = 2.
        let m = linalg::mat4_from_rt(&linalg::mat3_identity(), [0.0, 0.0, 2.0]);
        let plane = LightPlane::from_matrix4d(&m);
        assert!((plane.normal[2] - 1.0).abs() < 1e-12);
        assert!((plane.d + 2.0).abs() < 1e-12);
        let hit = plane.intersect([0.0, 0.0, 0.0], [0.0, 0.0, 1.0]).unwrap();
        assert!(linalg::dist(hit, [0.0, 0.0, 2.0]) < 1e-9);
        assert!((plane.distance([1.0, 1.0, 5.0]) - 3.0).abs() < 1e-12);
    }

    #[test]
    fn light_plane_parallel_and_backward_none() {
        let plane = LightPlane::new([0.0, 0.0, 1.0], -2.0);
        assert!(plane.intersect([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]).is_none());
        assert!(plane.intersect([0.0, 0.0, 0.0], [0.0, 0.0, -1.0]).is_none());
    }

    #[test]
    fn quadratic_plane_matches_light_plane() {
        let plane = LightPlane::new([0.0, 0.0, 1.0], -3.0);
        let q = QuadraticSurface::from_plane(&plane);
        let o = [0.5, -0.2, 0.0];
        let d = linalg::normalize([0.1, 0.05, 1.0]);
        let a = plane.intersect(o, d).unwrap();
        let b = q.intersect(o, d).unwrap();
        assert!(linalg::dist(a, b) < 1e-9);
    }

    #[test]
    fn quadratic_sphere_intersect() {
        // x^2 + y^2 + z^2 - 4 = 0 (radius 2 sphere at origin).
        let mut c = [0.0; 10];
        c[0] = 1.0;
        c[1] = 1.0;
        c[2] = 1.0;
        c[9] = -4.0;
        let q = QuadraticSurface { c };
        let hit = q.intersect([0.0, 0.0, -5.0], [0.0, 0.0, 1.0]).unwrap();
        assert!(linalg::dist(hit, [0.0, 0.0, -2.0]) < 1e-9);
        assert!(q.intersect([0.0, 0.0, -5.0], [1.0, 0.0, 0.0]).is_none());
    }

    fn rot_z(a: f64) -> volpe_geom::linalg::Mat3 {
        let (s, c) = (a.sin(), a.cos());
        [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    }

    #[test]
    fn marker_pose_recovers_transform() {
        let base = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [5.0, 5.0, 3.0]];
        let pose = Pose::from_rt(rot_z(0.4), [3.0, -2.0, 1.0]);
        let moving: Vec<V3> = base.iter().map(|&p| pose.inverse().apply(p)).collect();
        let pairs: Vec<(usize, usize)> = (0..4).map(|i| (i, i)).collect();
        let est = marker_pose(&base, &moving, &pairs, false).unwrap();
        for &b in &base {
            assert!(linalg::dist(est.apply(pose.inverse().apply(b)), b) < 1e-6);
        }
    }

    #[test]
    fn marker_pose_robust_rejects_outlier() {
        let base = [
            [0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [5.0, 5.0, 3.0],
            [8.0, 2.0, 1.0], [2.0, 7.0, 4.0], [6.0, 1.0, 5.0], [3.0, 4.0, 2.0],
        ];
        let pose = Pose::from_rt(rot_z(0.3), [2.0, 1.0, -1.0]);
        let mut moving: Vec<V3> = base.iter().map(|&p| pose.inverse().apply(p)).collect();
        moving[7] = [100.0, 100.0, 100.0]; // wrong correspondence
        let pairs: Vec<(usize, usize)> = (0..8).map(|i| (i, i)).collect();
        let est = marker_pose(&base, &moving, &pairs, true).unwrap();
        for i in 0..7 {
            assert!(linalg::dist(est.apply(moving[i]), base[i]) < 1e-3);
        }
    }

    #[test]
    fn match_markers_mutual_nearest() {
        let base = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]];
        let moving = [[0.1, 0.0, 0.0], [10.1, 0.0, 0.0], [50.0, 50.0, 0.0]];
        let pairs = match_markers(&base, &moving, 1.0);
        assert_eq!(pairs, vec![(0, 0), (1, 1)]);
    }

    #[test]
    fn fuse_merges_registered_frames() {
        let base_markers = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [5.0, 5.0, 3.0]];
        let pose = Pose::from_rt(rot_z(0.5), [4.0, -3.0, 2.0]);
        // Frame 1 is the base scene expressed in a moved camera frame.
        let f1_markers: Vec<V3> = base_markers.iter().map(|&p| pose.inverse().apply(p)).collect();
        let base_pts = [[1.0, 1.0, 1.0], [2.0, 3.0, 0.5]];
        let f1_pts: Vec<V3> = base_pts.iter().map(|&p| pose.inverse().apply(p)).collect();
        let frames = vec![
            MarkerFrame { markers: base_markers.to_vec(), points: base_pts.to_vec() },
            MarkerFrame { markers: f1_markers, points: f1_pts },
        ];
        let pairs = vec![(0..4).map(|i| (i, i)).collect::<Vec<_>>()];
        let res = fuse(&frames, &pairs, false).unwrap();
        assert_eq!(res.poses.len(), 2);
        assert_eq!(res.cloud.len(), 4);
        // The transformed frame-1 points land back on the base points.
        for &bp in &base_pts {
            let found = res
                .cloud
                .points
                .iter()
                .any(|p| linalg::dist([p[0] as f64, p[1] as f64, p[2] as f64], bp) < 1e-4);
            assert!(found, "base point {:?} not recovered", bp);
        }
    }
}

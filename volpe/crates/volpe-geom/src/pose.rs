//! Rigid transform (rotation + translation) with quaternion and Rodrigues
//! conversions, interoperable with a row-major 4x4 matrix.

use crate::linalg::{self, Mat3, Mat4, Quat, V3};

/// Rigid transform mapping a point `p` to `rot * p + trans`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    /// Rotation matrix.
    pub rot: Mat3,
    /// Translation.
    pub trans: V3,
}

impl Default for Pose {
    fn default() -> Self {
        Pose::identity()
    }
}

impl Pose {
    /// Identity transform.
    pub fn identity() -> Self {
        Pose { rot: linalg::mat3_identity(), trans: [0.0; 3] }
    }

    /// From a rotation matrix and a translation.
    pub fn from_rt(rot: Mat3, trans: V3) -> Self {
        Pose { rot, trans }
    }

    /// Composition `self * other`: applies `other` first, then `self`.
    pub fn compose(&self, other: &Pose) -> Pose {
        Pose {
            rot: linalg::mat3_orthonormalize(&linalg::mat3_mul(&self.rot, &other.rot)),
            trans: linalg::add(linalg::mat3_vec(&self.rot, other.trans), self.trans),
        }
    }

    /// Inverse rigid transform.
    pub fn inverse(&self) -> Pose {
        let rt = linalg::mat3_transpose(&self.rot);
        let t = linalg::scale(linalg::mat3_vec(&rt, self.trans), -1.0);
        Pose { rot: rt, trans: t }
    }

    /// Transforms a point (rotation and translation).
    pub fn apply(&self, p: V3) -> V3 {
        linalg::add(linalg::mat3_vec(&self.rot, p), self.trans)
    }

    /// Transforms a direction (rotation only).
    pub fn apply_vec(&self, v: V3) -> V3 {
        linalg::mat3_vec(&self.rot, v)
    }

    /// Row-major 4x4 representation.
    pub fn to_mat4(&self) -> Mat4 {
        linalg::mat4_from_rt(&self.rot, self.trans)
    }

    /// From a row-major 4x4 matrix (last row ignored).
    pub fn from_mat4(m: &Mat4) -> Pose {
        let mut rot = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                rot[i][j] = m[i][j];
            }
        }
        Pose { rot, trans: [m[0][3], m[1][3], m[2][3]] }
    }

    /// From a quaternion and a translation.
    pub fn from_quat_trans(q: Quat, trans: V3) -> Pose {
        Pose { rot: linalg::quat_to_mat3(q), trans }
    }

    /// Quaternion and translation.
    pub fn to_quat_trans(&self) -> (Quat, V3) {
        (linalg::mat3_to_quat(&self.rot), self.trans)
    }

    /// From a Rodrigues vector (axis * angle) and a translation.
    pub fn from_rodrigues_trans(r: V3, trans: V3) -> Pose {
        Pose { rot: linalg::rodrigues_to_mat3(r), trans }
    }

    /// Rodrigues vector and translation.
    pub fn to_rodrigues_trans(&self) -> (V3, V3) {
        (linalg::mat3_to_rodrigues(&self.rot), self.trans)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    #[test]
    fn compose_inverse() {
        let a = Pose::from_quat_trans(linalg::quat_from_axis_angle([0.0, 0.0, 1.0], 0.6), [1.0, 2.0, 3.0]);
        let b = Pose::from_quat_trans(linalg::quat_from_axis_angle([1.0, 0.0, 0.0], -0.4), [4.0, -1.0, 0.5]);
        let c = a.compose(&b);
        let p = [0.3, 0.7, -0.2];
        let direct = a.apply(b.apply(p));
        let composed = c.apply(p);
        for i in 0..3 {
            assert!(close(direct[i], composed[i], 1e-12));
        }
        let id = a.compose(&a.inverse());
        let q = id.apply(p);
        for i in 0..3 {
            assert!(close(q[i], p[i], 1e-9));
        }
    }

    #[test]
    fn mat4_roundtrip() {
        let a = Pose::from_rodrigues_trans([0.1, 0.2, 0.3], [5.0, 6.0, 7.0]);
        let m = a.to_mat4();
        let b = Pose::from_mat4(&m);
        let p = [1.0, 1.0, 1.0];
        let pa = a.apply(p);
        let pb = b.apply(p);
        let pm = linalg::mat4_point(&m, p);
        for i in 0..3 {
            assert!(close(pa[i], pb[i], 1e-12));
            assert!(close(pa[i], pm[i], 1e-12));
        }
    }

    #[test]
    fn direction_ignores_translation() {
        let a = Pose::from_rt(linalg::mat3_identity(), [10.0, 20.0, 30.0]);
        assert_eq!(a.apply_vec([1.0, 0.0, 0.0]), [1.0, 0.0, 0.0]);
        assert_eq!(a.apply([1.0, 0.0, 0.0]), [11.0, 20.0, 30.0]);
    }

    #[test]
    fn rodrigues_roundtrip() {
        let a = Pose::from_rodrigues_trans([0.0, 0.0, 1.3], [1.0, 2.0, 3.0]);
        let (r, t) = a.to_rodrigues_trans();
        let b = Pose::from_rodrigues_trans(r, t);
        let p = [0.5, -0.5, 2.0];
        for i in 0..3 {
            assert!(close(a.apply(p)[i], b.apply(p)[i], 1e-9));
        }
    }

    #[test]
    fn compose_inverse_chain_stays_orthonormal() {
        let mut prev = Pose::identity();
        let mut cur = Pose::from_rodrigues_trans([0.013, -0.021, 0.017], [1.5, -0.8, 2.3]);
        for _ in 0..200 {
            let v = prev.compose(&cur.inverse());
            let next = v.inverse().compose(&cur);
            let rtr = linalg::mat3_mul(&linalg::mat3_transpose(&next.rot), &next.rot);
            let mut max_err = 0.0f64;
            for i in 0..3 {
                for j in 0..3 {
                    let target = if i == j { 1.0 } else { 0.0 };
                    max_err = max_err.max((rtr[i][j] - target).abs());
                }
            }
            assert!((linalg::mat3_det(&next.rot) - 1.0).abs() < 1e-12);
            assert!(max_err < 1e-12, "max orthogonality error {max_err}");
            prev = cur;
            cur = next;
        }
    }
}

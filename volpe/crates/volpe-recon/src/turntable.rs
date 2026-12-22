//! Turntable motion model: rotation about a single fixed axis.
//!
//! A turntable scan moves the object (or camera) by rotation about one axis
//! through the origin. This module fits that axis from a set of relative
//! rotations, reads per-frame angles off it, and snaps noisy poses back onto the
//! constrained model. Pure rotation, no translation: the platform centre is the
//! origin. Hand-rolled on `volpe-geom`.

use volpe_geom::linalg::{self, V3};
use volpe_geom::pose::Pose;

/// A turntable defined by its unit rotation axis and a pivot point on the axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Turntable {
    /// Unit rotation axis.
    pub axis: V3,
    /// Point on the rotation axis (origin by default).
    pub origin: V3,
}

impl Turntable {
    /// Turntable about `axis` through the origin (`None` for a zero axis).
    pub fn new(axis: V3) -> Option<Self> {
        Self::with_origin(axis, [0.0; 3])
    }

    /// Turntable about `axis` through `origin` (`None` for a zero axis).
    pub fn with_origin(axis: V3, origin: V3) -> Option<Self> {
        let a = linalg::normalize(axis);
        if linalg::norm(a) < 0.5 || !origin.iter().all(|v| v.is_finite()) {
            return None;
        }
        Some(Turntable { axis: a, origin })
    }

    /// Pure-rotation pose at `angle` radians about the axis through `origin`.
    pub fn pose(&self, angle: f64) -> Pose {
        let rot = linalg::rodrigues_to_mat3(linalg::scale(self.axis, angle));
        let trans = linalg::sub(self.origin, linalg::mat3_vec(&rot, self.origin));
        Pose::from_rt(rot, trans)
    }

    /// Signed rotation angle of `pose` about the axis, from the Rodrigues vector
    /// projected onto the axis. Translation is ignored.
    pub fn angle(&self, pose: &Pose) -> f64 {
        let r = linalg::mat3_to_rodrigues(&pose.rot);
        linalg::dot(r, self.axis)
    }

    /// Snaps `pose` onto the model: rotation about the axis by its projected
    /// angle, preserving the pivot offset.
    pub fn constrain(&self, pose: &Pose) -> Pose {
        self.pose(self.angle(pose))
    }
}

/// Fits a common rotation axis (and off-origin pivot when translations are present)
/// from relative rotations between frames. `None` when fewer than one usable rotation
/// or the directions disagree beyond `max_spread` radians.
pub fn fit_axis(relations: &[Pose], max_spread: f64) -> Option<Turntable> {
    let mut acc = [0.0; 3];
    let mut reference: Option<V3> = None;
    let mut count = 0.0;
    for rel in relations {
        let r = linalg::mat3_to_rodrigues(&rel.rot);
        let angle = linalg::norm(r);
        if angle < 1e-6 {
            continue;
        }
        let dir = linalg::scale(r, 1.0 / angle);
        let dir = match reference {
            None => {
                reference = Some(dir);
                dir
            }
            Some(refd) => {
                if linalg::dot(dir, refd) < 0.0 {
                    linalg::scale(dir, -1.0)
                } else {
                    dir
                }
            }
        };
        if let Some(refd) = reference {
            let spread = linalg::dot(dir, refd).clamp(-1.0, 1.0).acos();
            if spread > max_spread {
                return None;
            }
        }
        acc = linalg::add(acc, dir);
        count += 1.0;
    }
    if count == 0.0 {
        return None;
    }
    let axis = linalg::normalize(linalg::scale(acc, 1.0 / count));
    // Estimate pivot origin via least-squares: (I - R_i) * origin = t_i, regularized along axis
    let mut ata = [[0.0f64; 3]; 3];
    let mut atb = [0.0f64; 3];
    let has_trans = relations.iter().any(|rel| linalg::norm(rel.trans) > 1e-9);
    let mut origin = [0.0; 3];
    if has_trans {
        for rel in relations {
            if linalg::norm(linalg::mat3_to_rodrigues(&rel.rot)) < 1e-6 {
                continue;
            }
            let mut m = [[0.0f64; 3]; 3];
            for r in 0..3 {
                for c in 0..3 {
                    m[r][c] = (if r == c { 1.0 } else { 0.0 }) - rel.rot[r][c];
                }
            }
            for c1 in 0..3 {
                for c2 in 0..3 {
                    for row in 0..3 {
                        ata[c1][c2] += m[row][c1] * m[row][c2];
                    }
                }
                for row in 0..3 {
                    atb[c1] += m[row][c1] * rel.trans[row];
                }
            }
        }
        // Constrain component along axis to 0 (axis * axis^T * origin = 0)
        for r in 0..3 {
            for c in 0..3 {
                ata[r][c] += axis[r] * axis[c];
            }
        }
        if let Some(o) = linalg::solve3(&ata, atb) {
            if o.iter().all(|v| v.is_finite()) {
                origin = o;
            }
        }
    }
    Turntable::with_origin(axis, origin)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pose_and_angle_roundtrip() {
        let tt = Turntable::new([0.0, 1.0, 0.0]).unwrap();
        for angle in [-1.2, -0.3, 0.0, 0.5, 2.0] {
            let p = tt.pose(angle);
            assert!((tt.angle(&p) - angle).abs() < 1e-9, "angle {angle}");
            // pure rotation: translation stays zero
            assert!(linalg::norm(p.trans) < 1e-12);
        }
        assert!(Turntable::new([0.0, 0.0, 0.0]).is_none());
    }

    #[test]
    fn fit_recovers_axis_and_angles() {
        let axis = linalg::normalize([0.2, 1.0, -0.1]);
        let truth = Turntable::new(axis).unwrap();
        let angles = [0.0, 0.3, 0.6, 0.9, 1.2];
        let poses: Vec<Pose> = angles.iter().map(|&a| truth.pose(a)).collect();
        let rels: Vec<Pose> = poses.windows(2).map(|w| w[0].inverse().compose(&w[1])).collect();
        let fitted = fit_axis(&rels, 0.05).expect("axis fit");
        // axis direction matches up to sign
        let align = linalg::dot(fitted.axis, truth.axis).abs();
        assert!(align > 0.999, "axis align {align}");
        // angles read off the fitted axis match the truth (sign-consistent)
        let sign = linalg::dot(fitted.axis, truth.axis).signum();
        for (p, &a) in poses.iter().zip(&angles) {
            assert!((fitted.angle(p) - sign * a).abs() < 1e-6);
        }
    }

    #[test]
    fn constrain_removes_off_model_noise() {
        let tt = Turntable::new([0.0, 0.0, 1.0]).unwrap();
        let clean = tt.pose(0.7);
        // add off-axis rotation and a stray translation
        let noise = Pose::from_rodrigues_trans([0.03, -0.02, 0.0], [2.0, -1.0, 3.0]);
        let noisy = clean.compose(&noise);
        let fixed = tt.constrain(&noisy);
        assert!(linalg::norm(fixed.trans) < 1e-12);
        let probe = [10.0, 0.0, 0.0];
        let a = fixed.apply(probe);
        let b = clean.apply(probe);
        assert!(linalg::norm(linalg::sub(a, b)) < 0.5, "constrain drift");
    }

    #[test]
    fn inconsistent_axes_rejected() {
        let a = Pose::from_rodrigues_trans([0.0, 0.5, 0.0], [0.0; 3]);
        let b = Pose::from_rodrigues_trans([0.5, 0.0, 0.0], [0.0; 3]);
        assert!(fit_axis(&[a, b], 0.1).is_none());
        assert!(fit_axis(&[], 0.1).is_none());
    }
}

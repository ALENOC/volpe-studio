//! Primitive fitting to point clouds: plane, sphere, cylinder and cone.
//!
//! Plane and cylinder-axis directions come from the covariance eigenstructure;
//! sphere and circle parameters from algebraic least squares. Each fit returns
//! its root-mean-square residual so callers can judge quality.

use crate::linalg::{self, Mat3, V3};

/// A plane through `point` with unit `normal`.
#[derive(Debug, Clone, Copy)]
pub struct Plane {
    /// A point on the plane (the centroid).
    pub point: V3,
    /// Unit normal.
    pub normal: V3,
    /// RMS distance of the samples to the plane.
    pub rmse: f64,
}

/// A sphere.
#[derive(Debug, Clone, Copy)]
pub struct Sphere {
    /// Centre.
    pub center: V3,
    /// Radius.
    pub radius: f64,
    /// RMS residual of `|p - center| - radius`.
    pub rmse: f64,
}

/// A cylinder defined by an axis line and a radius.
#[derive(Debug, Clone, Copy)]
pub struct Cylinder {
    /// A point on the axis (the centroid).
    pub point: V3,
    /// Unit axis direction.
    pub axis: V3,
    /// Radius.
    pub radius: f64,
    /// RMS residual of the radial distance minus the radius.
    pub rmse: f64,
}

/// A right circular cone defined by apex, axis and half-angle.
#[derive(Debug, Clone, Copy)]
pub struct Cone {
    /// Apex.
    pub apex: V3,
    /// Unit axis direction (apex toward the base).
    pub axis: V3,
    /// Half-angle in radians.
    pub half_angle: f64,
    /// RMS residual of the conical distance.
    pub rmse: f64,
}

fn centroid(pts: &[V3]) -> V3 {
    let mut c = [0.0; 3];
    for p in pts {
        c = linalg::add(c, *p);
    }
    linalg::scale(c, 1.0 / pts.len() as f64)
}

fn covariance(pts: &[V3], c: V3) -> Mat3 {
    let mut m = [[0.0; 3]; 3];
    for p in pts {
        let d = linalg::sub(*p, c);
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += d[i] * d[j];
            }
        }
    }
    m
}

/// Least-squares plane: the normal is the eigenvector of the smallest
/// covariance eigenvalue. Needs at least 3 points.
pub fn plane(pts: &[V3]) -> Option<Plane> {
    if pts.len() < 3 {
        return None;
    }
    let c = centroid(pts);
    let (vals, vecs) = linalg::sym3_eigen(&covariance(pts, c));
    let _ = vals;
    let normal = linalg::normalize([vecs[0][0], vecs[1][0], vecs[2][0]]);
    let mut se = 0.0;
    for p in pts {
        let d = linalg::dot(linalg::sub(*p, c), normal);
        se += d * d;
    }
    Some(Plane { point: c, normal, rmse: (se / pts.len() as f64).sqrt() })
}

/// Solves a small dense system by Gaussian elimination with partial pivoting.
fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for col in 0..n {
        let mut piv = col;
        for row in (col + 1)..n {
            if a[row][col].abs() > a[piv][col].abs() {
                piv = row;
            }
        }
        if a[piv][col].abs() < 1e-18 {
            return None;
        }
        a.swap(col, piv);
        b.swap(col, piv);
        let d = a[col][col];
        for row in (col + 1)..n {
            let f = a[row][col] / d;
            for k in col..n {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = vec![0.0; n];
    for row in (0..n).rev() {
        let mut s = b[row];
        for k in (row + 1)..n {
            s -= a[row][k] * x[k];
        }
        x[row] = s / a[row][row];
    }
    Some(x)
}

/// Algebraic (Kasa) sphere fit. Needs at least 4 points.
pub fn sphere(pts: &[V3]) -> Option<Sphere> {
    if pts.len() < 4 {
        return None;
    }
    // x^2+y^2+z^2 = 2 cx x + 2 cy y + 2 cz z + t, t = r^2 - |c|^2
    let mut a = vec![vec![0.0; 4]; 4];
    let mut b = vec![0.0; 4];
    for p in pts {
        let row = [2.0 * p[0], 2.0 * p[1], 2.0 * p[2], 1.0];
        let rhs = linalg::dot(*p, *p);
        for i in 0..4 {
            for j in 0..4 {
                a[i][j] += row[i] * row[j];
            }
            b[i] += row[i] * rhs;
        }
    }
    let x = solve(a, b)?;
    let center = [x[0], x[1], x[2]];
    let r2 = x[3] + linalg::dot(center, center);
    if r2 <= 0.0 {
        return None;
    }
    let radius = r2.sqrt();
    let mut se = 0.0;
    for p in pts {
        let d = linalg::norm(linalg::sub(*p, center)) - radius;
        se += d * d;
    }
    Some(Sphere { center, radius, rmse: (se / pts.len() as f64).sqrt() })
}

/// Algebraic circle fit in 2D (Kasa), returning centre and radius.
fn circle2(pts: &[[f64; 2]]) -> Option<([f64; 2], f64)> {
    if pts.len() < 3 {
        return None;
    }
    let mut a = vec![vec![0.0; 3]; 3];
    let mut b = vec![0.0; 3];
    for p in pts {
        let row = [2.0 * p[0], 2.0 * p[1], 1.0];
        let rhs = p[0] * p[0] + p[1] * p[1];
        for i in 0..3 {
            for j in 0..3 {
                a[i][j] += row[i] * row[j];
            }
            b[i] += row[i] * rhs;
        }
    }
    let x = solve(a, b)?;
    let c = [x[0], x[1]];
    let r2 = x[2] + c[0] * c[0] + c[1] * c[1];
    if r2 <= 0.0 {
        return None;
    }
    Some((c, r2.sqrt()))
}

fn cylinder_for_axis(pts: &[V3], c: V3, axis: V3) -> Option<Cylinder> {
    let u = linalg::normalize(if axis[0].abs() < 0.9 {
        linalg::cross(axis, [1.0, 0.0, 0.0])
    } else {
        linalg::cross(axis, [0.0, 1.0, 0.0])
    });
    let v = linalg::cross(axis, u);
    let proj: Vec<[f64; 2]> = pts
        .iter()
        .map(|p| {
            let d = linalg::sub(*p, c);
            [linalg::dot(d, u), linalg::dot(d, v)]
        })
        .collect();
    let (c2, radius) = circle2(&proj)?;
    let point = linalg::add(c, linalg::add(linalg::scale(u, c2[0]), linalg::scale(v, c2[1])));
    let mut se = 0.0;
    for p in pts {
        let d = linalg::sub(*p, point);
        let along = linalg::dot(d, axis);
        let radial = linalg::norm(linalg::sub(d, linalg::scale(axis, along)));
        let e = radial - radius;
        se += e * e;
    }
    Some(Cylinder { point, axis, radius, rmse: (se / pts.len() as f64).sqrt() })
}

/// Cylinder fit: tests all three covariance eigenvectors as candidate axes and
/// selects the one with minimum radial circle-fit residual. Needs at least 6 points.
pub fn cylinder(pts: &[V3]) -> Option<Cylinder> {
    if pts.len() < 6 {
        return None;
    }
    let c = centroid(pts);
    let (_vals, vecs) = linalg::sym3_eigen(&covariance(pts, c));
    let mut best: Option<Cylinder> = None;
    for col in [2usize, 1, 0] {
        let axis = linalg::normalize([vecs[0][col], vecs[1][col], vecs[2][col]]);
        if let Some(cand) = cylinder_for_axis(pts, c, axis) {
            if best.as_ref().is_none_or(|b| cand.rmse < b.rmse) {
                best = Some(cand);
            }
        }
    }
    best
}

fn cone_for_axis(pts: &[V3], c: V3, axis: V3) -> Option<Cone> {
    let u = linalg::normalize(if axis[0].abs() < 0.9 {
        linalg::cross(axis, [1.0, 0.0, 0.0])
    } else {
        linalg::cross(axis, [0.0, 1.0, 0.0])
    });
    let v = linalg::cross(axis, u);
    // Estimate center offset on the axis via planar circle fit of mid-band or least-squares
    // over (u, v, along): (u - u0)^2 + (v - v0)^2 = (m * along + b)^2.
    // Initialize (u0, v0) with the 2D circle fit so partial off-axis patches work too.
    let proj: Vec<[f64; 2]> = pts
        .iter()
        .map(|p| {
            let d = linalg::sub(*p, c);
            [linalg::dot(d, u), linalg::dot(d, v)]
        })
        .collect();
    let (mut c2, _) = circle2(&proj).unwrap_or(([0.0, 0.0], 1.0));
    let mut base = linalg::add(c, linalg::add(linalg::scale(u, c2[0]), linalg::scale(v, c2[1])));
    // Alternate between fitting radial(along) and refining transverse center (u0, v0)
    let mut apex = base;
    let mut final_axis = axis;
    let mut half_angle = 0.0;
    for _ in 0..8 {
        let mut samples = Vec::with_capacity(pts.len());
        for p in pts {
            let d = linalg::sub(*p, base);
            let along = linalg::dot(d, axis);
            let radial = linalg::norm(linalg::sub(d, linalg::scale(axis, along)));
            samples.push((along, radial));
        }
        let n = samples.len() as f64;
        let sx: f64 = samples.iter().map(|s| s.0).sum();
        let sy: f64 = samples.iter().map(|s| s.1).sum();
        let sxx: f64 = samples.iter().map(|s| s.0 * s.0).sum();
        let sxy: f64 = samples.iter().map(|s| s.0 * s.1).sum();
        let den = n * sxx - sx * sx;
        if den.abs() < 1e-18 {
            return None;
        }
        let slope = (n * sxy - sx * sy) / den;
        let intercept = (sy - slope * sx) / n;
        if slope.abs() < 1e-12 {
            return None;
        }
        let along_apex = -intercept / slope;
        apex = linalg::add(base, linalg::scale(axis, along_apex));
        let mean_along = sx / n;
        final_axis = if mean_along > along_apex { axis } else { linalg::scale(axis, -1.0) };
        half_angle = slope.abs().atan();
        // Refine transverse center by Gauss-Newton on residual r_i - along_i * tan(half_angle)
        let k = half_angle.tan();
        let mut h = [[0.0f64; 2]; 2];
        let mut g = [0.0f64; 2];
        for p in pts {
            let d = linalg::sub(*p, apex);
            let along = linalg::dot(d, final_axis);
            let pu = linalg::dot(d, u);
            let pv = linalg::dot(d, v);
            let r = pu.hypot(pv).max(1e-12);
            let err = r - along * k;
            let j0 = -pu / r;
            let j1 = -pv / r;
            h[0][0] += j0 * j0;
            h[0][1] += j0 * j1;
            h[1][0] += j1 * j0;
            h[1][1] += j1 * j1;
            g[0] += j0 * err;
            g[1] += j1 * err;
        }
        let det = h[0][0] * h[1][1] - h[0][1] * h[1][0];
        if det.abs() > 1e-12 {
            let du = -(h[1][1] * g[0] - h[0][1] * g[1]) / det;
            let dv = -(h[0][0] * g[1] - h[1][0] * g[0]) / det;
            c2[0] += du;
            c2[1] += dv;
            base = linalg::add(base, linalg::add(linalg::scale(u, du), linalg::scale(v, dv)));
        }
    }
    let mut se = 0.0;
    let tan_a = half_angle.tan();
    for p in pts {
        let d = linalg::sub(*p, apex);
        let along = linalg::dot(d, final_axis);
        let radial = linalg::norm(linalg::sub(d, linalg::scale(final_axis, along)));
        let e = radial - along * tan_a;
        se += e * e;
    }
    Some(Cone { apex, axis: final_axis, half_angle, rmse: (se / pts.len() as f64).sqrt() })
}

/// Cone fit: evaluates all three covariance eigenvectors as candidate axes and
/// refines the axis offset, apex, and half-angle. Needs at least 6 points.
pub fn cone(pts: &[V3]) -> Option<Cone> {
    if pts.len() < 6 {
        return None;
    }
    let c = centroid(pts);
    let (_vals, vecs) = linalg::sym3_eigen(&covariance(pts, c));
    let mut best: Option<Cone> = None;
    for col in [2usize, 1, 0] {
        let axis = linalg::normalize([vecs[0][col], vecs[1][col], vecs[2][col]]);
        if let Some(cand) = cone_for_axis(pts, c, axis) {
            if best.as_ref().is_none_or(|b| cand.rmse < b.rmse) {
                best = Some(cand);
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plane_fit_recovers_normal() {
        let mut pts = Vec::new();
        for i in 0..10 {
            for j in 0..10 {
                pts.push([i as f64, j as f64, 2.0 * i as f64 - 3.0 * j as f64 + 5.0]);
            }
        }
        let p = plane(&pts).unwrap();
        let want = linalg::normalize([-2.0, 3.0, 1.0]);
        let align = linalg::dot(p.normal, want).abs();
        assert!(align > 0.999, "normal {:?} want {:?}", p.normal, want);
        assert!(p.rmse < 1e-6);
    }

    #[test]
    fn sphere_fit_recovers_center_radius() {
        let mut pts = Vec::new();
        let c = [1.0, -2.0, 3.0];
        let r = 5.0;
        for i in 0..20 {
            let a = i as f64 * 0.7;
            let b = i as f64 * 0.31;
            let dir = [a.cos() * b.sin(), a.sin() * b.sin(), b.cos()];
            pts.push(linalg::add(c, linalg::scale(dir, r)));
        }
        let s = sphere(&pts).unwrap();
        assert!(linalg::norm(linalg::sub(s.center, c)) < 1e-6);
        assert!((s.radius - r).abs() < 1e-6);
        assert!(s.rmse < 1e-6);
    }

    #[test]
    fn cylinder_fit_recovers_axis_radius() {
        let mut pts = Vec::new();
        let r = 3.0;
        for i in 0..24 {
            let a = i as f64 * 0.5;
            for h in 0..6 {
                let z = h as f64 * 2.0;
                pts.push([r * a.cos(), r * a.sin(), z]);
            }
        }
        let c = cylinder(&pts).unwrap();
        let align = linalg::dot(c.axis, [0.0, 0.0, 1.0]).abs();
        assert!(align > 0.999, "axis {:?}", c.axis);
        assert!((c.radius - r).abs() < 1e-3, "radius {}", c.radius);
        assert!(c.rmse < 1e-3);
    }

    #[test]
    fn cone_fit_recovers_half_angle() {
        let mut pts = Vec::new();
        let slope = 0.5f64;
        for i in 0..24 {
            let a = i as f64 * std::f64::consts::PI / 12.0;
            for h in 1..7 {
                let z = h as f64;
                let r = slope * z;
                pts.push([r * a.cos(), r * a.sin(), z]);
            }
        }
        let c = cone(&pts).unwrap();
        let align = linalg::dot(c.axis, [0.0, 0.0, 1.0]).abs();
        assert!(align > 0.99, "axis {:?}", c.axis);
        assert!((c.half_angle - slope.atan()).abs() < 1e-3, "angle {}", c.half_angle);
        assert!(c.rmse < 1e-3);
    }

    #[test]
    fn too_few_points_is_none() {
        assert!(plane(&[[0.0; 3]]).is_none());
        assert!(sphere(&[[0.0; 3]; 3]).is_none());
        assert!(cylinder(&[[0.0; 3]; 5]).is_none());
        assert!(cone(&[[0.0; 3]; 5]).is_none());
    }
}

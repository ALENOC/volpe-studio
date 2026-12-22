//! Small hand-rolled linear algebra in f64: vectors, 3x3/4x4 matrices, symmetric
//! eigen decomposition, linear solve, quaternions and Rodrigues rotation vectors.

/// Three-component vector.
pub type V3 = [f64; 3];
/// Row-major 3x3 matrix.
pub type Mat3 = [[f64; 3]; 3];
/// Row-major 4x4 matrix.
pub type Mat4 = [[f64; 4]; 4];
/// Unit quaternion `[w, x, y, z]`.
pub type Quat = [f64; 4];

/// Vector sum.
pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

/// Vector difference `a - b`.
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// Vector scaled by `s`.
pub fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

/// Dot product.
pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Cross product.
pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// Squared euclidean norm.
pub fn norm2(a: V3) -> f64 {
    dot(a, a)
}

/// Euclidean norm.
pub fn norm(a: V3) -> f64 {
    norm2(a).sqrt()
}

/// Unit vector; returns the zero vector unchanged when its norm is below `1e-12`.
pub fn normalize(a: V3) -> V3 {
    let n = norm(a);
    if n < 1e-12 {
        [0.0; 3]
    } else {
        scale(a, 1.0 / n)
    }
}

/// Euclidean distance.
pub fn dist(a: V3, b: V3) -> f64 {
    norm(sub(a, b))
}

/// 3x3 identity.
pub fn mat3_identity() -> Mat3 {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

/// 4x4 identity.
pub fn mat4_identity() -> Mat4 {
    let mut m = [[0.0; 4]; 4];
    for i in 0..4 {
        m[i][i] = 1.0;
    }
    m
}

/// Matrix product `a * b` (3x3).
pub fn mat3_mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut r = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    r
}

/// Matrix-vector product `a * v` (3x3).
pub fn mat3_vec(a: &Mat3, v: V3) -> V3 {
    [
        a[0][0] * v[0] + a[0][1] * v[1] + a[0][2] * v[2],
        a[1][0] * v[0] + a[1][1] * v[1] + a[1][2] * v[2],
        a[2][0] * v[0] + a[2][1] * v[1] + a[2][2] * v[2],
    ]
}

/// Transpose (3x3).
pub fn mat3_transpose(a: &Mat3) -> Mat3 {
    let mut r = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] = a[j][i];
        }
    }
    r
}

/// Determinant (3x3).
pub fn mat3_det(a: &Mat3) -> f64 {
    a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
}

/// Inverse (3x3); `None` when singular.
pub fn mat3_inverse(a: &Mat3) -> Option<Mat3> {
    let det = mat3_det(a);
    if det.abs() < 1e-18 {
        return None;
    }
    let inv = 1.0 / det;
    let mut r = [[0.0; 3]; 3];
    r[0][0] = (a[1][1] * a[2][2] - a[1][2] * a[2][1]) * inv;
    r[0][1] = (a[0][2] * a[2][1] - a[0][1] * a[2][2]) * inv;
    r[0][2] = (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * inv;
    r[1][0] = (a[1][2] * a[2][0] - a[1][0] * a[2][2]) * inv;
    r[1][1] = (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * inv;
    r[1][2] = (a[0][2] * a[1][0] - a[0][0] * a[1][2]) * inv;
    r[2][0] = (a[1][0] * a[2][1] - a[1][1] * a[2][0]) * inv;
    r[2][1] = (a[0][1] * a[2][0] - a[0][0] * a[2][1]) * inv;
    r[2][2] = (a[0][0] * a[1][1] - a[0][1] * a[1][0]) * inv;
    Some(r)
}

/// Projects a near-rotation 3x3 matrix back onto SO(3). Uses one smooth polar
/// Newton-Schulz iteration when close to identity/orthogonal, and falls back
/// to quaternion projection otherwise.
pub fn mat3_orthonormalize(m: &Mat3) -> Mat3 {
    let mt = mat3_transpose(m);
    let mtm = mat3_mul(&mt, m);
    let mut err = 0.0f64;
    let mut corr = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let target = if i == j { 1.0 } else { 0.0 };
            let diff = (mtm[i][j] - target).abs();
            if diff.is_nan() {
                err = f64::NAN;
            } else if diff > err {
                err = diff;
            }
            corr[i][j] = (if i == j { 3.0 } else { 0.0 }) - mtm[i][j];
        }
    }
    if err.is_finite() && err < 0.25 && mat3_det(m) > 0.0 {
        let mut out = mat3_mul(m, &corr);
        for row in &mut out {
            for v in row {
                *v *= 0.5;
            }
        }
        out
    } else {
        quat_to_mat3(mat3_to_quat(m))
    }
}

/// Matrix product `a * b` (4x4).
pub fn mat4_mul(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut r = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            let mut s = 0.0;
            for k in 0..4 {
                s += a[i][k] * b[k][j];
            }
            r[i][j] = s;
        }
    }
    r
}

/// Transforms a point by a 4x4 matrix (assumes last row `[0,0,0,1]`).
pub fn mat4_point(m: &Mat4, p: V3) -> V3 {
    [
        m[0][0] * p[0] + m[0][1] * p[1] + m[0][2] * p[2] + m[0][3],
        m[1][0] * p[0] + m[1][1] * p[1] + m[1][2] * p[2] + m[1][3],
        m[2][0] * p[0] + m[2][1] * p[1] + m[2][2] * p[2] + m[2][3],
    ]
}

/// Builds a 4x4 rigid transform from a 3x3 rotation and a translation.
pub fn mat4_from_rt(r: &Mat3, t: V3) -> Mat4 {
    let mut m = mat4_identity();
    for i in 0..3 {
        for j in 0..3 {
            m[i][j] = r[i][j];
        }
        m[i][3] = t[i];
    }
    m
}

/// Solves `a * x = b` (3x3) by Gaussian elimination with partial pivoting.
/// `None` when singular.
pub fn solve3(a: &Mat3, b: V3) -> Option<V3> {
    let mut m = *a;
    let mut y = b;
    for col in 0..3 {
        let mut piv = col;
        for row in (col + 1)..3 {
            if m[row][col].abs() > m[piv][col].abs() {
                piv = row;
            }
        }
        if m[piv][col].abs() < 1e-18 {
            return None;
        }
        m.swap(col, piv);
        y.swap(col, piv);
        let d = m[col][col];
        for row in (col + 1)..3 {
            let f = m[row][col] / d;
            for k in col..3 {
                m[row][k] -= f * m[col][k];
            }
            y[row] -= f * y[col];
        }
    }
    let mut x = [0.0; 3];
    for row in (0..3).rev() {
        let mut s = y[row];
        for k in (row + 1)..3 {
            s -= m[row][k] * x[k];
        }
        x[row] = s / m[row][row];
    }
    Some(x)
}

/// Eigen decomposition of a symmetric 3x3 matrix by cyclic Jacobi rotations.
/// Returns eigenvalues in ascending order and a matrix whose columns are the
/// matching unit eigenvectors, so `a = v * diag(values) * v^T`.
pub fn sym3_eigen(a: &Mat3) -> ([f64; 3], Mat3) {
    let mut m = *a;
    let mut v = mat3_identity();
    for _ in 0..64 {
        let mut p = 0;
        let mut q = 1;
        let mut max = m[0][1].abs();
        if m[0][2].abs() > max {
            max = m[0][2].abs();
            p = 0;
            q = 2;
        }
        if m[1][2].abs() > max {
            max = m[1][2].abs();
            p = 1;
            q = 2;
        }
        if max < 1e-20 {
            break;
        }
        let apq = m[p][q];
        let theta = (m[q][q] - m[p][p]) / (2.0 * apq);
        let sign = if theta >= 0.0 { 1.0 } else { -1.0 };
        let t = sign / (theta.abs() + (theta * theta + 1.0).sqrt());
        let c = 1.0 / (t * t + 1.0).sqrt();
        let s = t * c;
        m[p][p] -= t * apq;
        m[q][q] += t * apq;
        m[p][q] = 0.0;
        m[q][p] = 0.0;
        for k in 0..3 {
            if k != p && k != q {
                let mkp = m[k][p];
                let mkq = m[k][q];
                m[k][p] = c * mkp - s * mkq;
                m[p][k] = m[k][p];
                m[k][q] = s * mkp + c * mkq;
                m[q][k] = m[k][q];
            }
            let vkp = v[k][p];
            let vkq = v[k][q];
            v[k][p] = c * vkp - s * vkq;
            v[k][q] = s * vkp + c * vkq;
        }
    }
    let mut order = [0usize, 1, 2];
    order.sort_by(|&i, &j| m[i][i].partial_cmp(&m[j][j]).unwrap_or(std::cmp::Ordering::Equal));
    let values = [m[order[0]][order[0]], m[order[1]][order[1]], m[order[2]][order[2]]];
    let mut vectors = [[0.0; 3]; 3];
    for col in 0..3 {
        for row in 0..3 {
            vectors[row][col] = v[row][order[col]];
        }
    }
    (values, vectors)
}

/// Eigen decomposition of a symmetric 4x4 matrix by cyclic Jacobi rotations.
/// Returns eigenvalues in ascending order and a matrix whose columns are the
/// matching unit eigenvectors, so `a = v * diag(values) * v^T`.
pub fn sym4_eigen(a: &Mat4) -> ([f64; 4], Mat4) {
    let mut m = *a;
    let mut v = [[0.0; 4]; 4];
    for i in 0..4 {
        v[i][i] = 1.0;
    }
    for _ in 0..100 {
        let mut p = 0;
        let mut q = 1;
        let mut max = m[0][1].abs();
        for i in 0..4 {
            for j in (i + 1)..4 {
                if m[i][j].abs() > max {
                    max = m[i][j].abs();
                    p = i;
                    q = j;
                }
            }
        }
        if max < 1e-20 {
            break;
        }
        let apq = m[p][q];
        let theta = (m[q][q] - m[p][p]) / (2.0 * apq);
        let sign = if theta >= 0.0 { 1.0 } else { -1.0 };
        let t = sign / (theta.abs() + (theta * theta + 1.0).sqrt());
        let c = 1.0 / (t * t + 1.0).sqrt();
        let s = t * c;
        m[p][p] -= t * apq;
        m[q][q] += t * apq;
        m[p][q] = 0.0;
        m[q][p] = 0.0;
        for k in 0..4 {
            if k != p && k != q {
                let mkp = m[k][p];
                let mkq = m[k][q];
                m[k][p] = c * mkp - s * mkq;
                m[p][k] = m[k][p];
                m[k][q] = s * mkp + c * mkq;
                m[q][k] = m[k][q];
            }
            let vkp = v[k][p];
            let vkq = v[k][q];
            v[k][p] = c * vkp - s * vkq;
            v[k][q] = s * vkp + c * vkq;
        }
    }
    let mut order = [0usize, 1, 2, 3];
    order.sort_by(|&i, &j| m[i][i].partial_cmp(&m[j][j]).unwrap_or(std::cmp::Ordering::Equal));
    let values = [m[order[0]][order[0]], m[order[1]][order[1]], m[order[2]][order[2]], m[order[3]][order[3]]];
    let mut vectors = [[0.0; 4]; 4];
    for col in 0..4 {
        for row in 0..4 {
            vectors[row][col] = v[row][order[col]];
        }
    }
    (values, vectors)
}

/// Accumulates the 6x6 normal equations of a linearized point-to-plane step.
/// The unknown is `[rotation(3), translation(3)]`; each correspondence adds a
/// row `J = [cross(ps, n), n]` with residual `r = dot(ps - q, n)`, building
/// `A = sum J^T J`, `b = -sum J^T r` and the squared-error total.
#[derive(Debug, Clone, Copy)]
pub struct IcpSystem {
    a: [[f64; 6]; 6],
    b: [f64; 6],
    err: f64,
    count: usize,
}

impl IcpSystem {
    /// Empty accumulator.
    pub fn new() -> Self {
        IcpSystem { a: [[0.0; 6]; 6], b: [0.0; 6], err: 0.0, count: 0 }
    }

    /// Adds one correspondence: transformed source `ps`, target `q`, normal `n`.
    pub fn add(&mut self, ps: V3, q: V3, n: V3) {
        self.add_weighted(ps, q, n, 1.0);
    }

    /// Adds one weighted point-to-plane correspondence.
    pub fn add_weighted(&mut self, ps: V3, q: V3, n: V3, weight: f64) {
        if !(weight.is_finite() && weight > 0.0) {
            return;
        }
        let d = sub(ps, q);
        let r = dot(d, n);
        let c = cross(ps, n);
        let row = [c[0], c[1], c[2], n[0], n[1], n[2]];
        for i in 0..6 {
            self.b[i] += weight * row[i] * -r;
            for j in 0..6 {
                self.a[i][j] += weight * row[i] * row[j];
            }
        }
        self.err += weight * r * r;
        self.count += 1;
    }

    /// Adds an isotropic point-to-point stabilizer term without incrementing `count`.
    pub fn add_point_to_point(&mut self, ps: V3, q: V3, weight: f64) {
        if !(weight.is_finite() && weight > 0.0) {
            return;
        }
        let d = sub(ps, q);
        for axis in 0..3 {
            let mut n = [0.0; 3];
            n[axis] = 1.0;
            let c = cross(ps, n);
            let row = [c[0], c[1], c[2], n[0], n[1], n[2]];
            let r = d[axis];
            for i in 0..6 {
                self.b[i] += weight * row[i] * -r;
                for j in 0..6 {
                    self.a[i][j] += weight * row[i] * row[j];
                }
            }
            self.err += weight * r * r;
        }
    }

    /// The 6x6 normal matrix `A`.
    pub fn matrix(&self) -> &[[f64; 6]; 6] {
        &self.a
    }

    /// The right-hand side `b`.
    pub fn rhs(&self) -> &[f64; 6] {
        &self.b
    }

    /// Sum of squared point-to-plane residuals.
    pub fn error(&self) -> f64 {
        self.err
    }

    /// Number of correspondences accumulated.
    pub fn count(&self) -> usize {
        self.count
    }
}

impl Default for IcpSystem {
    fn default() -> Self {
        Self::new()
    }
}

/// Quaternion product `a * b`.
pub fn quat_mul(a: Quat, b: Quat) -> Quat {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

/// Normalizes a quaternion; returns identity for a near-zero input.
pub fn quat_normalize(q: Quat) -> Quat {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if n < 1e-12 {
        [1.0, 0.0, 0.0, 0.0]
    } else {
        [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
    }
}

/// Quaternion from an axis (need not be unit) and an angle in radians.
pub fn quat_from_axis_angle(axis: V3, angle: f64) -> Quat {
    let a = normalize(axis);
    let h = angle * 0.5;
    let s = h.sin();
    [h.cos(), a[0] * s, a[1] * s, a[2] * s]
}

/// Rotation matrix from a unit quaternion.
pub fn quat_to_mat3(q: Quat) -> Mat3 {
    let [w, x, y, z] = quat_normalize(q);
    [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ]
}

/// Unit quaternion from a rotation matrix (Shepperd's method).
pub fn mat3_to_quat(m: &Mat3) -> Quat {
    let trace = m[0][0] + m[1][1] + m[2][2];
    let q = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s]
    } else if m[0][0] > m[1][1] && m[0][0] > m[2][2] {
        let s = (1.0 + m[0][0] - m[1][1] - m[2][2]).sqrt() * 2.0;
        [(m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s]
    } else if m[1][1] > m[2][2] {
        let s = (1.0 + m[1][1] - m[0][0] - m[2][2]).sqrt() * 2.0;
        [(m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s]
    } else {
        let s = (1.0 + m[2][2] - m[0][0] - m[1][1]).sqrt() * 2.0;
        [(m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s]
    };
    quat_normalize(q)
}

/// Rotation matrix from a Rodrigues vector (axis * angle in radians).
pub fn rodrigues_to_mat3(r: V3) -> Mat3 {
    let angle = norm(r);
    if angle < 1e-12 {
        return mat3_identity();
    }
    quat_to_mat3(quat_from_axis_angle(r, angle))
}

/// Rodrigues vector (axis * angle) from a rotation matrix, with angle in `[0, pi]`.
pub fn mat3_to_rodrigues(m: &Mat3) -> V3 {
    let mut q = mat3_to_quat(m);
    if q[0] < 0.0 {
        q = [-q[0], -q[1], -q[2], -q[3]];
    }
    let w = q[0].clamp(-1.0, 1.0);
    let angle = 2.0 * w.acos();
    let s = (1.0 - w * w).sqrt();
    if s < 1e-9 {
        // For near-0 or near-pi rotations: check if trace is near -1 (angle ~ pi)
        if angle > 1.0 {
            let v = [q[1], q[2], q[3]];
            let vn = norm(v);
            if vn > 1e-12 {
                return scale(v, angle / vn);
            }
        }
        [0.0; 3]
    } else {
        scale([q[1], q[2], q[3]], angle / s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    #[test]
    fn vector_ops() {
        assert_eq!(add([1.0, 2.0, 3.0], [4.0, 5.0, 6.0]), [5.0, 7.0, 9.0]);
        assert_eq!(cross([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]), [0.0, 0.0, 1.0]);
        assert!(close(dot([1.0, 2.0, 3.0], [4.0, 5.0, 6.0]), 32.0, 1e-12));
        assert!(close(norm([3.0, 4.0, 0.0]), 5.0, 1e-12));
        let u = normalize([0.0, 0.0, 7.0]);
        assert!(close(norm(u), 1.0, 1e-12));
        assert_eq!(normalize([0.0, 0.0, 0.0]), [0.0; 3]);
    }

    #[test]
    fn sym4_eigen_diagonal_and_reconstruct() {
        let a = [[2.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, 5.0, 0.0], [0.0, 0.0, 0.0, 3.0]];
        let (vals, vecs) = sym4_eigen(&a);
        assert!(close(vals[0], -1.0, 1e-9));
        assert!(close(vals[1], 2.0, 1e-9));
        assert!(close(vals[2], 3.0, 1e-9));
        assert!(close(vals[3], 5.0, 1e-9));
        // a = v * diag(vals) * v^T
        for i in 0..4 {
            for j in 0..4 {
                let mut s = 0.0;
                for k in 0..4 {
                    s += vecs[i][k] * vals[k] * vecs[j][k];
                }
                assert!(close(s, a[i][j], 1e-9), "reconstruct {i},{j}: {s} vs {}", a[i][j]);
            }
        }
    }

    #[test]
    fn sym4_eigen_coupled() {
        let a = [[4.0, 1.0, 0.0, 0.0], [1.0, 3.0, 0.0, 0.0], [0.0, 0.0, 2.0, 0.5], [0.0, 0.0, 0.5, 1.0]];
        let (vals, vecs) = sym4_eigen(&a);
        for k in 0..4 {
            // each column is a unit eigenvector: a * v = lambda * v
            let v = [vecs[0][k], vecs[1][k], vecs[2][k], vecs[3][k]];
            let vn = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2] + v[3] * v[3]).sqrt();
            assert!(close(vn, 1.0, 1e-9));
            for i in 0..4 {
                let mut av = 0.0;
                for j in 0..4 {
                    av += a[i][j] * v[j];
                }
                assert!(close(av, vals[k] * v[i], 1e-8), "eigen {k} row {i}");
            }
        }
        assert!(vals[0] <= vals[1] && vals[1] <= vals[2] && vals[2] <= vals[3]);
    }

    #[test]
    fn icp_system_matches_hand_computed() {
        let ps = [1.0, 2.0, 3.0];
        let q = [1.0, 2.0, 2.0];
        let n = [0.0, 0.0, 1.0];
        let mut sys = IcpSystem::new();
        sys.add(ps, q, n);
        // r = dot(ps-q, n) = 1; J = [cross(ps,n), n] = [2,-1,0, 0,0,1]
        let row = [2.0, -1.0, 0.0, 0.0, 0.0, 1.0];
        let a = sys.matrix();
        let b = sys.rhs();
        for i in 0..6 {
            assert!(close(b[i], -row[i], 1e-12), "b {i}");
            for j in 0..6 {
                assert!(close(a[i][j], row[i] * row[j], 1e-12), "a {i},{j}");
            }
        }
        assert!(close(sys.error(), 1.0, 1e-12));
        assert_eq!(sys.count(), 1);
    }

    #[test]
    fn icp_system_accumulates() {
        let mut sys = IcpSystem::new();
        sys.add([0.0, 0.0, 1.0], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
        sys.add([0.0, 0.0, 2.0], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
        assert_eq!(sys.count(), 2);
        assert!(close(sys.error(), 1.0 + 4.0, 1e-12));
        // translation-z block sums n_z^2 = 2; rhs z = -(1+2) = -3
        assert!(close(sys.matrix()[5][5], 2.0, 1e-12));
        assert!(close(sys.rhs()[5], -3.0, 1e-12));

        let mut weighted = IcpSystem::new();
        weighted.add_weighted([1.0, 2.0, 3.0], [1.0, 2.0, 2.0], [0.0, 0.0, 1.0], 0.5);
        let mut base = IcpSystem::new();
        base.add([1.0, 2.0, 3.0], [1.0, 2.0, 2.0], [0.0, 0.0, 1.0]);
        for i in 0..6 {
            assert!(close(weighted.rhs()[i], 0.5 * base.rhs()[i], 1e-12));
            for j in 0..6 {
                assert!(close(weighted.matrix()[i][j], 0.5 * base.matrix()[i][j], 1e-12));
            }
        }
        assert!(close(weighted.error(), 0.5 * base.error(), 1e-12));
    }

    #[test]
    fn mat3_inverse_and_solve() {
        let a = [[2.0, 1.0, 0.0], [1.0, 3.0, 1.0], [0.0, 1.0, 2.0]];
        let inv = mat3_inverse(&a).unwrap();
        let prod = mat3_mul(&a, &inv);
        for i in 0..3 {
            for j in 0..3 {
                assert!(close(prod[i][j], if i == j { 1.0 } else { 0.0 }, 1e-9));
            }
        }
        let b = [1.0, 2.0, 3.0];
        let x = solve3(&a, b).unwrap();
        let ax = mat3_vec(&a, x);
        for i in 0..3 {
            assert!(close(ax[i], b[i], 1e-9));
        }
        assert!(solve3(&[[0.0; 3]; 3], [1.0, 0.0, 0.0]).is_none());
    }

    #[test]
    fn eigen_reconstructs() {
        let cases = [
            mat3_identity(),
            [[1.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 3.0]],
            [[2.0, 1.0, 0.0], [1.0, 2.0, 0.0], [0.0, 0.0, 3.0]],
            [[4.0, 1.0, 2.0], [1.0, 3.0, 0.5], [2.0, 0.5, 5.0]],
        ];
        for a in cases {
            let (vals, vecs) = sym3_eigen(&a);
            assert!(vals[0] <= vals[1] && vals[1] <= vals[2]);
            // a = v * diag(vals) * v^T
            let mut recon = [[0.0; 3]; 3];
            for i in 0..3 {
                for j in 0..3 {
                    let mut s = 0.0;
                    for k in 0..3 {
                        s += vecs[i][k] * vals[k] * vecs[j][k];
                    }
                    recon[i][j] = s;
                }
            }
            for i in 0..3 {
                for j in 0..3 {
                    assert!(close(recon[i][j], a[i][j], 1e-8), "eigen reconstruct {i},{j}");
                }
            }
            // eigenvectors orthonormal
            let vt = mat3_transpose(&vecs);
            let orth = mat3_mul(&vt, &vecs);
            for i in 0..3 {
                for j in 0..3 {
                    assert!(close(orth[i][j], if i == j { 1.0 } else { 0.0 }, 1e-8));
                }
            }
        }
        let (vals, _) = sym3_eigen(&[[2.0, 1.0, 0.0], [1.0, 2.0, 0.0], [0.0, 0.0, 3.0]]);
        assert!(close(vals[0], 1.0, 1e-9) && close(vals[1], 3.0, 1e-9) && close(vals[2], 3.0, 1e-9));
    }

    #[test]
    fn quaternion_roundtrip() {
        for axis in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 2.0, 3.0]] {
            for angle in [0.0, 0.3, 1.0, 2.5, -1.2] {
                let q = quat_from_axis_angle(axis, angle);
                let m = quat_to_mat3(q);
                let q2 = mat3_to_quat(&m);
                let m2 = quat_to_mat3(q2);
                for i in 0..3 {
                    for j in 0..3 {
                        assert!(close(m[i][j], m2[i][j], 1e-9));
                    }
                }
                let r = mat3_to_rodrigues(&m);
                let m3 = rodrigues_to_mat3(r);
                for i in 0..3 {
                    for j in 0..3 {
                        assert!(close(m[i][j], m3[i][j], 1e-8));
                    }
                }
            }
        }
    }

    #[test]
    fn mat4_rigid() {
        let r = quat_to_mat3(quat_from_axis_angle([0.0, 0.0, 1.0], 0.7));
        let t = [1.0, 2.0, 3.0];
        let m = mat4_from_rt(&r, t);
        let p = mat4_point(&m, [1.0, 0.0, 0.0]);
        let expect = add(mat3_vec(&r, [1.0, 0.0, 0.0]), t);
        for i in 0..3 {
            assert!(close(p[i], expect[i], 1e-12));
        }
        let id = mat4_mul(&m, &mat4_from_rt(&mat3_transpose(&r), scale(mat3_vec(&mat3_transpose(&r), t), -1.0)));
        for i in 0..4 {
            for j in 0..4 {
                assert!(close(id[i][j], if i == j { 1.0 } else { 0.0 }, 1e-9));
            }
        }
    }
}

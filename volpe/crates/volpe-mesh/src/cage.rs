//! Cage-based mesh deformation with mean value coordinates.
//!
//! A closed triangular control cage surrounds the model; each model point gets
//! mean value weights over the cage vertices (Floater / Ju construction for
//! closed triangular meshes). The deformation blends the cage vertex
//! displacements and adds them to the rest point, so rigid cage translations
//! and the rest pose are reproduced exactly. Hand-rolled on `volpe-geom`; no
//! external dependencies.

use volpe_geom::linalg::{self, V3};

/// A closed triangular control cage.
#[derive(Debug, Clone, Default)]
pub struct Cage {
    pub vertices: Vec<[f32; 3]>,
    pub faces: Vec<[u32; 3]>,
}

fn to_v3(p: [f32; 3]) -> V3 {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

/// Mean value weights of `p` over the cage vertices, normalized to sum to one.
/// Returns a unit weight on the nearest vertex when `p` coincides with one.
pub fn mean_value_weights(cage: &Cage, p: [f32; 3]) -> Vec<f64> {
    let nv = cage.vertices.len();
    let mut w = vec![0.0f64; nv];
    if nv == 0 {
        return w;
    }
    let pp = to_v3(p);
    let verts: Vec<V3> = cage.vertices.iter().map(|&v| to_v3(v)).collect();
    let mut d = vec![0.0f64; nv];
    let mut u = vec![[0.0f64; 3]; nv];
    for (i, &v) in verts.iter().enumerate() {
        let diff = linalg::sub(v, pp);
        let dist = linalg::norm(diff);
        if dist < 1e-9 {
            let mut unit = vec![0.0f64; nv];
            unit[i] = 1.0;
            return unit;
        }
        d[i] = dist;
        u[i] = [diff[0] / dist, diff[1] / dist, diff[2] / dist];
    }
    for f in &cage.faces {
        let idx = [f[0] as usize, f[1] as usize, f[2] as usize];
        if idx[0] >= nv || idx[1] >= nv || idx[2] >= nv {
            continue;
        }
        let uv = [u[idx[0]], u[idx[1]], u[idx[2]]];
        let dv = [d[idx[0]], d[idx[1]], d[idx[2]]];
        let mut theta = [0.0f64; 3];
        for i in 0..3 {
            let j = (i + 1) % 3;
            let k = (i + 2) % 3;
            let chord = linalg::norm(linalg::sub(uv[j], uv[k]));
            theta[i] = 2.0 * (chord * 0.5).clamp(-1.0, 1.0).asin();
        }
        let h = 0.5 * (theta[0] + theta[1] + theta[2]);
        if std::f64::consts::PI - h < 1e-7 {
            // Point lies inside this triangle: exact 2D barycentric weights on the face.
            let mut bary = [0.0f64; 3];
            let mut bsum = 0.0f64;
            for i in 0..3 {
                let j = (i + 1) % 3;
                let k = (i + 2) % 3;
                bary[i] = theta[i].sin() * dv[j] * dv[k];
                bsum += bary[i];
            }
            if bsum.abs() > 1e-12 {
                let mut exact = vec![0.0f64; nv];
                for i in 0..3 {
                    exact[idx[i]] = bary[i] / bsum;
                }
                return exact;
            }
            continue;
        }
        let sin_h = h.sin();
        let sin_t = [theta[0].sin(), theta[1].sin(), theta[2].sin()];
        if sin_t[0].abs() < 1e-12 || sin_t[1].abs() < 1e-12 || sin_t[2].abs() < 1e-12 {
            continue;
        }
        let det = linalg::dot(uv[0], linalg::cross(uv[1], uv[2]));
        let det_sign = if det >= 0.0 { 1.0 } else { -1.0 };
        let mut c = [0.0f64; 3];
        let mut s = [0.0f64; 3];
        let mut coplanar_out = false;
        for i in 0..3 {
            let j = (i + 1) % 3;
            let k = (i + 2) % 3;
            c[i] = ((2.0 * sin_h * (h - theta[i]).sin()) / (sin_t[j] * sin_t[k]) - 1.0).clamp(-1.0, 1.0);
            s[i] = det_sign * (1.0 - c[i] * c[i]).max(0.0).sqrt();
            if s[i].abs() <= 1e-9 {
                coplanar_out = true;
                break;
            }
        }
        if coplanar_out {
            continue;
        }
        for i in 0..3 {
            let j = (i + 1) % 3;
            let k = (i + 2) % 3;
            let num = theta[i] - c[j] * theta[k] - c[k] * theta[j];
            let denom = 2.0 * dv[i] * sin_t[j] * s[k];
            if denom.abs() > 1e-15 {
                w[idx[i]] += num / denom;
            }
        }
    }
    let sum: f64 = w.iter().sum();
    if sum.abs() > 1e-12 {
        for x in &mut w {
            *x /= sum;
        }
    }
    w
}

/// Deforms `points` (given in the rest pose of `cage`) by blending the cage
/// vertex displacements `moved - cage` with the mean value weights and adding
/// them to each rest point. The two cages must share vertex count and topology.
pub fn deform(cage: &Cage, points: &[[f32; 3]], moved: &Cage) -> Vec<[f32; 3]> {
    assert_eq!(cage.vertices.len(), moved.vertices.len(), "cage vertex count mismatch");
    let disp: Vec<V3> = cage
        .vertices
        .iter()
        .zip(&moved.vertices)
        .map(|(&r, &m)| linalg::sub(to_v3(m), to_v3(r)))
        .collect();
    points
        .iter()
        .map(|&p| {
            let w = mean_value_weights(cage, p);
            let mut acc = to_v3(p);
            for (j, &wj) in w.iter().enumerate() {
                for a in 0..3 {
                    acc[a] += wj * disp[j][a];
                }
            }
            [acc[0] as f32, acc[1] as f32, acc[2] as f32]
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube_cage() -> Cage {
        Cage {
            vertices: vec![
                [-1.0, -1.0, -1.0],
                [1.0, -1.0, -1.0],
                [1.0, 1.0, -1.0],
                [-1.0, 1.0, -1.0],
                [-1.0, -1.0, 1.0],
                [1.0, -1.0, 1.0],
                [1.0, 1.0, 1.0],
                [-1.0, 1.0, 1.0],
            ],
            faces: vec![
                [0, 3, 2],
                [0, 2, 1],
                [4, 5, 6],
                [4, 6, 7],
                [0, 1, 5],
                [0, 5, 4],
                [2, 3, 7],
                [2, 7, 6],
                [0, 4, 7],
                [0, 7, 3],
                [1, 2, 6],
                [1, 6, 5],
            ],
        }
    }

    #[test]
    fn partition_of_unity_inside() {
        let cage = cube_cage();
        for p in [[0.0, 0.0, 0.0], [0.5, -0.3, 0.2], [-0.7, 0.6, 0.4]] {
            let w = mean_value_weights(&cage, p);
            let sum: f64 = w.iter().sum();
            assert!((sum - 1.0).abs() < 1e-9, "sum {sum}");
            assert!(w.iter().all(|&x| x >= -1e-9), "negative weight inside");
        }
    }

    #[test]
    fn deformation_interpolates_cage_vertices() {
        let cage = cube_cage();
        let mut moved = cage.clone();
        moved.vertices[6] = [2.0, 3.0, 4.0];
        moved.vertices[0] = [-3.0, -2.0, -4.0];
        let pts = [cage.vertices[6], cage.vertices[0]];
        let out = deform(&cage, &pts, &moved);
        for a in 0..3 {
            assert!((f64::from(out[0][a]) - f64::from(moved.vertices[6][a])).abs() < 1e-5);
            assert!((f64::from(out[1][a]) - f64::from(moved.vertices[0][a])).abs() < 1e-5);
        }
    }

    #[test]
    fn translation_is_reproduced() {
        let cage = cube_cage();
        let mut moved = cage.clone();
        for v in &mut moved.vertices {
            v[0] += 2.0;
            v[1] -= 1.0;
            v[2] += 0.5;
        }
        let pts = [[0.0, 0.0, 0.0], [0.5, -0.3, 0.2], [-0.7, 0.6, 0.4]];
        let out = deform(&cage, &pts, &moved);
        for (p, q) in pts.iter().zip(&out) {
            assert!((f64::from(q[0]) - f64::from(p[0]) - 2.0).abs() < 1e-5);
            assert!((f64::from(q[1]) - f64::from(p[1]) + 1.0).abs() < 1e-5);
            assert!((f64::from(q[2]) - f64::from(p[2]) - 0.5).abs() < 1e-5);
        }
    }

    #[test]
    fn vertex_coincidence_is_interpolatory() {
        let cage = cube_cage();
        let w = mean_value_weights(&cage, cage.vertices[6]);
        assert!((w[6] - 1.0).abs() < 1e-9);
        assert!(w.iter().enumerate().all(|(i, &x)| i == 6 || x.abs() < 1e-9));
    }

    #[test]
    fn rest_pose_deform_is_identity() {
        let cage = cube_cage();
        let pts = [[0.0, 0.0, 0.0], [0.5, -0.3, 0.2]];
        let out = deform(&cage, &pts, &cage);
        for (p, q) in pts.iter().zip(&out) {
            for a in 0..3 {
                assert!((f64::from(p[a]) - f64::from(q[a])).abs() < 1e-5);
            }
        }
    }
}

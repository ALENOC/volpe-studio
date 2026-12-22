//! Approximate uniform mesh offset along vertex normals.
//!
//! Every vertex is displaced by a fixed distance along its (angle-weighted)
//! normal: positive grows the surface outward, negative shrinks it inward. This
//! is the cheap normal-direction approximation of a uniform offset, not an exact
//! Minkowski sum, so it can self-intersect on concave regions at large distances.

use crate::normals;
use volpe_io::Mesh;

/// Offsets every vertex by `distance` along its normal. Vertex normals are
/// computed first when absent or stale. Topology and attributes are preserved.
pub fn uniform_approximate(mesh: &Mesh, distance: f32) -> Mesh {
    let mut m = mesh.clone();
    let stale = match &m.normals {
        Some(n) => n.len() != m.positions.len(),
        None => true,
    };
    if stale {
        normals::compute(&mut m);
    }
    let norms = m.normals.clone().unwrap_or_default();
    for (i, p) in m.positions.iter_mut().enumerate() {
        let n = norms.get(i).copied().unwrap_or([0.0, 0.0, 0.0]);
        for k in 0..3 {
            p[k] += n[k] * distance;
        }
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::split;

    fn tetra() -> Mesh {
        Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        }
    }

    #[test]
    fn outward_grows_inward_shrinks() {
        let m = tetra();
        let v0 = split::volume(&m);
        let out = uniform_approximate(&m, 0.1);
        let ins = uniform_approximate(&m, -0.05);
        assert_eq!(out.faces, m.faces);
        assert!(split::volume(&out) > v0, "outward offset must grow volume");
        assert!(split::volume(&ins) < v0, "inward offset must shrink volume");
    }

    #[test]
    fn displacement_follows_normal() {
        let mut m = tetra();
        normals::compute(&mut m);
        let n = m.normals.clone().unwrap();
        let off = uniform_approximate(&m, 0.2);
        for i in 0..m.positions.len() {
            for k in 0..3 {
                let expect = m.positions[i][k] + n[i][k] * 0.2;
                assert!((off.positions[i][k] - expect).abs() < 1e-5);
            }
        }
    }

    #[test]
    fn zero_offset_is_identity() {
        let m = tetra();
        let off = uniform_approximate(&m, 0.0);
        assert_eq!(off.positions, m.positions);
    }
}

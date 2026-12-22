//! Per-face and angle-weighted per-vertex normals for triangle meshes.

use volpe_io::Mesh;

fn sub(a: [f32; 3], b: [f32; 3]) -> [f64; 3] {
    [
        f64::from(a[0]) - f64::from(b[0]),
        f64::from(a[1]) - f64::from(b[1]),
        f64::from(a[2]) - f64::from(b[2]),
    ]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

fn unit(a: [f64; 3]) -> [f64; 3] {
    let n = norm(a);
    if n < 1e-20 {
        [0.0; 3]
    } else {
        [a[0] / n, a[1] / n, a[2] / n]
    }
}

/// Unit normal of each face (zero for degenerate faces).
pub fn face_normals(mesh: &Mesh) -> Vec<[f32; 3]> {
    mesh.faces
        .iter()
        .map(|f| {
            let a = mesh.positions[f[0] as usize];
            let b = mesh.positions[f[1] as usize];
            let c = mesh.positions[f[2] as usize];
            let n = unit(cross(sub(b, a), sub(c, a)));
            [n[0] as f32, n[1] as f32, n[2] as f32]
        })
        .collect()
}

/// Angle-weighted vertex normals: each face contributes its unit normal scaled
/// by the interior angle at the corner, so the result is independent of how the
/// surface is tessellated. Isolated vertices get a zero normal.
pub fn angle_weighted(mesh: &Mesh) -> Vec<[f32; 3]> {
    let mut acc = vec![[0.0f64; 3]; mesh.positions.len()];
    for f in &mesh.faces {
        let p = [
            mesh.positions[f[0] as usize],
            mesh.positions[f[1] as usize],
            mesh.positions[f[2] as usize],
        ];
        let n = unit(cross(sub(p[1], p[0]), sub(p[2], p[0])));
        for k in 0..3 {
            let a = sub(p[(k + 1) % 3], p[k]);
            let b = sub(p[(k + 2) % 3], p[k]);
            let na = norm(a);
            let nb = norm(b);
            if na < 1e-20 || nb < 1e-20 {
                continue;
            }
            let cos = (dot(a, b) / (na * nb)).clamp(-1.0, 1.0);
            let angle = cos.acos();
            let v = &mut acc[f[k] as usize];
            v[0] += n[0] * angle;
            v[1] += n[1] * angle;
            v[2] += n[2] * angle;
        }
    }
    acc.iter()
        .map(|&v| {
            let u = unit(v);
            [u[0] as f32, u[1] as f32, u[2] as f32]
        })
        .collect()
}

/// Recomputes and stores angle-weighted vertex normals on the mesh.
pub fn compute(mesh: &mut Mesh) {
    mesh.normals = Some(angle_weighted(mesh));
}

#[cfg(test)]
mod tests {
    use super::*;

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
    fn face_normals_unit() {
        let m = tetra();
        let ns = face_normals(&m);
        assert_eq!(ns.len(), 4);
        for n in ns {
            let l = norm([f64::from(n[0]), f64::from(n[1]), f64::from(n[2])]);
            assert!((l - 1.0).abs() < 1e-5);
        }
    }

    #[test]
    fn flat_grid_normals_align() {
        // two triangles forming a square in the z=0 plane, wound CCW seen from +z
        let m = Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 1, 2], [0, 2, 3]],
        };
        let ns = angle_weighted(&m);
        for n in ns {
            assert!(n[2] > 0.99, "normal {n:?}");
            assert!(n[0].abs() < 1e-5 && n[1].abs() < 1e-5);
        }
    }

    #[test]
    fn compute_stores_normals() {
        let mut m = tetra();
        compute(&mut m);
        assert!(m.normals.is_some());
        assert_eq!(m.normals.as_ref().unwrap().len(), 4);
    }
}

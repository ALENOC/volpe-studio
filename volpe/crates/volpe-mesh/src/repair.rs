//! Mesh topology repair: weld coincident vertices, drop degenerate and duplicate
//! faces, remove unreferenced vertices, and test/restore edge manifoldness.

use std::collections::HashMap;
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

fn norm(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

/// Twice the area of a triangle (zero for degenerate triangles).
fn area2(positions: &[[f32; 3]], f: &[u32; 3]) -> f64 {
    let a = positions[f[0] as usize];
    let b = positions[f[1] as usize];
    let c = positions[f[2] as usize];
    norm(cross(sub(b, a), sub(c, a)))
}

/// Merges vertices closer than `tol` (grid hash), remaps faces and drops the
/// degenerate faces this creates. Returns the number of vertices removed.
pub fn weld(mesh: &mut Mesh, tol: f64) -> usize {
    if tol <= 0.0 || mesh.positions.is_empty() {
        return 0;
    }
    let inv = 1.0 / tol;
    let mut cell: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    let mut remap: Vec<usize> = Vec::with_capacity(mesh.positions.len());
    let mut kept: Vec<[f32; 3]> = Vec::new();
    let mut kept_n = Vec::new();
    let mut kept_c = Vec::new();
    let mut kept_uv = Vec::new();
    for (vi, p) in mesh.positions.iter().enumerate() {
        let key = (
            (f64::from(p[0]) * inv).floor() as i64,
            (f64::from(p[1]) * inv).floor() as i64,
            (f64::from(p[2]) * inv).floor() as i64,
        );
        // search the 27 neighbouring cells for an existing vertex within tol
        let mut found = None;
        'outer: for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let k = (key.0 + dx, key.1 + dy, key.2 + dz);
                    if let Some(indices) = cell.get(&k) {
                        for &idx in indices {
                            let q = kept[idx];
                            if norm(sub(*p, q)) <= tol {
                                found = Some(idx);
                                break 'outer;
                            }
                        }
                    }
                }
            }
        }
        match found {
            Some(idx) => remap.push(idx),
            None => {
                let idx = kept.len();
                kept.push(*p);
                if let Some(ns) = &mesh.normals {
                    kept_n.push(ns[vi]);
                }
                if let Some(cs) = &mesh.colors {
                    kept_c.push(cs[vi]);
                }
                if let Some(us) = &mesh.uvs {
                    kept_uv.push(us[vi]);
                }
                cell.entry(key).or_default().push(idx);
                remap.push(idx);
            }
        }
    }
    let removed = mesh.positions.len() - kept.len();
    mesh.positions = kept;
    for f in &mut mesh.faces {
        for v in f.iter_mut() {
            *v = remap[*v as usize] as u32;
        }
    }
    mesh.normals = mesh.normals.as_ref().map(|_| kept_n);
    mesh.colors = mesh.colors.as_ref().map(|_| kept_c);
    mesh.uvs = mesh.uvs.as_ref().map(|_| kept_uv);
    remove_degenerate(mesh);
    removed
}

/// Drops faces with a repeated index or zero area. Returns the number removed.
pub fn remove_degenerate(mesh: &mut Mesh) -> usize {
    let before = mesh.faces.len();
    let positions = &mesh.positions;
    mesh.faces.retain(|f| {
        f[0] != f[1] && f[1] != f[2] && f[0] != f[2] && area2(positions, f) > 1e-12
    });
    before - mesh.faces.len()
}

/// Drops faces whose three vertices match an earlier face (any winding).
/// Returns the number removed.
pub fn remove_duplicate_faces(mesh: &mut Mesh) -> usize {
    let mut seen: HashMap<[u32; 3], ()> = HashMap::new();
    let before = mesh.faces.len();
    mesh.faces.retain(|f| {
        let mut k = *f;
        k.sort_unstable();
        seen.insert(k, ()).is_none()
    });
    before - mesh.faces.len()
}

/// Removes vertices not referenced by any face and compacts the index space.
/// Returns the number of vertices removed.
pub fn remove_isolated_vertices(mesh: &mut Mesh) -> usize {
    let n = mesh.positions.len();
    let mut used = vec![false; n];
    for f in &mesh.faces {
        for &v in f {
            if (v as usize) < n {
                used[v as usize] = true;
            }
        }
    }
    let mut remap = vec![usize::MAX; n];
    let mut kept = Vec::new();
    let mut kept_n = Vec::new();
    let mut kept_c = Vec::new();
    let mut kept_uv = Vec::new();
    for i in 0..n {
        if used[i] {
            remap[i] = kept.len();
            kept.push(mesh.positions[i]);
            if let Some(ns) = &mesh.normals {
                kept_n.push(ns[i]);
            }
            if let Some(cs) = &mesh.colors {
                kept_c.push(cs[i]);
            }
            if let Some(us) = &mesh.uvs {
                kept_uv.push(us[i]);
            }
        }
    }
    let removed = n - kept.len();
    mesh.positions = kept;
    mesh.normals = if mesh.normals.is_some() { Some(kept_n) } else { None };
    mesh.colors = if mesh.colors.is_some() { Some(kept_c) } else { None };
    mesh.uvs = if mesh.uvs.is_some() { Some(kept_uv) } else { None };
    for f in &mut mesh.faces {
        for v in f.iter_mut() {
            *v = remap[*v as usize] as u32;
        }
    }
    removed
}

/// True when every undirected edge is used by at most two faces.
pub fn is_manifold(mesh: &Mesh) -> bool {
    let mut count: HashMap<(u32, u32), usize> = HashMap::new();
    for f in &mesh.faces {
        for k in 0..3 {
            let a = f[k];
            let b = f[(k + 1) % 3];
            let key = if a < b { (a, b) } else { (b, a) };
            *count.entry(key).or_insert(0) += 1;
        }
    }
    count.values().all(|&n| n <= 2)
}

/// Drops faces that would leave an edge used by more than two faces, keeping the
/// first two faces per edge. Returns the number of faces removed.
pub fn remove_non_manifold(mesh: &mut Mesh) -> usize {
    let mut count: HashMap<(u32, u32), usize> = HashMap::new();
    let before = mesh.faces.len();
    mesh.faces.retain(|f| {
        let keys = [0, 1, 2].map(|k| {
            let (a, b) = (f[k], f[(k + 1) % 3]);
            if a < b { (a, b) } else { (b, a) }
        });
        if keys.iter().any(|key| count.get(key).copied().unwrap_or(0) >= 2) {
            return false;
        }
        for key in keys {
            *count.entry(key).or_insert(0) += 1;
        }
        true
    });
    before - mesh.faces.len()
}

/// Full repair pass: weld, drop degenerate and duplicate faces, restore edge
/// manifoldness and remove isolated vertices. Returns total faces removed.
pub fn repair(mesh: &mut Mesh, tol: f64) -> usize {
    let f0 = mesh.faces.len();
    weld(mesh, tol);
    remove_degenerate(mesh);
    remove_duplicate_faces(mesh);
    remove_non_manifold(mesh);
    remove_isolated_vertices(mesh);
    f0 - mesh.faces.len()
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
    fn weld_merges_coincident() {
        let mut m = tetra();
        // duplicate vertex 0 at the same location, used by a new face
        m.positions.push([0.0, 0.0, 0.0]);
        m.faces.push([4, 1, 2]);
        let removed = weld(&mut m, 1e-4);
        assert_eq!(removed, 1);
        assert_eq!(m.positions.len(), 4);
        // the duplicate face collapses onto an existing one and is dropped
        assert!(m.faces.iter().all(|f| f[0] != f[1] && f[1] != f[2] && f[0] != f[2]));
    }

    #[test]
    fn degenerate_and_duplicate_removed() {
        let mut m = tetra();
        m.faces.push([0, 0, 1]); // repeated index
        m.faces.push([0, 1, 2]); // duplicate of [0,2,1]
        assert_eq!(remove_degenerate(&mut m), 1);
        assert_eq!(remove_duplicate_faces(&mut m), 1);
        assert_eq!(m.faces.len(), 4);
    }

    #[test]
    fn isolated_vertex_removed() {
        let mut m = tetra();
        m.positions.push([9.0, 9.0, 9.0]);
        assert_eq!(remove_isolated_vertices(&mut m), 1);
        assert_eq!(m.positions.len(), 4);
        assert_eq!(m.faces.len(), 4);
    }

    #[test]
    fn manifold_checks() {
        let m = tetra();
        assert!(is_manifold(&m));
        let mut bad = tetra();
        // three faces sharing edge (0,1)
        bad.faces.push([0, 1, 3]);
        assert!(!is_manifold(&bad));
        let removed = remove_non_manifold(&mut bad);
        assert!(removed >= 1);
        assert!(is_manifold(&bad));
    }

    #[test]
    fn repair_clean_mesh_is_noop() {
        let mut m = tetra();
        let removed = repair(&mut m, 1e-4);
        assert_eq!(removed, 0);
        assert_eq!(m.faces.len(), 4);
        assert_eq!(m.positions.len(), 4);
    }
}

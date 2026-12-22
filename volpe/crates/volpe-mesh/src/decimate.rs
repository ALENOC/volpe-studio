//! Mesh decimation by uniform vertex clustering.

use std::collections::HashMap;
use volpe_io::Mesh;

/// Reduces the mesh by snapping vertices to a uniform grid of the given `cell`
/// size and merging all vertices that fall in the same cell into their average
/// position. Faces that collapse to a line or point are dropped. Per-vertex
/// normals, colours and uvs are discarded because the merge changes the vertex
/// set. A non-positive cell returns the mesh unchanged.
pub fn vertex_clustering(mesh: &Mesh, cell: f64) -> Mesh {
    if cell <= 0.0 || mesh.positions.is_empty() {
        return mesh.clone();
    }
    let mut cell_of: Vec<usize> = Vec::with_capacity(mesh.positions.len());
    let mut sums: Vec<[f64; 3]> = Vec::new();
    let mut counts: Vec<usize> = Vec::new();
    let mut index: HashMap<(i64, i64, i64), usize> = HashMap::new();
    for p in &mesh.positions {
        let key = (
            (f64::from(p[0]) / cell).floor() as i64,
            (f64::from(p[1]) / cell).floor() as i64,
            (f64::from(p[2]) / cell).floor() as i64,
        );
        let c = *index.entry(key).or_insert_with(|| {
            sums.push([0.0; 3]);
            counts.push(0);
            sums.len() - 1
        });
        for a in 0..3 {
            sums[c][a] += f64::from(p[a]);
        }
        counts[c] += 1;
        cell_of.push(c);
    }
    let positions: Vec<[f32; 3]> = sums
        .iter()
        .zip(&counts)
        .map(|(s, &n)| {
            let inv = 1.0 / n as f64;
            [(s[0] * inv) as f32, (s[1] * inv) as f32, (s[2] * inv) as f32]
        })
        .collect();
    let mut faces = Vec::new();
    for f in &mesh.faces {
        let a = cell_of[f[0] as usize] as u32;
        let b = cell_of[f[1] as usize] as u32;
        let c = cell_of[f[2] as usize] as u32;
        if a != b && b != c && a != c {
            faces.push([a, b, c]);
        }
    }
    Mesh { positions, normals: None, colors: None, uvs: None, faces }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid(n: usize) -> Mesh {
        let mut positions = Vec::new();
        for y in 0..n {
            for x in 0..n {
                positions.push([x as f32, y as f32, 0.0]);
            }
        }
        let mut faces = Vec::new();
        for y in 0..n - 1 {
            for x in 0..n - 1 {
                let i = (y * n + x) as u32;
                faces.push([i, i + 1, i + n as u32]);
                faces.push([i + 1, i + n as u32 + 1, i + n as u32]);
            }
        }
        Mesh { positions, normals: None, colors: None, uvs: None, faces }
    }

    #[test]
    fn coarser_cell_reduces_vertices() {
        let m = grid(20);
        let d = vertex_clustering(&m, 4.0);
        assert!(d.positions.len() < m.positions.len());
        assert!(d.faces.len() < m.faces.len());
        assert!(d.validate().is_ok());
        // bounding box stays within one cell of the original
        for p in &d.positions {
            assert!(p[0] >= -4.0 && p[0] <= 23.0);
            assert!(p[1] >= -4.0 && p[1] <= 23.0);
        }
    }

    #[test]
    fn fine_cell_keeps_all_vertices() {
        let m = grid(8);
        let d = vertex_clustering(&m, 0.25);
        assert_eq!(d.positions.len(), m.positions.len());
        assert_eq!(d.faces.len(), m.faces.len());
    }

    #[test]
    fn non_positive_cell_is_identity() {
        let m = grid(5);
        let d = vertex_clustering(&m, 0.0);
        assert_eq!(d.positions.len(), m.positions.len());
    }
}

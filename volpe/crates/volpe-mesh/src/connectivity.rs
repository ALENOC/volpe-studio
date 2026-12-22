//! Connected-component analysis: face regions, island removal by area ratio and
//! largest-region extraction.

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

fn face_area(mesh: &Mesh, f: &[u32; 3]) -> f64 {
    let a = mesh.positions[f[0] as usize];
    let b = mesh.positions[f[1] as usize];
    let c = mesh.positions[f[2] as usize];
    0.5 * norm(cross(sub(b, a), sub(c, a)))
}

struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self { parent: (0..n).collect() }
    }
    fn find(&mut self, x: usize) -> usize {
        let mut r = x;
        while self.parent[r] != r {
            r = self.parent[r];
        }
        let mut cur = x;
        while self.parent[cur] != r {
            let next = self.parent[cur];
            self.parent[cur] = r;
            cur = next;
        }
        r
    }
    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[rb] = ra;
        }
    }
}

/// Connected face regions (faces joined through shared edges), each a list of
/// face indices. Regions are ordered by descending face count.
pub fn regions(mesh: &Mesh) -> Vec<Vec<usize>> {
    let nf = mesh.faces.len();
    let mut uf = UnionFind::new(nf);
    let mut edge: HashMap<(u32, u32), usize> = HashMap::new();
    for (fi, f) in mesh.faces.iter().enumerate() {
        for k in 0..3 {
            let a = f[k];
            let b = f[(k + 1) % 3];
            let key = if a < b { (a, b) } else { (b, a) };
            match edge.get(&key) {
                Some(&other) => uf.union(fi, other),
                None => {
                    edge.insert(key, fi);
                }
            }
        }
    }
    let mut groups: HashMap<usize, Vec<usize>> = HashMap::new();
    for fi in 0..nf {
        let r = uf.find(fi);
        groups.entry(r).or_default().push(fi);
    }
    let mut out: Vec<Vec<usize>> = groups.into_values().collect();
    out.sort_by(|a, b| b.len().cmp(&a.len()));
    out
}

/// Total surface area of a face subset.
pub fn area(mesh: &Mesh, faces: &[usize]) -> f64 {
    faces.iter().map(|&fi| face_area(mesh, &mesh.faces[fi])).sum()
}

/// Builds a compacted submesh from valid face indices, preserving attributes.
pub fn submesh(mesh: &Mesh, faces: &[usize]) -> Mesh {
    let mut remap: HashMap<u32, u32> = HashMap::new();
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut colors = Vec::new();
    let mut uvs = Vec::new();
    let mut new_faces = Vec::new();
    for &fi in faces {
        let f = mesh.faces[fi];
        let mut nf = [0u32; 3];
        for k in 0..3 {
            let v = f[k];
            let next = positions.len() as u32;
            let idx = *remap.entry(v).or_insert_with(|| {
                positions.push(mesh.positions[v as usize]);
                if let Some(ns) = &mesh.normals {
                    normals.push(ns[v as usize]);
                }
                if let Some(cs) = &mesh.colors {
                    colors.push(cs[v as usize]);
                }
                if let Some(us) = &mesh.uvs {
                    uvs.push(us[v as usize]);
                }
                next
            });
            nf[k] = idx;
        }
        new_faces.push(nf);
    }
    Mesh {
        positions,
        normals: if mesh.normals.is_some() { Some(normals) } else { None },
        colors: if mesh.colors.is_some() { Some(colors) } else { None },
        uvs: if mesh.uvs.is_some() { Some(uvs) } else { None },
        faces: new_faces,
    }
}

/// Drops connected regions whose area is below `ratio` times the total area.
/// Returns the number of faces removed.
pub fn remove_small_islands(mesh: &mut Mesh, ratio: f64) -> usize {
    let regs = regions(mesh);
    let total: f64 = regs.iter().map(|r| area(mesh, r)).sum();
    if total <= 0.0 {
        return 0;
    }
    let thresh = ratio * total;
    let mut keep = Vec::new();
    for r in &regs {
        if area(mesh, r) >= thresh {
            keep.extend_from_slice(r);
        }
    }
    let before = mesh.faces.len();
    if keep.len() == before {
        return 0;
    }
    keep.sort_unstable();
    *mesh = submesh(mesh, &keep);
    before - mesh.faces.len()
}

/// Extracts the largest connected region (by face count) as a compacted mesh.
pub fn largest_region(mesh: &Mesh) -> Mesh {
    let regs = regions(mesh);
    match regs.first() {
        Some(r) => submesh(mesh, r),
        None => Mesh {
            positions: Vec::new(),
            normals: None,
            colors: None,
            uvs: None,
            faces: Vec::new(),
        },
    }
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
    fn closed_tetra_is_one_region() {
        let m = tetra();
        let r = regions(&m);
        assert_eq!(r.len(), 1);
        assert_eq!(r[0].len(), 4);
    }

    #[test]
    fn two_components_split() {
        let mut m = tetra();
        // a detached triangle far away
        let base = m.positions.len() as u32;
        m.positions.push([10.0, 0.0, 0.0]);
        m.positions.push([11.0, 0.0, 0.0]);
        m.positions.push([10.0, 1.0, 0.0]);
        m.faces.push([base, base + 1, base + 2]);
        let r = regions(&m);
        assert_eq!(r.len(), 2);
        assert_eq!(r[0].len(), 4);
        assert_eq!(r[1].len(), 1);
    }

    #[test]
    fn island_removal_drops_small() {
        let mut m = tetra();
        let base = m.positions.len() as u32;
        m.positions.push([10.0, 0.0, 0.0]);
        m.positions.push([10.1, 0.0, 0.0]);
        m.positions.push([10.0, 0.1, 0.0]);
        m.faces.push([base, base + 1, base + 2]);
        let removed = remove_small_islands(&mut m, 0.01);
        assert_eq!(removed, 1);
        assert_eq!(m.faces.len(), 4);
        assert_eq!(m.positions.len(), 4);
    }

    #[test]
    fn largest_region_extraction() {
        let mut m = tetra();
        let base = m.positions.len() as u32;
        m.positions.push([10.0, 0.0, 0.0]);
        m.positions.push([11.0, 0.0, 0.0]);
        m.positions.push([10.0, 1.0, 0.0]);
        m.faces.push([base, base + 1, base + 2]);
        let big = largest_region(&m);
        assert_eq!(big.faces.len(), 4);
        assert_eq!(big.positions.len(), 4);
    }
}

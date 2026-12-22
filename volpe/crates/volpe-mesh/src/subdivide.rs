//! Mesh subdivision: Loop subdivision (smooth) and length-based densification
//! (linear edge splits). Both produce a refined triangle mesh.

use std::collections::HashMap;
use volpe_io::Mesh;

fn v3(p: [f32; 3]) -> [f64; 3] {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

fn f32v(p: [f64; 3]) -> [f32; 3] {
    [p[0] as f32, p[1] as f32, p[2] as f32]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn edge_key(a: u32, b: u32) -> (u32, u32) {
    if a < b { (a, b) } else { (b, a) }
}

/// One Loop subdivision step: every triangle becomes four, edge midpoints use
/// the 3/8-1/8 stencil (interior) or the midpoint (boundary), and original
/// vertices are repositioned by the Loop valence weights.
pub fn loop_subdivide(mesh: &Mesh) -> Mesh {
    let nv = mesh.positions.len();
    let pos: Vec<[f64; 3]> = mesh.positions.iter().map(|&p| v3(p)).collect();

    // edge -> opposite vertices (the third corner of each face using the edge)
    let mut opposite: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
    // edge -> boundary neighbour count per vertex handled via face count
    let mut edge_faces: HashMap<(u32, u32), usize> = HashMap::new();
    for f in &mesh.faces {
        for k in 0..3 {
            let a = f[k];
            let b = f[(k + 1) % 3];
            let c = f[(k + 2) % 3];
            let key = edge_key(a, b);
            opposite.entry(key).or_default().push(c);
            *edge_faces.entry(key).or_insert(0) += 1;
        }
    }

    // original-vertex adjacency and boundary neighbours
    let mut neighbors: Vec<Vec<usize>> = vec![Vec::new(); nv];
    let mut boundary_nb: Vec<Vec<usize>> = vec![Vec::new(); nv];
    for (&(a, b), &n) in &edge_faces {
        neighbors[a as usize].push(b as usize);
        neighbors[b as usize].push(a as usize);
        if n == 1 {
            boundary_nb[a as usize].push(b as usize);
            boundary_nb[b as usize].push(a as usize);
        }
    }

    // new positions for original (even) vertices
    let mut even: Vec<[f64; 3]> = pos.clone();
    for v in 0..nv {
        let nb = &neighbors[v];
        let n = nb.len();
        if n == 0 {
            continue;
        }
        if boundary_nb[v].len() >= 2 {
            let b = &boundary_nb[v];
            let sum = add(pos[b[0]], pos[b[1]]);
            even[v] = add(scale(pos[v], 0.75), scale(sum, 0.125));
        } else {
            let nf = n as f64;
            let beta = (5.0 / 8.0 - (3.0 / 8.0 + 0.25 * (2.0 * std::f64::consts::PI / nf).cos()).powi(2)) / nf;
            let mut sum = [0.0; 3];
            for &u in nb {
                sum = add(sum, pos[u]);
            }
            even[v] = add(scale(pos[v], 1.0 - nf * beta), scale(sum, beta));
        }
    }

    // odd (edge midpoint) vertices
    let mut edge_index: HashMap<(u32, u32), u32> = HashMap::new();
    let mut positions: Vec<[f32; 3]> = even.iter().map(|&p| f32v(p)).collect();
    for (&key, opp) in &opposite {
        let (a, b) = key;
        let pa = pos[a as usize];
        let pb = pos[b as usize];
        let p = if opp.len() == 2 {
            let c = pos[opp[0] as usize];
            let d = pos[opp[1] as usize];
            add(scale(add(pa, pb), 3.0 / 8.0), scale(add(c, d), 1.0 / 8.0))
        } else {
            scale(add(pa, pb), 0.5)
        };
        let idx = positions.len() as u32;
        positions.push(f32v(p));
        edge_index.insert(key, idx);
    }

    let mut faces = Vec::new();
    for f in &mesh.faces {
        let a = f[0];
        let b = f[1];
        let c = f[2];
        let ab = edge_index[&edge_key(a, b)];
        let bc = edge_index[&edge_key(b, c)];
        let ca = edge_index[&edge_key(c, a)];
        faces.push([a, ab, ca]);
        faces.push([b, bc, ab]);
        faces.push([c, ca, bc]);
        faces.push([ab, bc, ca]);
    }

    Mesh { positions, normals: None, colors: None, uvs: None, faces }
}

/// Splits every edge longer than `max_edge` at its midpoint (linear), repeating
/// until no edge exceeds the limit or `max_iter` passes run. Returns the refined
/// mesh. A non-positive limit returns the mesh unchanged.
pub fn densify(mesh: &Mesh, max_edge: f64, max_iter: usize) -> Mesh {
    if max_edge <= 0.0 {
        return mesh.clone();
    }
    let mut current = mesh.clone();
    for _ in 0..max_iter {
        let mut longest = 0.0f64;
        for f in &current.faces {
            for k in 0..3 {
                let a = v3(current.positions[f[k] as usize]);
                let b = v3(current.positions[f[(k + 1) % 3] as usize]);
                let d = add(a, scale(b, -1.0));
                let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                if l > longest {
                    longest = l;
                }
            }
        }
        if longest <= max_edge {
            break;
        }
        current = split_long_edges(&current, max_edge);
    }
    current
}

/// One pass of longest-edge bisection: edges over the limit get a midpoint and
/// the incident triangles are re-triangulated (conforming via shared midpoints).
fn split_long_edges(mesh: &Mesh, max_edge: f64) -> Mesh {
    let mut edge_mid: HashMap<(u32, u32), u32> = HashMap::new();
    let mut positions = mesh.positions.clone();
    for f in &mesh.faces {
        for k in 0..3 {
            let a = f[k];
            let b = f[(k + 1) % 3];
            let pa = v3(positions[a as usize]);
            let pb = v3(positions[b as usize]);
            let d = add(pa, scale(pb, -1.0));
            let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            if l > max_edge {
                let key = edge_key(a, b);
                edge_mid.entry(key).or_insert_with(|| {
                    let mid = scale(add(pa, pb), 0.5);
                    let idx = positions.len() as u32;
                    positions.push(f32v(mid));
                    idx
                });
            }
        }
    }
    if edge_mid.is_empty() {
        return mesh.clone();
    }
    let mut faces = Vec::new();
    for f in &mesh.faces {
        let a = f[0];
        let b = f[1];
        let c = f[2];
        let ab = edge_mid.get(&edge_key(a, b)).copied();
        let bc = edge_mid.get(&edge_key(b, c)).copied();
        let ca = edge_mid.get(&edge_key(c, a)).copied();
        match (ab, bc, ca) {
            (Some(mab), Some(mbc), Some(mca)) => {
                faces.push([a, mab, mca]);
                faces.push([b, mbc, mab]);
                faces.push([c, mca, mbc]);
                faces.push([mab, mbc, mca]);
            }
            (Some(mab), None, None) => {
                faces.push([a, mab, c]);
                faces.push([mab, b, c]);
            }
            (None, Some(mbc), None) => {
                faces.push([b, mbc, a]);
                faces.push([mbc, c, a]);
            }
            (None, None, Some(mca)) => {
                faces.push([c, mca, b]);
                faces.push([mca, a, b]);
            }
            (Some(mab), Some(mbc), None) => {
                faces.push([a, mab, c]);
                faces.push([mab, b, mbc]);
                faces.push([mab, mbc, c]);
            }
            (None, Some(mbc), Some(mca)) => {
                faces.push([b, mbc, a]);
                faces.push([mbc, c, mca]);
                faces.push([mbc, mca, a]);
            }
            (Some(mab), None, Some(mca)) => {
                faces.push([c, mca, b]);
                faces.push([mca, a, mab]);
                faces.push([mca, mab, b]);
            }
            (None, None, None) => faces.push([a, b, c]),
        }
    }
    Mesh { positions, normals: None, colors: None, uvs: None, faces }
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
    fn loop_quadruples_faces() {
        let m = tetra();
        let s = loop_subdivide(&m);
        assert_eq!(s.faces.len(), 16);
        // 4 original + 6 edge midpoints
        assert_eq!(s.positions.len(), 10);
        s.validate().expect("subdivided mesh valid");
    }

    #[test]
    fn loop_preserves_closed_topology() {
        let m = tetra();
        let s = loop_subdivide(&m);
        assert!(crate::boundary_edges(&s).is_empty());
    }

    #[test]
    fn densify_shortens_edges() {
        let m = tetra(); // edges up to sqrt(2) ~ 1.414
        let d = densify(&m, 0.6, 6);
        let mut longest = 0.0f64;
        for f in &d.faces {
            for k in 0..3 {
                let a = v3(d.positions[f[k] as usize]);
                let b = v3(d.positions[f[(k + 1) % 3] as usize]);
                let dd = add(a, scale(b, -1.0));
                longest = longest.max((dd[0] * dd[0] + dd[1] * dd[1] + dd[2] * dd[2]).sqrt());
            }
        }
        assert!(longest <= 0.6 + 1e-5, "longest {longest}");
        assert!(d.faces.len() > m.faces.len());
    }

    #[test]
    fn densify_nonpositive_is_identity() {
        let m = tetra();
        let d = densify(&m, 0.0, 3);
        assert_eq!(d.faces.len(), m.faces.len());
    }
}

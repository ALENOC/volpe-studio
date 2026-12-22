//! Triangle mesh post-processing for Volpe Studio.
//!
//! Smoothing and filtering, decimation and QEM simplification, hole filling,
//! topology repair, vertex normals, connected-component analysis, subdivision,
//! sampling, plane splitting with volume/area metrics, measurement (ray
//! picking, distance, cross-section, polygon area), mesh metrics (wall
//! thickness, discrete principal curvature, geodesic distance), a point octree
//! for spatial picking and cell deletion, indexed-mesh editing with a
//! material/texture registry, UV atlas generation and packing, texture image
//! rasterization, face visibility / best-view selection and atlas seam
//! extraction / color leveling, approximate uniform normal offset and binary
//! graph-cut segmentation (Dinic max-flow / min-cut) and cage-based deformation
//! with mean value coordinates, on `volpe_io::Mesh`, whole-mesh mirror and
//! reorient tools, plus a text project container persisting named mesh/cloud
//! objects with poses and settings.
//! Hand-rolled on top of `volpe-geom`; no external dependencies.

pub mod picture;
pub mod scanproj;
pub mod cage;
pub mod connectivity;
pub mod decimate;
pub mod features;
pub mod graphcut;
pub mod holes;
pub mod mask;
pub mod measure;
pub mod metrics;
pub mod model;
pub mod normals;
pub mod octree;
pub mod offset;
pub mod project;
pub mod repair;
pub mod sample;
pub mod seam;
pub mod select;
pub mod simplify;
pub mod split;
pub mod smooth;
pub mod subdivide;
pub mod texture;
pub mod tools;
pub mod uv;
pub mod views;

use std::collections::HashMap;
use volpe_io::Mesh;

/// Vertex neighbour lists built from the face list (each edge contributes both
/// directions, duplicates removed).
pub fn adjacency(mesh: &Mesh) -> Vec<Vec<usize>> {
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); mesh.positions.len()];
    for f in &mesh.faces {
        for k in 0..3 {
            let a = f[k] as usize;
            let b = f[(k + 1) % 3] as usize;
            if a < adj.len() && b < adj.len() && a != b {
                adj[a].push(b);
                adj[b].push(a);
            }
        }
    }
    for list in &mut adj {
        list.sort_unstable();
        list.dedup();
    }
    adj
}

/// Undirected edge key.
fn edge_key(a: u32, b: u32) -> (u32, u32) {
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}

/// Boundary edges: undirected edges referenced by exactly one face, returned as
/// the directed pair stored in that face.
pub fn boundary_edges(mesh: &Mesh) -> Vec<(u32, u32)> {
    let mut count: HashMap<(u32, u32), usize> = HashMap::new();
    let mut directed: HashMap<(u32, u32), (u32, u32)> = HashMap::new();
    for f in &mesh.faces {
        for k in 0..3 {
            let a = f[k];
            let b = f[(k + 1) % 3];
            let key = edge_key(a, b);
            *count.entry(key).or_insert(0) += 1;
            directed.entry(key).or_insert((a, b));
        }
    }
    let mut out = Vec::new();
    for (key, n) in count {
        if n == 1 {
            out.push(directed[&key]);
        }
    }
    out
}

/// Closed boundary loops as vertex index cycles, chained deterministically
/// from boundary edges (handling pinch vertices shared between two holes).
pub fn boundary_loops(mesh: &Mesh) -> Vec<Vec<usize>> {
    use std::collections::{BTreeMap, VecDeque};
    let mut edges = boundary_edges(mesh);
    edges.sort_unstable();
    let mut adj: BTreeMap<usize, VecDeque<usize>> = BTreeMap::new();
    for (a, b) in edges {
        // follow the directed boundary so the loop winds opposite the surface
        adj.entry(b as usize).or_default().push_back(a as usize);
    }
    let mut loops = Vec::new();
    loop {
        let Some((&start, _)) = adj.iter().find(|(_, outs)| !outs.is_empty()) else {
            break;
        };
        let mut path: Vec<usize> = vec![start];
        let mut pos_in_path: HashMap<usize, usize> = HashMap::new();
        pos_in_path.insert(start, 0);
        while let Some(&cur) = path.last() {
            let next_v = adj.get_mut(&cur).and_then(|q| q.pop_front());
            let Some(nxt) = next_v else {
                // dead-end chain: backtrack off this branch
                if let Some(popped) = path.pop() {
                    pos_in_path.remove(&popped);
                }
                continue;
            };
            if let Some(&k) = pos_in_path.get(&nxt) {
                let cycle: Vec<usize> = path[k..].to_vec();
                for &v in &cycle {
                    pos_in_path.remove(&v);
                }
                path.truncate(k);
                pos_in_path.insert(nxt, path.len());
                path.push(nxt);
                if cycle.len() >= 3 {
                    loops.push(cycle);
                }
                if nxt == start {
                    // check if start still has remaining outgoing edges at pinch
                    if adj.get(&start).is_none_or(|q| q.is_empty()) {
                        break;
                    }
                }
            } else {
                pos_in_path.insert(nxt, path.len());
                path.push(nxt);
            }
        }
    }
    loops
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
    fn adjacency_of_tetra() {
        let m = tetra();
        let adj = adjacency(&m);
        assert_eq!(adj.len(), 4);
        for list in &adj {
            assert_eq!(list.len(), 3);
        }
    }

    #[test]
    fn closed_surface_has_no_boundary() {
        let m = tetra();
        assert!(boundary_edges(&m).is_empty());
        assert!(boundary_loops(&m).is_empty());
    }

    #[test]
    fn open_face_gives_one_loop() {
        let mut m = tetra();
        m.faces.pop();
        let loops = boundary_loops(&m);
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].len(), 3);
    }
}

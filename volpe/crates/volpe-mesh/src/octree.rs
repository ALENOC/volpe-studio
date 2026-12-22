//! Point octree for spatial picking on meshes: nearest-vertex lookup, radius
//! and box queries, face-cell picking by centroid proximity and cell deletion.
//! Hand-rolled arena octree; distances in f64. Depends only on volpe-io.

use std::collections::HashSet;

use volpe_io::Mesh;

/// Maximum subdivision depth; coincident points stop here and share a leaf.
const MAX_DEPTH: u32 = 24;
/// Points per leaf before a node subdivides.
const LEAF_CAP: usize = 8;

struct Node {
    min: [f32; 3],
    max: [f32; 3],
    /// Child node indices, `-1` when absent. All `-1` for a leaf.
    children: [i32; 8],
    /// Point indices held by a leaf; empty for an internal node.
    points: Vec<usize>,
}

/// Octree over a borrowed point slice.
pub struct Octree<'a> {
    pts: &'a [[f32; 3]],
    nodes: Vec<Node>,
}

fn box_dist2(q: [f32; 3], min: [f32; 3], max: [f32; 3]) -> f64 {
    let mut s = 0.0;
    for a in 0..3 {
        let v = f64::from(q[a]);
        let lo = f64::from(min[a]);
        let hi = f64::from(max[a]);
        let d = if v < lo { lo - v } else if v > hi { v - hi } else { 0.0 };
        s += d * d;
    }
    s
}

fn dist2(a: [f32; 3], b: [f32; 3]) -> f64 {
    let dx = f64::from(a[0]) - f64::from(b[0]);
    let dy = f64::from(a[1]) - f64::from(b[1]);
    let dz = f64::from(a[2]) - f64::from(b[2]);
    dx * dx + dy * dy + dz * dz
}

impl<'a> Octree<'a> {
    /// Builds an octree over `pts`. An empty slice yields an empty tree.
    pub fn new(pts: &'a [[f32; 3]]) -> Self {
        let mut tree = Octree { pts, nodes: Vec::new() };
        if pts.is_empty() {
            return tree;
        }
        let mut lo = pts[0];
        let mut hi = pts[0];
        for p in pts {
            for a in 0..3 {
                lo[a] = lo[a].min(p[a]);
                hi[a] = hi[a].max(p[a]);
            }
        }
        // pad so points on the boundary stay inside the root box
        for a in 0..3 {
            let pad = ((hi[a] - lo[a]).abs() * 1e-3).max(1e-3);
            lo[a] -= pad;
            hi[a] += pad;
        }
        let all: Vec<usize> = (0..pts.len()).collect();
        tree.nodes.push(Node { min: lo, max: hi, children: [-1; 8], points: Vec::new() });
        tree.build(0, all, 0);
        tree
    }

    fn build(&mut self, ni: usize, indices: Vec<usize>, depth: u32) {
        if indices.len() <= LEAF_CAP || depth >= MAX_DEPTH {
            self.nodes[ni].points = indices;
            return;
        }
        let min = self.nodes[ni].min;
        let max = self.nodes[ni].max;
        let mid = [
            (f64::from(min[0]) + f64::from(max[0])) * 0.5,
            (f64::from(min[1]) + f64::from(max[1])) * 0.5,
            (f64::from(min[2]) + f64::from(max[2])) * 0.5,
        ];
        let mut buckets: [Vec<usize>; 8] = Default::default();
        for &i in &indices {
            let p = self.pts[i];
            let oct = (if f64::from(p[0]) >= mid[0] { 1 } else { 0 })
                | (if f64::from(p[1]) >= mid[1] { 2 } else { 0 })
                | (if f64::from(p[2]) >= mid[2] { 4 } else { 0 });
            buckets[oct].push(i);
        }
        // all points in one bucket (coincident): keep as a leaf
        if buckets.iter().filter(|b| !b.is_empty()).count() <= 1 {
            self.nodes[ni].points = indices;
            return;
        }
        for oct in 0..8 {
            if buckets[oct].is_empty() {
                continue;
            }
            let eps = [
                ((max[0] - min[0]).abs() * 1e-5).max(1e-6),
                ((max[1] - min[1]).abs() * 1e-5).max(1e-6),
                ((max[2] - min[2]).abs() * 1e-5).max(1e-6),
            ];
            let cmin = [
                (if oct & 1 != 0 { mid[0] as f32 } else { min[0] }) - eps[0],
                (if oct & 2 != 0 { mid[1] as f32 } else { min[1] }) - eps[1],
                (if oct & 4 != 0 { mid[2] as f32 } else { min[2] }) - eps[2],
            ];
            let cmax = [
                (if oct & 1 != 0 { max[0] } else { mid[0] as f32 }) + eps[0],
                (if oct & 2 != 0 { max[1] } else { mid[1] as f32 }) + eps[1],
                (if oct & 4 != 0 { max[2] } else { mid[2] as f32 }) + eps[2],
            ];
            let child = self.nodes.len() as i32;
            self.nodes.push(Node { min: cmin, max: cmax, children: [-1; 8], points: Vec::new() });
            self.nodes[ni].children[oct] = child;
            let bucket = std::mem::take(&mut buckets[oct]);
            self.build(child as usize, bucket, depth + 1);
        }
    }

    /// Index of the point nearest to `q`, or `None` when the tree is empty.
    pub fn nearest(&self, q: [f32; 3]) -> Option<usize> {
        if self.nodes.is_empty() {
            return None;
        }
        let mut best: Option<usize> = None;
        let mut best_d = f64::INFINITY;
        self.nearest_rec(0, q, &mut best, &mut best_d);
        best
    }

    fn nearest_rec(&self, ni: usize, q: [f32; 3], best: &mut Option<usize>, best_d: &mut f64) {
        let node = &self.nodes[ni];
        if box_dist2(q, node.min, node.max) >= *best_d {
            return;
        }
        if !node.points.is_empty() {
            for &i in &node.points {
                let d = dist2(q, self.pts[i]);
                if d < *best_d {
                    *best_d = d;
                    *best = Some(i);
                }
            }
            return;
        }
        // visit children nearest-first for tighter pruning
        let mut order: Vec<(f64, usize)> = node
            .children
            .iter()
            .enumerate()
            .filter(|(_, &c)| c >= 0)
            .map(|(_, &c)| {
                let ch = &self.nodes[c as usize];
                (box_dist2(q, ch.min, ch.max), c as usize)
            })
            .collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_, c) in order {
            self.nearest_rec(c, q, best, best_d);
        }
    }

    /// Indices of points within `radius` of `q` (inclusive).
    pub fn radius(&self, q: [f32; 3], radius: f32) -> Vec<usize> {
        let mut out = Vec::new();
        if self.nodes.is_empty() || radius < 0.0 {
            return out;
        }
        let r2 = f64::from(radius) * f64::from(radius);
        self.radius_rec(0, q, r2, &mut out);
        out.sort_unstable();
        out
    }

    fn radius_rec(&self, ni: usize, q: [f32; 3], r2: f64, out: &mut Vec<usize>) {
        let node = &self.nodes[ni];
        if box_dist2(q, node.min, node.max) > r2 {
            return;
        }
        if !node.points.is_empty() {
            for &i in &node.points {
                if dist2(q, self.pts[i]) <= r2 {
                    out.push(i);
                }
            }
            return;
        }
        for &c in &node.children {
            if c >= 0 {
                self.radius_rec(c as usize, q, r2, out);
            }
        }
    }

    /// Indices of points inside the axis-aligned box `[min, max]` (inclusive).
    pub fn box_query(&self, min: [f32; 3], max: [f32; 3]) -> Vec<usize> {
        let mut out = Vec::new();
        if self.nodes.is_empty() {
            return out;
        }
        self.box_rec(0, min, max, &mut out);
        out.sort_unstable();
        out
    }

    fn box_rec(&self, ni: usize, min: [f32; 3], max: [f32; 3], out: &mut Vec<usize>) {
        let node = &self.nodes[ni];
        for a in 0..3 {
            if node.max[a] < min[a] || node.min[a] > max[a] {
                return;
            }
        }
        if !node.points.is_empty() {
            for &i in &node.points {
                let p = self.pts[i];
                if (0..3).all(|a| p[a] >= min[a] && p[a] <= max[a]) {
                    out.push(i);
                }
            }
            return;
        }
        for &c in &node.children {
            if c >= 0 {
                self.box_rec(c as usize, min, max, out);
            }
        }
    }
}

/// Index of the mesh vertex nearest to `q`, or `None` for an empty mesh.
pub fn nearest_vertex(mesh: &Mesh, q: [f32; 3]) -> Option<usize> {
    Octree::new(&mesh.positions).nearest(q)
}

fn centroid(mesh: &Mesh, f: &[u32; 3]) -> [f32; 3] {
    let a = mesh.positions[f[0] as usize];
    let b = mesh.positions[f[1] as usize];
    let c = mesh.positions[f[2] as usize];
    [
        (a[0] + b[0] + c[0]) / 3.0,
        (a[1] + b[1] + c[1]) / 3.0,
        (a[2] + b[2] + c[2]) / 3.0,
    ]
}

/// Face indices whose centroid lies within `radius` of `point`: the picked cells
/// around a pick location. Sorted ascending.
pub fn pick_cells(mesh: &Mesh, point: [f32; 3], radius: f32) -> Vec<usize> {
    let centroids: Vec<[f32; 3]> = mesh.faces.iter().map(|f| centroid(mesh, f)).collect();
    Octree::new(&centroids).radius(point, radius)
}

/// Removes the given face indices and compacts the mesh, dropping vertices no
/// longer referenced and reindexing the kept faces. Per-vertex attributes are
/// carried along for surviving vertices.
pub fn delete_cells(mesh: &Mesh, remove: &[usize]) -> Mesh {
    let drop: HashSet<usize> = remove.iter().copied().collect();
    let kept_faces: Vec<[u32; 3]> = mesh
        .faces
        .iter()
        .enumerate()
        .filter(|(i, _)| !drop.contains(i))
        .map(|(_, f)| *f)
        .collect();
    let mut remap = vec![u32::MAX; mesh.positions.len()];
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut colors = Vec::new();
    let mut uvs = Vec::new();
    let has_n = mesh.normals.is_some();
    let has_c = mesh.colors.is_some();
    let has_u = mesh.uvs.is_some();
    let mut faces = Vec::new();
    for f in kept_faces {
        let mut nf = [0u32; 3];
        for k in 0..3 {
            let old = f[k] as usize;
            if remap[old] == u32::MAX {
                let ni = positions.len() as u32;
                remap[old] = ni;
                positions.push(mesh.positions[old]);
                if has_n {
                    normals.push(mesh.normals.as_ref().unwrap()[old]);
                }
                if has_c {
                    colors.push(mesh.colors.as_ref().unwrap()[old]);
                }
                if has_u {
                    uvs.push(mesh.uvs.as_ref().unwrap()[old]);
                }
            }
            nf[k] = remap[old];
        }
        faces.push(nf);
    }
    Mesh {
        positions,
        normals: if has_n { Some(normals) } else { None },
        colors: if has_c { Some(colors) } else { None },
        uvs: if has_u { Some(uvs) } else { None },
        faces,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid_points() -> Vec<[f32; 3]> {
        let mut pts = Vec::new();
        for x in 0..20 {
            for y in 0..20 {
                pts.push([x as f32, y as f32, 0.0]);
            }
        }
        pts
    }

    #[test]
    fn nearest_matches_brute_force() {
        let pts = grid_points();
        let tree = Octree::new(&pts);
        for q in [[3.2, 7.8, 0.0], [0.0, 0.0, 5.0], [19.4, 19.4, -1.0], [10.5, 10.5, 0.0]] {
            let got = tree.nearest(q).unwrap();
            let brute = (0..pts.len())
                .min_by(|&a, &b| dist2(q, pts[a]).total_cmp(&dist2(q, pts[b])))
                .unwrap();
            assert!((dist2(q, pts[got]) - dist2(q, pts[brute])).abs() < 1e-9);
        }
        assert!(Octree::new(&[]).nearest([0.0, 0.0, 0.0]).is_none());
    }

    #[test]
    fn radius_and_box_queries() {
        let pts = grid_points();
        let tree = Octree::new(&pts);
        let r = tree.radius([5.0, 5.0, 0.0], 1.5);
        // the 3x3 block around (5,5) plus the four diagonal-at-1.414 neighbors
        for &i in &r {
            assert!(dist2([5.0, 5.0, 0.0], pts[i]) <= 1.5 * 1.5 + 1e-9);
        }
        assert!(r.contains(&(5 * 20 + 5)));
        let b = tree.box_query([2.0, 2.0, -1.0], [4.0, 4.0, 1.0]);
        assert_eq!(b.len(), 9);
        for &i in &b {
            assert!(pts[i][0] >= 2.0 && pts[i][0] <= 4.0 && pts[i][1] >= 2.0 && pts[i][1] <= 4.0);
        }
    }

    fn two_quads() -> Mesh {
        // two unit squares side by side along x, sharing no vertices
        Mesh {
            positions: vec![
                [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
                [2.0, 0.0, 0.0], [3.0, 0.0, 0.0], [3.0, 1.0, 0.0], [2.0, 1.0, 0.0],
            ],
            normals: None,
            colors: None,
            uvs: Some(vec![[0.0, 0.0]; 8]),
            faces: vec![[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]],
        }
    }

    #[test]
    fn nearest_vertex_on_mesh() {
        let m = two_quads();
        assert_eq!(nearest_vertex(&m, [2.9, 0.1, 0.0]), Some(5));
    }

    #[test]
    fn pick_and_delete_cells() {
        let m = two_quads();
        // pick around the second quad's centroid region (x ~ 2.5)
        let picked = pick_cells(&m, [2.5, 0.5, 0.0], 0.6);
        assert_eq!(picked, vec![2, 3]);
        let cut = delete_cells(&m, &picked);
        assert_eq!(cut.faces.len(), 2);
        // only the first quad's four vertices survive, reindexed from 0
        assert_eq!(cut.positions.len(), 4);
        assert!(cut.uvs.as_ref().unwrap().len() == 4);
        for f in &cut.faces {
            for &i in f {
                assert!(i < 4);
            }
        }
    }

    #[test]
    fn coincident_points_terminate() {
        let pts = vec![[1.0, 1.0, 1.0]; 50];
        let tree = Octree::new(&pts);
        assert_eq!(tree.nearest([1.0, 1.0, 1.0]), Some(0));
        assert_eq!(tree.radius([1.0, 1.0, 1.0], 0.1).len(), 50);
    }
}

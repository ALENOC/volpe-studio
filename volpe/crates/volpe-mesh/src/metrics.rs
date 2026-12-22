//! Mesh thickness, discrete principal curvature and geodesic distance.
//!
//! Thickness casts a ray from a surface point along the inward direction to the
//! opposite wall. Curvature combines the angle-defect Gaussian curvature with a
//! cotangent-Laplacian mean curvature to recover the two principal curvatures.
//! Geodesic distance is Dijkstra over the edge graph weighted by Euclidean edge
//! length. Hand-rolled on `volpe-geom`; no external dependencies.

use std::cmp::{Ordering, Reverse};
use std::collections::{BinaryHeap, HashMap};
use volpe_geom::linalg::{self, V3};
use volpe_io::Mesh;

use crate::measure::ray_mesh;
use crate::normals::{angle_weighted, face_normals};

fn v3(p: [f32; 3]) -> V3 {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

/// Wall thickness at a surface point: distance to the nearest opposite surface
/// along `inward`, a direction pointing into the material. `None` when the ray
/// escapes without meeting another surface or `inward` is degenerate.
pub fn thickness_at(mesh: &Mesh, point: V3, inward: V3) -> Option<f64> {
    let dir = linalg::normalize(inward);
    if linalg::norm2(dir) < 1e-18 {
        return None;
    }
    // step off the surface so the ray cannot re-hit its own face at t = 0
    let orig = linalg::add(point, linalg::scale(dir, 1e-6));
    let hit = ray_mesh(orig, dir, mesh)?;
    Some(linalg::dist(point, hit.point))
}

struct BvhNode {
    min: V3,
    max: V3,
    start: usize,
    len: usize,
    left: usize,
    right: usize,
}

struct FaceBvh {
    nodes: Vec<BvhNode>,
    order: Vec<usize>,
    tris: Vec<[V3; 3]>,
}

fn ray_hits_aabb(orig: V3, inv_dir: V3, min: V3, max: V3, t_max: f64) -> bool {
    let mut tmin = 0.0f64;
    let mut tmax = t_max;
    for a in 0..3 {
        let t1 = (min[a] - orig[a]) * inv_dir[a];
        let t2 = (max[a] - orig[a]) * inv_dir[a];
        let (lo, hi) = if t1 < t2 { (t1, t2) } else { (t2, t1) };
        tmin = tmin.max(lo);
        tmax = tmax.min(hi);
        if tmax < tmin {
            return false;
        }
    }
    true
}

impl FaceBvh {
    fn new(mesh: &Mesh) -> Self {
        let tris: Vec<[V3; 3]> = mesh
            .faces
            .iter()
            .map(|f| [v3(mesh.positions[f[0] as usize]), v3(mesh.positions[f[1] as usize]), v3(mesh.positions[f[2] as usize])])
            .collect();
        let mut order: Vec<usize> = (0..tris.len()).collect();
        let mut nodes = Vec::new();
        if !order.is_empty() {
            Self::build(&tris, &mut order, 0, tris.len(), &mut nodes);
        }
        Self { nodes, order, tris }
    }

    fn build(tris: &[[V3; 3]], order: &mut [usize], start: usize, end: usize, nodes: &mut Vec<BvhNode>) -> usize {
        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];
        for &fi in &order[start..end] {
            for p in &tris[fi] {
                for a in 0..3 {
                    bmin[a] = bmin[a].min(p[a]);
                    bmax[a] = bmax[a].max(p[a]);
                }
            }
        }
        let ni = nodes.len();
        nodes.push(BvhNode { min: bmin, max: bmax, start, len: end - start, left: usize::MAX, right: usize::MAX });
        if end - start <= 8 {
            return ni;
        }
        let ext = [bmax[0] - bmin[0], bmax[1] - bmin[1], bmax[2] - bmin[2]];
        let ax = if ext[0] >= ext[1] && ext[0] >= ext[2] { 0 } else if ext[1] >= ext[2] { 1 } else { 2 };
        let mid = (start + end) / 2;
        order[start..end].select_nth_unstable_by(mid - start, |&i, &j| {
            let ci = tris[i][0][ax] + tris[i][1][ax] + tris[i][2][ax];
            let cj = tris[j][0][ax] + tris[j][1][ax] + tris[j][2][ax];
            ci.total_cmp(&cj)
        });
        let left = Self::build(tris, order, start, mid, nodes);
        let right = Self::build(tris, order, mid, end, nodes);
        nodes[ni].len = 0;
        nodes[ni].left = left;
        nodes[ni].right = right;
        ni
    }

    fn intersect(&self, orig: V3, dir: V3) -> Option<f64> {
        if self.nodes.is_empty() {
            return None;
        }
        let inv_dir = [
            if dir[0].abs() > 1e-18 { 1.0 / dir[0] } else { f64::INFINITY },
            if dir[1].abs() > 1e-18 { 1.0 / dir[1] } else { f64::INFINITY },
            if dir[2].abs() > 1e-18 { 1.0 / dir[2] } else { f64::INFINITY },
        ];
        let mut best = f64::INFINITY;
        let mut stack = vec![0usize];
        while let Some(ni) = stack.pop() {
            let n = &self.nodes[ni];
            if !ray_hits_aabb(orig, inv_dir, n.min, n.max, best) {
                continue;
            }
            if n.len > 0 {
                for &fi in &self.order[n.start..n.start + n.len] {
                    let [a, b, c] = self.tris[fi];
                    if let Some(t) = crate::measure::ray_triangle(orig, dir, a, b, c) {
                        if t < best {
                            best = t;
                        }
                    }
                }
            } else {
                stack.push(n.left);
                stack.push(n.right);
            }
        }
        best.is_finite().then_some(best)
    }
}

/// Per-face wall thickness: cast from each face centroid along the inward
/// (negated outward face normal) direction using a BVH. `None` for faces whose
/// inward ray misses the opposite surface.
pub fn face_thickness(mesh: &Mesh) -> Vec<Option<f64>> {
    let normals = face_normals(mesh);
    let bvh = FaceBvh::new(mesh);
    mesh
        .faces
        .iter()
        .enumerate()
        .map(|(fi, f)| {
            let a = v3(mesh.positions[f[0] as usize]);
            let b = v3(mesh.positions[f[1] as usize]);
            let c = v3(mesh.positions[f[2] as usize]);
            let cen = linalg::scale(linalg::add(linalg::add(a, b), c), 1.0 / 3.0);
            let dir = linalg::normalize(linalg::scale(v3(normals[fi]), -1.0));
            if linalg::norm2(dir) < 1e-18 {
                return None;
            }
            let orig = linalg::add(cen, linalg::scale(dir, 1e-6));
            let t = bvh.intersect(orig, dir)?;
            Some(linalg::dist(cen, linalg::add(orig, linalg::scale(dir, t))))
        })
        .collect()
}

/// Discrete curvature at a vertex.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Curvature {
    /// Gaussian curvature: angle defect over the barycentric mixed area.
    pub gaussian: f64,
    /// Signed mean curvature: half the cotangent-Laplacian magnitude, positive
    /// where the surface bends toward its outward normal.
    pub mean: f64,
    /// Larger principal curvature, `mean + sqrt(mean^2 - gaussian)`.
    pub k1: f64,
    /// Smaller principal curvature, `mean - sqrt(mean^2 - gaussian)`.
    pub k2: f64,
}

fn edge_key(a: usize, b: usize) -> (usize, usize) {
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}

/// Per-vertex discrete principal curvature. Gaussian curvature comes from the
/// angle defect (`2*pi` minus incident face angles, `pi` at a boundary vertex)
/// divided by the barycentric area; mean curvature from the cotangent-weighted
/// Laplacian of position projected on the outward vertex normal. The principal
/// pair are the roots of `k^2 - 2*mean*k + gaussian = 0`. Isolated vertices with
/// no incident face get all-zero curvature.
pub fn principal_curvature(mesh: &Mesh) -> Vec<Curvature> {
    let n = mesh.positions.len();
    let pos: Vec<V3> = mesh.positions.iter().map(|p| v3(*p)).collect();
    let mut area = vec![0.0f64; n];
    let mut angle_sum = vec![0.0f64; n];
    let mut cot: HashMap<(usize, usize), f64> = HashMap::new();
    for f in &mesh.faces {
        let idx = [f[0] as usize, f[1] as usize, f[2] as usize];
        let p = [pos[idx[0]], pos[idx[1]], pos[idx[2]]];
        let fa = 0.5 * linalg::norm(linalg::cross(linalg::sub(p[1], p[0]), linalg::sub(p[2], p[0])));
        for k in 0..3 {
            area[idx[k]] += fa / 3.0;
            let u = linalg::sub(p[(k + 1) % 3], p[k]);
            let v = linalg::sub(p[(k + 2) % 3], p[k]);
            let lu = linalg::norm(u);
            let lv = linalg::norm(v);
            if lu > 1e-12 && lv > 1e-12 {
                angle_sum[idx[k]] += (linalg::dot(u, v) / (lu * lv)).clamp(-1.0, 1.0).acos();
            }
            // the angle at this corner is opposite the edge joining the other two
            let cr = linalg::norm(linalg::cross(u, v));
            if cr > 1e-12 {
                let c = linalg::dot(u, v) / cr;
                *cot.entry(edge_key(idx[(k + 1) % 3], idx[(k + 2) % 3])).or_insert(0.0) += c;
            }
        }
    }
    let mut boundary = vec![false; n];
    for (a, b) in crate::boundary_edges(mesh) {
        if (a as usize) < n {
            boundary[a as usize] = true;
        }
        if (b as usize) < n {
            boundary[b as usize] = true;
        }
    }
    let vn = angle_weighted(mesh);
    let adj = crate::adjacency(mesh);
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        if area[i] <= 1e-12 || angle_sum[i] <= 0.0 {
            out.push(Curvature { gaussian: 0.0, mean: 0.0, k1: 0.0, k2: 0.0 });
            continue;
        }
        let a = area[i];
        let full = if boundary[i] { std::f64::consts::PI } else { 2.0 * std::f64::consts::PI };
        let gaussian = (full - angle_sum[i]) / a;
        let mut lap = [0.0f64; 3];
        for &j in &adj[i] {
            let w = cot.get(&edge_key(i, j)).copied().unwrap_or(0.0);
            lap = linalg::add(lap, linalg::scale(linalg::sub(pos[j], pos[i]), w));
        }
        let hn = linalg::scale(lap, 1.0 / (2.0 * a));
        let mean = -0.5 * linalg::dot(hn, v3(vn[i]));
        let disc = (mean * mean - gaussian).max(0.0).sqrt();
        out.push(Curvature { gaussian, mean, k1: mean + disc, k2: mean - disc });
    }
    out
}

struct State {
    dist: f64,
    vertex: usize,
}

impl PartialEq for State {
    fn eq(&self, other: &Self) -> bool {
        self.dist == other.dist && self.vertex == other.vertex
    }
}

impl Eq for State {}

impl Ord for State {
    fn cmp(&self, other: &Self) -> Ordering {
        self.dist.total_cmp(&other.dist).then(self.vertex.cmp(&other.vertex))
    }
}

impl PartialOrd for State {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Approximate geodesic distance from `source` to every vertex: Dijkstra shortest
/// paths over the edge graph weighted by Euclidean edge length. The source gets
/// 0, unreachable vertices get `f64::INFINITY`. An out-of-range source yields all
/// `INFINITY`. This is a graph geodesic, so it overestimates true surface distance
/// on coarse meshes and converges as the mesh is refined.
pub fn geodesic_distance(mesh: &Mesh, source: usize) -> Vec<f64> {
    let n = mesh.positions.len();
    let mut dist = vec![f64::INFINITY; n];
    if source >= n {
        return dist;
    }
    let pos: Vec<V3> = mesh.positions.iter().map(|p| v3(*p)).collect();
    let adj = crate::adjacency(mesh);
    dist[source] = 0.0;
    let mut heap = BinaryHeap::new();
    heap.push(Reverse(State { dist: 0.0, vertex: source }));
    while let Some(Reverse(State { dist: d, vertex: u })) = heap.pop() {
        if d > dist[u] {
            continue;
        }
        for &v in &adj[u] {
            let nd = d + linalg::dist(pos[u], pos[v]);
            if nd < dist[v] {
                dist[v] = nd;
                heap.push(Reverse(State { dist: nd, vertex: v }));
            }
        }
    }
    dist
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Closed box [0,1] x [0,1] x [0,t], outward-facing triangles.
    fn slab(t: f32) -> Mesh {
        let p = vec![
            [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
            [0.0, 0.0, t], [1.0, 0.0, t], [1.0, 1.0, t], [0.0, 1.0, t],
        ];
        let f = vec![
            [0, 2, 1], [0, 3, 2], // bottom (-z)
            [4, 5, 6], [4, 6, 7], // top (+z)
            [0, 1, 5], [0, 5, 4], // front (-y)
            [2, 3, 7], [2, 7, 6], // back (+y)
            [0, 4, 7], [0, 7, 3], // left (-x)
            [1, 2, 6], [1, 6, 5], // right (+x)
        ];
        Mesh { positions: p, normals: None, colors: None, uvs: None, faces: f }
    }

    #[test]
    fn thickness_of_slab_top_is_height() {
        let m = slab(0.2);
        let th = face_thickness(&m);
        // top face centroids cast down to the bottom: thickness 0.2
        assert!((th[2].unwrap() - 0.2).abs() < 1e-5, "top {:?}", th[2]);
        assert!((th[3].unwrap() - 0.2).abs() < 1e-5, "top {:?}", th[3]);
        // bottom faces cast up to the top: also 0.2
        assert!((th[0].unwrap() - 0.2).abs() < 1e-5);
        // right face casts across to the left: thickness 1.0
        assert!((th[10].unwrap() - 1.0).abs() < 1e-5, "side {:?}", th[10]);
    }

    #[test]
    fn thickness_open_mesh_misses() {
        // a single quad has no opposite wall
        let m = Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 2, 1], [0, 3, 2]],
        };
        assert!(face_thickness(&m).iter().all(|t| t.is_none()));
        assert!(thickness_at(&m, [0.5, 0.5, 0.0], [0.0, 0.0, 0.0]).is_none());
    }

    /// Open cylinder of radius 1 about the z axis, `seg` segments, two rings at
    /// z = 0 and z = 2, outward-facing side quads split into triangles.
    fn cylinder(seg: usize) -> Mesh {
        let mut positions = Vec::new();
        for ring in 0..2 {
            let z = ring as f32 * 2.0;
            for s in 0..seg {
                let a = 2.0 * std::f32::consts::PI * s as f32 / seg as f32;
                positions.push([a.cos(), a.sin(), z]);
            }
        }
        let mut faces = Vec::new();
        for s in 0..seg {
            let t = (s + 1) % seg;
            let b0 = s as u32;
            let b1 = t as u32;
            let t0 = (seg + s) as u32;
            let t1 = (seg + t) as u32;
            // outward winding: bottom ring then top ring
            faces.push([b0, b1, t1]);
            faces.push([b0, t1, t0]);
        }
        Mesh { positions, normals: None, colors: None, uvs: None, faces }
    }

    #[test]
    fn cylinder_curvature_is_developable() {
        let seg = 64;
        let m = cylinder(seg);
        let cur = principal_curvature(&m);
        // interior side vertices (skip the two boundary rings' seam duplicates):
        // Gaussian ~ 0, mean ~ 1/(2r) = 0.5, principal pair ~ (1, 0)
        let mut checked = 0;
        for c in &cur {
            if c.gaussian.abs() < 0.05 && (c.mean - 0.5).abs() < 0.05 {
                assert!((c.k1 - 1.0).abs() < 0.1, "k1 {}", c.k1);
                assert!(c.k2.abs() < 0.1, "k2 {}", c.k2);
                checked += 1;
            }
        }
        assert!(checked > seg, "only {} vertices matched", checked);
        // every vertex is near-developable: Gaussian stays small
        for c in &cur {
            assert!(c.gaussian.abs() < 0.1, "gauss {}", c.gaussian);
        }
    }

    #[test]
    fn flat_interior_vertex_has_zero_curvature() {
        // a flat hexagon fan: the center is an interior vertex with a full 2*pi
        // incident angle, so both Gaussian and mean curvature vanish there.
        let mut positions = vec![[0.0f32, 0.0, 0.0]];
        for s in 0..6 {
            let a = 2.0 * std::f32::consts::PI * s as f32 / 6.0;
            positions.push([a.cos(), a.sin(), 0.0]);
        }
        let faces = (0..6u32).map(|s| [0, 1 + s, 1 + (s + 1) % 6]).collect();
        let m = Mesh { positions, normals: None, colors: None, uvs: None, faces };
        let c = principal_curvature(&m)[0];
        assert!(c.gaussian.abs() < 1e-9, "gauss {}", c.gaussian);
        assert!(c.mean.abs() < 1e-9, "mean {}", c.mean);
        assert!(c.k1.abs() < 1e-9 && c.k2.abs() < 1e-9);
    }

    fn quad() -> Mesh {
        Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 1, 2], [0, 2, 3]],
        }
    }

    #[test]
    fn geodesic_on_quad_uses_diagonal() {
        let m = quad();
        let d = geodesic_distance(&m, 0);
        assert_eq!(d[0], 0.0);
        assert!((d[1] - 1.0).abs() < 1e-9);
        assert!((d[3] - 1.0).abs() < 1e-9);
        // vertex 2 is reached by the diagonal edge, shorter than two unit edges
        assert!((d[2] - 2.0f64.sqrt()).abs() < 1e-9, "d2 {}", d[2]);
    }

    #[test]
    fn geodesic_unreachable_is_infinity() {
        let mut m = quad();
        // a disconnected fifth vertex
        m.positions.push([5.0, 5.0, 5.0]);
        let d = geodesic_distance(&m, 0);
        assert!(d[4].is_infinite());
        assert!(geodesic_distance(&m, 99).iter().all(|x| x.is_infinite()));
    }
}

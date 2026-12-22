//! Quadric error metric (QEM) mesh simplification by greedy edge collapse.
//!
//! Each vertex accumulates the sum of squared-distance planes of its incident
//! faces; an edge collapse picks the position minimising the combined quadric
//! and is ordered by its error. Independent hand-rolled implementation.

use std::cmp::Ordering;
use std::collections::{BTreeSet, BinaryHeap};
use std::collections::hash_map::Entry;
use std::collections::HashMap;
use volpe_geom::linalg::{self, Mat3, V3};
use volpe_io::Mesh;

/// Symmetric 4x4 quadric stored as 10 floats:
/// [a00, a01, a02, a03, a11, a12, a13, a22, a23, a33].
type Quadric = [f64; 10];

fn plane_quadric(n: V3, d: f64) -> Quadric {
    let [x, y, z] = n;
    [
        x * x, x * y, x * z, x * d,
        y * y, y * z, y * d,
        z * z, z * d,
        d * d,
    ]
}

fn add_quadric(a: &Quadric, b: &Quadric) -> Quadric {
    let mut r = [0.0; 10];
    for i in 0..10 {
        r[i] = a[i] + b[i];
    }
    r
}

fn quadric_error(q: &Quadric, x: f64, y: f64, z: f64) -> f64 {
    q[0] * x * x + 2.0 * q[1] * x * y + 2.0 * q[2] * x * z + 2.0 * q[3] * x
        + q[4] * y * y + 2.0 * q[5] * y * z + 2.0 * q[6] * y
        + q[7] * z * z + 2.0 * q[8] * z + q[9]
}

/// Position minimising the quadric, falling back to the cheaper of the two
/// endpoints or their midpoint when the system is singular.
fn optimal_position(q: &Quadric, pa: V3, pb: V3) -> V3 {
    let m: Mat3 = [
        [q[0], q[1], q[2]],
        [q[1], q[4], q[5]],
        [q[2], q[5], q[7]],
    ];
    let b: V3 = [-q[3], -q[6], -q[8]];
    let mid = linalg::scale(linalg::add(pa, pb), 0.5);
    let edge_len = linalg::dist(pa, pb).max(1e-12);
    if let Some(x) = linalg::solve3(&m, b) {
        if x.iter().all(|v| v.is_finite()) && linalg::dist(x, mid) <= 2.0 * edge_len {
            return x;
        }
    }
    let mut best = pa;
    let mut best_e = quadric_error(q, pa[0], pa[1], pa[2]);
    for cand in [pb, mid] {
        let e = quadric_error(q, cand[0], cand[1], cand[2]);
        if e < best_e {
            best_e = e;
            best = cand;
        }
    }
    best
}

fn v3(p: [f32; 3]) -> V3 {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

struct Candidate {
    cost: f64,
    a: usize,
    b: usize,
    va: u64,
    vb: u64,
}

impl PartialEq for Candidate {
    fn eq(&self, other: &Self) -> bool {
        self.cost == other.cost
    }
}
impl Eq for Candidate {}
impl Ord for Candidate {
    fn cmp(&self, other: &Self) -> Ordering {
        self.cost.total_cmp(&other.cost)
    }
}
impl PartialOrd for Candidate {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn lerp_t(a: V3, b: V3, target: V3) -> f64 {
    let ab = linalg::sub(b, a);
    let len2 = linalg::norm2(ab);
    if len2 > 1e-24 {
        (linalg::dot(linalg::sub(target, a), ab) / len2).clamp(0.0, 1.0)
    } else {
        0.5
    }
}

fn link_and_flip_ok(
    a: usize,
    b: usize,
    target: V3,
    neighbors: &[BTreeSet<usize>],
    vert_faces: &[Vec<usize>],
    faces: &[[u32; 3]],
    face_alive: &[bool],
    cur_pos: &[V3],
) -> bool {
    let mut shared_faces = 0usize;
    for &fi in &vert_faces[a] {
        if !face_alive[fi] {
            continue;
        }
        let f = faces[fi];
        let touches_b = f[0] as usize == b || f[1] as usize == b || f[2] as usize == b;
        if touches_b {
            shared_faces += 1;
            continue;
        }
        let p = [cur_pos[f[0] as usize], cur_pos[f[1] as usize], cur_pos[f[2] as usize]];
        let old_n = linalg::cross(linalg::sub(p[1], p[0]), linalg::sub(p[2], p[0]));
        let q = f.map(|v| if v as usize == a { target } else { cur_pos[v as usize] });
        let new_n = linalg::cross(linalg::sub(q[1], q[0]), linalg::sub(q[2], q[0]));
        let lo = linalg::norm(old_n);
        let ln = linalg::norm(new_n);
        if lo > 1e-12 && ln > 1e-12 && linalg::dot(old_n, new_n) < 0.2 * lo * ln {
            return false;
        }
    }
    for &fi in &vert_faces[b] {
        if !face_alive[fi] {
            continue;
        }
        let f = faces[fi];
        if f[0] as usize == a || f[1] as usize == a || f[2] as usize == a {
            continue;
        }
        let p = [cur_pos[f[0] as usize], cur_pos[f[1] as usize], cur_pos[f[2] as usize]];
        let old_n = linalg::cross(linalg::sub(p[1], p[0]), linalg::sub(p[2], p[0]));
        let q = f.map(|v| if v as usize == b { target } else { cur_pos[v as usize] });
        let new_n = linalg::cross(linalg::sub(q[1], q[0]), linalg::sub(q[2], q[0]));
        let lo = linalg::norm(old_n);
        let ln = linalg::norm(new_n);
        if lo > 1e-12 && ln > 1e-12 && linalg::dot(old_n, new_n) < 0.2 * lo * ln {
            return false;
        }
    }
    let common_neighbors = neighbors[a].iter().filter(|n| neighbors[b].contains(n)).count();
    common_neighbors == shared_faces
}

/// Simplifies the mesh toward `target_faces` faces by QEM edge collapse.
/// A target at or above the current face count leaves the mesh unchanged.
pub fn quadric(mesh: &Mesh, target_faces: usize) -> Mesh {
    let nf = mesh.faces.len();
    if target_faces >= nf || nf == 0 {
        return mesh.clone();
    }
    let nv = mesh.positions.len();
    let pos: Vec<V3> = mesh.positions.iter().map(|&p| v3(p)).collect();

    // per-vertex quadrics from incident face planes + boundary constraint planes
    let mut quadrics: Vec<Quadric> = vec![[0.0; 10]; nv];
    let mut edge_faces: HashMap<(usize, usize), Vec<V3>> = HashMap::new();
    for f in &mesh.faces {
        let a = pos[f[0] as usize];
        let b = pos[f[1] as usize];
        let c = pos[f[2] as usize];
        let n = linalg::normalize(linalg::cross(linalg::sub(b, a), linalg::sub(c, a)));
        if linalg::norm2(n) < 1e-20 {
            continue;
        }
        let d = -linalg::dot(n, a);
        let k = plane_quadric(n, d);
        for &v in f {
            quadrics[v as usize] = add_quadric(&quadrics[v as usize], &k);
        }
        for i in 0..3 {
            let u = f[i] as usize;
            let v = f[(i + 1) % 3] as usize;
            let key = if u < v { (u, v) } else { (v, u) };
            edge_faces.entry(key).or_default().push(n);
        }
    }
    for ((u, v), fns) in edge_faces {
        if fns.len() == 1 {
            let ev = linalg::sub(pos[v], pos[u]);
            let bn = linalg::normalize(linalg::cross(ev, fns[0]));
            if linalg::norm2(bn) > 1e-20 {
                let bq = plane_quadric(bn, -linalg::dot(bn, pos[u]));
                let w = 10.0;
                for i in 0..10 {
                    quadrics[u][i] += w * bq[i];
                    quadrics[v][i] += w * bq[i];
                }
            }
        }
    }

    let mut alive = vec![true; nv];
    let mut version = vec![0u64; nv];
    let mut neighbors: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); nv];
    let mut vert_faces: Vec<Vec<usize>> = vec![Vec::new(); nv];
    let mut faces: Vec<[u32; 3]> = mesh.faces.clone();
    let mut face_alive = vec![true; nf];
    let mut live_faces = nf;
    for (fi, f) in faces.iter().enumerate() {
        for &v in f {
            vert_faces[v as usize].push(fi);
        }
        for k in 0..3 {
            let a = f[k] as usize;
            let b = f[(k + 1) % 3] as usize;
            if a != b {
                neighbors[a].insert(b);
                neighbors[b].insert(a);
            }
        }
    }

    let mut heap: BinaryHeap<std::cmp::Reverse<Candidate>> = BinaryHeap::new();
    let push_edge = |heap: &mut BinaryHeap<std::cmp::Reverse<Candidate>>,
                         quadrics: &[Quadric],
                         pos: &[V3],
                         version: &[u64],
                         a: usize,
                         b: usize| {
        if a == b {
            return;
        }
        let (a, b) = if a < b { (a, b) } else { (b, a) };
        let q = add_quadric(&quadrics[a], &quadrics[b]);
        let target = optimal_position(&q, pos[a], pos[b]);
        let cost = quadric_error(&q, target[0], target[1], target[2]).max(0.0);
        heap.push(std::cmp::Reverse(Candidate { cost, a, b, va: version[a], vb: version[b] }));
    };

    for a in 0..nv {
        for &b in &neighbors[a] {
            if a < b {
                push_edge(&mut heap, &quadrics, &pos, &version, a, b);
            }
        }
    }

    let mut cur_pos = pos;
    let mut cur_nrm = mesh.normals.as_ref().map(|ns| ns.iter().map(|&n| v3(n)).collect::<Vec<_>>());
    let mut cur_col = mesh.colors.as_ref().map(|cs| {
        cs.iter()
            .map(|&c| [f64::from(c[0]), f64::from(c[1]), f64::from(c[2])])
            .collect::<Vec<_>>()
    });
    let mut cur_uv = mesh.uvs.as_ref().map(|us| {
        us.iter()
            .map(|&u| [f64::from(u[0]), f64::from(u[1])])
            .collect::<Vec<_>>()
    });

    while live_faces > target_faces {
        let Some(std::cmp::Reverse(c)) = heap.pop() else { break };
        let (a, b) = (c.a, c.b);
        if !alive[a] || !alive[b] || version[a] != c.va || version[b] != c.vb {
            continue;
        }
        if !neighbors[a].contains(&b) {
            continue;
        }
        let q = add_quadric(&quadrics[a], &quadrics[b]);
        let target = optimal_position(&q, cur_pos[a], cur_pos[b]);
        if !link_and_flip_ok(a, b, target, &neighbors, &vert_faces, &faces, &face_alive, &cur_pos) {
            continue;
        }

        let t = lerp_t(cur_pos[a], cur_pos[b], target);
        if let Some(ns) = cur_nrm.as_mut() {
            ns[a] = linalg::normalize(linalg::add(linalg::scale(ns[a], 1.0 - t), linalg::scale(ns[b], t)));
        }
        if let Some(cs) = cur_col.as_mut() {
            for i in 0..3 {
                cs[a][i] = cs[a][i] + t * (cs[b][i] - cs[a][i]);
            }
        }
        if let Some(us) = cur_uv.as_mut() {
            for i in 0..2 {
                us[a][i] = us[a][i] + t * (us[b][i] - us[a][i]);
            }
        }
        cur_pos[a] = target;
        quadrics[a] = q;
        alive[b] = false;

        // rewrite only faces incident to b via vert_faces[b]
        let b_faces = std::mem::take(&mut vert_faces[b]);
        for fi in b_faces {
            if !face_alive[fi] {
                continue;
            }
            let f = &mut faces[fi];
            for v in f.iter_mut() {
                if *v as usize == b {
                    *v = a as u32;
                }
            }
            if f[0] == f[1] || f[1] == f[2] || f[0] == f[2] {
                face_alive[fi] = false;
                live_faces -= 1;
            } else {
                vert_faces[a].push(fi);
            }
        }
        vert_faces[a].retain(|&fi| face_alive[fi]);

        // merge neighbourhoods from b into a without invalidating n's other edges
        let b_neighbors = std::mem::take(&mut neighbors[b]);
        for n in b_neighbors {
            neighbors[n].remove(&b);
            if n != a {
                neighbors[n].insert(a);
                neighbors[a].insert(n);
            }
        }
        neighbors[a].remove(&b);
        version[a] += 1;
        version[b] += 1;
        for &n in &neighbors[a] {
            push_edge(&mut heap, &quadrics, &cur_pos, &version, a, n);
        }
    }

    // compact surviving vertices and faces
    let mut remap: HashMap<usize, u32> = HashMap::new();
    let mut positions = Vec::new();
    let mut out_normals = Vec::new();
    let mut out_colors = Vec::new();
    let mut out_uvs = Vec::new();
    for v in 0..nv {
        if alive[v] {
            if let Entry::Vacant(e) = remap.entry(v) {
                let p = cur_pos[v];
                e.insert(positions.len() as u32);
                positions.push([p[0] as f32, p[1] as f32, p[2] as f32]);
                if let Some(ns) = &cur_nrm {
                    out_normals.push([ns[v][0] as f32, ns[v][1] as f32, ns[v][2] as f32]);
                }
                if let Some(cs) = &cur_col {
                    out_colors.push([
                        cs[v][0].round().clamp(0.0, 255.0) as u8,
                        cs[v][1].round().clamp(0.0, 255.0) as u8,
                        cs[v][2].round().clamp(0.0, 255.0) as u8,
                    ]);
                }
                if let Some(us) = &cur_uv {
                    out_uvs.push([us[v][0] as f32, us[v][1] as f32]);
                }
            }
        }
    }
    let mut out_faces = Vec::new();
    for fi in 0..nf {
        if face_alive[fi] {
            let f = faces[fi];
            let na = remap[&(f[0] as usize)];
            let nb = remap[&(f[1] as usize)];
            let nc = remap[&(f[2] as usize)];
            if na != nb && nb != nc && na != nc {
                out_faces.push([na, nb, nc]);
            }
        }
    }
    Mesh {
        positions,
        normals: cur_nrm.map(|_| out_normals),
        colors: cur_col.map(|_| out_colors),
        uvs: cur_uv.map(|_| out_uvs),
        faces: out_faces,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A regular grid of `n x n` cells in the z=0 plane (2 triangles per cell).
    fn grid(n: usize) -> Mesh {
        let side = n + 1;
        let mut positions = Vec::new();
        for j in 0..side {
            for i in 0..side {
                positions.push([i as f32, j as f32, 0.0]);
            }
        }
        let mut faces = Vec::new();
        for j in 0..n {
            for i in 0..n {
                let a = (j * side + i) as u32;
                let b = a + 1;
                let c = a + side as u32;
                let d = c + 1;
                faces.push([a, b, d]);
                faces.push([a, d, c]);
            }
        }
        Mesh { positions, normals: None, colors: None, uvs: None, faces }
    }

    #[test]
    fn reduces_face_count() {
        let m = grid(8); // 128 faces
        let s = quadric(&m, 32);
        assert!(s.faces.len() <= 40, "faces {}", s.faces.len());
        assert!(s.faces.len() < m.faces.len());
        s.validate().expect("simplified mesh valid");
    }

    #[test]
    fn planar_grid_stays_planar() {
        let m = grid(6);
        let s = quadric(&m, 20);
        // collapsing a flat surface keeps every vertex on z=0
        for p in &s.positions {
            assert!(p[2].abs() < 1e-4, "z {}", p[2]);
        }
    }

    #[test]
    fn target_above_count_is_identity() {
        let m = grid(3);
        let s = quadric(&m, 1000);
        assert_eq!(s.faces.len(), m.faces.len());
        assert_eq!(s.positions.len(), m.positions.len());
    }

    #[test]
    fn indices_in_range() {
        let m = grid(5);
        let s = quadric(&m, 10);
        for f in &s.faces {
            for &v in f {
                assert!((v as usize) < s.positions.len());
            }
        }
    }
}

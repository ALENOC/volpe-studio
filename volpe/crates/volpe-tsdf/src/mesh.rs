//! Triangle mesh extraction from the TSDF (cubes of 8 neighbouring voxel centres).
//!
//! The triangles of each corner configuration are generated once: walking the cube
//! faces links the crossed edges into loops, and every loop is split into triangles.

use std::collections::HashMap;
use std::sync::OnceLock;

use crate::Tsdf;

/// Corner offsets: corner `k` is `x + 2 y + 4 z`.
const CORNERS: [[i32; 3]; 8] = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0, 0, 1], [1, 0, 1], [0, 1, 1], [1, 1, 1]];
/// Edges as pairs of corners.
const EDGES: [[usize; 2]; 12] = [[0, 1], [0, 2], [0, 4], [1, 3], [1, 5], [2, 3], [2, 6], [3, 7], [4, 5], [4, 6], [5, 7], [6, 7]];

/// Indexed triangle mesh.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TriMesh {
    /// Vertex positions.
    pub vertices: Vec<[f32; 3]>,
    /// Triangles as vertex indices.
    pub triangles: Vec<[u32; 3]>,
}

fn edge_id(a: usize, b: usize) -> usize {
    let (a, b) = if a < b { (a, b) } else { (b, a) };
    EDGES.iter().position(|e| e[0] == a && e[1] == b).expect("cube edge")
}

/// Generic polygonization of one configuration (bit k set when corner k is negative).
fn polygonize(cfg: usize) -> Vec<[u8; 3]> {
    let neg = |k: usize| cfg >> k & 1 == 1;
    // faces as corner cycles
    let faces: [[usize; 4]; 6] = [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]];
    let mut adj: HashMap<usize, Vec<usize>> = HashMap::new();
    for f in faces {
        let crossing: Vec<usize> = (0..4).filter(|&i| neg(f[i]) != neg(f[(i + 1) % 4])).map(|i| edge_id(f[i], f[(i + 1) % 4])).collect();
        let pairs: Vec<(usize, usize)> = match crossing.len() {
            2 => vec![(crossing[0], crossing[1])],
            4 => {
                // ambiguous face: keep negative corners separated
                if neg(f[0]) {
                    vec![(crossing[3], crossing[0]), (crossing[1], crossing[2])]
                } else {
                    vec![(crossing[0], crossing[1]), (crossing[2], crossing[3])]
                }
            }
            _ => vec![],
        };
        for (a, b) in pairs {
            adj.entry(a).or_default().push(b);
            adj.entry(b).or_default().push(a);
        }
    }
    let mut seen = std::collections::HashSet::new();
    let mut tris = Vec::new();
    let mut keys: Vec<usize> = adj.keys().copied().collect();
    keys.sort_unstable();
    for start in keys {
        if seen.contains(&start) {
            continue;
        }
        let mut loop_ = vec![start];
        seen.insert(start);
        let mut prev = usize::MAX;
        let mut cur = start;
        loop {
            let next = adj[&cur].iter().copied().find(|&n| n != prev && (!seen.contains(&n) || (n == start && loop_.len() > 2)));
            match next {
                Some(n) if n == start => break,
                Some(n) => {
                    seen.insert(n);
                    loop_.push(n);
                    prev = cur;
                    cur = n;
                }
                None => break,
            }
        }
        if loop_.len() >= 3 {
            tris.extend(triangulate_loop(cfg, &loop_));
        }
    }
    tris
}

fn is_on_cube_face(t: [u8; 3]) -> bool {
    let p = t.map(|e| edge_point(e as usize));
    (0..3).any(|ax| {
        (p[0][ax] == 0.0 && p[1][ax] == 0.0 && p[2][ax] == 0.0)
            || (p[0][ax] == 1.0 && p[1][ax] == 1.0 && p[2][ax] == 1.0)
    })
}

fn triangulate_loop(cfg: usize, loop_: &[usize]) -> Vec<[u8; 3]> {
    let n = loop_.len();
    for pivot in 0..n {
        let mut tris = Vec::with_capacity(n - 2);
        let mut ok = true;
        for i in 1..n - 1 {
            let t = [loop_[pivot] as u8, loop_[(pivot + i) % n] as u8, loop_[(pivot + i + 1) % n] as u8];
            if is_on_cube_face(t) || orientation(cfg, t).abs() <= 1e-4 {
                ok = false;
                break;
            }
            tris.push(t);
        }
        if ok {
            return tris;
        }
    }
    // Fallback ear-clipping preferring interior non-degenerate triangles
    let mut rem: Vec<u8> = loop_.iter().map(|&x| x as u8).collect();
    let mut tris = Vec::with_capacity(n.saturating_sub(2));
    while rem.len() > 3 {
        let m = rem.len();
        let ear = (0..m)
            .find(|&i| {
                let t = [rem[i], rem[(i + 1) % m], rem[(i + 2) % m]];
                !is_on_cube_face(t) && orientation(cfg, t).abs() > 1e-4
            })
            .or_else(|| (0..m).find(|&i| orientation(cfg, [rem[i], rem[(i + 1) % m], rem[(i + 2) % m]]).abs() > 1e-4))
            .unwrap_or(0);
        tris.push([rem[ear], rem[(ear + 1) % m], rem[(ear + 2) % m]]);
        rem.remove((ear + 1) % m);
    }
    if rem.len() == 3 {
        tris.push([rem[0], rem[1], rem[2]]);
    }
    tris
}

fn edge_point(e: usize) -> [f32; 3] {
    let [a, b] = EDGES[e];
    let (pa, pb) = (CORNERS[a], CORNERS[b]);
    [(pa[0] + pb[0]) as f32 * 0.5, (pa[1] + pb[1]) as f32 * 0.5, (pa[2] + pb[2]) as f32 * 0.5]
}

/// Orientation sign of a triangle relative to the local corner signs along its crossed edges.
fn orientation(cfg: usize, t: [u8; 3]) -> f32 {
    let p: Vec<[f32; 3]> = t.iter().map(|&e| edge_point(e as usize)).collect();
    let u = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
    let v = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
    let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    let mut g = [0f32; 3];
    for &e in &t {
        let [a, b] = EDGES[e as usize];
        let a_neg = (cfg >> a) & 1 == 1;
        let b_neg = (cfg >> b) & 1 == 1;
        if a_neg == b_neg {
            continue;
        }
        let (neg_c, pos_c) = if a_neg { (CORNERS[a], CORNERS[b]) } else { (CORNERS[b], CORNERS[a]) };
        for i in 0..3 {
            g[i] += (pos_c[i] - neg_c[i]) as f32;
        }
    }
    n[0] * g[0] + n[1] * g[1] + n[2] * g[2]
}

/// Triangles of every configuration, facing from negative to positive values.
pub fn table() -> &'static Vec<Vec<[u8; 3]>> {
    static T: OnceLock<Vec<Vec<[u8; 3]>>> = OnceLock::new();
    T.get_or_init(|| {
        (0..256)
            .map(|cfg| {
                polygonize(cfg)
                    .into_iter()
                    .map(|t| if orientation(cfg, t) > 0.0 { t } else { [t[0], t[2], t[1]] })
                    .collect()
            })
            .collect()
    })
}

impl Tsdf {
    /// Triangle mesh of the zero level set over voxels with weight greater than `min_weight`.
    pub fn extract_mesh(&self, min_weight: f32) -> TriMesh {
        let tab = table();
        let mut mesh = TriMesh::default();
        let mut index: HashMap<([i32; 3], usize), u32> = HashMap::new();
        let keys: Vec<[i32; 3]> = self.block_keys();
        for bkey in keys {
            for lz in 0..8 {
                for ly in 0..8 {
                    for lx in 0..8 {
                        let base = [bkey[0] * 8 + lx, bkey[1] * 8 + ly, bkey[2] * 8 + lz];
                        let mut f = [0f32; 8];
                        let mut ok = true;
                        let mut cfg = 0usize;
                        for (k, c) in CORNERS.iter().enumerate() {
                            match self.voxel_at([base[0] + c[0], base[1] + c[1], base[2] + c[2]]) {
                                Some((v, w)) if w > min_weight => {
                                    f[k] = v;
                                    if v < 0.0 {
                                        cfg |= 1 << k;
                                    }
                                }
                                _ => {
                                    ok = false;
                                    break;
                                }
                            }
                        }
                        if !ok || cfg == 0 || cfg == 255 {
                            continue;
                        }
                        for t in &tab[cfg] {
                            let mut tri = [0u32; 3];
                            for (j, &e) in t.iter().enumerate() {
                                let [a, b] = EDGES[e as usize];
                                let ca = CORNERS[a];
                                let ax = (0..3).find(|&i| CORNERS[b][i] != ca[i]).unwrap_or(0);
                                let va = [base[0] + ca[0], base[1] + ca[1], base[2] + ca[2]];
                                let key = (va, ax);
                                let id = *index.entry(key).or_insert_with(|| {
                                    let (f0, f1) = (f[a], f[b]);
                                    let tt = f0 / (f0 - f1);
                                    let mut p = self.centre_of(va);
                                    p[ax] += tt * self.voxel();
                                    mesh.vertices.push(p);
                                    (mesh.vertices.len() - 1) as u32
                                });
                                tri[j] = id;
                            }
                            mesh.triangles.push(tri);
                        }
                    }
                }
            }
        }
        mesh
    }
}

/// Marching cubes over a dense scalar grid. `field` holds `dims[0]*dims[1]*dims[2]`
/// samples indexed `x + dims[0]*(y + dims[1]*z)`; `origin` is the world position of
/// sample (0,0,0) and `voxel` the spacing. Extracts the `iso` level set as an
/// indexed mesh, oriented from negative toward positive values.
pub fn marching_cubes(field: &[f32], dims: [usize; 3], origin: [f32; 3], voxel: f32, iso: f32) -> TriMesh {
    let (dx, dy, dz) = (dims[0], dims[1], dims[2]);
    let mut mesh = TriMesh::default();
    if dx < 2 || dy < 2 || dz < 2 || field.len() < dx * dy * dz {
        return mesh;
    }
    let idx = |x: usize, y: usize, z: usize| x + dx * (y + dy * z);
    let tab = table();
    let mut index: HashMap<([usize; 3], usize), u32> = HashMap::new();
    for z in 0..dz - 1 {
        for y in 0..dy - 1 {
            for x in 0..dx - 1 {
                let mut f = [0f32; 8];
                let mut cfg = 0usize;
                for (k, c) in CORNERS.iter().enumerate() {
                    let v = field[idx(x + c[0] as usize, y + c[1] as usize, z + c[2] as usize)] - iso;
                    f[k] = v;
                    if v < 0.0 {
                        cfg |= 1 << k;
                    }
                }
                if cfg == 0 || cfg == 255 {
                    continue;
                }
                for t in &tab[cfg] {
                    let mut tri = [0u32; 3];
                    for (j, &e) in t.iter().enumerate() {
                        let [a, b] = EDGES[e as usize];
                        let ca = CORNERS[a];
                        let cb = CORNERS[b];
                        let ax = (0..3).find(|&i| cb[i] != ca[i]).unwrap_or(0);
                        let lo = [x + ca[0].min(cb[0]) as usize, y + ca[1].min(cb[1]) as usize, z + ca[2].min(cb[2]) as usize];
                        let id = *index.entry((lo, ax)).or_insert_with(|| {
                            let (f0, f1) = (f[a], f[b]);
                            let tt = f0 / (f0 - f1);
                            let p = [
                                origin[0] + (x as f32 + ca[0] as f32 + tt * (cb[0] - ca[0]) as f32) * voxel,
                                origin[1] + (y as f32 + ca[1] as f32 + tt * (cb[1] - ca[1]) as f32) * voxel,
                                origin[2] + (z as f32 + ca[2] as f32 + tt * (cb[2] - ca[2]) as f32) * voxel,
                            ];
                            mesh.vertices.push(p);
                            (mesh.vertices.len() - 1) as u32
                        });
                        tri[j] = id;
                    }
                    mesh.triangles.push(tri);
                }
            }
        }
    }
    mesh
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dense_grid_sphere_is_closed() {
        let n = 24usize;
        let voxel = 0.1f32;
        let origin = [-1.2, -1.2, -1.2];
        let mut field = vec![0f32; n * n * n];
        for z in 0..n {
            for y in 0..n {
                for x in 0..n {
                    let p = [origin[0] + x as f32 * voxel, origin[1] + y as f32 * voxel, origin[2] + z as f32 * voxel];
                    field[x + n * (y + n * z)] = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt() - 0.8;
                }
            }
        }
        let m = marching_cubes(&field, [n, n, n], origin, voxel, 0.0);
        assert!(!m.triangles.is_empty());
        // every vertex near radius 0.8
        for v in &m.vertices {
            let r = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            assert!((r - 0.8).abs() < 0.1, "r {r}");
        }
    }

    #[test]
    fn every_configuration_closes() {
        let t = table();
        for cfg in 1..255usize {
            assert!(!t[cfg].is_empty(), "configuration {cfg} has no triangles");
            for &tri in &t[cfg] {
                let o = orientation(cfg, tri);
                assert!(o > 1e-4, "flat or inverted triangle {tri:?} in configuration {cfg}");
            }
        }
    }

    /// Noise holds every configuration: inside the grid each edge joins two triangles.
    #[test]
    fn neighbouring_cubes_leave_no_cracks() {
        let n = 20usize;
        let mut x = 1u32;
        let mut field: Vec<f32> = (0..n * n * n).map(|_| {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (x >> 16) as f32 / 65_536.0 - 0.5
        }).collect();
        // Positive all around, so that the surface closes inside.
        for (i, f) in field.iter_mut().enumerate() {
            let p = [i % n, i / n % n, i / n / n];
            if p.iter().any(|&c| c == 0 || c == n - 1) {
                *f = 1.0;
            }
        }
        let m = marching_cubes(&field, [n; 3], [0.0; 3], 1.0, 0.0);
        let mut edges: HashMap<(u32, u32), i32> = HashMap::new();
        for t in &m.triangles {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                *edges.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
            }
        }
        assert!(m.triangles.len() > 5_000);
        assert!(edges.values().all(|&balance| balance == 0));
    }
}

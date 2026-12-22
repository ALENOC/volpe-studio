//! Mesh metrics and plane splitting: signed volume, surface area, and cutting a
//! mesh into the two half-spaces of a plane.

use std::collections::HashMap;
use volpe_io::Mesh;

fn v3(p: [f32; 3]) -> [f64; 3] {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

/// Volume between a surface and `apex`, as the signed sum of the cones over its
/// triangles. For a solid cut open by one plane, an apex on that plane gives the
/// exact volume of the open part, because the missing cap adds nothing.
pub fn volume_from(mesh: &Mesh, apex: [f64; 3]) -> f64 {
    let corner = |i: u32| {
        let p = mesh.positions[i as usize];
        [f64::from(p[0]) - apex[0], f64::from(p[1]) - apex[1], f64::from(p[2]) - apex[2]]
    };
    let sum: f64 = mesh.faces.iter().map(|f| {
        let (a, b, c) = (corner(f[0]), corner(f[1]), corner(f[2]));
        a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0])
    }).sum();
    (sum / 6.0).abs()
}

/// Volumes on the two sides of a plane: along `normal` first, then against it.
pub fn side_volumes(mesh: &Mesh, point: [f32; 3], normal: [f32; 3]) -> [f64; 2] {
    let apex = point.map(f64::from);
    [true, false].map(|side| volume_from(&clip_with_texture(mesh, point, normal, side), apex))
}

/// Volume enclosed by some faces of a mesh once their open rims are closed flat.
pub fn region_volume(mesh: &Mesh, faces: &[usize]) -> f64 {
    let mut part = crate::connectivity::submesh(mesh, faces);
    crate::holes::fill(&mut part, usize::MAX);
    volume(&part).abs()
}

/// Signed volume enclosed by a closed, consistently oriented mesh (divergence
/// theorem). Open meshes give an approximate, origin-dependent value.
pub fn volume(mesh: &Mesh) -> f64 {
    let mut v = 0.0;
    for f in &mesh.faces {
        let a = v3(mesh.positions[f[0] as usize]);
        let b = v3(mesh.positions[f[1] as usize]);
        let c = v3(mesh.positions[f[2] as usize]);
        v += dot(a, cross(b, c)) / 6.0;
    }
    v
}

/// Total triangle area.
pub fn surface_area(mesh: &Mesh) -> f64 {
    let mut a = 0.0;
    for f in &mesh.faces {
        let p = v3(mesh.positions[f[0] as usize]);
        let q = v3(mesh.positions[f[1] as usize]);
        let r = v3(mesh.positions[f[2] as usize]);
        let cr = cross(sub(q, p), sub(r, p));
        a += 0.5 * (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
    }
    a
}

fn f32v(p: [f64; 3]) -> [f32; 3] {
    [p[0] as f32, p[1] as f32, p[2] as f32]
}

fn lerp3(u: [f64; 3], v: [f64; 3], t: f64) -> [f64; 3] {
    [u[0] + t * (v[0] - u[0]), u[1] + t * (v[1] - u[1]), u[2] + t * (v[2] - u[2])]
}

struct ClipBuilder<'a> {
    mesh: &'a Mesh,
    keep_attrs: bool,
    nrm: Option<Vec<[f64; 3]>>,
    col: Option<Vec<[f64; 3]>>,
    uv: Option<Vec<[f64; 2]>>,
    vert_map: HashMap<usize, u32>,
    edge_map: HashMap<(usize, usize), u32>,
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    colors: Vec<[u8; 3]>,
    uvs: Vec<[f32; 2]>,
    faces: Vec<[u32; 3]>,
}

impl<'a> ClipBuilder<'a> {
    fn new(mesh: &'a Mesh, keep_attrs: bool) -> Self {
        let nrm = if keep_attrs {
            mesh.normals.as_ref().map(|v| v.iter().map(|&p| v3(p)).collect())
        } else {
            None
        };
        let col = if keep_attrs {
            mesh.colors.as_ref().map(|v| {
                v.iter()
                    .map(|&c| [f64::from(c[0]), f64::from(c[1]), f64::from(c[2])])
                    .collect()
            })
        } else {
            None
        };
        let uv = if keep_attrs {
            mesh.uvs.as_ref().map(|v| {
                v.iter()
                    .map(|&p| [f64::from(p[0]), f64::from(p[1])])
                    .collect()
            })
        } else {
            None
        };
        Self {
            mesh,
            keep_attrs,
            nrm,
            col,
            uv,
            vert_map: HashMap::new(),
            edge_map: HashMap::new(),
            positions: Vec::new(),
            normals: Vec::new(),
            colors: Vec::new(),
            uvs: Vec::new(),
            faces: Vec::new(),
        }
    }

    fn push_orig(&mut self, vi: usize) -> u32 {
        if let Some(&id) = self.vert_map.get(&vi) {
            return id;
        }
        let id = self.positions.len() as u32;
        self.vert_map.insert(vi, id);
        self.positions.push(self.mesh.positions[vi]);
        if let Some(src) = &self.nrm {
            self.normals.push(f32v(src[vi]));
        }
        if let Some(src) = &self.col {
            self.colors.push([
                src[vi][0].round().clamp(0.0, 255.0) as u8,
                src[vi][1].round().clamp(0.0, 255.0) as u8,
                src[vi][2].round().clamp(0.0, 255.0) as u8,
            ]);
        }
        if let Some(src) = &self.uv {
            self.uvs.push([src[vi][0] as f32, src[vi][1] as f32]);
        }
        id
    }

    fn push_edge(&mut self, a: usize, b: usize, t: f64) -> u32 {
        let (lo, hi, tt) = if a < b { (a, b, t) } else { (b, a, 1.0 - t) };
        if let Some(&id) = self.edge_map.get(&(lo, hi)) {
            return id;
        }
        let id = self.positions.len() as u32;
        self.edge_map.insert((lo, hi), id);
        let p = lerp3(v3(self.mesh.positions[lo]), v3(self.mesh.positions[hi]), tt);
        self.positions.push(f32v(p));
        if let Some(src) = &self.nrm {
            let mut n = lerp3(src[lo], src[hi], tt);
            let unit_src = (norm(src[lo]) - 1.0).abs() < 1e-3 && (norm(src[hi]) - 1.0).abs() < 1e-3;
            if unit_src {
                let len = norm(n);
                if len > 1e-12 {
                    n = [n[0] / len, n[1] / len, n[2] / len];
                }
            }
            self.normals.push(f32v(n));
        }
        if let Some(src) = &self.col {
            let c = lerp3(src[lo], src[hi], tt);
            self.colors.push([
                c[0].round().clamp(0.0, 255.0) as u8,
                c[1].round().clamp(0.0, 255.0) as u8,
                c[2].round().clamp(0.0, 255.0) as u8,
            ]);
        }
        if let Some(src) = &self.uv {
            let u = src[lo];
            let v = src[hi];
            self.uvs.push([(u[0] + tt * (v[0] - u[0])) as f32, (u[1] + tt * (v[1] - u[1])) as f32]);
        }
        id
    }

    fn finish(self) -> Mesh {
        Mesh {
            positions: self.positions,
            normals: if self.keep_attrs { self.nrm.map(|_| self.normals) } else { None },
            colors: if self.keep_attrs { self.col.map(|_| self.colors) } else { None },
            uvs: if self.keep_attrs { self.uv.map(|_| self.uvs) } else { None },
            faces: self.faces,
        }
    }
}

fn clip_halfspace(
    mesh: &Mesh,
    point: [f32; 3],
    normal: [f32; 3],
    positive: bool,
    keep_attrs: bool,
) -> Mesh {
    let pt = v3(point);
    let n = v3(normal);
    let side = |p: [f64; 3]| {
        let d = dot(sub(p, pt), n);
        if positive { d } else { -d }
    };
    let mut b = ClipBuilder::new(mesh, keep_attrs);
    if mesh.faces.is_empty() {
        for (vi, &p) in mesh.positions.iter().enumerate() {
            let d = dot(sub(v3(p), pt), n);
            let keep = if positive { d >= 0.0 } else { d < 0.0 };
            if keep {
                b.push_orig(vi);
            }
        }
        return b.finish();
    }
    let eps = 1e-9;
    for f in &mesh.faces {
        let idx = [f[0] as usize, f[1] as usize, f[2] as usize];
        let raw_d = idx.map(|vi| dot(sub(v3(mesh.positions[vi]), pt), n));
        let all_coplanar = raw_d.iter().all(|&d| d.abs() <= eps);
        if all_coplanar && !positive {
            continue;
        }
        let mut poly: Vec<u32> = Vec::with_capacity(4);
        for k in 0..3 {
            let va = idx[k];
            let vb = idx[(k + 1) % 3];
            let da = side(v3(mesh.positions[va]));
            let db = side(v3(mesh.positions[vb]));
            if da >= 0.0 {
                poly.push(b.push_orig(va));
            }
            if (da > 0.0 && db < 0.0) || (da < 0.0 && db > 0.0) {
                let id = b.push_edge(va, vb, da / (da - db));
                if poly.last().copied() != Some(id) {
                    poly.push(id);
                }
            }
        }
        if poly.len() > 1 && poly.first() == poly.last() {
            poly.pop();
        }
        if poly.len() < 3 {
            continue;
        }
        for i in 1..(poly.len() - 1) {
            if poly[0] != poly[i] && poly[i] != poly[i + 1] && poly[0] != poly[i + 1] {
                b.faces.push([poly[0], poly[i], poly[i + 1]]);
            }
        }
    }
    b.finish()
}

/// Splits the mesh by the plane through `point` with `normal`, returning
/// `(positive_side, negative_side)`. Triangles straddling the plane are clipped
/// and re-triangulated with edge-cached vertices; point clouds are partitioned
/// by half-space. Per-vertex attributes are dropped.
pub fn split_plane(mesh: &Mesh, point: [f32; 3], normal: [f32; 3]) -> (Mesh, Mesh) {
    (
        clip_halfspace(mesh, point, normal, true, false),
        clip_halfspace(mesh, point, normal, false, false),
    )
}

/// Splits the mesh by several planes in sequence, returning the non-empty
/// pieces. Each cut divides every current piece into its two half-spaces, so
/// `cuts.len()` planes yield up to `2^cuts.len()` pieces. Per-vertex attributes
/// are dropped, as in [`split_plane`]. With no cuts the whole mesh is returned.
pub fn split_planes(mesh: &Mesh, cuts: &[([f32; 3], [f32; 3])]) -> Vec<Mesh> {
    let mut pieces = vec![mesh.clone()];
    for &(point, normal) in cuts {
        let mut next = Vec::new();
        for piece in &pieces {
            let (a, b) = split_plane(piece, point, normal);
            if !a.faces.is_empty() || (piece.faces.is_empty() && !a.positions.is_empty()) {
                next.push(a);
            }
            if !b.faces.is_empty() || (piece.faces.is_empty() && !b.positions.is_empty()) {
                next.push(b);
            }
        }
        pieces = next;
    }
    pieces
}

/// Clips the mesh to the half-space `dot(p - point, normal) >= 0` (or `< 0`
/// when `positive` is false), keeping per-vertex normals, colors and uvs by
/// linear interpolation at the inserted cut points (renormalizing unit normals).
pub fn clip_with_texture(mesh: &Mesh, point: [f32; 3], normal: [f32; 3], positive: bool) -> Mesh {
    clip_halfspace(mesh, point, normal, positive, true)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit_cube() -> Mesh {
        let p = vec![
            [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
        ];
        // outward-facing triangles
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
    fn cube_volume_and_area() {
        let m = unit_cube();
        assert!((volume(&m) - 1.0).abs() < 1e-6, "vol {}", volume(&m));
        assert!((surface_area(&m) - 6.0).abs() < 1e-6, "area {}", surface_area(&m));
    }

    #[test]
    fn split_cube_in_half() {
        let m = unit_cube();
        let (a, b) = split_plane(&m, [0.5, 0.0, 0.0], [1.0, 0.0, 0.0]);
        assert!(!a.faces.is_empty() && !b.faces.is_empty());
        // open halves: the shared cut cancels, so volumes sum to the original
        assert!((volume(&a) + volume(&b) - 1.0).abs() < 1e-5);
        // every positive-side vertex lies at x >= 0.5, negative at x <= 0.5
        for p in &a.positions {
            assert!(p[0] >= 0.5 - 1e-5, "pos x {}", p[0]);
        }
        for p in &b.positions {
            assert!(p[0] <= 0.5 + 1e-5, "neg x {}", p[0]);
        }
        // outer surface is partitioned, no cap added: areas sum to the original
        assert!((surface_area(&a) + surface_area(&b) - 6.0).abs() < 1e-5);
    }

    #[test]
    fn split_all_one_side() {
        let m = unit_cube();
        let (a, b) = split_plane(&m, [2.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        assert!(a.faces.is_empty());
        assert!((volume(&b) - 1.0).abs() < 1e-5);
    }

    #[test]
    fn split_planes_quarters_the_cube() {
        let m = unit_cube();
        let cuts = [([0.5, 0.0, 0.0], [1.0, 0.0, 0.0]), ([0.0, 0.5, 0.0], [0.0, 1.0, 0.0])];
        let pieces = split_planes(&m, &cuts);
        assert_eq!(pieces.len(), 4);
        let total: f64 = pieces.iter().map(volume).sum();
        assert!((total - 1.0).abs() < 1e-5, "total {}", total);
        for p in &pieces {
            assert!(!p.faces.is_empty());
        }
    }

    #[test]
    fn split_planes_no_cuts_returns_whole() {
        let m = unit_cube();
        let pieces = split_planes(&m, &[]);
        assert_eq!(pieces.len(), 1);
        assert!((volume(&pieces[0]) - 1.0).abs() < 1e-6);
    }

    fn textured_cube() -> Mesh {
        let mut m = unit_cube();
        m.normals = Some(m.positions.clone());
        m.uvs = Some(m.positions.iter().map(|&p| [p[0], p[1]]).collect());
        m.colors = Some(
            m.positions
                .iter()
                .map(|&p| [(p[0] * 255.0).round() as u8, (p[1] * 255.0).round() as u8, (p[2] * 255.0).round() as u8])
                .collect(),
        );
        m
    }

    #[test]
    fn clip_with_texture_preserves_affine_attributes() {
        let m = textured_cube();
        let clipped = clip_with_texture(&m, [0.5, 0.0, 0.0], [1.0, 0.0, 0.0], true);
        let (plain, _) = split_plane(&m, [0.5, 0.0, 0.0], [1.0, 0.0, 0.0]);
        assert_eq!(clipped.positions.len(), plain.positions.len());
        assert_eq!(clipped.faces, plain.faces);
        let nrm = clipped.normals.as_ref().unwrap();
        let uv = clipped.uvs.as_ref().unwrap();
        let col = clipped.colors.as_ref().unwrap();
        assert_eq!(nrm.len(), clipped.positions.len());
        assert_eq!(uv.len(), clipped.positions.len());
        assert_eq!(col.len(), clipped.positions.len());
        for (i, &p) in clipped.positions.iter().enumerate() {
            assert!(p[0] >= 0.5 - 1e-5);
            // normals and uvs are affine in position, so interpolation preserves them
            for k in 0..3 {
                assert!((f64::from(nrm[i][k]) - f64::from(p[k])).abs() < 1e-5);
            }
            assert!((f64::from(uv[i][0]) - f64::from(p[0])).abs() < 1e-5);
            assert!((f64::from(uv[i][1]) - f64::from(p[1])).abs() < 1e-5);
            // colors are affine but rounded to u8: within one unit of position * 255
            for k in 0..3 {
                let expect = f64::from(p[k]) * 255.0;
                assert!((f64::from(col[i][k]) - expect).abs() <= 1.0 + 1e-3);
            }
        }
    }

    #[test]
    fn clip_with_texture_no_attributes_matches_split() {
        let m = unit_cube();
        let clipped = clip_with_texture(&m, [0.5, 0.0, 0.0], [1.0, 0.0, 0.0], false);
        let (_, plain) = split_plane(&m, [0.5, 0.0, 0.0], [1.0, 0.0, 0.0]);
        assert_eq!(clipped.positions, plain.positions);
        assert_eq!(clipped.faces, plain.faces);
        assert!(clipped.normals.is_none() && clipped.colors.is_none() && clipped.uvs.is_none());
    }

    #[test]
    fn clip_with_texture_all_one_side_empty() {
        let m = textured_cube();
        let clipped = clip_with_texture(&m, [2.0, 0.0, 0.0], [1.0, 0.0, 0.0], true);
        assert!(clipped.faces.is_empty());
        assert!(clipped.positions.is_empty());
        assert_eq!(clipped.normals.as_ref().unwrap().len(), 0);
        assert_eq!(clipped.colors.as_ref().unwrap().len(), 0);
        assert_eq!(clipped.uvs.as_ref().unwrap().len(), 0);
    }

    #[test]
    fn part_volumes_add_up() {
        // Box 2 x 3 x 4 with outward faces.
        let positions = (0..8).map(|i| [(i & 1) as f32 * 2.0, (i >> 1 & 1) as f32 * 3.0, (i >> 2 & 1) as f32 * 4.0]).collect();
        let quads = [[0u32, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        let faces = quads.iter().flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]).collect();
        let mesh = Mesh { positions, faces, ..Mesh::default() };
        let [above, below] = side_volumes(&mesh, [0.0, 0.0, 1.0], [0.0, 0.0, 1.0]);
        assert!((above - 18.0).abs() < 1e-4 && (below - 6.0).abs() < 1e-4, "{above} {below}");
        // Tilted cut through the center halves the box.
        let [a, b] = side_volumes(&mesh, [1.0, 1.5, 2.0], [0.5, 0.3, 0.8]);
        assert!((a - 12.0).abs() < 1e-3 && (b - 12.0).abs() < 1e-3, "{a} {b}");
        // Five sides without the bottom still enclose the box.
        assert!((region_volume(&mesh, &(2..12).collect::<Vec<_>>()) - 24.0).abs() < 1e-4);
    }
}

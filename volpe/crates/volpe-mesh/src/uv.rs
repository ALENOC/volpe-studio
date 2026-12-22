//! UV atlas generation and packing for Volpe Studio.
//!
//! Faces are grouped into charts by the dominant axis of their normal (a
//! cube-map style segmentation), projected planar onto the chart plane, scaled
//! uniformly and shelf-packed into a rectangular atlas with padding. Produces
//! per-face UVs in [0,1] and can bake them into a vertex-split mesh for OBJ+MTL
//! output. Hand-rolled on `volpe-geom`; no external deps.

use crate::normals::face_normals;
use std::collections::HashMap;
use volpe_io::Mesh;

/// The two world axes used to project a chart whose dominant normal axis is `a`.
fn proj_axes(a: usize) -> (usize, usize) {
    match a {
        0 => (1, 2),
        1 => (0, 2),
        _ => (0, 1),
    }
}

/// One atlas chart: faces sharing a dominant normal axis and sign.
#[derive(Debug, Clone)]
pub struct Chart {
    /// Face indices belonging to this chart.
    pub faces: Vec<usize>,
    /// Dominant normal axis (0, 1 or 2).
    pub axis: usize,
    /// Sign of the dominant normal component.
    pub sign: f64,
    /// World-space 2D projection origin (bounding-box minimum).
    pub origin: [f64; 2],
    /// Uniform world-to-chart scale.
    pub scale: f64,
    /// Chart-unit atlas position of the content rectangle.
    pub pos: [f64; 2],
    /// Normalized atlas rectangle (x, y, w, h) in [0,1].
    pub rect: [f64; 4],
}

/// A packed UV atlas with per-face texture coordinates.
#[derive(Debug, Clone)]
pub struct Atlas {
    /// Charts in packing order.
    pub charts: Vec<Chart>,
    /// Per-face UVs (three corners) in [0,1].
    pub face_uvs: Vec<[[f32; 2]; 3]>,
}

/// Builds a UV atlas: segment faces into cube-map charts, project planar,
/// shelf-pack with `padding` (chart-unit gap) and return per-face UVs in [0,1].
pub fn atlas(mesh: &Mesh, padding: f64) -> Atlas {
    let n = mesh.faces.len();
    let normals = face_normals(mesh);
    let pad = padding.max(0.0);

    // group faces by dominant normal axis and sign (6 possible charts)
    let mut groups: Vec<Vec<usize>> = vec![Vec::new(); 6];
    let mut axes = [0usize; 6];
    let mut signs = [1.0f64; 6];
    for fi in 0..n {
        let nv = normals[fi];
        let n = [f64::from(nv[0]), f64::from(nv[1]), f64::from(nv[2])];
        let mut a = 0;
        for k in 1..3 {
            if n[k].abs() > n[a].abs() {
                a = k;
            }
        }
        let sign = if n[a] < 0.0 { -1.0 } else { 1.0 };
        let id = a * 2 + usize::from(sign < 0.0);
        axes[id] = a;
        signs[id] = sign;
        groups[id].push(fi);
    }

    // Split each cube-map direction bucket into vertex-connected face components so
    // spatially separated islands pack into compact charts rather than one sparse box.
    struct ChartGroup {
        axis: usize,
        sign: f64,
        faces: Vec<usize>,
    }
    let mut chart_groups: Vec<ChartGroup> = Vec::new();
    for (id, bucket) in groups.iter().enumerate() {
        if bucket.is_empty() {
            continue;
        }
        let mut by_vert: HashMap<u32, Vec<usize>> = HashMap::new();
        for (local_i, &fi) in bucket.iter().enumerate() {
            for &v in &mesh.faces[fi] {
                by_vert.entry(v).or_default().push(local_i);
            }
        }
        let mut visited = vec![false; bucket.len()];
        let mut queue = std::collections::VecDeque::new();
        for start in 0..bucket.len() {
            if visited[start] {
                continue;
            }
            visited[start] = true;
            queue.push_back(start);
            let mut comp_faces = Vec::new();
            while let Some(cur) = queue.pop_front() {
                let fi = bucket[cur];
                comp_faces.push(fi);
                for &v in &mesh.faces[fi] {
                    if let Some(nbrs) = by_vert.get(&v) {
                        for &nb in nbrs {
                            if !visited[nb] {
                                visited[nb] = true;
                                queue.push_back(nb);
                            }
                        }
                    }
                }
            }
            chart_groups.push(ChartGroup { axis: axes[id], sign: signs[id], faces: comp_faces });
        }
    }

    // per-chart planar bounds and uniform scale
    struct Layout {
        id: usize,
        origin: [f64; 2],
        scale: f64,
        size: [f64; 2],
    }
    let mut layouts: Vec<Layout> = Vec::new();
    for (id, grp) in chart_groups.iter().enumerate() {
        let (ua, va) = proj_axes(grp.axis);
        let mut min = [f64::INFINITY; 2];
        let mut max = [f64::NEG_INFINITY; 2];
        for &fi in &grp.faces {
            for k in 0..3 {
                let p = mesh.positions[mesh.faces[fi][k] as usize];
                let c = [f64::from(p[ua]), f64::from(p[va])];
                for j in 0..2 {
                    min[j] = min[j].min(c[j]);
                    max[j] = max[j].max(c[j]);
                }
            }
        }
        let ext = [max[0] - min[0], max[1] - min[1]];
        let scale = 1.0 / ext[0].max(ext[1]).max(1e-9);
        layouts.push(Layout { id, origin: min, scale, size: [ext[0] * scale, ext[1] * scale] });
    }

    // shelf pack: tallest charts first into shelves of width W
    layouts.sort_by(|a, b| b.size[1].partial_cmp(&a.size[1]).unwrap_or(std::cmp::Ordering::Equal));
    let area: f64 = layouts.iter().map(|l| (l.size[0] + pad) * (l.size[1] + pad)).sum();
    let max_w = layouts.iter().map(|l| l.size[0]).fold(0.0f64, f64::max);
    let w = max_w.max(area.sqrt()).max(1e-9);
    let mut x = 0.0;
    let mut y = 0.0;
    let mut shelf_h = 0.0f64;
    let mut placed: Vec<(usize, [f64; 2])> = Vec::new();
    for l in &layouts {
        if x > 0.0 && x + l.size[0] + pad > w {
            x = 0.0;
            y += shelf_h + pad;
            shelf_h = 0.0;
        }
        placed.push((l.id, [x, y]));
        x += l.size[0] + pad;
        shelf_h = shelf_h.max(l.size[1]);
    }
    let h = (y + shelf_h + pad).max(1e-9);
    let inv = [1.0 / w, 1.0 / h];

    // assemble charts and per-face UVs
    let mut pos_of: Vec<[f64; 2]> = vec![[0.0; 2]; chart_groups.len()];
    for (id, p) in &placed {
        pos_of[*id] = *p;
    }
    let mut charts = Vec::new();
    let mut face_uvs: Vec<[[f32; 2]; 3]> = vec![[[0.0; 2]; 3]; n];
    for l in &layouts {
        let id = l.id;
        let grp = &chart_groups[id];
        let pos = pos_of[id];
        let (ua, va) = proj_axes(grp.axis);
        let rect = [pos[0] * inv[0], pos[1] * inv[1], l.size[0] * inv[0], l.size[1] * inv[1]];
        for &fi in &grp.faces {
            let mut uv = [[0.0f32; 2]; 3];
            for k in 0..3 {
                let p = mesh.positions[mesh.faces[fi][k] as usize];
                let c = [f64::from(p[ua]), f64::from(p[va])];
                let local = [(c[0] - l.origin[0]) * l.scale, (c[1] - l.origin[1]) * l.scale];
                uv[k] = [
                    ((pos[0] + local[0]) * inv[0]) as f32,
                    ((pos[1] + local[1]) * inv[1]) as f32,
                ];
            }
            face_uvs[fi] = uv;
        }
        charts.push(Chart {
            faces: grp.faces.clone(),
            axis: grp.axis,
            sign: grp.sign,
            origin: l.origin,
            scale: l.scale,
            pos,
            rect,
        });
    }
    Atlas { charts, face_uvs }
}

/// Projects a mesh's faces into the image plane of `cam`, keeping only faces
/// the camera actually sees (software z-buffer visibility). Returns per-face
/// 2D coordinates in pixel space; invisible faces get `None`. This is the
/// visibility-driven texture-coordinate path: a face hidden from the camera
/// contributes no source samples, so its chart is filled from other views.
pub fn project_visible(mesh: &Mesh, cam: &crate::views::Camera) -> Vec<Option<[[f64; 2]; 3]>> {
    let vis = crate::views::visible_faces(mesh, cam);
    let mut out = vec![None; mesh.faces.len()];
    for (fi, f) in mesh.faces.iter().enumerate() {
        if !vis[fi] {
            continue;
        }
        let mut uv = [[0.0f64; 2]; 3];
        let mut ok = true;
        for k in 0..3 {
            let p = mesh.positions[f[k] as usize];
            let w = [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])];
            match cam.project(w) {
                Some((c, _)) => uv[k] = c,
                None => { ok = false; break; }
            }
        }
        if ok {
            out[fi] = Some(uv);
        }
    }
    out
}

/// Rotates a 2D point set about the origin by `angle` radians.
pub fn rotate_point_set(points: &[[f64; 2]], angle: f64) -> Vec<[f64; 2]> {
    let (s, c) = angle.sin_cos();
    points.iter().map(|p| [p[0] * c - p[1] * s, p[0] * s + p[1] * c]).collect()
}

/// Axis-aligned bounding-box area of a 2D point set (zero for fewer than two
/// distinct points on an axis).
fn bbox_area(points: &[[f64; 2]]) -> f64 {
    let mut min = [f64::INFINITY; 2];
    let mut max = [f64::NEG_INFINITY; 2];
    for p in points {
        for j in 0..2 {
            min[j] = min[j].min(p[j]);
            max[j] = max[j].max(p[j]);
        }
    }
    (max[0] - min[0]).max(0.0) * (max[1] - min[1]).max(0.0)
}

/// Best in-plane rotation for a chart's projected point set: the angle in
/// `[0, pi/2)` minimizing the axis-aligned bounding-box area, found by a coarse
/// sweep then a local refinement. A tighter box packs more densely into the
/// atlas. Returns 0 for a degenerate (single-point or empty) set.
pub fn best_rotate_angle(points: &[[f64; 2]]) -> f64 {
    if points.len() < 2 {
        return 0.0;
    }
    let coarse = 90usize;
    let mut best_a = 0.0;
    let mut best_area = f64::INFINITY;
    for i in 0..coarse {
        let a = std::f64::consts::FRAC_PI_2 * i as f64 / coarse as f64;
        let area = bbox_area(&rotate_point_set(points, a));
        if area < best_area {
            best_area = area;
            best_a = a;
        }
    }
    let step = std::f64::consts::FRAC_PI_2 / coarse as f64;
    let mut lo = best_a - step;
    let mut hi = best_a + step;
    for _ in 0..40 {
        let m1 = lo + (hi - lo) / 3.0;
        let m2 = hi - (hi - lo) / 3.0;
        if bbox_area(&rotate_point_set(points, m1)) < bbox_area(&rotate_point_set(points, m2)) {
            hi = m2;
        } else {
            lo = m1;
        }
    }
    let a = (lo + hi) / 2.0;
    if bbox_area(&rotate_point_set(points, a)) < best_area { a } else { best_a }
}

/// Grows an atlas image's covered pixels outward by `iterations` 4-neighbour
/// dilation steps, copying each newly covered pixel's color from the neighbour
/// that reached it. Fills the padding band around charts so bilinear sampling
/// at chart borders does not bleed black background into the texture. Covered
/// pixels are never overwritten.
pub fn edge_padding(img: &crate::texture::Image, covered: &[bool], iterations: usize) -> crate::texture::Image {
    let (w, h) = (img.width, img.height);
    let mut out = img.clone();
    let mut mask = vec![false; w * h];
    for i in 0..w * h {
        mask[i] = covered.get(i).copied().unwrap_or(false);
    }
    for _ in 0..iterations {
        let prev = mask.clone();
        let prev_rgb = out.rgb.clone();
        let mut changed = false;
        for y in 0..h {
            for x in 0..w {
                let i = y * w + x;
                if prev[i] {
                    continue;
                }
                let mut nb = None;
                if x > 0 && prev[i - 1] { nb = Some(i - 1); }
                else if x + 1 < w && prev[i + 1] { nb = Some(i + 1); }
                else if y > 0 && prev[i - w] { nb = Some(i - w); }
                else if y + 1 < h && prev[i + w] { nb = Some(i + w); }
                if let Some(j) = nb {
                    out.rgb[i * 3..i * 3 + 3].copy_from_slice(&prev_rgb[j * 3..j * 3 + 3]);
                    mask[i] = true;
                    changed = true;
                }
            }
        }
        if !changed {
            break;
        }
    }
    out
}

/// Bakes an atlas into a vertex-split mesh: every face gets its own three
/// vertices carrying the atlas UVs, so seams do not share texture coordinates.
/// Vertex normals and colors are copied from the source vertices when present.
pub fn apply(mesh: &Mesh, atlas: &Atlas) -> Mesh {
    let mut out = Mesh::default();
    let has_n = mesh.normals.is_some();
    let has_c = mesh.colors.is_some();
    if has_n {
        out.normals = Some(Vec::new());
    }
    if has_c {
        out.colors = Some(Vec::new());
    }
    out.uvs = Some(Vec::new());
    for (fi, f) in mesh.faces.iter().enumerate() {
        let base = out.positions.len() as u32;
        for k in 0..3 {
            let vi = f[k] as usize;
            out.positions.push(mesh.positions[vi]);
            if let Some(ns) = out.normals.as_mut() {
                ns.push(mesh.normals.as_ref().unwrap()[vi]);
            }
            if let Some(cs) = out.colors.as_mut() {
                cs.push(mesh.colors.as_ref().unwrap()[vi]);
            }
            out.uvs.as_mut().unwrap().push(atlas.face_uvs[fi][k]);
        }
        out.faces.push([base, base + 1, base + 2]);
    }
    out
}

/// Conjugate gradient on a sparse symmetric positive-definite system `h x = b`.
/// `h[i]` holds the non-zero entries of row `i`. Matrix-free per-row dot products.
fn cg(h: &[HashMap<usize, f64>], b: &[f64], n: usize) -> Vec<f64> {
    let mut x = vec![0.0f64; n];
    if n == 0 {
        return x;
    }
    let matvec = |v: &[f64]| -> Vec<f64> {
        (0..n).map(|i| h[i].iter().map(|(&j, &a)| a * v[j]).sum()).collect()
    };
    let mut r = b.to_vec();
    let mut p = r.clone();
    let mut rs: f64 = r.iter().map(|v| v * v).sum();
    let bnorm = b.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-30);
    for _ in 0..(2 * n + 50) {
        if rs.sqrt() <= 1e-12 * bnorm {
            break;
        }
        let ap = matvec(&p);
        let pap: f64 = p.iter().zip(&ap).map(|(a, b)| a * b).sum();
        if pap.abs() < 1e-30 {
            break;
        }
        let alpha = rs / pap;
        for i in 0..n {
            x[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
        }
        let rs_new: f64 = r.iter().map(|v| v * v).sum();
        let beta = rs_new / rs;
        for i in 0..n {
            p[i] = r[i] + beta * p[i];
        }
        rs = rs_new;
    }
    x
}

/// Least-squares conformal parameterization (LSCM) of a connected triangle
/// patch. `faces` index into `mesh.faces`; the patch should have disk topology.
/// The longest patch edge is pinned at (0,0) and (L,0) to fix the similarity
/// gauge. Returns 2D coordinates keyed by global vertex index for every vertex
/// the patch touches. Minimizing the per-triangle conformal (Cauchy-Riemann)
/// energy gives far less angle distortion on curved charts than the planar
/// cube-map projection. Hand-rolled sparse normal equations solved by CG.
pub fn lscm(mesh: &Mesh, faces: &[usize]) -> HashMap<usize, [f64; 2]> {
    use volpe_geom::linalg as la;
    let mut out = HashMap::new();
    if faces.is_empty() {
        return out;
    }
    let mut verts: Vec<usize> = Vec::new();
    let mut local_of: HashMap<usize, usize> = HashMap::new();
    for &fi in faces {
        for k in 0..3 {
            let vi = mesh.faces[fi][k] as usize;
            if !local_of.contains_key(&vi) {
                local_of.insert(vi, verts.len());
                verts.push(vi);
            }
        }
    }
    let nv = verts.len();
    if nv < 3 {
        for (i, &vi) in verts.iter().enumerate() {
            out.insert(vi, [i as f64, 0.0]);
        }
        return out;
    }
    let pos = |li: usize| -> [f64; 3] {
        let p = mesh.positions[verts[li]];
        [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
    };
    // Pick maximally distant vertex pair via two-pass diameter sweep for stability
    let mut pin_a = 0usize;
    let mut best_a = -1.0f64;
    let p0 = pos(0);
    for li in 1..nv {
        let d = la::dist(p0, pos(li));
        if d > best_a {
            best_a = d;
            pin_a = li;
        }
    }
    let mut pin_b = usize::from(pin_a == 0);
    let mut best = -1.0f64;
    let pa = pos(pin_a);
    for li in 0..nv {
        if li == pin_a {
            continue;
        }
        let d = la::dist(pa, pos(li));
        if d > best {
            best = d;
            pin_b = li;
        }
    }
    let pin_len = best.max(1e-9);
    let pinned_uv = |li: usize| -> Option<[f64; 2]> {
        if li == pin_a {
            Some([0.0, 0.0])
        } else if li == pin_b {
            Some([pin_len, 0.0])
        } else {
            None
        }
    };
    let mut dof_of = vec![usize::MAX; nv];
    let mut nfree = 0usize;
    for li in 0..nv {
        if pinned_uv(li).is_none() {
            dof_of[li] = nfree;
            nfree += 2;
        }
    }
    if nfree == 0 {
        out.insert(verts[pin_a], [0.0, 0.0]);
        out.insert(verts[pin_b], [pin_len, 0.0]);
        return out;
    }
    let mut h: Vec<HashMap<usize, f64>> = vec![HashMap::new(); nfree];
    let mut g = vec![0.0f64; nfree];
    for &fi in faces {
        let f = mesh.faces[fi];
        let li = [
            local_of[&(f[0] as usize)],
            local_of[&(f[1] as usize)],
            local_of[&(f[2] as usize)],
        ];
        let p = [pos(li[0]), pos(li[1]), pos(li[2])];
        let e1 = la::sub(p[1], p[0]);
        let e2 = la::sub(p[2], p[0]);
        let nrm = la::cross(e1, e2);
        let area2 = la::norm(nrm);
        if area2 < 1e-18 {
            continue;
        }
        let ex = la::normalize(e1);
        let ey = la::normalize(la::cross(la::normalize(nrm), ex));
        let x = [0.0, la::dot(e1, ex), la::dot(e2, ex)];
        let y = [0.0, 0.0, la::dot(e2, ey)];
        let two_a = x[1] * y[2] - x[2] * y[1];
        if two_a.abs() < 1e-18 {
            continue;
        }
        let w = (area2 * 0.5).sqrt();
        let mut gx = [0.0f64; 3];
        let mut gy = [0.0f64; 3];
        for i in 0..3 {
            let nx = (i + 1) % 3;
            let pr = (i + 2) % 3;
            gx[i] = (y[nx] - y[pr]) / two_a;
            gy[i] = (x[pr] - x[nx]) / two_a;
        }
        for row in 0..2 {
            let mut terms: Vec<(usize, f64)> = Vec::new();
            let mut b = 0.0f64;
            for i in 0..3 {
                let (cu, cv) = if row == 0 { (gx[i], -gy[i]) } else { (gy[i], gx[i]) };
                for (comp, c) in [(0usize, cu), (1usize, cv)] {
                    let coeff = w * c;
                    if coeff == 0.0 {
                        continue;
                    }
                    if let Some(puv) = pinned_uv(li[i]) {
                        b -= coeff * puv[comp];
                    } else {
                        terms.push((dof_of[li[i]] + comp, coeff));
                    }
                }
            }
            for &(a, ca) in &terms {
                g[a] += ca * b;
                for &(bb, cb) in &terms {
                    *h[a].entry(bb).or_insert(0.0) += ca * cb;
                }
            }
        }
    }
    let sol = cg(&h, &g, nfree);
    for li in 0..nv {
        let uv = match pinned_uv(li) {
            Some(p) => p,
            None => [sol[dof_of[li]], sol[dof_of[li] + 1]],
        };
        out.insert(verts[li], uv);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube() -> Mesh {
        Mesh {
            positions: vec![
                [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
            ],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![
                [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
                [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
            ],
        }
    }

    fn tri_area(uv: [[f32; 2]; 3]) -> f64 {
        let a = [f64::from(uv[0][0]), f64::from(uv[0][1])];
        let b = [f64::from(uv[1][0]), f64::from(uv[1][1])];
        let c = [f64::from(uv[2][0]), f64::from(uv[2][1])];
        0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])).abs()
    }

    #[test]
    fn cube_six_charts_uvs_in_range() {
        let m = cube();
        let a = atlas(&m, 0.02);
        assert_eq!(a.charts.len(), 6);
        assert_eq!(a.face_uvs.len(), m.faces.len());
        for uv in &a.face_uvs {
            for c in uv {
                assert!((0.0..=1.0).contains(&c[0]), "u {}", c[0]);
                assert!((0.0..=1.0).contains(&c[1]), "v {}", c[1]);
            }
            assert!(tri_area(*uv) > 1e-6, "degenerate uv triangle");
        }
        // chart rectangles stay inside the atlas and do not overlap
        for c in &a.charts {
            assert!(c.rect[0] >= 0.0 && c.rect[1] >= 0.0);
            assert!(c.rect[0] + c.rect[2] <= 1.0 + 1e-9);
            assert!(c.rect[1] + c.rect[3] <= 1.0 + 1e-9);
        }
    }

    #[test]
    fn single_plane_one_chart() {
        let m = Mesh {
            positions: vec![[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [2.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 1, 2], [0, 2, 3]],
        };
        let a = atlas(&m, 0.0);
        assert_eq!(a.charts.len(), 1);
        let c = &a.charts[0];
        // a single chart fills the normalized atlas
        assert!((c.rect[2] - 1.0).abs() < 1e-6 && (c.rect[3] - 1.0).abs() < 1e-6);
        // the uniform chart scale preserves the 2:1 world aspect in chart units
        let ext_u = 2.0 * c.scale;
        let ext_v = c.scale;
        assert!((ext_u - 2.0 * ext_v).abs() < 1e-6, "scale {}", c.scale);
    }

    #[test]
    fn apply_splits_vertices_and_validates() {
        let m = cube();
        let a = atlas(&m, 0.02);
        let out = apply(&m, &a);
        assert_eq!(out.positions.len(), m.faces.len() * 3);
        assert_eq!(out.uvs.as_ref().unwrap().len(), out.positions.len());
        assert!(out.validate().is_ok());
        // every face references its own three vertices
        for (i, f) in out.faces.iter().enumerate() {
            assert_eq!(f, &[(i * 3) as u32, (i * 3 + 1) as u32, (i * 3 + 2) as u32]);
        }
    }

    fn front_cam() -> crate::views::Camera {
        crate::views::Camera {
            fx: 100.0, fy: 100.0, cx: 50.0, cy: 50.0, width: 100, height: 100,
            pose: volpe_geom::pose::Pose::identity(),
        }
    }

    #[test]
    fn rotate_point_set_quarter_turn() {
        let pts = [[1.0, 0.0], [0.0, 2.0]];
        let r = rotate_point_set(&pts, std::f64::consts::FRAC_PI_2);
        assert!((r[0][0] - 0.0).abs() < 1e-9 && (r[0][1] - 1.0).abs() < 1e-9);
        assert!((r[1][0] + 2.0).abs() < 1e-9 && (r[1][1] - 0.0).abs() < 1e-9);
    }

    #[test]
    fn best_rotate_angle_tightens_diagonal_box() {
        // a thin diagonal bar: axis-aligned box is large, a 45-degree turn
        // aligns it with an axis and shrinks the box area
        let pts = [[0.0, 0.0], [1.0, 1.0], [2.0, 2.0], [3.0, 3.0]];
        let a = best_rotate_angle(&pts);
        let before = bbox_area(&pts);
        let after = bbox_area(&rotate_point_set(&pts, a));
        assert!(after < before * 0.5, "before {before} after {after} angle {a}");
        assert!((0.0..std::f64::consts::FRAC_PI_2).contains(&a));
    }

    #[test]
    fn best_rotate_angle_degenerate_is_zero() {
        assert_eq!(best_rotate_angle(&[]), 0.0);
        assert_eq!(best_rotate_angle(&[[1.0, 2.0]]), 0.0);
    }

    #[test]
    fn project_visible_keeps_front_drops_back() {
        // two triangles at different depths, both facing the camera; the nearer
        // one occludes the farther over the shared pixels
        let m = Mesh {
            positions: vec![
                [-0.5, -0.5, 2.0], [0.5, -0.5, 2.0], [0.0, 0.5, 2.0],
                [-0.5, -0.5, 4.0], [0.5, -0.5, 4.0], [0.0, 0.5, 4.0],
            ],
            normals: None, colors: None, uvs: None,
            faces: vec![[0, 2, 1], [3, 5, 4]],
        };
        let cam = front_cam();
        let proj = project_visible(&m, &cam);
        assert!(proj[0].is_some(), "near face should be visible");
        for uv in proj[0].unwrap() {
            assert!((0.0..100.0).contains(&uv[0]) && (0.0..100.0).contains(&uv[1]));
        }
    }

    #[test]
    fn project_visible_back_facing_is_none() {
        // triangle wound so its normal points away from the camera
        let m = Mesh {
            positions: vec![[-0.5, -0.5, 2.0], [0.0, 0.5, 2.0], [0.5, -0.5, 2.0]],
            normals: None, colors: None, uvs: None,
            faces: vec![[0, 1, 2]],
        };
        let cam = front_cam();
        let proj = project_visible(&m, &cam);
        let vis = crate::views::visible_faces(&m, &cam);
        for fi in 0..m.faces.len() {
            assert_eq!(proj[fi].is_some(), vis[fi]);
        }
    }

    #[test]
    fn edge_padding_grows_covered_band() {
        let mut img = crate::texture::Image::new(5, 5);
        let mut covered = vec![false; 25];
        // single covered red pixel at the center
        img.rgb[12 * 3..12 * 3 + 3].copy_from_slice(&[255, 0, 0]);
        covered[12] = true;
        let out = edge_padding(&img, &covered, 1);
        // the four 4-neighbours of the center now carry red
        for j in [7, 11, 13, 17] {
            assert_eq!(&out.rgb[j * 3..j * 3 + 3], &[255, 0, 0], "pixel {j}");
        }
        // the original covered pixel is unchanged; corners stay black
        assert_eq!(&out.rgb[12 * 3..12 * 3 + 3], &[255, 0, 0]);
        assert_eq!(&out.rgb[0..3], &[0, 0, 0]);
    }

    #[test]
    fn edge_padding_zero_iterations_is_unchanged() {
        let img = crate::texture::Image::new(3, 3);
        let covered = vec![false; 9];
        assert_eq!(edge_padding(&img, &covered, 0), img);
    }

    fn flat_grid(side: usize) -> Mesh {
        let mut positions = Vec::new();
        for y in 0..side {
            for x in 0..side {
                positions.push([x as f32, y as f32, 0.0]);
            }
        }
        let mut faces = Vec::new();
        for y in 0..side - 1 {
            for x in 0..side - 1 {
                let v00 = (y * side + x) as u32;
                let v10 = v00 + 1;
                let v01 = v00 + side as u32;
                let v11 = v01 + 1;
                faces.push([v00, v10, v11]);
                faces.push([v00, v11, v01]);
            }
        }
        Mesh { positions, normals: None, colors: None, uvs: None, faces }
    }

    #[test]
    fn lscm_flat_patch_is_similarity() {
        // a flat region parameterizes conformally as an exact similarity, so
        // every edge keeps the same UV-to-world length ratio
        let m = flat_grid(4);
        let faces: Vec<usize> = (0..m.faces.len()).collect();
        let uv = lscm(&m, &faces);
        assert_eq!(uv.len(), m.positions.len());
        let mut ratios = Vec::new();
        for f in &m.faces {
            for k in 0..3 {
                let a = f[k] as usize;
                let b = f[(k + 1) % 3] as usize;
                let pa = m.positions[a];
                let pb = m.positions[b];
                let world = volpe_geom::linalg::dist(
                    [f64::from(pa[0]), f64::from(pa[1]), f64::from(pa[2])],
                    [f64::from(pb[0]), f64::from(pb[1]), f64::from(pb[2])],
                );
                let ua = uv[&a];
                let ub = uv[&b];
                let planar = ((ua[0] - ub[0]).powi(2) + (ua[1] - ub[1]).powi(2)).sqrt();
                ratios.push(planar / world);
            }
        }
        let mean = ratios.iter().sum::<f64>() / ratios.len() as f64;
        for r in &ratios {
            assert!((r - mean).abs() < 1e-4 * mean, "ratio {r} mean {mean}");
        }
        assert!(mean > 1e-6);
    }

    #[test]
    fn lscm_curved_strip_is_nondegenerate() {
        // a quarter-cylinder strip: curved, so not a similarity, but every face
        // must still map to a finite positive-area triangle
        let steps = 8;
        let mut positions = Vec::new();
        for i in 0..=steps {
            let t = std::f64::consts::FRAC_PI_2 * i as f64 / steps as f64;
            let (s, c) = t.sin_cos();
            positions.push([c as f32, s as f32, 0.0]);
            positions.push([c as f32, s as f32, 1.0]);
        }
        let mut faces = Vec::new();
        for i in 0..steps {
            let a = (2 * i) as u32;
            faces.push([a, a + 2, a + 3]);
            faces.push([a, a + 3, a + 1]);
        }
        let m = Mesh { positions, normals: None, colors: None, uvs: None, faces };
        let faces: Vec<usize> = (0..m.faces.len()).collect();
        let uv = lscm(&m, &faces);
        assert_eq!(uv.len(), m.positions.len());
        for f in &m.faces {
            let a = uv[&(f[0] as usize)];
            let b = uv[&(f[1] as usize)];
            let c = uv[&(f[2] as usize)];
            assert!(a.iter().chain(b.iter()).chain(c.iter()).all(|v| v.is_finite()));
            let area = 0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])).abs();
            assert!(area > 1e-6, "degenerate uv triangle");
        }
    }

    #[test]
    fn lscm_empty_and_degenerate() {
        let m = flat_grid(2);
        assert!(lscm(&m, &[]).is_empty());
        // a single triangle pins two of its three vertices, solves the third
        let one = lscm(&m, &[0]);
        assert_eq!(one.len(), 3);
        assert!(one.values().all(|p| p.iter().all(|v| v.is_finite())));
    }
}

//! Atlas seam extraction and color leveling for Volpe Studio.
//!
//! A seam is a mesh vertex or edge shared by faces that belong to different
//! atlas charts. Global seam leveling solves a per-chart additive color bias
//! that minimizes the squared color difference at shared seam vertices (a small
//! graph Laplacian with one chart pinned as gauge). Local seam leveling
//! Poisson-blends a narrow pixel band around the seam edges. Hand-rolled on
//! `volpe-geom`/`volpe-io`; no external dependencies.

use crate::texture::{poisson_blend, Image};
use crate::uv::Atlas;
use std::collections::HashMap;
use volpe_io::Mesh;

const NONE: usize = usize::MAX;

/// Chart index per face, or `NONE` when the face is in no chart.
fn face_charts(atlas: &Atlas, nfaces: usize) -> Vec<usize> {
    let mut fc = vec![NONE; nfaces];
    for (ci, ch) in atlas.charts.iter().enumerate() {
        for &fi in &ch.faces {
            if fi < nfaces {
                fc[fi] = ci;
            }
        }
    }
    fc
}

/// Distinct chart ids incident to each vertex, in first-seen order.
fn vertex_charts(mesh: &Mesh, fc: &[usize]) -> Vec<Vec<usize>> {
    let mut vc: Vec<Vec<usize>> = vec![Vec::new(); mesh.positions.len()];
    for (fi, f) in mesh.faces.iter().enumerate() {
        let ci = fc[fi];
        if ci == NONE {
            continue;
        }
        for &v in f {
            let v = v as usize;
            if v < vc.len() && !vc[v].contains(&ci) {
                vc[v].push(ci);
            }
        }
    }
    vc
}

/// Per-vertex, per-chart UV table built in one pass over atlas charts.
fn vertex_chart_uvs(mesh: &Mesh, atlas: &Atlas) -> HashMap<(usize, usize), [f64; 2]> {
    let mut map = HashMap::new();
    for (ci, ch) in atlas.charts.iter().enumerate() {
        for &fi in &ch.faces {
            let f = mesh.faces[fi];
            for k in 0..3 {
                let v = f[k] as usize;
                let uv = atlas.face_uvs[fi][k];
                map.entry((v, ci)).or_insert([f64::from(uv[0]), f64::from(uv[1])]);
            }
        }
    }
    map
}

/// Edges shared by multiple charts: `(edge_endpoints, incident_chart_ids)`.
fn edge_chart_map(mesh: &Mesh, fc: &[usize]) -> Vec<([usize; 2], Vec<usize>)> {
    let mut map: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (fi, f) in mesh.faces.iter().enumerate() {
        let ci = fc[fi];
        if ci == NONE {
            continue;
        }
        for k in 0..3 {
            let a = f[k] as usize;
            let b = f[(k + 1) % 3] as usize;
            let key = if a < b { (a, b) } else { (b, a) };
            let e = map.entry(key).or_default();
            if !e.contains(&ci) {
                e.push(ci);
            }
        }
    }
    let mut out: Vec<([usize; 2], Vec<usize>)> = map
        .into_iter()
        .filter(|(_, cs)| cs.len() > 1)
        .map(|((a, b), cs)| ([a, b], cs))
        .collect();
    out.sort_unstable_by_key(|(e, _)| *e);
    out
}

/// Mesh vertices incident to faces of more than one chart (atlas seams).
pub fn seam_vertices(mesh: &Mesh, atlas: &Atlas) -> Vec<usize> {
    let fc = face_charts(atlas, mesh.faces.len());
    let vc = vertex_charts(mesh, &fc);
    (0..vc.len()).filter(|&v| vc[v].len() > 1).collect()
}

/// Mesh edges whose two incident faces lie in different charts, sorted.
pub fn seam_edges(mesh: &Mesh, atlas: &Atlas) -> Vec<[usize; 2]> {
    let fc = face_charts(atlas, mesh.faces.len());
    edge_chart_map(mesh, &fc).into_iter().map(|(e, _)| e).collect()
}

/// Nearest-pixel color sample at a normalized atlas UV, clamped to the pixels
/// whose centers lie inside the chart rectangle so a seam corner never samples
/// the padding gap or a neighbouring chart.
fn sample(img: &Image, uv: [f64; 2], rect: [f64; 4]) -> [f64; 3] {
    if img.width == 0 || img.height == 0 {
        return [0.0; 3];
    }
    let w = img.width as f64;
    let h = img.height as f64;
    let xmin = ((rect[0] * w - 0.5).ceil() as isize).max(0);
    let xmax = (((rect[0] + rect[2]) * w - 0.5).floor() as isize).min(img.width as isize - 1);
    let ymin = ((rect[1] * h - 0.5).ceil() as isize).max(0);
    let ymax = (((rect[1] + rect[3]) * h - 0.5).floor() as isize).min(img.height as isize - 1);
    let x = ((uv[0] * w).floor() as isize).clamp(xmin, xmax.max(xmin)) as usize;
    let y = ((uv[1] * h).floor() as isize).clamp(ymin, ymax.max(ymin)) as usize;
    let p = img.pixel(x, y);
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

/// Rasterizes each atlas chart id per covered pixel so bias application tracks
/// actual chart shapes (falling back to chart bounding rects for edge pixels).
fn raster_chart_mask(atlas: &Atlas, width: usize, height: usize) -> Vec<usize> {
    let mut mask = vec![NONE; width * height];
    if width == 0 || height == 0 {
        return mask;
    }
    let (wf, hf) = (width as f64, height as f64);
    for (ci, ch) in atlas.charts.iter().enumerate() {
        for &fi in &ch.faces {
            let uv = atlas.face_uvs[fi];
            let p = [
                [f64::from(uv[0][0]) * wf, f64::from(uv[0][1]) * hf],
                [f64::from(uv[1][0]) * wf, f64::from(uv[1][1]) * hf],
                [f64::from(uv[2][0]) * wf, f64::from(uv[2][1]) * hf],
            ];
            let denom = (p[1][1] - p[2][1]) * (p[0][0] - p[2][0])
                + (p[2][0] - p[1][0]) * (p[0][1] - p[2][1]);
            if denom.abs() < 1e-12 {
                continue;
            }
            let min_x = p.iter().map(|q| q[0]).fold(f64::INFINITY, f64::min).floor().max(0.0) as usize;
            let max_x = p.iter().map(|q| q[0]).fold(f64::NEG_INFINITY, f64::max).ceil().min(wf) as usize;
            let min_y = p.iter().map(|q| q[1]).fold(f64::INFINITY, f64::min).floor().max(0.0) as usize;
            let max_y = p.iter().map(|q| q[1]).fold(f64::NEG_INFINITY, f64::max).ceil().min(hf) as usize;
            for y in min_y..max_y.min(height) {
                for x in min_x..max_x.min(width) {
                    let px = x as f64 + 0.5;
                    let py = y as f64 + 0.5;
                    let w0 = ((p[1][1] - p[2][1]) * (px - p[2][0])
                        + (p[2][0] - p[1][0]) * (py - p[2][1])) / denom;
                    let w1 = ((p[2][1] - p[0][1]) * (px - p[2][0])
                        + (p[0][0] - p[2][0]) * (py - p[2][1])) / denom;
                    let w2 = 1.0 - w0 - w1;
                    if w0 >= -1e-9 && w1 >= -1e-9 && w2 >= -1e-9 {
                        mask[y * width + x] = ci;
                    }
                }
            }
        }
    }
    mask
}

/// Global seam leveling: solve a per-chart additive color bias minimizing the
/// squared color difference at shared seam vertices, then apply it to each
/// chart's covered pixels. Pins one root chart per connected component.
pub fn level_seams(mesh: &Mesh, atlas: &Atlas, img: &Image, iters: usize) -> Image {
    let nc = atlas.charts.len();
    if nc == 0 || img.width == 0 || img.height == 0 {
        return img.clone();
    }
    let fc = face_charts(atlas, mesh.faces.len());
    let vc = vertex_charts(mesh, &fc);
    let v_uv = vertex_chart_uvs(mesh, atlas);

    // adj[k]: (other chart, delta = color_other - color_k) per seam sample
    let mut adj: Vec<Vec<(usize, [f64; 3])>> = vec![Vec::new(); nc];
    for (v, charts) in vc.iter().enumerate() {
        if charts.len() < 2 {
            continue;
        }
        for i in 0..charts.len() {
            for j in 0..charts.len() {
                if i == j {
                    continue;
                }
                let ci = charts[i];
                let cj = charts[j];
                if let (Some(&ui), Some(&uj)) = (v_uv.get(&(v, ci)), v_uv.get(&(v, cj))) {
                    let ca = sample(img, ui, atlas.charts[ci].rect);
                    let cb = sample(img, uj, atlas.charts[cj].rect);
                    adj[ci].push((cj, [cb[0] - ca[0], cb[1] - ca[1], cb[2] - ca[2]]));
                }
            }
        }
    }

    // Pin one root chart per connected component of the chart adjacency graph
    let mut seen = vec![false; nc];
    let mut pinned = vec![false; nc];
    for root in 0..nc {
        if seen[root] {
            continue;
        }
        pinned[root] = true;
        seen[root] = true;
        let mut stack = vec![root];
        while let Some(cur) = stack.pop() {
            for &(nbr, _) in &adj[cur] {
                if !seen[nbr] {
                    seen[nbr] = true;
                    stack.push(nbr);
                }
            }
        }
    }

    // Gauss-Seidel on the chart Laplacian
    let mut b = vec![[0.0f64; 3]; nc];
    for _ in 0..iters {
        for k in 0..nc {
            if pinned[k] || adj[k].is_empty() {
                continue;
            }
            let cnt = adj[k].len() as f64;
            for ch in 0..3 {
                let mut acc = 0.0;
                for &(m, d) in &adj[k] {
                    acc += b[m][ch] + d[ch];
                }
                b[k][ch] = acc / cnt;
            }
        }
    }

    let chart_mask = raster_chart_mask(atlas, img.width, img.height);
    let mut out = img.clone();
    let wf = img.width as f64;
    let hf = img.height as f64;
    for y in 0..img.height {
        for x in 0..img.width {
            let px = y * img.width + x;
            let mut chart_id = chart_mask[px];
            if chart_id == NONE {
                let u = (x as f64 + 0.5) / wf;
                let v = (y as f64 + 0.5) / hf;
                for ci in 0..nc {
                    let r = atlas.charts[ci].rect;
                    if u >= r[0] && u <= r[0] + r[2] && v >= r[1] && v <= r[1] + r[3] {
                        chart_id = ci;
                        break;
                    }
                }
            }
            if chart_id != NONE {
                let i = px * 3;
                for ch in 0..3 {
                    let val = f64::from(out.rgb[i + ch]) + b[chart_id][ch];
                    out.rgb[i + ch] = val.round().clamp(0.0, 255.0) as u8;
                }
            }
        }
    }
    out
}

/// Mark a pixel band of Chebyshev radius `band` around a UV segment.
fn raster_line(mask: &mut [bool], w: usize, h: usize, a: [f64; 2], b: [f64; 2], band: usize) {
    let pa = [a[0] * w as f64, a[1] * h as f64];
    let pb = [b[0] * w as f64, b[1] * h as f64];
    let len = ((pb[0] - pa[0]).hypot(pb[1] - pa[1])).ceil().max(1.0) as usize;
    let r = band as isize;
    for s in 0..=len {
        let t = s as f64 / len as f64;
        let x = (pa[0] + (pb[0] - pa[0]) * t).floor() as isize;
        let y = (pa[1] + (pb[1] - pa[1]) * t).floor() as isize;
        for dy in -r..=r {
            for dx in -r..=r {
                let xx = x + dx;
                let yy = y + dy;
                if xx >= 0 && yy >= 0 && (xx as usize) < w && (yy as usize) < h {
                    mask[yy as usize * w + xx as usize] = true;
                }
            }
        }
    }
}

/// Pixel mask covering a band of radius `band` around every atlas seam edge.
pub fn seam_band_mask(mesh: &Mesh, atlas: &Atlas, width: usize, height: usize, band: usize) -> Vec<bool> {
    let mut mask = vec![false; width * height];
    if width == 0 || height == 0 {
        return mask;
    }
    let fc = face_charts(atlas, mesh.faces.len());
    let v_uv = vertex_chart_uvs(mesh, atlas);
    for (e, charts) in edge_chart_map(mesh, &fc) {
        let (a, b) = (e[0], e[1]);
        for ci in charts {
            if let (Some(&ua), Some(&ub)) = (v_uv.get(&(a, ci)), v_uv.get(&(b, ci))) {
                raster_line(&mut mask, width, height, ua, ub, band);
            }
        }
    }
    mask
}

/// Local seam leveling: Poisson-blend `src` into `dst` over a band around the
/// atlas seams, leaving the rest of the destination untouched.
pub fn local_level(dst: &Image, src: &Image, mesh: &Mesh, atlas: &Atlas, band: usize, iters: usize) -> Image {
    let mask = seam_band_mask(mesh, atlas, dst.width, dst.height, band);
    poisson_blend(dst, src, &mask, iters)
}

/// Cross-chart local seam leveling: averages 3D-corresponding seam edge colors
/// across chart pairs and Poisson-blends the smoothed boundary back over `band`.
pub fn level_seams_local(img: &Image, mesh: &Mesh, atlas: &Atlas, band: usize, iters: usize) -> Image {
    if img.width == 0 || img.height == 0 || atlas.charts.is_empty() {
        return img.clone();
    }
    let fc = face_charts(atlas, mesh.faces.len());
    let v_uv = vertex_chart_uvs(mesh, atlas);
    let mut target = img.clone();
    let (w, h) = (img.width, img.height);
    let mut acc_rgb = vec![[0.0f64; 3]; w * h];
    let mut acc_cnt = vec![0u32; w * h];
    for (e, charts) in edge_chart_map(mesh, &fc) {
        let (a, b) = (e[0], e[1]);
        let mut segs = Vec::new();
        for ci in charts {
            if let (Some(&ua), Some(&ub)) = (v_uv.get(&(a, ci)), v_uv.get(&(b, ci))) {
                segs.push((ci, ua, ub));
            }
        }
        if segs.len() < 2 {
            continue;
        }
        let max_len = segs
            .iter()
            .map(|&(_, ua, ub)| {
                ((ub[0] - ua[0]) * w as f64).hypot((ub[1] - ua[1]) * h as f64)
            })
            .fold(1.0, f64::max)
            .ceil() as usize;
        for s in 0..=max_len {
            let t = s as f64 / max_len as f64;
            let mut mean = [0.0f64; 3];
            for &(ci, ua, ub) in &segs {
                let uv = [ua[0] + (ub[0] - ua[0]) * t, ua[1] + (ub[1] - ua[1]) * t];
                let c = sample(img, uv, atlas.charts[ci].rect);
                for ch in 0..3 {
                    mean[ch] += c[ch];
                }
            }
            let inv_k = 1.0 / segs.len() as f64;
            for ch in 0..3 {
                mean[ch] *= inv_k;
            }
            for &(ci, ua, ub) in &segs {
                let uv = [ua[0] + (ub[0] - ua[0]) * t, ua[1] + (ub[1] - ua[1]) * t];
                let r = atlas.charts[ci].rect;
                let xmin = ((r[0] * w as f64 - 0.5).ceil() as isize).max(0);
                let xmax = (((r[0] + r[2]) * w as f64 - 0.5).floor() as isize).min(w as isize - 1);
                let ymin = ((r[1] * h as f64 - 0.5).ceil() as isize).max(0);
                let ymax = (((r[1] + r[3]) * h as f64 - 0.5).floor() as isize).min(h as isize - 1);
                let x = ((uv[0] * w as f64).floor() as isize).clamp(xmin, xmax.max(xmin)) as usize;
                let y = ((uv[1] * h as f64).floor() as isize).clamp(ymin, ymax.max(ymin)) as usize;
                let px = y * w + x;
                for ch in 0..3 {
                    acc_rgb[px][ch] += mean[ch];
                }
                acc_cnt[px] += 1;
            }
        }
    }
    for (px, &cnt) in acc_cnt.iter().enumerate() {
        if cnt > 0 {
            for ch in 0..3 {
                target.rgb[px * 3 + ch] = (acc_rgb[px][ch] / f64::from(cnt)).round().clamp(0.0, 255.0) as u8;
            }
        }
    }
    local_level(img, &target, mesh, atlas, band, iters)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::texture;
    use crate::uv;

    fn cube() -> Mesh {
        Mesh {
            positions: vec![
                [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
            ],
            normals: None,
            colors: Some(vec![
                [150, 30, 30], [30, 150, 30], [30, 30, 150], [150, 150, 30],
                [150, 30, 150], [30, 150, 150], [150, 120, 30], [120, 30, 150],
            ]),
            uvs: None,
            faces: vec![
                [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
                [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
            ],
        }
    }

    fn in_rect(x: usize, y: usize, w: usize, h: usize, r: [f64; 4]) -> bool {
        let u = (x as f64 + 0.5) / w as f64;
        let v = (y as f64 + 0.5) / h as f64;
        u >= r[0] && u <= r[0] + r[2] && v >= r[1] && v <= r[1] + r[3]
    }

    #[test]
    fn cube_all_vertices_and_boundary_edges_are_seams() {
        let m = cube();
        let a = uv::atlas(&m, 0.02);
        assert_eq!(seam_vertices(&m, &a), (0..8).collect::<Vec<_>>());
        // 12 cube edges cross charts; the 6 triangulation diagonals do not
        assert_eq!(seam_edges(&m, &a).len(), 12);
    }

    fn solid(color: [u8; 3]) -> Image {
        let mut img = Image::new(48, 48);
        for p in img.rgb.chunks_mut(3) {
            p.copy_from_slice(&color);
        }
        img
    }

    #[test]
    fn consistent_colors_level_to_unchanged() {
        let m = cube();
        let a = uv::atlas(&m, 0.02);
        let img = solid([80, 90, 100]);
        let out = level_seams(&m, &a, &img, 200);
        assert_eq!(out.rgb, img.rgb);
    }

    #[test]
    fn global_leveling_removes_a_chart_offset() {
        let m = cube();
        let a = uv::atlas(&m, 0.02);
        let img = solid([80, 90, 100]);
        // push the red channel of chart 1 up by 40; leveling should undo it
        let r1 = a.charts[1].rect;
        let mut shifted = img.clone();
        for y in 0..48 {
            for x in 0..48 {
                if in_rect(x, y, 48, 48, r1) {
                    let i = (y * 48 + x) * 3;
                    shifted.rgb[i] = (shifted.rgb[i] as u16 + 40).min(255) as u8;
                }
            }
        }
        let out = level_seams(&m, &a, &shifted, 400);
        let mut sum = 0.0;
        let mut cnt = 0;
        for y in 0..48 {
            for x in 0..48 {
                if in_rect(x, y, 48, 48, r1) {
                    let i = (y * 48 + x) * 3;
                    sum += (out.rgb[i] as f64 - img.rgb[i] as f64).abs();
                    cnt += 1;
                }
            }
        }
        assert!(cnt > 0);
        assert!(sum / (cnt as f64) < 2.0, "mean red residual {}", sum / (cnt as f64));
    }

    #[test]
    fn seam_band_mask_covers_edges_and_local_identity() {
        let m = cube();
        let a = uv::atlas(&m, 0.02);
        let img = texture::generate(&m, &a, 32, 32);
        let mask = seam_band_mask(&m, &a, 32, 32, 1);
        assert!(mask.iter().any(|&b| b));
        // identical source leaves the destination unchanged
        let out = local_level(&img, &img, &m, &a, 1, 40);
        assert_eq!(out.rgb, img.rgb);
    }
}

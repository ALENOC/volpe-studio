//! Texture image generation from a UV atlas for Volpe Studio.
//!
//! Rasterizes each face's atlas UV triangle into an RGB image, either by
//! barycentric interpolation of vertex colors ([`generate`]) or by projecting a
//! source camera view onto the surface ([`project`]), and writes the result as a
//! binary PPM (P6) that an MTL material can reference. [`texture_views`]
//! orchestrates the full multi-view pipeline: MRF view-label refinement,
//! projection, coverage tracking and chart-bounded hole filling. Hand-rolled on
//! `volpe-io` and `volpe-geom`; no external deps.

use crate::uv::Atlas;
use crate::views::{Camera, NO_VIEW};
use std::collections::VecDeque;
use std::io::Write;
use volpe_geom::linalg::{self, V3};
use volpe_io::{IoError, Mesh};

/// An 8-bit RGB image, three bytes per pixel, row-major from the top left.
#[derive(Debug, Clone, PartialEq)]
pub struct Image {
    /// Width in pixels.
    pub width: usize,
    /// Height in pixels.
    pub height: usize,
    /// Interleaved RGB bytes (`width * height * 3`).
    pub rgb: Vec<u8>,
}

impl Image {
    /// A black image of the given size.
    pub fn new(width: usize, height: usize) -> Self {
        Image { width, height, rgb: vec![0; width * height * 3] }
    }

    /// The RGB triple at a pixel.
    pub fn pixel(&self, x: usize, y: usize) -> [u8; 3] {
        let i = (y * self.width + x) * 3;
        [self.rgb[i], self.rgb[i + 1], self.rgb[i + 2]]
    }
}

/// Visits every pixel center covered by a UV triangle scaled to `wf` x `hf`,
/// calling `f(x, y, w0, w1, w2)` with the barycentric weights. UV `v` maps to the
/// image row directly (v = 0 at the top). Degenerate triangles are skipped.
fn raster_uv<F: FnMut(usize, usize, f64, f64, f64)>(
    uv: [[f32; 2]; 3],
    wf: f64,
    hf: f64,
    width: usize,
    height: usize,
    mut f: F,
) {
    let p = [
        [f64::from(uv[0][0]) * wf, f64::from(uv[0][1]) * hf],
        [f64::from(uv[1][0]) * wf, f64::from(uv[1][1]) * hf],
        [f64::from(uv[2][0]) * wf, f64::from(uv[2][1]) * hf],
    ];
    let denom = (p[1][1] - p[2][1]) * (p[0][0] - p[2][0])
        + (p[2][0] - p[1][0]) * (p[0][1] - p[2][1]);
    if denom.abs() < 1e-12 {
        return;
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
            if w0 < -1e-9 || w1 < -1e-9 || w2 < -1e-9 {
                continue;
            }
            f(x, y, w0, w1, w2);
        }
    }
}

/// Rasterizes the atlas into a `width` x `height` image. Each face's UV triangle
/// is filled by barycentric interpolation of its three vertex colors. Faces are
/// skipped when the mesh has no per-vertex colors. Background pixels stay black.
pub fn generate(mesh: &Mesh, atlas: &Atlas, width: usize, height: usize) -> Image {
    let mut img = Image::new(width, height);
    let Some(colors) = &mesh.colors else { return img };
    if width == 0 || height == 0 {
        return img;
    }
    let (wf, hf) = (width as f64, height as f64);
    for (fi, f) in mesh.faces.iter().enumerate() {
        let c = [
            to_rgb(colors[f[0] as usize]),
            to_rgb(colors[f[1] as usize]),
            to_rgb(colors[f[2] as usize]),
        ];
        raster_uv(atlas.face_uvs[fi], wf, hf, width, height, |x, y, w0, w1, w2| {
            let i = (y * width + x) * 3;
            for k in 0..3 {
                let v = w0 * c[0][k] + w1 * c[1][k] + w2 * c[2][k];
                img.rgb[i + k] = v.round().clamp(0.0, 255.0) as u8;
            }
        });
    }
    img
}

/// Projects source camera views onto the mesh and rasterizes the result into the
/// atlas. `views[fi]` names the source camera for face `fi` (see
/// [`crate::views::select_views`]); [`NO_VIEW`] or an out-of-range index leaves
/// the face black. Each source image must match its camera's sensor size. A
/// covered atlas pixel is mapped back to a world point by barycentric
/// interpolation of the face corners, projected into the source camera and
/// sampled with nearest-neighbor lookup. Background pixels stay black.
pub fn project(
    mesh: &Mesh,
    atlas: &Atlas,
    views: &[usize],
    cams: &[Camera],
    images: &[Image],
    width: usize,
    height: usize,
) -> Image {
    project_inner(mesh, atlas, views, cams, images, width, height, false).0
}

/// [`project`] with bilinear source sampling: each source lookup interpolates the
/// four neighbouring sensor pixels instead of taking the nearest one, smoothing
/// the colorized atlas at the cost of a little sharpness.
pub fn project_bilinear(
    mesh: &Mesh,
    atlas: &Atlas,
    views: &[usize],
    cams: &[Camera],
    images: &[Image],
    width: usize,
    height: usize,
) -> Image {
    project_inner(mesh, atlas, views, cams, images, width, height, true).0
}

/// [`project`] plus a per-pixel coverage mask: `covered[i]` is true where a
/// source sample was actually written (the face had a valid view and its world
/// point projected inside the sensor). Chart pixels left black because no view
/// covered them are holes; pixels outside every chart stay false.
fn project_covered(
    mesh: &Mesh,
    atlas: &Atlas,
    views: &[usize],
    cams: &[Camera],
    images: &[Image],
    width: usize,
    height: usize,
) -> (Image, Vec<bool>) {
    project_inner(mesh, atlas, views, cams, images, width, height, false)
}

fn project_inner(
    mesh: &Mesh,
    atlas: &Atlas,
    views: &[usize],
    cams: &[Camera],
    images: &[Image],
    width: usize,
    height: usize,
    bilinear: bool,
) -> (Image, Vec<bool>) {
    let mut img = Image::new(width, height);
    let mut covered = vec![false; width * height];
    if width == 0 || height == 0 {
        return (img, covered);
    }
    let (wf, hf) = (width as f64, height as f64);
    for (fi, &f) in mesh.faces.iter().enumerate() {
        let ci = views.get(fi).copied().unwrap_or(NO_VIEW);
        if ci == NO_VIEW || ci >= cams.len() || ci >= images.len() {
            continue;
        }
        let (cam, src) = (&cams[ci], &images[ci]);
        let a = v3(mesh.positions[f[0] as usize]);
        let b = v3(mesh.positions[f[1] as usize]);
        let c = v3(mesh.positions[f[2] as usize]);
        raster_uv(atlas.face_uvs[fi], wf, hf, width, height, |x, y, w0, w1, w2| {
            let world = linalg::add(
                linalg::add(linalg::scale(a, w0), linalg::scale(b, w1)),
                linalg::scale(c, w2),
            );
            if let Some((uv, _)) = cam.project(world) {
                let col = if bilinear { sample_bilinear(src, uv[0], uv[1]) } else { sample_nearest(src, uv[0], uv[1]) };
                let i = (y * width + x) * 3;
                img.rgb[i..i + 3].copy_from_slice(&col);
                covered[y * width + x] = true;
            }
        });
    }
    (img, covered)
}

/// Marks every atlas pixel inside some face's UV triangle (the chart interior),
/// independent of source-view sampling. Used to keep hole filling inside charts
/// so the padding gaps between charts stay black.
fn chart_mask(mesh: &Mesh, atlas: &Atlas, width: usize, height: usize) -> Vec<bool> {
    let mut mask = vec![false; width * height];
    if width == 0 || height == 0 {
        return mask;
    }
    let (wf, hf) = (width as f64, height as f64);
    for fi in 0..mesh.faces.len() {
        raster_uv(atlas.face_uvs[fi], wf, hf, width, height, |x, y, _, _, _| {
            mask[y * width + x] = true;
        });
    }
    mask
}

/// Full multi-view projective texturing. Refines the per-face source-view labels
/// with the Potts MRF ([`crate::views::refine_views`], weight `lambda`, `iters`
/// sweeps; `lambda == 0` reduces to greedy best-view selection), projects each
/// face from its chosen camera image, then fills chart pixels no view covered
/// from the nearest covered pixel ([`fill_holes`]). Filling is restricted to the
/// chart interior so atlas padding stays black. Faces seen by no camera stay
/// black unless a neighbouring covered chart pixel fills them.
pub fn texture_views(
    mesh: &Mesh,
    atlas: &Atlas,
    cams: &[Camera],
    images: &[Image],
    width: usize,
    height: usize,
    lambda: f64,
    iters: usize,
) -> Image {
    texture_views_with_coverage(mesh, atlas, cams, images, width, height, lambda, iters).0
}

/// Options for multi-view texture baking.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TextureOptions {
    /// Use bilinear source image sampling (vs nearest neighbor).
    pub bilinear: bool,
    /// MRF smoothness weight between adjacent faces.
    pub lambda: f64,
    /// MRF belief-propagation sweep iterations.
    pub mrf_iters: usize,
    /// Global per-chart color leveling iterations (0 to skip).
    pub color_level_iters: usize,
    /// UV-border dilation iterations after baking (0 to skip).
    pub edge_pad_iters: usize,
}

impl Default for TextureOptions {
    fn default() -> Self {
        Self {
            bilinear: true,
            lambda: 0.25,
            mrf_iters: 8,
            color_level_iters: 200,
            edge_pad_iters: 4,
        }
    }
}

/// Full multi-view projective texturing with configurable sampling, MRF view
/// selection, chart-bounded hole filling, global seam leveling, and edge padding.
pub fn texture_views_with_options(
    mesh: &Mesh,
    atlas: &Atlas,
    cams: &[Camera],
    images: &[Image],
    width: usize,
    height: usize,
    opts: TextureOptions,
) -> (Image, usize) {
    let labels = crate::views::refine_views(mesh, cams, opts.lambda, opts.mrf_iters);
    let (img, sampled) = project_inner(mesh, atlas, &labels, cams, images, width, height, opts.bilinear);
    let chart = chart_mask(mesh, atlas, width, height);
    let filled = fill_holes_in_mask(&img, &sampled, &chart);
    let leveled = if opts.color_level_iters > 0 {
        crate::seam::level_seams(mesh, atlas, &filled, opts.color_level_iters)
    } else {
        filled
    };
    let padded = if opts.edge_pad_iters > 0 {
        crate::uv::edge_padding(&leveled, &chart, opts.edge_pad_iters)
    } else {
        leveled
    };
    let covered = sampled.iter().filter(|&&valid| valid).count();
    (padded, covered)
}

/// Returns the atlas and the number of pixels observed directly by a camera.
pub fn texture_views_with_coverage(
    mesh: &Mesh,
    atlas: &Atlas,
    cams: &[Camera],
    images: &[Image],
    width: usize,
    height: usize,
    lambda: f64,
    iters: usize,
) -> (Image, usize) {
    let labels = crate::views::refine_views(mesh, cams, lambda, iters);
    let (img, sampled) = project_covered(mesh, atlas, &labels, cams, images, width, height);
    let chart = chart_mask(mesh, atlas, width, height);
    let out = fill_holes_in_mask(&img, &sampled, &chart);
    let covered = sampled.iter().filter(|&&valid| valid).count();
    (out, covered)
}

fn sample_nearest(img: &Image, u: f64, v: f64) -> [u8; 3] {
    if img.width == 0 || img.height == 0 {
        return [0, 0, 0];
    }
    let x = (u.floor() as isize).clamp(0, img.width as isize - 1) as usize;
    let y = (v.floor() as isize).clamp(0, img.height as isize - 1) as usize;
    img.pixel(x, y)
}

/// Bilinear sample at continuous pixel coordinates `(u, v)`: interpolates the
/// four neighbours around `(floor(u), floor(v))` by the fractional offsets, with
/// indices clamped to the image bounds. An integer coordinate returns that pixel
/// exactly; an empty image returns black.
pub fn sample_bilinear(img: &Image, u: f64, v: f64) -> [u8; 3] {
    if img.width == 0 || img.height == 0 {
        return [0, 0, 0];
    }
    let xmax = img.width as isize - 1;
    let ymax = img.height as isize - 1;
    let x0 = (u.floor() as isize).clamp(0, xmax);
    let y0 = (v.floor() as isize).clamp(0, ymax);
    let x1 = (x0 + 1).min(xmax);
    let y1 = (y0 + 1).min(ymax);
    let fx = (u - u.floor()).clamp(0.0, 1.0);
    let fy = (v - v.floor()).clamp(0.0, 1.0);
    let c00 = img.pixel(x0 as usize, y0 as usize);
    let c10 = img.pixel(x1 as usize, y0 as usize);
    let c01 = img.pixel(x0 as usize, y1 as usize);
    let c11 = img.pixel(x1 as usize, y1 as usize);
    let mut out = [0u8; 3];
    for k in 0..3 {
        let top = f64::from(c00[k]) * (1.0 - fx) + f64::from(c10[k]) * fx;
        let bot = f64::from(c01[k]) * (1.0 - fx) + f64::from(c11[k]) * fx;
        out[k] = (top * (1.0 - fy) + bot * fy).round().clamp(0.0, 255.0) as u8;
    }
    out
}

/// Reprojects a source image into a destination camera view given per-pixel
/// source depth and the two camera poses (the image-to-image warp). Each source
/// pixel with positive depth is back-projected to a world point through
/// `src_cam`, then forward-splatted into `dst_cam` at its projected location.
/// `depth` holds one camera-space z per source pixel (row-major); a destination
/// z-buffer keeps the nearest sample where splats overlap. The result has the
/// destination sensor size; pixels no source sample reaches stay black.
pub fn project_image_to_image(
    src: &Image,
    depth: &[f64],
    src_cam: &Camera,
    dst_cam: &Camera,
) -> Image {
    let mut out = Image::new(dst_cam.width, dst_cam.height);
    if src.width == 0 || src.height == 0 || dst_cam.width == 0 || dst_cam.height == 0 {
        return out;
    }
    let mut zbuf = vec![f64::INFINITY; dst_cam.width * dst_cam.height];
    let inv = src_cam.pose.inverse();
    for y in 0..src.height {
        for x in 0..src.width {
            let i = y * src.width + x;
            let z = depth.get(i).copied().unwrap_or(0.0);
            if z <= 1e-9 {
                continue;
            }
            let pc = [
                (x as f64 - src_cam.cx) / src_cam.fx * z,
                (y as f64 - src_cam.cy) / src_cam.fy * z,
                z,
            ];
            let world = inv.apply(pc);
            if let Some((uv, zdst)) = dst_cam.project(world) {
                let dx = uv[0].round() as usize;
                let dy = uv[1].round() as usize;
                if dx >= dst_cam.width || dy >= dst_cam.height {
                    continue;
                }
                let j = dy * dst_cam.width + dx;
                if zdst < zbuf[j] {
                    zbuf[j] = zdst;
                    out.rgb[j * 3..j * 3 + 3].copy_from_slice(&src.pixel(x, y));
                }
            }
        }
    }
    out
}

fn v3(p: [f32; 3]) -> V3 {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

fn to_rgb(c: [u8; 3]) -> [f64; 3] {
    [f64::from(c[0]), f64::from(c[1]), f64::from(c[2])]
}

/// Fills uncovered atlas pixels from the nearest covered pixel. `covered` holds
/// one flag per pixel (row-major, `width * height`); a covered pixel keeps its
/// color, a hole takes the color of the closest covered pixel found by
/// 4-neighbour breadth-first propagation. Pixels beyond the mask length are
/// treated as holes. With no covered pixel the image is returned unchanged.
/// Bilinear/cubic sampling and patch-hole sorting are not modelled here.
pub fn fill_holes(img: &Image, covered: &[bool]) -> Image {
    let n = img.width * img.height;
    let all = vec![true; n];
    fill_holes_in_mask(img, covered, &all)
}

/// Fills uncovered pixels only within `allowed`, stopping at chart/background boundaries
/// so colors never bleed across empty padding gaps from one chart into another.
pub fn fill_holes_in_mask(img: &Image, covered: &[bool], allowed: &[bool]) -> Image {
    let (w, h) = (img.width, img.height);
    let n = w * h;
    let mut src: Vec<usize> = (0..n)
        .map(|i| if covered.get(i).copied().unwrap_or(false) { i } else { usize::MAX })
        .collect();
    let mut queue: VecDeque<usize> = (0..n).filter(|&i| src[i] != usize::MAX).collect();
    while let Some(i) = queue.pop_front() {
        let (x, y) = (i % w, i / w);
        let s = src[i];
        let mut visit = |j: usize| {
            if src[j] == usize::MAX && allowed.get(j).copied().unwrap_or(false) {
                src[j] = s;
                queue.push_back(j);
            }
        };
        if x > 0 { visit(i - 1); }
        if x + 1 < w { visit(i + 1); }
        if y > 0 { visit(i - w); }
        if y + 1 < h { visit(i + w); }
    }
    let mut out = img.clone();
    for i in 0..n {
        if src[i] != usize::MAX && src[i] != i {
            let c = img.pixel(src[i] % w, src[i] / w);
            out.rgb[i * 3..i * 3 + 3].copy_from_slice(&c);
        }
    }
    out
}

/// Finds the hole patches of a coverage mask: each patch is a 4-connected
/// component of uncovered pixels (a list of row-major indices), so adjacent
/// holes merge into one patch. Patches are sorted by descending size. Pixels
/// beyond the mask length are treated as holes; a fully covered mask yields no
/// patches. Used to rank and manage texture holes before filling.
pub fn hole_patches(covered: &[bool], width: usize, height: usize) -> Vec<Vec<usize>> {
    let n = width * height;
    let is_hole = |i: usize| !covered.get(i).copied().unwrap_or(false);
    let mut seen = vec![false; n];
    let mut patches: Vec<Vec<usize>> = Vec::new();
    for start in 0..n {
        if seen[start] || !is_hole(start) {
            continue;
        }
        let mut stack = vec![start];
        seen[start] = true;
        let mut patch = Vec::new();
        while let Some(i) = stack.pop() {
            patch.push(i);
            let (x, y) = (i % width, i / width);
            let mut visit = |j: usize| {
                if !seen[j] && is_hole(j) {
                    seen[j] = true;
                    stack.push(j);
                }
            };
            if x > 0 { visit(i - 1); }
            if x + 1 < width { visit(i + 1); }
            if y > 0 { visit(i - width); }
            if y + 1 < height { visit(i + width); }
        }
        patches.push(patch);
    }
    patches.sort_by(|a, b| b.len().cmp(&a.len()));
    patches
}

/// Harmonizes an image's color to a reference by matching each channel's mean
/// and standard deviation (global gain + bias transfer): `out = (in - mean_in) *
/// (std_ref / std_in) + mean_ref`, clamped to 0..255. A channel whose source
/// deviation is near zero is shifted by the mean difference only. Used to bring
/// multiple source views to a common color balance before blending. Both images
/// must have the same pixel count; an empty image is returned unchanged.
pub fn color_adjust(img: &Image, reference: &Image) -> Image {
    let n = img.width * img.height;
    if n == 0 || reference.width * reference.height != n {
        return img.clone();
    }
    let nf = n as f64;
    let mut out = img.clone();
    for k in 0..3 {
        let (mut si, mut ri) = (0.0, 0.0);
        for i in 0..n {
            si += f64::from(img.rgb[i * 3 + k]);
            ri += f64::from(reference.rgb[i * 3 + k]);
        }
        let (mi, mr) = (si / nf, ri / nf);
        let (mut vi, mut vr) = (0.0, 0.0);
        for i in 0..n {
            let di = f64::from(img.rgb[i * 3 + k]) - mi;
            let dr = f64::from(reference.rgb[i * 3 + k]) - mr;
            vi += di * di;
            vr += dr * dr;
        }
        let (sdi, sdr) = ((vi / nf).sqrt(), (vr / nf).sqrt());
        let gain = if sdi > 1e-6 { sdr / sdi } else { 1.0 };
        for i in 0..n {
            let v = (f64::from(img.rgb[i * 3 + k]) - mi) * gain + mr;
            out.rgb[i * 3 + k] = v.round().clamp(0.0, 255.0) as u8;
        }
    }
    out
}

/// Poisson-blends a source region into a destination image (seamless clone).
/// `mask` flags the pixels to replace (row-major, `width * height`). Inside the
/// mask each channel solves the Laplace equation guided by the source gradient,
/// with the destination as the Dirichlet boundary; outside the mask the
/// destination is kept. Solved by `iters` Jacobi sweeps over the 4-neighbour
/// grid. A flat source (zero gradient) collapses to the boundary value. Images
/// must share the pixel count; a mismatch or empty image returns the destination.
pub fn poisson_blend(dst: &Image, src: &Image, mask: &[bool], iters: usize) -> Image {
    let (w, h) = (dst.width, dst.height);
    let n = w * h;
    if n == 0 || src.width * src.height != n {
        return dst.clone();
    }
    let inside = |i: usize| mask.get(i).copied().unwrap_or(false);
    let mut out = dst.clone();
    for k in 0..3 {
        let d: Vec<f64> = (0..n).map(|i| f64::from(dst.rgb[i * 3 + k])).collect();
        let s: Vec<f64> = (0..n).map(|i| f64::from(src.rgb[i * 3 + k])).collect();
        let mut f = d.clone();
        for _ in 0..iters {
            for parity in 0..2 {
                for y in 0..h {
                    for x in (0..w).skip((y + parity) % 2).step_by(2) {
                        let i = y * w + x;
                        if !inside(i) {
                            continue;
                        }
                        let mut rhs = 0.0;
                        let mut guidance = 0.0;
                        let mut count = 0.0;
                        let mut acc = |j: usize| {
                            rhs += if inside(j) { f[j] } else { d[j] };
                            guidance += s[i] - s[j];
                            count += 1.0;
                        };
                        if x > 0 { acc(i - 1); }
                        if x + 1 < w { acc(i + 1); }
                        if y > 0 { acc(i - w); }
                        if y + 1 < h { acc(i + w); }
                        if count > 0.0 {
                            f[i] = (rhs + guidance) / count;
                        } else {
                            f[i] = s[i];
                        }
                    }
                }
            }
        }
        for i in 0..n {
            out.rgb[i * 3 + k] = f[i].round().clamp(0.0, 255.0) as u8;
        }
    }
    out
}

/// Writes the image as a binary PPM (P6, maxval 255).
pub fn write_ppm<W: Write>(img: &Image, mut w: W) -> Result<(), IoError> {
    writeln!(w, "P6\n{} {}\n255", img.width, img.height)?;
    w.write_all(&img.rgb)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::uv;
    use volpe_geom::pose::Pose;

    fn front_cam() -> Camera {
        Camera { fx: 100.0, fy: 100.0, cx: 50.0, cy: 50.0, width: 100, height: 100, pose: Pose::identity() }
    }

    fn front_mesh() -> (Mesh, Atlas) {
        let m = Mesh {
            positions: vec![[-0.5, -0.5, 2.0], [0.0, 0.5, 2.0], [0.5, -0.5, 2.0]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 1, 2]],
        };
        let a = uv::atlas(&m, 0.0);
        (m, a)
    }

    fn solid(color: [u8; 3]) -> Image {
        let mut img = Image::new(100, 100);
        for p in img.rgb.chunks_mut(3) {
            p.copy_from_slice(&color);
        }
        img
    }

    fn colored_tri() -> (Mesh, Atlas) {
        let m = Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            normals: None,
            colors: Some(vec![[255, 0, 0], [0, 255, 0], [0, 0, 255]]),
            uvs: None,
            faces: vec![[0, 1, 2]],
        };
        let a = uv::atlas(&m, 0.0);
        (m, a)
    }

    #[test]
    fn rasterizes_triangle_with_interpolated_colors() {
        let (m, a) = colored_tri();
        let img = generate(&m, &a, 16, 16);
        assert_eq!(img.rgb.len(), 16 * 16 * 3);
        // the chart fills the atlas; the triangle covers part of it
        let covered = (0..16).flat_map(|y| (0..16).map(move |x| (x, y)))
            .filter(|&(x, y)| img.pixel(x, y) != [0, 0, 0]).count();
        assert!(covered > 20, "covered {covered}");
        // every covered pixel is a convex blend of the three corner colors
        for y in 0..16 {
            for x in 0..16 {
                let p = img.pixel(x, y);
                if p != [0, 0, 0] {
                    assert!(p[0] as u16 + p[1] as u16 + p[2] as u16 <= 255 + 2);
                }
            }
        }
    }

    #[test]
    fn no_colors_is_black() {
        let (mut m, a) = colored_tri();
        m.colors = None;
        let img = generate(&m, &a, 8, 8);
        assert!(img.rgb.iter().all(|&b| b == 0));
    }

    #[test]
    fn ppm_header_and_payload() {
        let img = Image { width: 2, height: 1, rgb: vec![1, 2, 3, 4, 5, 6] };
        let mut buf = Vec::new();
        write_ppm(&img, &mut buf).unwrap();
        assert!(buf.starts_with(b"P6\n2 1\n255\n"));
        assert_eq!(&buf[buf.len() - 6..], &[1, 2, 3, 4, 5, 6]);
    }

    #[test]
    fn project_solid_source_fills_triangle() {
        let (m, a) = front_mesh();
        let src = solid([10, 20, 30]);
        let img = project(&m, &a, &[0], &[front_cam()], &[src], 32, 32);
        let covered = img.rgb.chunks(3).filter(|p| p.iter().any(|&b| b != 0)).count();
        assert!(covered > 20, "covered {covered}");
        for p in img.rgb.chunks(3) {
            assert!(p == [0, 0, 0] || p == [10, 20, 30], "pixel {p:?}");
        }
    }

    #[test]
    fn project_samples_spatially_varying_source() {
        let (m, a) = front_mesh();
        let mut src = Image::new(100, 100);
        for y in 0..100 {
            for x in 0..100 {
                let c = if x < 50 { [255, 0, 0] } else { [0, 0, 255] };
                let i = (y * 100 + x) * 3;
                src.rgb[i..i + 3].copy_from_slice(&c);
            }
        }
        let img = project(&m, &a, &[0], &[front_cam()], &[src], 64, 64);
        assert!(img.rgb.chunks(3).any(|p| p == [255, 0, 0]), "no red half");
        assert!(img.rgb.chunks(3).any(|p| p == [0, 0, 255]), "no blue half");
    }

    #[test]
    fn project_no_view_or_bad_index_is_black() {
        let (m, a) = front_mesh();
        let src = solid([10, 20, 30]);
        let cam = front_cam();
        let none = project(&m, &a, &[NO_VIEW], &[cam], &[src.clone()], 16, 16);
        assert!(none.rgb.iter().all(|&b| b == 0));
        let bad = project(&m, &a, &[5], &[cam], &[src], 16, 16);
        assert!(bad.rgb.iter().all(|&b| b == 0));
    }

    #[test]
    fn texture_views_full_coverage_matches_project() {
        let (m, a) = front_mesh();
        let cam = front_cam();
        let src = solid([10, 20, 30]);
        let labels = crate::views::select_views(&m, &[cam]);
        let plain = project(&m, &a, &labels, &[cam], &[src.clone()], 32, 32);
        let orchestrated = texture_views(&m, &a, &[cam], &[src], 32, 32, 0.0, 10);
        assert_eq!(orchestrated, plain);
    }

    #[test]
    fn texture_views_fills_uncovered_chart_pixels() {
        let (m, a) = front_mesh();
        let mut cam = front_cam();
        cam.cx = 0.0; // shift the principal point so part of the triangle leaves the sensor
        let src = solid([10, 20, 30]);
        let labels = crate::views::select_views(&m, &[cam]);
        let plain = project(&m, &a, &labels, &[cam], &[src.clone()], 32, 32);
        let filled = texture_views(&m, &a, &[cam], &[src], 32, 32, 0.0, 10);
        let chart = chart_mask(&m, &a, 32, 32);
        let mut holes = 0;
        for i in 0..32 * 32 {
            let p = &filled.rgb[i * 3..i * 3 + 3];
            if chart[i] {
                assert_eq!(p, &[10, 20, 30], "chart pixel {i} not filled");
                if plain.rgb[i * 3..i * 3 + 3] == [0, 0, 0] {
                    holes += 1;
                }
            } else {
                assert_eq!(p, &[0, 0, 0], "background pixel {i} not black");
            }
        }
        assert!(holes > 0, "expected uncovered chart pixels in the plain projection");
    }

    #[test]
    fn texture_views_no_cameras_is_black() {
        let (m, a) = front_mesh();
        let img = texture_views(&m, &a, &[], &[], 16, 16, 0.5, 10);
        assert!(img.rgb.iter().all(|&b| b == 0));
    }

    #[test]
    fn texture_views_keeps_padding_black_between_charts() {
        // two disjoint triangles pack into separate charts; a solid source covers
        // both, but the gap between charts must stay black
        let m = Mesh {
            positions: vec![
                [-0.5, -0.5, 2.0], [0.0, 0.5, 2.0], [0.5, -0.5, 2.0],
                [-0.5, -0.5, 4.0], [0.0, 0.5, 4.0], [0.5, -0.5, 4.0],
            ],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 1, 2], [3, 4, 5]],
        };
        let a = uv::atlas(&m, 0.0);
        let cam = front_cam();
        let src = solid([10, 20, 30]);
        let img = texture_views(&m, &a, &[cam], &[src], 32, 32, 0.0, 10);
        let chart = chart_mask(&m, &a, 32, 32);
        for i in 0..32 * 32 {
            if !chart[i] {
                assert_eq!(&img.rgb[i * 3..i * 3 + 3], &[0, 0, 0], "padding pixel {i}");
            }
        }
        assert!(img.rgb.chunks(3).any(|p| p == [10, 20, 30]));
    }

    #[test]
    fn fill_holes_takes_nearest_covered_color() {
        // 5x1 row: covered red at x=0, covered blue at x=4, holes between
        let mut img = Image::new(5, 1);
        img.rgb[0..3].copy_from_slice(&[255, 0, 0]);
        img.rgb[12..15].copy_from_slice(&[0, 0, 255]);
        let covered = vec![true, false, false, false, true];
        let out = fill_holes(&img, &covered);
        assert_eq!(out.pixel(0, 0), [255, 0, 0]);
        assert_eq!(out.pixel(4, 0), [0, 0, 255]);
        // x=1,2 are nearer the red end; x=3 is nearer the blue end
        assert_eq!(out.pixel(1, 0), [255, 0, 0]);
        assert_eq!(out.pixel(2, 0), [255, 0, 0]);
        assert_eq!(out.pixel(3, 0), [0, 0, 255]);
    }

    #[test]
    fn fill_holes_all_covered_is_unchanged() {
        let img = solid([7, 8, 9]);
        let covered = vec![true; 100 * 100];
        assert_eq!(fill_holes(&img, &covered), img);
    }

    #[test]
    fn fill_holes_nothing_covered_is_unchanged() {
        let img = Image::new(4, 4);
        let covered = vec![false; 16];
        assert_eq!(fill_holes(&img, &covered), img);
    }

    #[test]
    fn fill_holes_fills_interior_from_surround() {
        // 3x3 solid green ring with a black center hole
        let mut img = Image::new(3, 3);
        let mut covered = vec![true; 9];
        covered[4] = false;
        for i in 0..9 {
            if i != 4 {
                img.rgb[i * 3..i * 3 + 3].copy_from_slice(&[0, 255, 0]);
            }
        }
        let out = fill_holes(&img, &covered);
        assert_eq!(out.pixel(1, 1), [0, 255, 0]);
        assert!(out.rgb.chunks(3).all(|p| p == [0, 255, 0]));
    }

    #[test]
    fn sample_bilinear_midpoint_averages_neighbors() {
        let mut img = Image::new(2, 1);
        img.rgb[3..6].copy_from_slice(&[200, 200, 200]);
        assert_eq!(sample_bilinear(&img, 0.5, 0.0), [100, 100, 100]);
    }

    #[test]
    fn sample_bilinear_integer_coords_are_exact() {
        let mut img = Image::new(2, 1);
        img.rgb[3..6].copy_from_slice(&[200, 200, 200]);
        assert_eq!(sample_bilinear(&img, 0.0, 0.0), [0, 0, 0]);
        assert_eq!(sample_bilinear(&img, 1.0, 0.0), [200, 200, 200]);
    }

    #[test]
    fn sample_bilinear_clamps_out_of_range() {
        let mut img = Image::new(2, 1);
        img.rgb[3..6].copy_from_slice(&[200, 200, 200]);
        assert_eq!(sample_bilinear(&img, -5.0, 0.0), [0, 0, 0]);
        assert_eq!(sample_bilinear(&img, 10.0, 0.0), [200, 200, 200]);
        assert_eq!(sample_bilinear(&Image::new(0, 0), 0.0, 0.0), [0, 0, 0]);
    }

    #[test]
    fn project_bilinear_blends_source_boundary() {
        let (m, a) = front_mesh();
        let mut src = Image::new(100, 100);
        for y in 0..100 {
            for x in 0..100 {
                let c = if x < 50 { [255, 0, 0] } else { [0, 0, 255] };
                let i = (y * 100 + x) * 3;
                src.rgb[i..i + 3].copy_from_slice(&c);
            }
        }
        let img = project_bilinear(&m, &a, &[0], &[front_cam()], &[src], 64, 64);
        assert!(
            img.rgb.chunks(3).any(|p| p[0] > 0 && p[2] > 0),
            "expected blended pixels at the red/blue boundary"
        );
    }

    #[test]
    fn hole_patches_sorts_by_descending_size() {
        // 5x1 row: a 1-pixel hole at x=0 and a 3-pixel hole at x=2..4
        let covered = vec![false, true, false, false, false];
        let patches = hole_patches(&covered, 5, 1);
        assert_eq!(patches.len(), 2);
        assert_eq!(patches[0].len(), 3);
        assert_eq!(patches[1].len(), 1);
        assert_eq!(patches[1], vec![0]);
    }

    #[test]
    fn hole_patches_merges_adjacent_holes() {
        let covered = vec![false; 4];
        let patches = hole_patches(&covered, 2, 2);
        assert_eq!(patches.len(), 1);
        assert_eq!(patches[0].len(), 4);
    }

    #[test]
    fn hole_patches_all_covered_is_empty() {
        assert!(hole_patches(&vec![true; 4], 2, 2).is_empty());
    }

    #[test]
    fn hole_patches_short_mask_counts_missing_as_holes() {
        let patches = hole_patches(&[], 2, 2);
        assert_eq!(patches.len(), 1);
        assert_eq!(patches[0].len(), 4);
    }

    #[test]
    fn color_adjust_solid_to_solid_matches_reference() {
        let src = solid([100, 100, 100]);
        let reference = solid([200, 50, 25]);
        let out = color_adjust(&src, &reference);
        assert!(out.rgb.chunks(3).all(|p| p == [200, 50, 25]));
    }

    #[test]
    fn color_adjust_zero_reference_deviation_collapses_to_mean() {
        // source half black / half white, reference a flat gray: gain -> 0
        let mut src = Image::new(4, 4);
        for i in 0..16 {
            let c = if i % 2 == 0 { [0, 0, 0] } else { [255, 255, 255] };
            src.rgb[i * 3..i * 3 + 3].copy_from_slice(&c);
        }
        let mut reference = Image::new(4, 4);
        for p in reference.rgb.chunks_mut(3) {
            p.copy_from_slice(&[64, 64, 64]);
        }
        let out = color_adjust(&src, &reference);
        assert!(out.rgb.chunks(3).all(|p| p == [64, 64, 64]));
    }

    #[test]
    fn color_adjust_identical_reference_is_unchanged() {
        let mut src = Image::new(8, 1);
        for x in 0..8 {
            let v = (x * 30) as u8;
            src.rgb[x * 3..x * 3 + 3].copy_from_slice(&[v, v, v]);
        }
        assert_eq!(color_adjust(&src, &src.clone()), src);
    }

    #[test]
    fn color_adjust_mismatched_size_is_unchanged() {
        let src = solid([10, 20, 30]);
        let reference = Image::new(10, 10);
        assert_eq!(color_adjust(&src, &reference), src);
    }

    fn gray(w: usize, h: usize, vals: &[u8]) -> Image {
        let mut img = Image::new(w, h);
        for (i, &v) in vals.iter().enumerate() {
            img.rgb[i * 3..i * 3 + 3].copy_from_slice(&[v, v, v]);
        }
        img
    }

    #[test]
    fn poisson_blend_empty_mask_keeps_destination() {
        let dst = gray(3, 1, &[10, 20, 30]);
        let src = gray(3, 1, &[200, 200, 200]);
        let out = poisson_blend(&dst, &src, &[false, false, false], 20);
        assert_eq!(out, dst);
    }

    #[test]
    fn poisson_blend_identical_source_keeps_destination() {
        let dst = gray(4, 4, &[50; 16]);
        let out = poisson_blend(&dst, &dst.clone(), &[true; 16], 30);
        assert_eq!(out, dst);
    }

    #[test]
    fn poisson_blend_single_interior_pixel_reproduces_source() {
        let dst = gray(3, 1, &[0, 0, 0]);
        let src = gray(3, 1, &[0, 100, 0]);
        let out = poisson_blend(&dst, &src, &[false, true, false], 5);
        assert_eq!(out.pixel(0, 0), [0, 0, 0]);
        assert_eq!(out.pixel(1, 0), [100, 100, 100]);
        assert_eq!(out.pixel(2, 0), [0, 0, 0]);
    }

    #[test]
    fn poisson_blend_flat_source_collapses_to_boundary() {
        // destination black, source flat gray, central 3x3 mask: zero guidance
        // means the harmonic solution takes the black boundary value
        let dst = gray(5, 5, &[0; 25]);
        let src = gray(5, 5, &[100; 25]);
        let mut mask = vec![false; 25];
        for y in 1..4 {
            for x in 1..4 {
                mask[y * 5 + x] = true;
            }
        }
        let out = poisson_blend(&dst, &src, &mask, 80);
        assert!(out.rgb.iter().all(|&b| b == 0));
    }

    fn cam(w: usize, h: usize, pose: volpe_geom::pose::Pose) -> Camera {
        Camera { fx: 1.0, fy: 1.0, cx: 0.0, cy: 0.0, width: w, height: h, pose }
    }

    #[test]
    fn project_image_to_image_identity_roundtrip() {
        let mut src = Image::new(5, 5);
        for y in 0..5 {
            for x in 0..5 {
                let i = (y * 5 + x) * 3;
                src.rgb[i..i + 3].copy_from_slice(&[(x * 40) as u8, (y * 40) as u8, 90]);
            }
        }
        let depth = vec![2.0; 25];
        let c = cam(5, 5, volpe_geom::pose::Pose::identity());
        let out = project_image_to_image(&src, &depth, &c, &c);
        assert_eq!(out, src);
    }

    #[test]
    fn project_image_to_image_translation_shifts_pixel() {
        let mut src = Image::new(5, 5);
        let i = (2 * 5 + 2) * 3;
        src.rgb[i..i + 3].copy_from_slice(&[255, 255, 255]);
        let depth = vec![2.0; 25];
        let src_cam = cam(5, 5, volpe_geom::pose::Pose::identity());
        let dst_cam = cam(5, 5, volpe_geom::pose::Pose::from_rt(linalg::mat3_identity(), [2.0, 0.0, 0.0]));
        let out = project_image_to_image(&src, &depth, &src_cam, &dst_cam);
        assert_eq!(out.pixel(3, 2), [255, 255, 255]);
        assert_eq!(out.pixel(2, 2), [0, 0, 0]);
    }
}

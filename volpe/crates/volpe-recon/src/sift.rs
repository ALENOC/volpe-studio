//! SIFT-like scale-space features on a grayscale image and 3D keypoint matching.
//!
//! Difference-of-Gaussian extrema over an octave pyramid give scale-invariant
//! keypoints; a dominant gradient orientation and a 4x4x8 gradient histogram
//! give a rotation-aware 128-bin descriptor. Descriptors match by a nearest
//! neighbour ratio test. Keypoints lifted to camera coordinates through a depth
//! image feed a robust RANSAC rigid fit, optionally refined by point-to-plane
//! ICP. Hand-rolled; the scale-space and descriptor follow the public SIFT
//! recipe (patent expired), not any vendor code.

use crate::icp::{self, IcpParams};
use crate::ransac::{self, RansacParams};
use crate::vmap;
use volpe_geom::linalg::{self, V3};
use volpe_geom::pose::Pose;

/// Detector and descriptor tuning.
#[derive(Debug, Clone, Copy)]
pub struct SiftParams {
    /// Base Gaussian sigma of the first octave level (pixels).
    pub gaussian_sigma: f32,
    /// Scale intervals per octave (DoG layers searched for extrema).
    pub octave_layers: usize,
    /// Keep at most this many keypoints, strongest first.
    pub max_features: usize,
    /// Minimum absolute DoG response to accept an extremum.
    pub min_contrast: f32,
    /// Maximum principal-curvature ratio before an edge is rejected.
    pub min_edge_ratio: f32,
    /// Upsample the input by two before building the pyramid.
    pub expand_image: bool,
}

impl Default for SiftParams {
    fn default() -> Self {
        SiftParams {
            gaussian_sigma: 1.6,
            octave_layers: 3,
            max_features: 2000,
            min_contrast: 0.03,
            min_edge_ratio: 10.0,
            expand_image: false,
        }
    }
}

/// A detected keypoint in original-image pixel coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Keypoint {
    /// Column in the original image.
    pub x: f32,
    /// Row in the original image.
    pub y: f32,
    /// Detection scale (Gaussian sigma) in original-image pixels.
    pub scale: f32,
    /// Dominant gradient orientation in radians, `[0, 2*pi)`.
    pub orientation: f32,
    /// Absolute DoG response at the extremum.
    pub response: f32,
}

/// A descriptor correspondence between two feature sets.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Match {
    /// Index into the source descriptor list.
    pub source: usize,
    /// Index into the target descriptor list.
    pub target: usize,
    /// Euclidean descriptor distance.
    pub distance: f32,
}

/// Outcome of a 3D keypoint match.
#[derive(Debug, Clone)]
pub struct Match3d {
    /// Rigid transform mapping source camera points onto target camera points.
    pub pose: Pose,
    /// Matched keypoint index pairs `(source, target)` that were lifted to 3D.
    pub pairs: Vec<(usize, usize)>,
    /// Indices into `pairs` kept as RANSAC inliers.
    pub inliers: Vec<usize>,
    /// Root-mean-square residual over the inliers (millimetres).
    pub rmse: f64,
}

struct Image {
    w: usize,
    h: usize,
    data: Vec<f32>,
}

impl Image {
    fn at(&self, x: usize, y: usize) -> f32 {
        self.data[y * self.w + x]
    }
}

struct Octave {
    gauss: Vec<Image>,
    dogs: Vec<Image>,
    /// Original-image coordinate = local coordinate * factor.
    factor: f32,
}

/// Separable Gaussian blur with clamp-to-edge borders.
fn gaussian(src: &[f32], w: usize, h: usize, sigma: f32) -> Vec<f32> {
    let sigma = sigma.max(0.1);
    let radius = (3.0 * sigma).ceil() as usize;
    let radius = radius.max(1);
    let mut kernel = vec![0.0f32; 2 * radius + 1];
    let mut sum = 0.0;
    for (i, k) in kernel.iter_mut().enumerate() {
        let d = i as f32 - radius as f32;
        *k = (-d * d / (2.0 * sigma * sigma)).exp();
        sum += *k;
    }
    for k in kernel.iter_mut() {
        *k /= sum;
    }
    let clamp = |v: isize, n: usize| -> usize { v.clamp(0, n as isize - 1) as usize };
    let mut tmp = vec![0.0f32; w * h];
    for y in 0..h {
        for x in 0..w {
            let mut acc = 0.0;
            for (i, &k) in kernel.iter().enumerate() {
                let sx = clamp(x as isize + i as isize - radius as isize, w);
                acc += k * src[y * w + sx];
            }
            tmp[y * w + x] = acc;
        }
    }
    let mut out = vec![0.0f32; w * h];
    for y in 0..h {
        for x in 0..w {
            let mut acc = 0.0;
            for (i, &k) in kernel.iter().enumerate() {
                let sy = clamp(y as isize + i as isize - radius as isize, h);
                acc += k * tmp[sy * w + x];
            }
            out[y * w + x] = acc;
        }
    }
    out
}

fn upsample2(src: &[f32], w: usize, h: usize) -> (Vec<f32>, usize, usize) {
    let (nw, nh) = (w * 2, h * 2);
    let mut out = vec![0.0f32; nw * nh];
    for y in 0..nh {
        for x in 0..nw {
            let sx = (x / 2).min(w - 1);
            let sy = (y / 2).min(h - 1);
            out[y * nw + x] = src[sy * w + sx];
        }
    }
    (out, nw, nh)
}

fn downsample2(src: &[f32], w: usize, h: usize) -> (Vec<f32>, usize, usize) {
    let (nw, nh) = (w / 2, h / 2);
    let mut out = vec![0.0f32; nw * nh];
    for y in 0..nh {
        for x in 0..nw {
            out[y * nw + x] = src[(2 * y) * w + 2 * x];
        }
    }
    (out, nw, nh)
}

fn difference(a: &Image, b: &Image) -> Image {
    let data = a.data.iter().zip(&b.data).map(|(x, y)| x - y).collect();
    Image { w: a.w, h: a.h, data }
}

/// Builds the octave pyramid of Gaussian and difference-of-Gaussian images.
fn pyramid(gray: &[f32], w: usize, h: usize, p: &SiftParams) -> Vec<Octave> {
    let s = p.octave_layers.max(1);
    let k = 2.0f32.powf(1.0 / s as f32);
    let sigma0 = p.gaussian_sigma.max(0.5);
    let (mut cur, mut cw, mut ch, expand) = if p.expand_image {
        let (d, nw, nh) = upsample2(gray, w, h);
        (d, nw, nh, 2.0)
    } else {
        (gray.to_vec(), w, h, 1.0)
    };
    let mut octaves = Vec::new();
    for o in 0..6 {
        if cw < 8 || ch < 8 {
            break;
        }
        let mut gauss: Vec<Image> = Vec::with_capacity(s + 3);
        for i in 0..s + 3 {
            let sigma_i = sigma0 * k.powi(i as i32);
            let data = if i == 0 {
                if o == 0 {
                    let inc = (sigma0 * sigma0 - 0.25).max(0.01).sqrt();
                    gaussian(&cur, cw, ch, inc)
                } else {
                    cur.clone()
                }
            } else {
                let prev = sigma0 * k.powi(i as i32 - 1);
                let inc = (sigma_i * sigma_i - prev * prev).max(0.01).sqrt();
                gaussian(&gauss[i - 1].data, cw, ch, inc)
            };
            gauss.push(Image { w: cw, h: ch, data });
        }
        let mut dogs = Vec::with_capacity(s + 2);
        for i in 0..s + 2 {
            dogs.push(difference(&gauss[i + 1], &gauss[i]));
        }
        let factor = 2.0f32.powi(o) / expand;
        let (d, nw, nh) = downsample2(&gauss[s].data, cw, ch);
        octaves.push(Octave { gauss, dogs, factor });
        cur = d;
        cw = nw;
        ch = nh;
    }
    octaves
}

/// Gradient magnitude and orientation at a pixel by central differences.
fn gradient(img: &Image, x: usize, y: usize) -> (f32, f32) {
    if x == 0 || y == 0 || x + 1 >= img.w || y + 1 >= img.h {
        return (0.0, 0.0);
    }
    let gx = img.at(x + 1, y) - img.at(x - 1, y);
    let gy = img.at(x, y + 1) - img.at(x, y - 1);
    let mag = (gx * gx + gy * gy).sqrt();
    let mut ori = gy.atan2(gx);
    if ori < 0.0 {
        ori += std::f32::consts::TAU;
    }
    (mag, ori)
}

/// Dominant orientations from a 36-bin gradient histogram around a keypoint.
fn orientations(img: &Image, x: usize, y: usize, sigma: f32) -> Vec<f32> {
    let win = (1.5 * sigma).max(1.0);
    let radius = (3.0 * win).round() as isize;
    let mut hist = [0.0f32; 36];
    for dy in -radius..=radius {
        for dx in -radius..=radius {
            let px = x as isize + dx;
            let py = y as isize + dy;
            if px < 1 || py < 1 || px + 1 >= img.w as isize || py + 1 >= img.h as isize {
                continue;
            }
            let (mag, ori) = gradient(img, px as usize, py as usize);
            let w = (-(dx * dx + dy * dy) as f32 / (2.0 * win * win)).exp();
            let bin = ((ori / std::f32::consts::TAU) * 36.0) as usize % 36;
            hist[bin] += mag * w;
        }
    }
    // circular smoothing
    let mut sm = [0.0f32; 36];
    for i in 0..36 {
        let p2 = (i + 34) % 36;
        let p1 = (i + 35) % 36;
        let n1 = (i + 1) % 36;
        let n2 = (i + 2) % 36;
        sm[i] = (hist[p2] + 4.0 * hist[p1] + 6.0 * hist[i] + 4.0 * hist[n1] + hist[n2]) / 16.0;
    }
    let mut peak = 0.0f32;
    for &v in &sm {
        peak = peak.max(v);
    }
    if peak <= 1e-12 {
        return vec![0.0];
    }
    let mut out = Vec::new();
    for i in 0..36 {
        let p = (i + 35) % 36;
        let n = (i + 1) % 36;
        if sm[i] >= 0.8 * peak && sm[i] >= sm[p] && sm[i] >= sm[n] {
            // parabolic interpolation of the peak position
            let denom = sm[p] - 2.0 * sm[i] + sm[n];
            let offset = if denom.abs() > 1e-12 { 0.5 * (sm[p] - sm[n]) / denom } else { 0.0 };
            let mut angle = (i as f32 + offset) / 36.0 * std::f32::consts::TAU;
            if angle < 0.0 {
                angle += std::f32::consts::TAU;
            }
            out.push(angle % std::f32::consts::TAU);
        }
    }
    if out.is_empty() {
        out.push(0.0);
    }
    out
}

/// 4x4x8 gradient-histogram descriptor (128 bins), L2 normalized and clamped.
fn descriptor(img: &Image, x: usize, y: usize, sigma: f32, orientation: f32) -> Vec<f32> {
    let (cos, sin) = (orientation.cos(), orientation.sin());
    let step = (0.75 * sigma).max(0.5);
    let mut hist = [0.0f32; 4 * 4 * 8];
    for cy in -8..8 {
        for cx in -8..8 {
            let rx = cx as f32 * cos - cy as f32 * sin;
            let ry = cx as f32 * sin + cy as f32 * cos;
            let px = (x as f32 + rx * step).round() as isize;
            let py = (y as f32 + ry * step).round() as isize;
            if px < 1 || py < 1 || px + 1 >= img.w as isize || py + 1 >= img.h as isize {
                continue;
            }
            let (mag, ori) = gradient(img, px as usize, py as usize);
            let mut rel = ori - orientation;
            while rel < 0.0 {
                rel += std::f32::consts::TAU;
            }
            while rel >= std::f32::consts::TAU {
                rel -= std::f32::consts::TAU;
            }
            let weight = mag * (-((cx * cx + cy * cy) as f32) / (2.0 * 8.0 * 8.0)).exp();
            // spatial cell coordinates in [0,4)
            let fx = (cx + 8) as f32 / 4.0 - 0.5;
            let fy = (cy + 8) as f32 / 4.0 - 0.5;
            let fo = rel / std::f32::consts::TAU * 8.0;
            let x0 = fx.floor() as isize;
            let y0 = fy.floor() as isize;
            let o0 = fo.floor() as isize;
            let dx = fx - x0 as f32;
            let dy = fy - y0 as f32;
            let do_ = fo - o0 as f32;
            for iy in 0..2 {
                for ix in 0..2 {
                    for io in 0..2 {
                        let yy = y0 + iy;
                        let xx = x0 + ix;
                        if xx < 0 || yy < 0 || xx >= 4 || yy >= 4 {
                            continue;
                        }
                        let oo = (o0 + io).rem_euclid(8) as usize;
                        let wx = if ix == 0 { 1.0 - dx } else { dx };
                        let wy = if iy == 0 { 1.0 - dy } else { dy };
                        let wo = if io == 0 { 1.0 - do_ } else { do_ };
                        let idx = (yy as usize * 4 + xx as usize) * 8 + oo;
                        hist[idx] += weight * wx * wy * wo;
                    }
                }
            }
        }
    }
    normalize(&mut hist);
    for v in hist.iter_mut() {
        *v = v.min(0.2);
    }
    normalize(&mut hist);
    hist.to_vec()
}

fn normalize(v: &mut [f32]) {
    let n = v.iter().map(|x| x * x).sum::<f32>().sqrt();
    if n > 1e-12 {
        for x in v.iter_mut() {
            *x /= n;
        }
    }
}

/// Detects scale-space keypoints on a grayscale image (values in `[0, 1]`).
pub fn detect(gray: &[f32], w: usize, h: usize, p: &SiftParams) -> Vec<Keypoint> {
    if w < 8 || h < 8 || gray.len() != w * h {
        return Vec::new();
    }
    let octaves = pyramid(gray, w, h, p);
    detect_in_pyramid(&octaves, p)
}

fn detect_in_pyramid(octaves: &[Octave], p: &SiftParams) -> Vec<Keypoint> {
    let s = p.octave_layers.max(1);
    let k = 2.0f32.powf(1.0 / s as f32);
    let sigma0 = p.gaussian_sigma.max(0.5);
    let edge_thresh = (p.min_edge_ratio + 1.0) * (p.min_edge_ratio + 1.0) / p.min_edge_ratio.max(0.1);
    let mut out = Vec::new();
    for oct in octaves {
        let (cw, ch) = (oct.gauss[0].w, oct.gauss[0].h);
        for i in 1..=s {
            let dog = &oct.dogs[i];
            for y in 1..ch - 1 {
                for x in 1..cw - 1 {
                    let v = dog.at(x, y);
                    if v.abs() < p.min_contrast {
                        continue;
                    }
                    if !is_extremum(&oct.dogs, i, x, y, v) {
                        continue;
                    }
                    // edge rejection via the DoG Hessian
                    let dxx = dog.at(x + 1, y) + dog.at(x - 1, y) - 2.0 * v;
                    let dyy = dog.at(x, y + 1) + dog.at(x, y - 1) - 2.0 * v;
                    let dxy = 0.25 * (dog.at(x + 1, y + 1) + dog.at(x - 1, y - 1)
                        - dog.at(x + 1, y - 1) - dog.at(x - 1, y + 1));
                    let tr = dxx + dyy;
                    let det = dxx * dyy - dxy * dxy;
                    if det <= 0.0 || tr * tr / det > edge_thresh {
                        continue;
                    }
                    let sigma_local = sigma0 * k.powi(i as i32);
                    let scale = sigma_local * oct.factor;
                    for ori in orientations(&oct.gauss[i], x, y, sigma_local) {
                        out.push(Keypoint {
                            x: x as f32 * oct.factor,
                            y: y as f32 * oct.factor,
                            scale,
                            orientation: ori,
                            response: v.abs(),
                        });
                    }
                }
            }
        }
    }
    out.sort_by(|a, b| b.response.partial_cmp(&a.response).unwrap_or(std::cmp::Ordering::Equal));
    out.truncate(p.max_features);
    out
}

fn is_extremum(dogs: &[Image], i: usize, x: usize, y: usize, v: f32) -> bool {
    let mut greater = true;
    let mut less = true;
    for (li, layer) in (i - 1..=i + 1).zip(&dogs[i - 1..=i + 1]) {
        for dy in -1isize..=1 {
            for dx in -1isize..=1 {
                if li == i && dx == 0 && dy == 0 {
                    continue;
                }
                let px = (x as isize + dx) as usize;
                let py = (y as isize + dy) as usize;
                let n = layer.at(px, py);
                if n >= v {
                    greater = false;
                }
                if n <= v {
                    less = false;
                }
            }
        }
    }
    greater || less
}

/// Computes a 128-bin descriptor for each keypoint.
pub fn describe(gray: &[f32], w: usize, h: usize, keypoints: &[Keypoint], p: &SiftParams) -> Vec<Vec<f32>> {
    if w < 8 || h < 8 || gray.len() != w * h {
        return vec![vec![0.0; 128]; keypoints.len()];
    }
    let octaves = pyramid(gray, w, h, p);
    describe_in_pyramid(&octaves, keypoints, p)
}

fn describe_in_pyramid(octaves: &[Octave], keypoints: &[Keypoint], p: &SiftParams) -> Vec<Vec<f32>> {
    let s = p.octave_layers.max(1);
    let k = 2.0f32.powf(1.0 / s as f32);
    let sigma0 = p.gaussian_sigma.max(0.5);
    let mut out = Vec::with_capacity(keypoints.len());
    for kp in keypoints {
        // locate the octave and level whose scale matches the keypoint
        let mut best: Option<(usize, usize, f32)> = None;
        for (oi, oct) in octaves.iter().enumerate() {
            for i in 1..=s {
                let scale = sigma0 * k.powi(i as i32) * oct.factor;
                let err = (scale - kp.scale).abs();
                if best.map(|(_, _, e)| err < e).unwrap_or(true) {
                    best = Some((oi, i, err));
                }
            }
        }
        let Some((oi, i, _)) = best else {
            out.push(vec![0.0; 128]);
            continue;
        };
        let oct = &octaves[oi];
        let lx = (kp.x / oct.factor).round() as usize;
        let ly = (kp.y / oct.factor).round() as usize;
        let img = &oct.gauss[i];
        if lx < 1 || ly < 1 || lx + 1 >= img.w || ly + 1 >= img.h {
            out.push(vec![0.0; 128]);
            continue;
        }
        let sigma_local = sigma0 * k.powi(i as i32);
        out.push(descriptor(img, lx, ly, sigma_local, kp.orientation));
    }
    out
}

/// Detects keypoints and computes their descriptors in one pass sharing one pyramid.
pub fn detect_and_compute(gray: &[f32], w: usize, h: usize, p: &SiftParams) -> (Vec<Keypoint>, Vec<Vec<f32>>) {
    if w < 8 || h < 8 || gray.len() != w * h {
        return (Vec::new(), Vec::new());
    }
    let octaves = pyramid(gray, w, h, p);
    let kp = detect_in_pyramid(&octaves, p);
    let desc = describe_in_pyramid(&octaves, &kp, p);
    (kp, desc)
}

/// Matches descriptors by a nearest-neighbour distance ratio test (Lowe).
/// For a single target descriptor (`b.len() == 1`), accepts when distance `< ratio`.
pub fn match_descriptors(a: &[Vec<f32>], b: &[Vec<f32>], ratio: f32) -> Vec<Match> {
    let mut out = Vec::new();
    if b.is_empty() {
        return out;
    }
    for (si, da) in a.iter().enumerate() {
        let mut best = f32::INFINITY;
        let mut second = f32::INFINITY;
        let mut bi = 0;
        for (ti, db) in b.iter().enumerate() {
            let d = l2(da, db);
            if d < best {
                second = best;
                best = d;
                bi = ti;
            } else if d < second {
                second = d;
            }
        }
        let pass = if b.len() == 1 { best < ratio } else { best < ratio * second };
        if pass {
            out.push(Match { source: si, target: bi, distance: best });
        }
    }
    out
}

fn l2(a: &[f32], b: &[f32]) -> f32 {
    a.iter().zip(b).map(|(x, y)| (x - y) * (x - y)).sum::<f32>().sqrt()
}

/// Back-projects a pixel through a depth image (millimetres) to a camera-space
/// point and surface normal. `None` when the pixel is outside the image or has
/// no valid depth.
pub fn cvt_uv_to_point_normal(
    depth: &[f32],
    w: usize,
    h: usize,
    k: &vmap::Intrinsics,
    u: f32,
    v: f32,
) -> Option<(V3, V3)> {
    let ui = u.round() as isize;
    let vi = v.round() as isize;
    if ui < 0 || vi < 0 || ui >= w as isize || vi >= h as isize {
        return None;
    }
    let (ux, vy) = (ui as usize, vi as usize);
    let z = f64::from(depth[vy * w + ux]);
    if z <= 0.0 || !z.is_finite() {
        return None;
    }
    let back = |px: usize, py: usize| -> Option<V3> {
        let d = f64::from(depth[py * w + px]);
        if d <= 0.0 || !d.is_finite() {
            return None;
        }
        Some([(px as f64 - k.cx) / k.fx * d, (py as f64 - k.cy) / k.fy * d, d])
    };
    let point = back(ux, vy)?;
    let mut normal = [0.0; 3];
    if ux >= 1 && vy >= 1 && ux + 1 < w && vy + 1 < h {
        if let (Some(l), Some(r), Some(t), Some(b)) = (back(ux - 1, vy), back(ux + 1, vy), back(ux, vy - 1), back(ux, vy + 1)) {
            let dx = linalg::sub(r, l);
            let dy = linalg::sub(b, t);
            let mut n = linalg::normalize(linalg::cross(dx, dy));
            if linalg::dot(n, point) > 0.0 {
                n = linalg::scale(n, -1.0);
            }
            normal = n;
        }
    }
    Some((point, normal))
}

/// Lifts matched keypoints to 3D and robustly fits the rigid transform from
/// source to target with RANSAC. `None` when fewer than three pairs survive.
#[allow(clippy::too_many_arguments)]
pub fn ransac_match_3d(
    src_kp: &[Keypoint],
    src_desc: &[Vec<f32>],
    src_depth: &[f32],
    dst_kp: &[Keypoint],
    dst_desc: &[Vec<f32>],
    dst_depth: &[f32],
    w: usize,
    h: usize,
    k: &vmap::Intrinsics,
    ratio: f32,
    ransac: &RansacParams,
) -> Option<Match3d> {
    let matches = match_descriptors(src_desc, dst_desc, ratio);
    let mut src = Vec::new();
    let mut dst = Vec::new();
    let mut pairs = Vec::new();
    for m in &matches {
        let s = cvt_uv_to_point_normal(src_depth, w, h, k, src_kp[m.source].x, src_kp[m.source].y);
        let d = cvt_uv_to_point_normal(dst_depth, w, h, k, dst_kp[m.target].x, dst_kp[m.target].y);
        if let (Some((sp, _)), Some((dp, _))) = (s, d) {
            src.push(sp);
            dst.push(dp);
            pairs.push((m.source, m.target));
        }
    }
    if src.len() < 3 {
        return None;
    }
    let fit = ransac::estimate(&src, &dst, ransac)?;
    let mut err = 0.0;
    for &i in &fit.inliers {
        let e = linalg::sub(fit.pose.apply(src[i]), dst[i]);
        err += linalg::dot(e, e);
    }
    let rmse = if fit.inliers.is_empty() { f64::INFINITY } else { (err / fit.inliers.len() as f64).sqrt() };
    Some(Match3d { pose: fit.pose, pairs, inliers: fit.inliers, rmse })
}

/// RANSAC fit followed by point-to-plane ICP refinement on the inlier points.
#[allow(clippy::too_many_arguments)]
pub fn iterative_match_3d(
    src_kp: &[Keypoint],
    src_desc: &[Vec<f32>],
    src_depth: &[f32],
    dst_kp: &[Keypoint],
    dst_desc: &[Vec<f32>],
    dst_depth: &[f32],
    w: usize,
    h: usize,
    k: &vmap::Intrinsics,
    ratio: f32,
    ransac: &RansacParams,
    icp: &IcpParams,
) -> Option<Match3d> {
    let mut m = ransac_match_3d(src_kp, src_desc, src_depth, dst_kp, dst_desc, dst_depth, w, h, k, ratio, ransac)?;
    let mut src = Vec::new();
    let mut dst = Vec::new();
    let mut normals = Vec::new();
    for &i in &m.inliers {
        let (si, ti) = m.pairs[i];
        if let (Some((sp, _)), Some((dp, dn))) = (
            cvt_uv_to_point_normal(src_depth, w, h, k, src_kp[si].x, src_kp[si].y),
            cvt_uv_to_point_normal(dst_depth, w, h, k, dst_kp[ti].x, dst_kp[ti].y),
        ) {
            src.push(sp);
            dst.push(dp);
            normals.push(dn);
        }
    }
    if src.len() >= 3 {
        let refined = icp::point_to_plane(&src, &dst, &normals, m.pose, icp);
        m.pose = refined.pose;
        m.rmse = refined.rmse;
    }
    Some(m)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A deterministic multi-blob grayscale image with interior texture.
    fn blobs(w: usize, h: usize) -> Vec<f32> {
        let centers = [(24.0, 24.0), (64.0, 30.0), (40.0, 72.0), (96.0, 84.0), (80.0, 56.0), (30.0, 96.0)];
        let mut img = vec![0.0f32; w * h];
        for y in 0..h {
            for x in 0..w {
                let mut v = 0.05;
                for &(cx, cy) in &centers {
                    let dx = x as f32 - cx;
                    let dy = y as f32 - cy;
                    v += (-((dx * dx + dy * dy) / (2.0 * 4.0 * 4.0))).exp();
                }
                v += 0.02 * ((x as f32 * 0.5).sin() * (y as f32 * 0.5).cos());
                img[y * w + x] = v.min(1.0);
            }
        }
        img
    }

    fn params() -> SiftParams {
        SiftParams { min_contrast: 0.01, ..Default::default() }
    }

    #[test]
    fn detects_scale_space_keypoints() {
        let (w, h) = (128, 128);
        let img = blobs(w, h);
        let kp = detect(&img, w, h, &params());
        assert!(kp.len() >= 3, "only {} keypoints", kp.len());
        for k in &kp {
            assert!(k.scale > 0.0);
            assert!(k.response >= 0.01);
            assert!(k.orientation >= 0.0 && k.orientation < std::f32::consts::TAU + 1e-3);
        }
    }

    #[test]
    fn descriptors_are_normalized_128() {
        let (w, h) = (128, 128);
        let img = blobs(w, h);
        let (kp, desc) = detect_and_compute(&img, w, h, &params());
        assert_eq!(kp.len(), desc.len());
        assert!(!desc.is_empty());
        for d in &desc {
            assert_eq!(d.len(), 128);
            let n = d.iter().map(|x| x * x).sum::<f32>().sqrt();
            assert!((n - 1.0).abs() < 1e-3 || n < 1e-6, "norm {n}");
            assert!(d.iter().all(|&x| x >= 0.0));
        }
    }

    #[test]
    fn translation_gives_matching_descriptors() {
        let (w, h) = (128, 128);
        let a = blobs(w, h);
        let (dx, dy) = (7usize, 5usize);
        let mut b = vec![0.0f32; w * h];
        for y in 0..h {
            for x in 0..w {
                if x >= dx && y >= dy && x < w && y < h {
                    b[y * w + x] = a[(y - dy) * w + (x - dx)];
                }
            }
        }
        let p = params();
        let (ka, da) = detect_and_compute(&a, w, h, &p);
        let (kb, db) = detect_and_compute(&b, w, h, &p);
        let matches = match_descriptors(&da, &db, 0.7);
        assert!(matches.len() >= 3, "only {} matches", matches.len());
        let mut good = 0;
        for m in &matches {
            if m.distance < 0.3 {
                let ox = kb[m.target].x - ka[m.source].x;
                let oy = kb[m.target].y - ka[m.source].y;
                if (ox - dx as f32).abs() < 2.5 && (oy - dy as f32).abs() < 2.5 {
                    good += 1;
                }
            }
        }
        assert!(good >= 3, "only {good} geometrically consistent matches");
    }

    #[test]
    fn max_features_caps_output() {
        let (w, h) = (128, 128);
        let img = blobs(w, h);
        let p = SiftParams { max_features: 2, min_contrast: 0.01, ..Default::default() };
        let kp = detect(&img, w, h, &p);
        assert!(kp.len() <= 2);
    }

    #[test]
    fn empty_and_tiny_are_safe() {
        assert!(detect(&[], 0, 0, &SiftParams::default()).is_empty());
        let small = vec![0.5f32; 16];
        assert!(detect(&small, 4, 4, &SiftParams::default()).is_empty());
        assert!(match_descriptors(&[], &[], 0.8).is_empty());
    }

    fn intrinsics(w: usize, h: usize) -> vmap::Intrinsics {
        vmap::Intrinsics { fx: 300.0, fy: 300.0, cx: w as f64 / 2.0, cy: h as f64 / 2.0 }
    }

    /// Z-buffer raster of camera points into a depth image.
    fn raster(points: &[V3], k: &vmap::Intrinsics, w: usize, h: usize) -> Vec<f32> {
        let mut depth = vec![0.0f32; w * h];
        for &p in points {
            if p[2] <= 1.0 {
                continue;
            }
            let u = (k.fx * p[0] / p[2] + k.cx).round() as isize;
            let v = (k.fy * p[1] / p[2] + k.cy).round() as isize;
            if u < 0 || v < 0 || u >= w as isize || v >= h as isize {
                continue;
            }
            let i = v as usize * w + u as usize;
            let z = p[2] as f32;
            if depth[i] == 0.0 || z < depth[i] {
                depth[i] = z;
            }
        }
        depth
    }

    #[test]
    fn ransac_3d_recovers_known_pose() {
        let (w, h) = (128, 128);
        let k = intrinsics(w, h);
        let img = blobs(w, h);
        let p = params();
        let (kp, desc) = detect_and_compute(&img, w, h, &p);
        assert!(kp.len() >= 4);
        let src_depth = vec![300.0f32; w * h];
        let truth = Pose::from_rodrigues_trans([0.02, -0.03, 0.04], [5.0, -3.0, 2.0]);

        let mut src_pts = Vec::new();
        let mut dst_kp = Vec::new();
        let mut dst_pts = Vec::new();
        for key in &kp {
            let Some((sp, _)) = cvt_uv_to_point_normal(&src_depth, w, h, &k, key.x, key.y) else { continue };
            let dp = truth.apply(sp);
            let u = (k.fx * dp[0] / dp[2] + k.cx) as f32;
            let v = (k.fy * dp[1] / dp[2] + k.cy) as f32;
            if u < 1.0 || v < 1.0 || u >= (w - 1) as f32 || v >= (h - 1) as f32 {
                continue;
            }
            src_pts.push(sp);
            dst_pts.push(dp);
            dst_kp.push(Keypoint { x: u, y: v, scale: key.scale, orientation: key.orientation, response: key.response });
        }
        assert!(src_pts.len() >= 4);
        // target descriptors copied so correspondence is exact; depth rasterized
        let dst_depth = raster(&dst_pts, &k, w, h);
        let src_desc: Vec<Vec<f32>> = src_pts.iter().enumerate().map(|(i, _)| desc[i].clone()).collect();
        let dst_desc = src_desc.clone();
        let src_kp: Vec<Keypoint> = src_pts.iter().enumerate().map(|(i, _)| kp[i]).collect();

        let r = ransac_match_3d(&src_kp, &src_desc, &src_depth, &dst_kp, &dst_desc, &dst_depth, w, h, &k, 0.9, &RansacParams::default())
            .expect("3d match");
        assert!(r.rmse < 0.5, "rmse {}", r.rmse);
        assert_eq!(r.inliers.len(), r.pairs.len());
        for (i, &sp) in src_pts.iter().enumerate() {
            let got = r.pose.apply(sp);
            let want = truth.apply(sp);
            assert!(linalg::norm(linalg::sub(got, want)) < 0.5, "point {i}");
        }
    }

    #[test]
    fn iterative_3d_refines_on_bumpy_surface() {
        let (w, h) = (128, 128);
        let k = intrinsics(w, h);
        let img = blobs(w, h);
        let p = params();
        let (kp, desc) = detect_and_compute(&img, w, h, &p);
        let mut src_depth = vec![0.0f32; w * h];
        for y in 0..h {
            for x in 0..w {
                src_depth[y * w + x] = 300.0 + 3.0 * (x as f32 * 0.2).sin() * (y as f32 * 0.2).cos();
            }
        }
        let truth = Pose::from_rodrigues_trans([0.01, 0.02, -0.02], [3.0, 2.0, 1.0]);

        // dense transformed bumpy surface for well-constrained target normals
        let mut dense = Vec::new();
        for y in 0..h {
            for x in 0..w {
                let z = f64::from(src_depth[y * w + x]);
                let sp = [(x as f64 - k.cx) / k.fx * z, (y as f64 - k.cy) / k.fy * z, z];
                dense.push(truth.apply(sp));
            }
        }
        let dst_depth = raster(&dense, &k, w, h);

        let mut src_kp = Vec::new();
        let mut src_desc = Vec::new();
        let mut dst_kp = Vec::new();
        for (i, key) in kp.iter().enumerate() {
            let Some((sp, _)) = cvt_uv_to_point_normal(&src_depth, w, h, &k, key.x, key.y) else { continue };
            let dp = truth.apply(sp);
            let u = (k.fx * dp[0] / dp[2] + k.cx) as f32;
            let v = (k.fy * dp[1] / dp[2] + k.cy) as f32;
            if u < 1.0 || v < 1.0 || u >= (w - 1) as f32 || v >= (h - 1) as f32 {
                continue;
            }
            src_kp.push(*key);
            src_desc.push(desc[i].clone());
            dst_kp.push(Keypoint { x: u, y: v, scale: key.scale, orientation: key.orientation, response: key.response });
        }
        let dst_desc = src_desc.clone();
        assert!(src_kp.len() >= 4);
        let icp = IcpParams { max_iter: 40, dist_thresh: 30.0, tol: 1e-7 };
        let r = iterative_match_3d(&src_kp, &src_desc, &src_depth, &dst_kp, &dst_desc, &dst_depth, w, h, &k, 0.9, &RansacParams::default(), &icp)
            .expect("iterative 3d match");
        assert!(r.rmse < 1.0, "rmse {}", r.rmse);
        for key in &src_kp {
            let sp = cvt_uv_to_point_normal(&src_depth, w, h, &k, key.x, key.y).unwrap().0;
            let got = r.pose.apply(sp);
            let want = truth.apply(sp);
            assert!(linalg::norm(linalg::sub(got, want)) < 1.0);
        }
    }

    #[test]
    fn cvt_rejects_invalid_depth() {
        let k = intrinsics(8, 8);
        let depth = vec![0.0f32; 64];
        assert!(cvt_uv_to_point_normal(&depth, 8, 8, &k, 4.0, 4.0).is_none());
        assert!(cvt_uv_to_point_normal(&depth, 8, 8, &k, -1.0, 4.0).is_none());
        let mut d = vec![0.0f32; 64];
        d[4 * 8 + 4] = 300.0;
        let (p, _) = cvt_uv_to_point_normal(&d, 8, 8, &k, 4.0, 4.0).unwrap();
        assert!((p[2] - 300.0).abs() < 1e-9);
    }
}

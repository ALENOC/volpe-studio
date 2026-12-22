//! 2D image features for texture registration: corner detection, patch
//! descriptors and descriptor matching. This is the correspondence front-end
//! that feeds extrinsic refinement (`volpe-recon::extrinsic`): detect keypoints
//! in two images, describe each, match the descriptors, then lift the matches to
//! 3D-2D pairs. Hand-rolled on `volpe-geom`; matching is exact brute force (the
//! nearest-neighbour and radius-match roles), no external dependencies.

use crate::texture::Image;

/// Grayscale luminance of an RGB image, one value per pixel in `0..=255`
/// (Rec. 601 weights).
pub fn gray(img: &Image) -> Vec<f64> {
    img.rgb
        .chunks_exact(3)
        .map(|p| 0.299 * f64::from(p[0]) + 0.587 * f64::from(p[1]) + 0.114 * f64::from(p[2]))
        .collect()
}

/// Harris corner keypoints `(x, y, response)`, strongest first. The structure
/// tensor is summed over a `(2*win+1)` square window; the response is
/// `det(M) - k * trace(M)^2`. A pixel is kept when its response exceeds
/// `threshold` and is a local maximum in its 3x3 neighbourhood. `g` is a
/// row-major grayscale buffer of `w * h` samples (see [`gray`]).
pub fn harris(g: &[f64], w: usize, h: usize, win: usize, k: f64, threshold: f64) -> Vec<(usize, usize, f64)> {
    if w == 0 || h == 0 || g.len() < w * h {
        return Vec::new();
    }
    let mut ix = vec![0.0f64; w * h];
    let mut iy = vec![0.0f64; w * h];
    for y in 0..h {
        for x in 0..w {
            let i = y * w + x;
            if x > 0 && x + 1 < w {
                ix[i] = (g[i + 1] - g[i - 1]) * 0.5;
            }
            if y > 0 && y + 1 < h {
                iy[i] = g[i + w] - g[i - w];
                iy[i] *= 0.5;
            }
        }
    }
    let mut resp = vec![0.0f64; w * h];
    let wr = win as isize;
    for y in 0..h {
        for x in 0..w {
            let (mut sxx, mut syy, mut sxy) = (0.0, 0.0, 0.0);
            for dy in -wr..=wr {
                let yy = y as isize + dy;
                if yy < 0 || yy >= h as isize {
                    continue;
                }
                for dx in -wr..=wr {
                    let xx = x as isize + dx;
                    if xx < 0 || xx >= w as isize {
                        continue;
                    }
                    let j = yy as usize * w + xx as usize;
                    sxx += ix[j] * ix[j];
                    syy += iy[j] * iy[j];
                    sxy += ix[j] * iy[j];
                }
            }
            let det = sxx * syy - sxy * sxy;
            let trace = sxx + syy;
            resp[y * w + x] = det - k * trace * trace;
        }
    }
    let mut out = Vec::new();
    for y in 0..h {
        for x in 0..w {
            let r = resp[y * w + x];
            if r <= threshold {
                continue;
            }
            let mut is_max = true;
            for dy in -1isize..=1 {
                for dx in -1isize..=1 {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let xx = x as isize + dx;
                    let yy = y as isize + dy;
                    if xx < 0 || yy < 0 || xx >= w as isize || yy >= h as isize {
                        continue;
                    }
                    if resp[yy as usize * w + xx as usize] > r {
                        is_max = false;
                    }
                }
            }
            if is_max {
                out.push((x, y, r));
            }
        }
    }
    out.sort_by(|a, b| b.2.partial_cmp(&a.2).unwrap_or(std::cmp::Ordering::Equal));
    out
}

/// Normalized intensity-patch descriptor of radius `radius` around `(x, y)`:
/// the `(2*radius+1)^2` window, mean-subtracted and L2-normalized for partial
/// illumination invariance. `None` when the window does not fit inside the image
/// or the patch is flat (zero variance).
pub fn descriptor(g: &[f64], w: usize, h: usize, x: usize, y: usize, radius: usize) -> Option<Vec<f64>> {
    if w == 0 || h == 0 || g.len() < w * h {
        return None;
    }
    if x < radius || y < radius || x + radius >= w || y + radius >= h {
        return None;
    }
    let side = 2 * radius + 1;
    let mut v = Vec::with_capacity(side * side);
    for dy in 0..side {
        for dx in 0..side {
            v.push(g[(y + dy - radius) * w + (x + dx - radius)]);
        }
    }
    let mean = v.iter().sum::<f64>() / v.len() as f64;
    for a in &mut v {
        *a -= mean;
    }
    let norm = v.iter().map(|a| a * a).sum::<f64>().sqrt();
    if norm < 1e-9 {
        return None;
    }
    for a in &mut v {
        *a /= norm;
    }
    Some(v)
}

/// Squared Euclidean distance between two descriptors (paired by index up to the
/// shorter length).
fn dist2(a: &[f64], b: &[f64]) -> f64 {
    let n = a.len().min(b.len());
    let mut s = 0.0;
    for i in 0..n {
        let d = a[i] - b[i];
        s += d * d;
    }
    s
}

/// Exact nearest-neighbour matching: for each descriptor in `a`, the closest in
/// `b` by Euclidean distance, as `(a_index, b_index, distance)`. Empty when
/// either set is empty. This is the approximate nearest-neighbour matcher role,
/// computed exactly by brute force.
pub fn match_nn(a: &[Vec<f64>], b: &[Vec<f64>]) -> Vec<(usize, usize, f64)> {
    let mut out = Vec::new();
    if b.is_empty() {
        return out;
    }
    for (i, da) in a.iter().enumerate() {
        let mut best = usize::MAX;
        let mut best_d = f64::INFINITY;
        for (j, db) in b.iter().enumerate() {
            let d = dist2(da, db);
            if d < best_d {
                best_d = d;
                best = j;
            }
        }
        if best != usize::MAX {
            out.push((i, best, best_d.sqrt()));
        }
    }
    out
}

/// Radius matching: every pair `(a_index, b_index, distance)` whose Euclidean
/// distance is at most `radius`. This is the radius-match role, computed exactly
/// by brute force.
pub fn match_radius(a: &[Vec<f64>], b: &[Vec<f64>], radius: f64) -> Vec<(usize, usize, f64)> {
    let mut out = Vec::new();
    if !radius.is_finite() || radius < 0.0 {
        return out;
    }
    let r2 = radius * radius;
    for (i, da) in a.iter().enumerate() {
        for (j, db) in b.iter().enumerate() {
            let d = dist2(da, db);
            if d <= r2 {
                out.push((i, j, d.sqrt()));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn solid(w: usize, h: usize, c: [u8; 3]) -> Image {
        let mut img = Image::new(w, h);
        for p in img.rgb.chunks_mut(3) {
            p.copy_from_slice(&c);
        }
        img
    }

    #[test]
    fn gray_luminance_weights() {
        let mut img = Image::new(3, 1);
        img.rgb[0..3].copy_from_slice(&[255, 255, 255]);
        img.rgb[3..6].copy_from_slice(&[0, 0, 0]);
        img.rgb[6..9].copy_from_slice(&[255, 0, 0]);
        let g = gray(&img);
        assert!((g[0] - 255.0).abs() < 1e-9);
        assert!(g[1].abs() < 1e-9);
        assert!((g[2] - 76.245).abs() < 1e-3);
    }

    #[test]
    fn harris_finds_rectangle_corner() {
        let (w, h) = (16, 16);
        let mut img = solid(w, h, [255, 255, 255]);
        for y in 4..=11 {
            for x in 4..=11 {
                let i = (y * w + x) * 3;
                img.rgb[i..i + 3].copy_from_slice(&[0, 0, 0]);
            }
        }
        let g = gray(&img);
        let kp = harris(&g, w, h, 1, 0.04, 0.0);
        assert!(!kp.is_empty(), "rectangle corners should respond");
        let (x, y, _) = kp[0];
        let corners = [(4, 4), (11, 4), (4, 11), (11, 11)];
        let near = corners.iter().any(|&(cx, cy)| {
            (x as isize - cx).abs() <= 2 && (y as isize - cy).abs() <= 2
        });
        assert!(near, "strongest keypoint ({x},{y}) should sit near a rectangle corner");
    }

    #[test]
    fn harris_flat_image_has_no_corners() {
        let g = gray(&solid(8, 8, [128, 128, 128]));
        assert!(harris(&g, 8, 8, 1, 0.04, 0.0).is_empty());
    }

    #[test]
    fn descriptor_is_zero_mean_unit_norm() {
        let (w, h) = (7, 7);
        let mut g = vec![0.0; w * h];
        for y in 0..h {
            for x in 0..w {
                g[y * w + x] = (x + 2 * y) as f64;
            }
        }
        let d = descriptor(&g, w, h, 3, 3, 2).expect("patch fits");
        assert_eq!(d.len(), 25);
        let mean = d.iter().sum::<f64>() / d.len() as f64;
        assert!(mean.abs() < 1e-9);
        let norm = d.iter().map(|a| a * a).sum::<f64>().sqrt();
        assert!((norm - 1.0).abs() < 1e-9);
    }

    #[test]
    fn descriptor_out_of_bounds_and_flat_are_none() {
        let g = vec![5.0; 9];
        assert!(descriptor(&g, 3, 3, 0, 0, 1).is_none());
        assert!(descriptor(&g, 3, 3, 1, 1, 1).is_none(), "flat patch has no texture");
    }

    #[test]
    fn match_nn_identical_sets_match_self() {
        let a = vec![vec![1.0, 0.0], vec![0.0, 1.0], vec![1.0, 1.0]];
        let m = match_nn(&a, &a);
        assert_eq!(m.len(), 3);
        for (i, j, d) in m {
            assert_eq!(i, j);
            assert!(d < 1e-9);
        }
    }

    #[test]
    fn match_radius_filters_by_distance() {
        let a = vec![vec![0.0, 0.0]];
        let b = vec![vec![0.1, 0.0], vec![3.0, 4.0]];
        let near = match_radius(&a, &b, 0.5);
        assert_eq!(near.len(), 1);
        assert_eq!(near[0].1, 0);
        assert!(match_radius(&a, &b, 0.05).is_empty());
        let all = match_radius(&a, &b, 5.0);
        assert_eq!(all.len(), 2);
    }
}

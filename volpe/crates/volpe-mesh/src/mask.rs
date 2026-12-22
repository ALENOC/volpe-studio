//! Foreground/background masking and matting for Volpe Studio.
//!
//! Segments a source image into foreground and background from a color model
//! (a trimap of known foreground/background seeds, or an automatic border
//! background assumption), produces a soft alpha matte, and renders masks and
//! coverage back into images. Hand-rolled on `volpe-geom`; no external deps.

use crate::texture::Image;

/// Per-pixel classification seed: known foreground, known background, or
/// unknown (to be solved by the segmentation).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Seed {
    /// Definitely foreground.
    Foreground,
    /// Definitely background.
    Background,
    /// Unclassified; the solver decides.
    Unknown,
}

/// A single-channel mask over an image, one byte per pixel (0 = background,
/// 255 = foreground, intermediate values are partial coverage).
#[derive(Debug, Clone, PartialEq)]
pub struct Mask {
    /// Width in pixels.
    pub width: usize,
    /// Height in pixels.
    pub height: usize,
    /// One alpha byte per pixel (`width * height`).
    pub alpha: Vec<u8>,
}

impl Mask {
    /// An all-background mask of the given size.
    pub fn new(width: usize, height: usize) -> Self {
        Mask { width, height, alpha: vec![0; width * height] }
    }

    /// The alpha byte at a pixel.
    pub fn at(&self, x: usize, y: usize) -> u8 {
        self.alpha[y * self.width + x]
    }
}

/// Mean color of the pixels whose seed matches `want`. Returns black when no
/// pixel matches.
fn mean_color(img: &Image, seeds: &[Seed], want: Seed) -> [f64; 3] {
    let mut sum = [0.0f64; 3];
    let mut n = 0usize;
    for (i, &s) in seeds.iter().enumerate() {
        if s != want {
            continue;
        }
        let p = img.pixel(i % img.width, i / img.width);
        for k in 0..3 {
            sum[k] += f64::from(p[k]);
        }
        n += 1;
    }
    if n == 0 {
        return [0.0; 3];
    }
    [sum[0] / n as f64, sum[1] / n as f64, sum[2] / n as f64]
}

/// Foreground/background segmentation from a trimap. Known seeds are kept;
/// unknown pixels are assigned to whichever mean color (foreground or
/// background) they are closer to in RGB. Returns a hard mask (0 or 255).
/// This is the color-model segmentation path: a cheap likelihood ratio against
/// the two seed means, equivalent to a one-step GrabCut without the graph cut.
pub fn segment(img: &Image, seeds: &[Seed]) -> Mask {
    let n = img.width * img.height;
    // With no explicit foreground seed (the automatic border trimap), model the
    // foreground from the unclassified interior instead of an empty black mean.
    let fg = if seeds.iter().any(|&s| s == Seed::Foreground) {
        mean_color(img, seeds, Seed::Foreground)
    } else {
        mean_color(img, seeds, Seed::Unknown)
    };
    let bg = mean_color(img, seeds, Seed::Background);
    let mut out = Mask::new(img.width, img.height);
    for i in 0..n {
        let s = seeds.get(i).copied().unwrap_or(Seed::Unknown);
        let a = match s {
            Seed::Foreground => 255,
            Seed::Background => 0,
            Seed::Unknown => {
                let p = img.pixel(i % img.width, i / img.width);
                let pf = [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])];
                let df = (pf[0] - fg[0]).powi(2) + (pf[1] - fg[1]).powi(2) + (pf[2] - fg[2]).powi(2);
                let db = (pf[0] - bg[0]).powi(2) + (pf[1] - bg[1]).powi(2) + (pf[2] - bg[2]).powi(2);
                if df <= db { 255 } else { 0 }
            }
        };
        out.alpha[i] = a;
    }
    out
}

/// Automatic trimap: the image border (a `border`-pixel-wide frame) is marked
/// background, the interior unknown. Used when no manual seeds are given, on
/// the assumption that the object sits away from the frame edge.
pub fn border_seeds(width: usize, height: usize, border: usize) -> Vec<Seed> {
    let mut seeds = vec![Seed::Unknown; width * height];
    for y in 0..height {
        for x in 0..width {
            if x < border || y < border || x + border >= width || y + border >= height {
                seeds[y * width + x] = Seed::Background;
            }
        }
    }
    seeds
}

/// Soft alpha matting from a hard mask: each pixel's alpha is a weighted blend
/// of its own hard label and its 4-neighbours' labels, giving a feathered edge
/// over `radius` dilation passes. Interior and exterior pixels stay saturated;
/// only the boundary band softens. Returns a new mask.
pub fn matte(mask: &Mask, radius: usize) -> Mask {
    let (w, h) = (mask.width, mask.height);
    let mut cur = mask.alpha.clone();
    for _ in 0..radius {
        let prev = cur.clone();
        for y in 0..h {
            for x in 0..w {
                let i = y * w + x;
                let mut sum = f64::from(prev[i]) * 2.0;
                let mut wt = 2.0;
                if x > 0 { sum += f64::from(prev[i - 1]); wt += 1.0; }
                if x + 1 < w { sum += f64::from(prev[i + 1]); wt += 1.0; }
                if y > 0 { sum += f64::from(prev[i - w]); wt += 1.0; }
                if y + 1 < h { sum += f64::from(prev[i + w]); wt += 1.0; }
                cur[i] = (sum / wt).round().clamp(0.0, 255.0) as u8;
            }
        }
    }
    Mask { width: w, height: h, alpha: cur }
}

/// Renders a mask as a grayscale RGB image (alpha replicated to all channels).
pub fn render_mask(mask: &Mask) -> Image {
    let mut img = Image::new(mask.width, mask.height);
    for i in 0..mask.width * mask.height {
        let a = mask.alpha[i];
        img.rgb[i * 3..i * 3 + 3].copy_from_slice(&[a, a, a]);
    }
    img
}

/// Composites a source image over black using a mask's alpha: each channel is
/// scaled by `alpha / 255`. Background pixels become black, foreground keeps
/// its color, partial alpha darkens proportionally.
pub fn apply_mask(img: &Image, mask: &Mask) -> Image {
    let mut out = Image::new(img.width, img.height);
    for i in 0..img.width * img.height {
        let a = f64::from(mask.alpha.get(i).copied().unwrap_or(0)) / 255.0;
        for k in 0..3 {
            out.rgb[i * 3 + k] = (f64::from(img.rgb[i * 3 + k]) * a).round().clamp(0.0, 255.0) as u8;
        }
    }
    out
}

/// Extracts the valid (foreground) region of a mask as a coverage boolean vec,
/// one entry per pixel, true where alpha is at least `threshold`.
pub fn extract_valid_region(mask: &Mask, threshold: u8) -> Vec<bool> {
    mask.alpha.iter().map(|&a| a >= threshold).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn solid(width: usize, height: usize, c: [u8; 3]) -> Image {
        let mut img = Image::new(width, height);
        for p in img.rgb.chunks_mut(3) {
            p.copy_from_slice(&c);
        }
        img
    }

    #[test]
    fn segment_keeps_seeds_and_assigns_unknown() {
        // left half red, right half blue; seed one pixel of each
        let mut img = Image::new(4, 1);
        for x in 0..2 {
            img.rgb[x * 3..x * 3 + 3].copy_from_slice(&[255, 0, 0]);
        }
        for x in 2..4 {
            img.rgb[x * 3..x * 3 + 3].copy_from_slice(&[0, 0, 255]);
        }
        let seeds = vec![Seed::Foreground, Seed::Unknown, Seed::Unknown, Seed::Background];
        let m = segment(&img, &seeds);
        assert_eq!(m.at(0, 0), 255);
        assert_eq!(m.at(3, 0), 0);
        // x=1 is red like the foreground seed mean -> foreground
        assert_eq!(m.at(1, 0), 255);
        // x=2 is blue like the background seed mean -> background
        assert_eq!(m.at(2, 0), 0);
    }

    #[test]
    fn border_seeds_frame_is_background() {
        let s = border_seeds(5, 5, 1);
        assert_eq!(s[0], Seed::Background);
        assert_eq!(s[12], Seed::Unknown); // center
        assert_eq!(s[24], Seed::Background);
    }

    #[test]
    fn segment_border_assumption_isolates_center() {
        // black frame, white center object
        let mut img = solid(7, 7, [0, 0, 0]);
        for y in 2..5 {
            for x in 2..5 {
                let i = (y * 7 + x) * 3;
                img.rgb[i..i + 3].copy_from_slice(&[255, 255, 255]);
            }
        }
        let seeds = border_seeds(7, 7, 1);
        let m = segment(&img, &seeds);
        assert_eq!(m.at(3, 3), 255, "white center should be foreground");
        assert_eq!(m.at(0, 0), 0, "black frame should be background");
        assert_eq!(m.at(1, 1), 0, "black interior ring should be background");
    }

    #[test]
    fn matte_softens_boundary_only() {
        let mut mask = Mask::new(5, 5);
        for y in 1..4 {
            for x in 1..4 {
                mask.alpha[y * 5 + x] = 255;
            }
        }
        let soft = matte(&mask, 1);
        // interior stays saturated
        assert_eq!(soft.at(2, 2), 255);
        // a boundary-adjacent background pixel gains partial alpha
        assert!(soft.at(0, 2) > 0 && soft.at(0, 2) < 255);
    }

    #[test]
    fn matte_zero_radius_is_unchanged() {
        let mask = Mask::new(3, 3);
        assert_eq!(matte(&mask, 0), mask);
    }

    #[test]
    fn render_mask_is_grayscale() {
        let mut mask = Mask::new(2, 1);
        mask.alpha[0] = 128;
        mask.alpha[1] = 255;
        let img = render_mask(&mask);
        assert_eq!(img.pixel(0, 0), [128, 128, 128]);
        assert_eq!(img.pixel(1, 0), [255, 255, 255]);
    }

    #[test]
    fn apply_mask_scales_by_alpha() {
        let img = solid(2, 1, [200, 100, 50]);
        let mut mask = Mask::new(2, 1);
        mask.alpha[0] = 255;
        mask.alpha[1] = 128;
        let out = apply_mask(&img, &mask);
        assert_eq!(out.pixel(0, 0), [200, 100, 50]);
        let p = out.pixel(1, 0);
        assert!((p[0] as i32 - 100).abs() <= 1);
        assert!((p[1] as i32 - 50).abs() <= 1);
    }

    #[test]
    fn extract_valid_region_thresholds() {
        let mut mask = Mask::new(3, 1);
        mask.alpha = vec![0, 128, 255];
        assert_eq!(extract_valid_region(&mask, 128), vec![false, true, true]);
        assert_eq!(extract_valid_region(&mask, 255), vec![false, false, true]);
    }
}

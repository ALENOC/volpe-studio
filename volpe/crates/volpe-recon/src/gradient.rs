//! Image gradients (Sobel 3x3) for feature detection and depth filtering.
//!
//! Hand-rolled on plain `f32` slices; no external dependencies. Border pixels
//! use clamped (replicated) neighbours so the output matches the input size.

/// Per-pixel gradient of a grayscale image, row major, same size as the input.
#[derive(Debug, Clone, PartialEq)]
pub struct Gradients {
    /// Width in pixels.
    pub width: usize,
    /// Height in pixels.
    pub height: usize,
    /// Horizontal derivative (Sobel x).
    pub gx: Vec<f32>,
    /// Vertical derivative (Sobel y).
    pub gy: Vec<f32>,
    /// Gradient magnitude `sqrt(gx^2 + gy^2)`.
    pub magnitude: Vec<f32>,
    /// Gradient orientation in radians, `[0, 2*pi)`.
    pub orientation: Vec<f32>,
}

/// Clamped sample so border pixels replicate their nearest neighbour.
fn at(gray: &[f32], w: usize, h: usize, x: isize, y: isize) -> f32 {
    let cx = x.clamp(0, w as isize - 1) as usize;
    let cy = y.clamp(0, h as isize - 1) as usize;
    gray[cy * w + cx]
}

/// Sobel 3x3 gradients of a grayscale image. `gray` is row major with
/// `width * height` samples. An empty image yields empty maps.
pub fn sobel(gray: &[f32], width: usize, height: usize) -> Gradients {
    let n = width * height;
    let mut gx = vec![0.0; n];
    let mut gy = vec![0.0; n];
    let mut magnitude = vec![0.0; n];
    let mut orientation = vec![0.0; n];
    for y in 0..height {
        for x in 0..width {
            let xi = x as isize;
            let yi = y as isize;
            let tl = at(gray, width, height, xi - 1, yi - 1);
            let tc = at(gray, width, height, xi, yi - 1);
            let tr = at(gray, width, height, xi + 1, yi - 1);
            let ml = at(gray, width, height, xi - 1, yi);
            let mr = at(gray, width, height, xi + 1, yi);
            let bl = at(gray, width, height, xi - 1, yi + 1);
            let bc = at(gray, width, height, xi, yi + 1);
            let br = at(gray, width, height, xi + 1, yi + 1);
            let dx = (tr + 2.0 * mr + br) - (tl + 2.0 * ml + bl);
            let dy = (bl + 2.0 * bc + br) - (tl + 2.0 * tc + tr);
            let i = y * width + x;
            gx[i] = dx;
            gy[i] = dy;
            magnitude[i] = (dx * dx + dy * dy).sqrt();
            let mut ori = dy.atan2(dx);
            if ori < 0.0 {
                ori += std::f32::consts::TAU;
            }
            orientation[i] = ori;
        }
    }
    Gradients { width, height, gx, gy, magnitude, orientation }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constant_image_has_zero_gradient() {
        let g = sobel(&vec![7.0; 25], 5, 5);
        assert!(g.gx.iter().all(|&v| v == 0.0));
        assert!(g.gy.iter().all(|&v| v == 0.0));
        assert!(g.magnitude.iter().all(|&v| v == 0.0));
    }

    #[test]
    fn horizontal_ramp_points_along_x() {
        let w = 8;
        let h = 8;
        let gray: Vec<f32> = (0..h).flat_map(|_| (0..w).map(|x| x as f32)).collect();
        let g = sobel(&gray, w, h);
        let i = 4 * w + 4;
        assert!((g.gx[i] - 8.0).abs() < 1e-4, "gx {}", g.gx[i]);
        assert!(g.gy[i].abs() < 1e-4);
        assert!((g.magnitude[i] - 8.0).abs() < 1e-4);
        assert!(g.orientation[i].abs() < 1e-4 || (g.orientation[i] - std::f32::consts::TAU).abs() < 1e-4);
    }

    #[test]
    fn vertical_ramp_points_along_y() {
        let w = 8;
        let h = 8;
        let gray: Vec<f32> = (0..h).flat_map(|y| (0..w).map(move |_| y as f32)).collect();
        let g = sobel(&gray, w, h);
        let i = 4 * w + 4;
        assert!(g.gx[i].abs() < 1e-4);
        assert!((g.gy[i] - 8.0).abs() < 1e-4, "gy {}", g.gy[i]);
        assert!((g.orientation[i] - std::f32::consts::FRAC_PI_2).abs() < 1e-4);
    }

    #[test]
    fn orientation_stays_in_range() {
        let gray: Vec<f32> = (0..64).map(|i| ((i * 37) % 13) as f32).collect();
        let g = sobel(&gray, 8, 8);
        assert!(g.orientation.iter().all(|&o| (0.0..std::f32::consts::TAU).contains(&o)));
    }

    #[test]
    fn step_edge_magnitude_peaks_at_boundary() {
        let w = 8;
        let h = 8;
        let gray: Vec<f32> = (0..h).flat_map(|_| (0..w).map(|x| if x < 4 { 0.0 } else { 100.0 })).collect();
        let g = sobel(&gray, w, h);
        let edge = g.magnitude[4 * w + 4];
        let flat = g.magnitude[4 * w + 1];
        assert!(edge > flat, "edge {edge} flat {flat}");
        assert!(edge > 0.0);
    }

    #[test]
    fn empty_image_yields_empty_maps() {
        let g = sobel(&[], 0, 0);
        assert!(g.gx.is_empty() && g.magnitude.is_empty());
    }
}

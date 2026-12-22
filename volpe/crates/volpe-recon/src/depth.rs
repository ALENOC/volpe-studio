//! Depth-image quality filtering for Volpe Studio.
//!
//! Operates on row-major depth grids where a sample is invalid when it is zero
//! or non-finite (no return). Provides median blur, morphological erosion of the
//! valid mask, edge-noise (flying pixel) removal and a multi-frame temporal
//! median. Hand-rolled; no external dependencies.

/// A sample carries a depth return when it is finite and strictly positive.
#[inline]
fn valid(v: f32) -> bool {
    v.is_finite() && v > 0.0
}

/// Median of a non-empty slice (average of the two middle values when even).
fn median(vals: &mut [f32]) -> f32 {
    vals.sort_by(|a, b| a.total_cmp(b));
    let n = vals.len();
    if n % 2 == 1 {
        vals[n / 2]
    } else {
        0.5 * (vals[n / 2 - 1] + vals[n / 2])
    }
}

/// Replaces each valid sample with the median of the valid samples in its
/// `(2*radius+1)` square window. Invalid samples stay invalid. Suppresses salt
/// noise while keeping depth edges sharp.
pub fn median_blur(depth: &[f32], w: usize, h: usize, radius: usize) -> Vec<f32> {
    let mut out = vec![0.0f32; w * h];
    if radius == 0 || depth.len() < w * h {
        if depth.len() == w * h {
            out.copy_from_slice(depth);
        }
        return out;
    }
    let r = radius as isize;
    let side = 2 * radius + 1;
    let mut win = Vec::with_capacity(side * side);
    for y in 0..h {
        for x in 0..w {
            let c = depth[x + w * y];
            if !valid(c) {
                continue;
            }
            win.clear();
            for dy in -r..=r {
                for dx in -r..=r {
                    let nx = x as isize + dx;
                    let ny = y as isize + dy;
                    if nx < 0 || ny < 0 || nx >= w as isize || ny >= h as isize {
                        continue;
                    }
                    let v = depth[nx as usize + w * ny as usize];
                    if valid(v) {
                        win.push(v);
                    }
                }
            }
            out[x + w * y] = if win.is_empty() { 0.0 } else { median(&mut win) };
        }
    }
    out
}

/// Erodes the valid mask with a 3x3 structuring element: a sample stays valid
/// only when it and all eight neighbors are valid. Image borders count as
/// invalid. Repeat `iterations` times. Surviving depths are unchanged; this
/// strips the unreliable fringe around holes and object boundaries.
pub fn erode(depth: &[f32], w: usize, h: usize, iterations: usize) -> Vec<f32> {
    let mut cur = depth.to_vec();
    for _ in 0..iterations {
        let mut next = vec![0.0f32; w * h];
        for y in 0..h {
            for x in 0..w {
                if !valid(cur[x + w * y]) {
                    continue;
                }
                let mut all = true;
                for dy in -1isize..=1 {
                    for dx in -1isize..=1 {
                        let nx = x as isize + dx;
                        let ny = y as isize + dy;
                        if nx < 0 || ny < 0 || nx >= w as isize || ny >= h as isize {
                            all = false;
                            continue;
                        }
                        if !valid(cur[nx as usize + w * ny as usize]) {
                            all = false;
                        }
                    }
                }
                if all {
                    next[x + w * y] = cur[x + w * y];
                }
            }
        }
        cur = next;
    }
    cur
}

/// Removes flying pixels at depth discontinuities. A valid sample is kept only
/// when at least two of its valid eight-neighbors agree with it within
/// `rel_grad * depth` (a relative depth tolerance). Isolated outliers have no
/// agreeing neighbors and drop; samples on a genuine surface keep their
/// same-surface neighbors. Decisions use the original frame, so removals do not
/// cascade.
pub fn filter_edge_noise(depth: &[f32], w: usize, h: usize, rel_grad: f64) -> Vec<f32> {
    let mut out = depth.to_vec();
    for y in 0..h {
        for x in 0..w {
            let c = depth[x + w * y];
            if !valid(c) {
                continue;
            }
            let tol = rel_grad * f64::from(c);
            let mut agree = 0usize;
            for dy in -1isize..=1 {
                for dx in -1isize..=1 {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let nx = x as isize + dx;
                    let ny = y as isize + dy;
                    if nx < 0 || ny < 0 || nx >= w as isize || ny >= h as isize {
                        continue;
                    }
                    let v = depth[nx as usize + w * ny as usize];
                    if valid(v) && (f64::from(v) - f64::from(c)).abs() <= tol {
                        agree += 1;
                    }
                }
            }
            if agree < 2 {
                out[x + w * y] = 0.0;
            }
        }
    }
    out
}

/// Per-pixel temporal median across several frames of a static scene. A pixel
/// is reconstructed only when a strict majority of frames return a valid depth
/// there; transient noise and single-frame dropouts are rejected. All frames
/// must share `w * h`.
pub fn filter_multiframe(frames: &[&[f32]], w: usize, h: usize) -> Vec<f32> {
    let mut out = vec![0.0f32; w * h];
    if frames.is_empty() {
        return out;
    }
    let need = frames.len() / 2 + 1;
    let mut vals = Vec::with_capacity(frames.len());
    for i in 0..w * h {
        vals.clear();
        for f in frames {
            let v = f[i];
            if valid(v) {
                vals.push(v);
            }
        }
        if vals.len() >= need {
            out[i] = median(&mut vals);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat(w: usize, h: usize, v: f32) -> Vec<f32> {
        vec![v; w * h]
    }

    #[test]
    fn median_blur_removes_spike() {
        let mut d = flat(7, 7, 100.0);
        d[3 + 7 * 3] = 300.0;
        let out = median_blur(&d, 7, 7, 1);
        assert!((out[3 + 7 * 3] - 100.0).abs() < 1e-3);
        assert!(out.iter().all(|&v| (v - 100.0).abs() < 1e-3));
    }

    #[test]
    fn median_blur_keeps_invalid() {
        let mut d = flat(5, 5, 100.0);
        d[2 + 5 * 2] = 0.0;
        let out = median_blur(&d, 5, 5, 1);
        assert_eq!(out[2 + 5 * 2], 0.0);
    }

    #[test]
    fn erode_shrinks_block() {
        let d = flat(5, 5, 100.0);
        let out = erode(&d, 5, 5, 1);
        let n = out.iter().filter(|&&v| valid(v)).count();
        assert_eq!(n, 9, "inner 3x3 should survive");
        assert!(valid(out[2 + 5 * 2]));
        assert!(!valid(out[0]));
    }

    #[test]
    fn erode_zero_iterations_is_identity() {
        let d = flat(4, 4, 50.0);
        assert_eq!(erode(&d, 4, 4, 0), d);
    }

    #[test]
    fn edge_noise_drops_flying_pixel() {
        let mut d = flat(7, 7, 100.0);
        d[3 + 7 * 3] = 160.0; // isolated 60% jump
        let out = filter_edge_noise(&d, 7, 7, 0.05);
        assert!(!valid(out[3 + 7 * 3]), "flying pixel should drop");
        let kept = out.iter().filter(|&&v| valid(v)).count();
        assert_eq!(kept, 48, "only the outlier drops");
    }

    #[test]
    fn edge_noise_keeps_step_edge() {
        // left half at 100, right half at 200: a real depth step
        let mut d = flat(8, 8, 100.0);
        for y in 0..8 {
            for x in 4..8 {
                d[x + 8 * y] = 200.0;
            }
        }
        let out = filter_edge_noise(&d, 8, 8, 0.05);
        // interior samples on each side keep same-surface neighbors
        assert!(valid(out[1 + 8 * 4]));
        assert!(valid(out[6 + 8 * 4]));
    }

    #[test]
    fn multiframe_median_rejects_transient() {
        let a = flat(5, 5, 100.0);
        let b = flat(5, 5, 100.0);
        let mut c = flat(5, 5, 100.0);
        c[2 + 5 * 2] = 500.0; // transient in one frame
        let out = filter_multiframe(&[&a, &b, &c], 5, 5);
        assert!((out[2 + 5 * 2] - 100.0).abs() < 1e-3);
    }

    #[test]
    fn multiframe_needs_majority() {
        let a = flat(3, 3, 100.0);
        let z = flat(3, 3, 0.0);
        // only one of three frames valid -> no majority -> invalid
        let out = filter_multiframe(&[&a, &z, &z], 3, 3);
        assert!(out.iter().all(|&v| !valid(v)));
    }
}

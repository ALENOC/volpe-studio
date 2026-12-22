//! Vertex and normal maps back-projected from a depth image.

use volpe_geom::linalg::{self, V3};

/// Pinhole intrinsics in pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Intrinsics {
    /// Focal length x.
    pub fx: f64,
    /// Focal length y.
    pub fy: f64,
    /// Principal point x.
    pub cx: f64,
    /// Principal point y.
    pub cy: f64,
}

/// A depth frame back-projected into camera coordinates: per-pixel vertex,
/// surface normal and validity flag, row major.
#[derive(Debug, Clone)]
pub struct Frame {
    /// Width in pixels.
    pub width: usize,
    /// Height in pixels.
    pub height: usize,
    /// Camera intrinsics.
    pub k: Intrinsics,
    /// Camera-space vertex per pixel (zero when invalid).
    pub vertices: Vec<V3>,
    /// Unit surface normal per pixel, pointing toward the camera (zero when unknown).
    pub normals: Vec<V3>,
    /// Whether the pixel has a valid depth sample.
    pub valid: Vec<bool>,
}

impl Frame {
    /// Back-projects a depth image (millimetres, row major). Non-positive or
    /// non-finite depths are invalid. Normals come from central differences of
    /// the vertex map and are oriented toward the camera.
    pub fn from_depth(depth: &[f32], width: usize, height: usize, k: Intrinsics) -> Frame {
        let n = width * height;
        let mut vertices = vec![[0.0; 3]; n];
        let mut valid = vec![false; n];
        for v in 0..height {
            for u in 0..width {
                let i = v * width + u;
                let z = f64::from(depth[i]);
                if z > 0.0 && z.is_finite() {
                    let x = (u as f64 - k.cx) / k.fx * z;
                    let y = (v as f64 - k.cy) / k.fy * z;
                    vertices[i] = [x, y, z];
                    valid[i] = true;
                }
            }
        }
        let normals = normal_map(&vertices, &valid, width, height);
        Frame { width, height, k, vertices, normals, valid }
    }

    /// Projects a camera-space point to a pixel index, or `None` when behind the
    /// camera or outside the image.
    pub fn project(&self, p: V3) -> Option<usize> {
        if p[2] <= 1e-9 {
            return None;
        }
        let u = (self.k.fx * p[0] / p[2] + self.k.cx).round();
        let v = (self.k.fy * p[1] / p[2] + self.k.cy).round();
        if u < 0.0 || v < 0.0 || u >= self.width as f64 || v >= self.height as f64 {
            return None;
        }
        Some(v as usize * self.width + u as usize)
    }

    /// Averages valid pixels in `factor x factor` blocks into a smaller frame.
    /// Intrinsics scale with the block size. Used to build an ICP pyramid.
    pub fn downsample(&self, factor: usize) -> Frame {
        let f = factor.max(1);
        let w = self.width / f;
        let h = self.height / f;
        let k = Intrinsics {
            fx: self.k.fx / f as f64,
            fy: self.k.fy / f as f64,
            cx: (self.k.cx + 0.5) / f as f64 - 0.5,
            cy: (self.k.cy + 0.5) / f as f64 - 0.5,
        };
        let mut vertices = vec![[0.0; 3]; w * h];
        let mut normals = vec![[0.0; 3]; w * h];
        let mut valid = vec![false; w * h];
        for by in 0..h {
            for bx in 0..w {
                let mut sum = [0.0; 3];
                let mut nsum = [0.0; 3];
                let mut count = 0.0;
                for dy in 0..f {
                    for dx in 0..f {
                        let i = (by * f + dy) * self.width + (bx * f + dx);
                        if self.valid[i] {
                            sum = linalg::add(sum, self.vertices[i]);
                            nsum = linalg::add(nsum, self.normals[i]);
                            count += 1.0;
                        }
                    }
                }
                let o = by * w + bx;
                if count > 0.0 {
                    vertices[o] = linalg::scale(sum, 1.0 / count);
                    normals[o] = linalg::normalize(nsum);
                    valid[o] = true;
                }
            }
        }
        Frame { width: w, height: h, k, vertices, normals, valid }
    }
}

/// 3x3 edge-preserving bilateral filter over valid depth pixels (zero stays zero).
pub fn bilateral_smooth_depth(depth: &[f32], width: usize, height: usize, sigma_z: f32) -> Vec<f32> {
    if width == 0 || height == 0 || depth.len() != width * height {
        return Vec::new();
    }
    if !(sigma_z.is_finite() && sigma_z > 0.0) {
        return depth.to_vec();
    }
    let inv_two_var = -0.5 / (sigma_z * sigma_z);
    let max_dz = 2.5 * sigma_z;
    let mut out = vec![0.0f32; depth.len()];
    for y in 0..height {
        let y0 = y.saturating_sub(1);
        let y1 = (y + 1).min(height - 1);
        for x in 0..width {
            let center = depth[y * width + x];
            if !(center > 0.0 && center.is_finite()) {
                continue;
            }
            let x0 = x.saturating_sub(1);
            let x1 = (x + 1).min(width - 1);
            let mut sum = 0.0f32;
            let mut wsum = 0.0f32;
            for ny in y0..=y1 {
                let wy = if ny == y { 2.0f32 } else { 1.0f32 };
                for nx in x0..=x1 {
                    let nz = depth[ny * width + nx];
                    if !(nz > 0.0 && nz.is_finite()) {
                        continue;
                    }
                    let dz = (nz - center).abs();
                    if dz > max_dz {
                        continue;
                    }
                    let wx = if nx == x { 2.0f32 } else { 1.0f32 };
                    let w = wx * wy * (dz * dz * inv_two_var).exp();
                    sum += w * nz;
                    wsum += w;
                }
            }
            out[y * width + x] = if wsum > 0.0 { sum / wsum } else { center };
        }
    }
    out
}

fn tangent_diff(neg_ok: bool, neg: V3, pos_ok: bool, pos: V3, center: V3) -> Option<V3> {
    if neg_ok && pos_ok && (pos[2] - neg[2]).abs() <= 20.0 {
        Some(linalg::sub(pos, neg))
    } else if pos_ok && (pos[2] - center[2]).abs() <= 12.0 {
        Some(linalg::sub(pos, center))
    } else if neg_ok && (center[2] - neg[2]).abs() <= 12.0 {
        Some(linalg::sub(center, neg))
    } else {
        None
    }
}

/// Surface normals from finite differences of a vertex map, oriented toward
/// the camera (negative dot with the viewing ray). Uses central differences and
/// falls back to one-sided differences beside holes. Zero where undefined.
fn normal_map(vertices: &[V3], valid: &[bool], width: usize, height: usize) -> Vec<V3> {
    let mut out = vec![[0.0; 3]; width * height];
    for v in 1..height.saturating_sub(1) {
        for u in 1..width.saturating_sub(1) {
            let i = v * width + u;
            if !valid[i] {
                continue;
            }
            let l = i - 1;
            let r = i + 1;
            let t = i - width;
            let b = i + width;
            let Some(dx) = tangent_diff(valid[l], vertices[l], valid[r], vertices[r], vertices[i]) else {
                continue;
            };
            let Some(dy) = tangent_diff(valid[t], vertices[t], valid[b], vertices[b], vertices[i]) else {
                continue;
            };
            let cross = linalg::cross(dx, dy);
            if linalg::norm2(cross) <= 1e-18 {
                continue;
            }
            let mut n = linalg::normalize(cross);
            if linalg::dot(n, vertices[i]) > 0.0 {
                n = linalg::scale(n, -1.0);
            }
            out[i] = n;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plane_frame(z: f64, w: usize, h: usize) -> Frame {
        let k = Intrinsics { fx: 300.0, fy: 300.0, cx: w as f64 / 2.0, cy: h as f64 / 2.0 };
        let depth = vec![z as f32; w * h];
        Frame::from_depth(&depth, w, h, k)
    }

    #[test]
    fn back_projection_and_normals() {
        let f = plane_frame(300.0, 32, 24);
        let i = 12 * 32 + 16;
        assert!(f.valid[i]);
        assert!((f.vertices[i][2] - 300.0).abs() < 1e-9);
        // a fronto-parallel plane has normals along -z (toward the camera)
        let n = f.normals[i];
        assert!(n[2] < -0.99, "normal {n:?}");
        assert!((linalg::norm(n) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn invalid_depth_and_project() {
        let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 16.0, cy: 12.0 };
        let mut depth = vec![300.0f32; 32 * 24];
        depth[0] = 0.0;
        depth[1] = -5.0;
        let f = Frame::from_depth(&depth, 32, 24, k);
        assert!(!f.valid[0] && !f.valid[1]);
        assert_eq!(f.project([0.0, 0.0, 300.0]), Some(12 * 32 + 16));
        assert_eq!(f.project([0.0, 0.0, -1.0]), None);
        assert_eq!(f.project([1e6, 0.0, 1.0]), None);
    }

    #[test]
    fn downsample_keeps_plane() {
        let f = plane_frame(300.0, 32, 24);
        let d = f.downsample(2);
        assert_eq!((d.width, d.height), (16, 12));
        let i = 6 * 16 + 8;
        assert!(d.valid[i]);
        assert!((d.vertices[i][2] - 300.0).abs() < 1e-6);
        assert!(d.normals[i][2] < -0.99);
    }

    #[test]
    fn one_sided_normals_survive_adjacent_hole() {
        let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 16.0, cy: 12.0 };
        let mut depth = vec![300.0f32; 32 * 24];
        // Punch a 1-pixel hole next to the center pixel (16, 12).
        depth[12 * 32 + 17] = 0.0;
        let f = Frame::from_depth(&depth, 32, 24, k);
        let n = f.normals[12 * 32 + 16];
        assert!(linalg::norm2(n) > 0.99 && n[2] < -0.99, "expected valid border normal, got {n:?}");
    }

    #[test]
    fn bilateral_smooth_preserves_step_and_reduces_jitter() {
        let (w, h) = (32, 24);
        let mut depth = vec![300.0f32; w * h];
        for y in 0..h {
            for x in 0..w {
                if x >= w / 2 {
                    depth[y * w + x] = 340.0;
                } else {
                    let sign = if (x + y) % 2 == 0 { 0.5 } else { -0.5 };
                    depth[y * w + x] = 300.0 + sign;
                }
            }
        }
        let smoothed = bilateral_smooth_depth(&depth, w, h, 4.0);
        // Step across x=15..16 must stay sharp (~40 mm).
        assert!(smoothed[12 * w + 15] < 301.0);
        assert!(smoothed[12 * w + 16] > 339.0);
        // Jitter on the left side should shrink significantly.
        assert!((smoothed[12 * w + 8] - 300.0).abs() < 0.15, "got {}", smoothed[12 * w + 8]);
    }
}

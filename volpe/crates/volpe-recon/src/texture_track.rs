//! Frame tracking from surface texture: image features lifted to 3D through the
//! depth map and matched against recent keyframes.

use std::collections::VecDeque;

use volpe_geom::{linalg::{self, V3}, pose::Pose};

use crate::{
    dense::TextureHint,
    ransac::{self, RansacParams},
    sift::{self, SiftParams},
    vmap::Intrinsics,
};

const MAX_KEYFRAMES: usize = 12;
const MIN_MATCHES: usize = 10;
/// Largest residual of a matched point, in millimetres.
const MATCH_TOLERANCE: f64 = 1.5;

/// Texture features of one frame in camera coordinates.
#[derive(Clone, Default)]
pub struct Features {
    points: Vec<V3>,
    descriptors: Vec<Vec<f32>>,
}

impl Features {
    pub fn len(&self) -> usize {
        self.points.len()
    }

    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    /// Finds features in `gray` (0 to 1, `None` where no brightness was seen),
    /// keeping those that sit on solid measured surface.
    pub fn extract(gray: &[Option<f32>], depth: &[f32], width: usize, height: usize, k: Intrinsics) -> Features {
        if width < 16 || height < 16 || gray.len() != width * height || depth.len() != gray.len() {
            return Features::default();
        }
        let image = fill_gaps(gray, width, height);
        let params = SiftParams { max_features: 500, min_contrast: 0.012, ..SiftParams::default() };
        let (keypoints, descriptors) = sift::detect_and_compute(&image, width, height, &params);
        let mut out = Features::default();
        for (keypoint, descriptor) in keypoints.into_iter().zip(descriptors) {
            // Features near a gap describe the gap, not the surface.
            let reach = (keypoint.scale * 2.0).ceil().clamp(2.0, 8.0) as isize;
            let (x, y) = (keypoint.x.round() as isize, keypoint.y.round() as isize);
            let solid = [(-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)].iter().all(|&(dx, dy)| {
                let (u, v) = (x + dx * reach, y + dy * reach);
                u >= 0 && v >= 0 && (u as usize) < width && (v as usize) < height && gray[v as usize * width + u as usize].is_some()
            });
            if !solid {
                continue;
            }
            if let Some(point) = lift(depth, width, height, k, keypoint.x, keypoint.y) {
                out.points.push(point);
                out.descriptors.push(descriptor);
            }
        }
        out
    }
}

/// Camera-space point at a sub-pixel position, with depth averaged over the
/// neighbours that belong to the same surface.
fn lift(depth: &[f32], width: usize, height: usize, k: Intrinsics, u: f32, v: f32) -> Option<V3> {
    let (cx, cy) = (u.round() as isize, v.round() as isize);
    let at = |x: isize, y: isize| {
        (x >= 0 && y >= 0 && (x as usize) < width && (y as usize) < height)
            .then(|| depth[y as usize * width + x as usize]).filter(|z| z.is_finite() && *z > 0.0)
    };
    let center = at(cx, cy)?;
    let (mut sum, mut count) = (0.0f64, 0.0f64);
    for dy in -1..=1 {
        for dx in -1..=1 {
            if let Some(z) = at(cx + dx, cy + dy).filter(|z| (z - center).abs() < 2.0) {
                sum += f64::from(z);
                count += 1.0;
            }
        }
    }
    let z = sum / count;
    Some([(f64::from(u) - k.cx) / k.fx * z, (f64::from(v) - k.cy) / k.fy * z, z])
}

/// Replaces unseen pixels with the nearest value on the same row, then column.
fn fill_gaps(gray: &[Option<f32>], width: usize, height: usize) -> Vec<f32> {
    let mut rows: Vec<Option<f32>> = gray.to_vec();
    for row in rows.chunks_exact_mut(width) {
        let mut last = None;
        for value in row.iter_mut() {
            last = value.or(last);
            *value = last;
        }
        last = None;
        for value in row.iter_mut().rev() {
            last = value.or(last);
            *value = last;
        }
    }
    for x in 0..width {
        let mut last = None;
        for y in (0..height).chain((0..height).rev()) {
            let value = &mut rows[y * width + x];
            last = value.or(last);
            *value = last;
        }
    }
    rows.into_iter().map(|v| v.unwrap_or(0.0)).collect()
}

struct Keyframe {
    pose: Pose,
    world: Vec<V3>,
    descriptors: Vec<Vec<f32>>,
}

/// Remembers textured keyframes and places new frames against them.
#[derive(Default)]
pub struct TextureTracker {
    keyframes: VecDeque<Keyframe>,
}

impl TextureTracker {
    /// Matches `features` against the keyframes nearest to `last` (world to camera).
    pub fn estimate(&self, features: &Features, last: Pose) -> Option<TextureHint> {
        if features.len() < MIN_MATCHES {
            return None;
        }
        let mut order: Vec<usize> = (0..self.keyframes.len()).collect();
        order.sort_by(|&a, &b| {
            let gap = |i: usize| {
                let (turn, shift) = self.keyframes[i].pose.compose(&last.inverse()).to_rodrigues_trans();
                linalg::norm(turn) * 200.0 + linalg::norm(shift)
            };
            gap(a).total_cmp(&gap(b))
        });
        let (mut camera, mut world) = (Vec::new(), Vec::new());
        for i in order.into_iter().take(3) {
            let keyframe = &self.keyframes[i];
            for m in sift::match_descriptors(&features.descriptors, &keyframe.descriptors, 0.78) {
                camera.push(features.points[m.source]);
                world.push(keyframe.world[m.target]);
            }
        }
        if camera.len() < MIN_MATCHES {
            return None;
        }
        let params = RansacParams { iterations: 400, thresh: MATCH_TOLERANCE, min_inliers: MIN_MATCHES };
        let fit = ransac::estimate(&world, &camera, &params)?;
        // A few points on one line leave the rotation around it undefined.
        let spread = fit.inliers.iter().map(|&i| linalg::dist(camera[i], camera[fit.inliers[0]])).fold(0.0, f64::max);
        if fit.inliers.len() < MIN_MATCHES || fit.inliers.len() * 5 < camera.len() || spread < 12.0 {
            return None;
        }
        Some(TextureHint { pose: fit.pose, pins: fit.inliers.iter().map(|&i| (camera[i], world[i])).collect() })
    }

    /// Stores an accepted frame when it shows the surface from a new place.
    pub fn accept(&mut self, features: &Features, pose: Pose) {
        if features.len() < MIN_MATCHES {
            return;
        }
        let known = self.keyframes.iter().any(|k| {
            let (turn, shift) = k.pose.compose(&pose.inverse()).to_rodrigues_trans();
            linalg::norm(turn) < 0.12 && linalg::norm(shift) < 15.0
        });
        if known {
            return;
        }
        if self.keyframes.len() >= MAX_KEYFRAMES {
            // The first keyframe anchors the session.
            self.keyframes.remove(1);
        }
        let inverse = pose.inverse();
        self.keyframes.push_back(Keyframe {
            pose,
            world: features.points.iter().map(|&p| inverse.apply(p)).collect(),
            descriptors: features.descriptors.clone(),
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dense::DenseTracker;

    const W: usize = 320;
    const H: usize = 240;
    const K: Intrinsics = Intrinsics { fx: 300.0, fy: 300.0, cx: 160.0, cy: 120.0 };

    /// Printed pattern on the plane z = 300: smooth blobs at fixed pseudo-random places.
    fn print_at(x: f64, y: f64) -> f32 {
        let (gx, gy) = ((x / 14.0).floor() as i64, (y / 14.0).floor() as i64);
        let mut value = 0.35;
        for i in gx - 1..=gx + 1 {
            for j in gy - 1..=gy + 1 {
                let h = (i.wrapping_mul(73_856_093) ^ j.wrapping_mul(19_349_663)).wrapping_mul(2_654_435_761) as u64;
                let (a, b, c) = ((h >> 8 & 255) as f64 / 255.0, (h >> 16 & 255) as f64 / 255.0, (h >> 24 & 255) as f64 / 255.0);
                let (px, py) = ((i as f64 + a) * 14.0, (j as f64 + b) * 14.0);
                let d2 = (x - px).powi(2) + (y - py).powi(2);
                value += (c - 0.5) * 1.3 * (-d2 / 14.0).exp();
            }
        }
        value.clamp(0.0, 1.0) as f32
    }

    /// Fronto-parallel wall seen after the camera slid sideways by `(dx, dy)`.
    fn wall(dx: f64, dy: f64) -> (Vec<Option<f32>>, Vec<f32>) {
        let mut gray = Vec::with_capacity(W * H);
        for v in 0..H {
            for u in 0..W {
                let (x, y) = ((u as f64 - K.cx) / K.fx * 300.0 + dx, (v as f64 - K.cy) / K.fy * 300.0 + dy);
                gray.push(Some(print_at(x, y)));
            }
        }
        (gray, vec![300.0; W * H])
    }

    #[test]
    fn texture_recovers_the_slide_that_a_flat_wall_hides() {
        let (gray, depth) = wall(0.0, 0.0);
        let first = Features::extract(&gray, &depth, W, H, K);
        assert!(first.len() > 40, "{} features", first.len());
        let mut texture = TextureTracker::default();
        texture.accept(&first, Pose::identity());
        let mut dense = DenseTracker::default();
        let start = dense.estimate(&depth, W, H, K, None).unwrap();
        dense.accept(&depth, W, H, K, start);

        let (gray, depth) = wall(9.0, -5.0);
        let hint = texture.estimate(&Features::extract(&gray, &depth, W, H, K), Pose::identity()).expect("texture match");
        let blind = dense.estimate(&depth, W, H, K, None).unwrap();
        assert!(linalg::norm(blind.pose.trans) < 1.0, "shape alone cannot see the slide");
        let guided = dense.estimate_with_hint(&depth, W, H, K, None, Some(&hint)).unwrap();
        let miss = linalg::dist(guided.pose.trans, [-9.0, 5.0, 0.0]);
        assert!(miss < 0.4, "{:?}", guided.pose.trans);
    }

    #[test]
    fn plain_surfaces_give_no_hint() {
        let depth = vec![300.0; W * H];
        let features = Features::extract(&vec![Some(0.5); W * H], &depth, W, H, K);
        assert!(TextureTracker::default().estimate(&features, Pose::identity()).is_none());
        assert!(features.is_empty());
    }
}

//! Turntable plane recognition and the scan volume above it.
//!
//! With the scanner on a tripod, the empty turntable is seen first. Its plane,
//! center and radius then bound the region where the object can be, so that the
//! platform and the background never reach the reconstruction.

use volpe_geom::{fit, linalg::{self, V3}};

use crate::vmap::Intrinsics;

/// Height above the platform where the object starts, in millimetres.
const CLEARANCE: f64 = 2.5;
/// Tallest object kept, in millimetres.
const MAX_HEIGHT: f64 = 300.0;
/// Frames that must agree before the plane is trusted.
const STABLE_FRAMES: usize = 6;

/// A turntable platform in camera coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Platform {
    /// Unit normal pointing up, away from the platform.
    pub normal: V3,
    pub center: V3,
    pub radius: f64,
}

impl Platform {
    /// Largest flat surface in a depth map, or `None` when no plane dominates it.
    pub fn detect(depth: &[f32], width: usize, k: Intrinsics) -> Option<Platform> {
        if width == 0 {
            return None;
        }
        let valid = depth.iter().filter(|z| z.is_finite() && **z > 0.0).count();
        let step = valid.div_ceil(6_000).max(1);
        let points: Vec<V3> = depth.iter().enumerate().filter(|(_, z)| z.is_finite() && **z > 0.0).step_by(step).map(|(i, &z)| {
            let z = f64::from(z);
            [((i % width) as f64 - k.cx) / k.fx * z, ((i / width) as f64 - k.cy) / k.fy * z, z]
        }).collect();
        if points.len() < 150 {
            return None;
        }
        let mut seed = 0x9e37_79b9_7f4a_7c15u64;
        let mut pick = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            points[(seed % points.len() as u64) as usize]
        };
        let mut best = (0usize, [0.0; 3], [0.0; 3]);
        for _ in 0..300 {
            let (a, b, c) = (pick(), pick(), pick());
            let cross = linalg::cross(linalg::sub(b, a), linalg::sub(c, a));
            if linalg::norm(cross) < 50.0 {
                continue;
            }
            let normal = linalg::normalize(cross);
            let count = points.iter().filter(|&&p| linalg::dot(linalg::sub(p, a), normal).abs() < 1.5).count();
            if count > best.0 {
                best = (count, a, normal);
            }
        }
        if best.0 * 2 < points.len() {
            return None;
        }
        let near: Vec<V3> = points.iter().copied().filter(|&p| linalg::dot(linalg::sub(p, best.1), best.2).abs() < 2.0).collect();
        let plane = fit::plane(&near)?;
        let on: Vec<V3> = near.into_iter().filter(|&p| linalg::dot(linalg::sub(p, plane.point), plane.normal).abs() < 1.2).collect();
        // A pixel covers more surface the farther it looks: weigh samples by that area.
        let area = |p: V3| p[2].powi(3) / linalg::dot(p, plane.normal).abs().max(1e-6);
        let total: f64 = on.iter().map(|&p| area(p)).sum();
        let center = linalg::scale(on.iter().fold([0.0; 3], |s, &p| linalg::add(s, linalg::scale(p, area(p)))), 1.0 / total);
        let mut reach: Vec<f64> = on.iter().map(|&p| linalg::dist(p, center)).collect();
        reach.sort_unstable_by(f64::total_cmp);
        let radius = (reach.get(reach.len() * 97 / 100)? * 1.03).clamp(30.0, 300.0);
        // The camera looks down on the platform, so up is towards the camera.
        let normal = if linalg::dot(plane.normal, center) > 0.0 { linalg::scale(plane.normal, -1.0) } else { plane.normal };
        Some(Platform { normal, center, radius })
    }

    /// Whether a camera-space point belongs to an object standing on the platform.
    pub fn holds(&self, p: V3) -> bool {
        let d = linalg::sub(p, self.center);
        let height = linalg::dot(d, self.normal);
        (CLEARANCE..=MAX_HEIGHT).contains(&height)
            && linalg::norm(linalg::sub(d, linalg::scale(self.normal, height))) <= self.radius
    }

    /// Clears every depth sample outside the scan volume.
    pub fn mask(&self, depth: &mut [f32], width: usize, k: Intrinsics) {
        for (i, z) in depth.iter_mut().enumerate() {
            if *z > 0.0 {
                let d = f64::from(*z);
                let p = [((i % width) as f64 - k.cx) / k.fx * d, ((i / width) as f64 - k.cy) / k.fy * d, d];
                if !self.holds(p) {
                    *z = 0.0;
                }
            }
        }
    }
}

/// Waits until consecutive frames agree on the platform.
#[derive(Debug, Clone, Default)]
pub struct PlatformFinder {
    seen: Vec<Platform>,
}

impl PlatformFinder {
    /// Adds the detection of one frame; returns the averaged platform once stable.
    pub fn push(&mut self, found: Option<Platform>) -> Option<Platform> {
        let Some(new) = found else {
            self.seen.clear();
            return None;
        };
        let agrees = self.seen.last().is_none_or(|old| {
            linalg::dot(old.normal, new.normal) > 0.9997
                && linalg::dot(linalg::sub(new.center, old.center), old.normal).abs() < 1.0
                && linalg::dist(new.center, old.center) < 12.0
        });
        if !agrees {
            self.seen.clear();
        }
        self.seen.push(new);
        (self.seen.len() >= STABLE_FRAMES).then(|| {
            let inv = 1.0 / self.seen.len() as f64;
            let mean = |f: fn(&Platform) -> V3| linalg::scale(self.seen.iter().fold([0.0; 3], |s, p| linalg::add(s, f(p))), inv);
            Platform {
                normal: linalg::normalize(mean(|p| p.normal)),
                center: mean(|p| p.center),
                radius: self.seen.iter().map(|p| p.radius).sum::<f64>() * inv,
            }
        })
    }

    /// Share of the needed agreement reached so far.
    pub fn progress(&self) -> f32 {
        (self.seen.len() as f32 / STABLE_FRAMES as f32).min(1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const W: usize = 320;
    const H: usize = 180;
    const K: Intrinsics = Intrinsics { fx: 250.0, fy: 250.0, cx: 160.0, cy: 90.0 };

    /// Tilted platform of radius 90 mm, optionally with a ball standing on it.
    fn scene(ball: bool, noise: f64) -> Vec<f32> {
        let up = linalg::normalize([0.0, -0.8, -0.6]);
        let center = [0.0, 20.0, 330.0];
        let middle = linalg::add(center, linalg::scale(up, 25.0));
        (0..W * H).map(|i| {
            let ray = [((i % W) as f64 - K.cx) / K.fx, ((i / W) as f64 - K.cy) / K.fy, 1.0];
            let jitter = noise * (((i * 7919) % 101) as f64 / 50.0 - 1.0);
            let t = linalg::dot(center, up) / linalg::dot(ray, up);
            let hit = linalg::scale(ray, t);
            let mut z = if t > 0.0 && linalg::dist(hit, center) <= 90.0 { t } else { 0.0 };
            if ball {
                let (a, b) = (linalg::dot(ray, ray), linalg::dot(ray, middle));
                let disc = b * b - a * (linalg::dot(middle, middle) - 625.0);
                if disc > 0.0 {
                    z = (b - disc.sqrt()) / a;
                }
            }
            if z > 0.0 { (z + jitter) as f32 } else { 0.0 }
        }).collect()
    }

    #[test]
    fn learns_the_platform_and_keeps_only_the_object() {
        let mut finder = PlatformFinder::default();
        let mut platform = None;
        for _ in 0..STABLE_FRAMES {
            assert!(platform.is_none());
            platform = finder.push(Platform::detect(&scene(false, 0.2), W, K));
        }
        let platform = platform.expect("stable platform");
        assert_eq!(finder.progress(), 1.0);
        assert!(linalg::dot(platform.normal, linalg::normalize([0.0, -0.8, -0.6])) > 0.9999);
        assert!((platform.radius - 90.0).abs() < 8.0, "radius {}", platform.radius);

        let mut depth = scene(true, 0.2);
        let before = depth.iter().filter(|z| **z > 0.0).count();
        platform.mask(&mut depth, W, K);
        let empty = {
            let mut d = scene(false, 0.2);
            platform.mask(&mut d, W, K);
            d.iter().filter(|z| **z > 0.0).count()
        };
        let kept = depth.iter().filter(|z| **z > 0.0).count();
        assert_eq!(empty, 0);
        assert!(kept > 500 && kept < before / 2, "kept {kept} of {before}");
    }

    #[test]
    fn a_curved_scene_is_not_a_platform_and_resets_progress() {
        let bowl: Vec<f32> = (0..W * H).map(|i| {
            let (x, y) = ((i % W) as f32 - 160.0, (i / W) as f32 - 90.0);
            300.0 + (x * x + y * y) * 0.006
        }).collect();
        assert!(Platform::detect(&bowl, W, K).is_none());
        let mut finder = PlatformFinder::default();
        finder.push(Platform::detect(&scene(false, 0.0), W, K));
        assert!(finder.progress() > 0.0);
        finder.push(None);
        assert_eq!(finder.progress(), 0.0);
    }
}

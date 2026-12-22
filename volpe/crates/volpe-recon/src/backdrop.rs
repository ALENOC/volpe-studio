//! Tells the object in front of the scanner from what stands behind it.

use volpe_geom::{fit::plane, linalg, pose::Pose};

use crate::vmap::Intrinsics;

const BIN_MM: f32 = 10.0;
/// Empty depth that separates the object from the background.
const GAP_BINS: usize = 4;

/// Depth where the background starts: the first wide gap behind a near surface.
/// `None` when everything belongs together.
pub fn background_start(depth: &[f32]) -> Option<f32> {
    let mut bins = [0usize; 256];
    let mut total = 0;
    for &z in depth.iter().filter(|z| **z > 0.0) {
        bins[((z / BIN_MM) as usize).min(255)] += 1;
        total += 1;
    }
    if total < 200 {
        return None;
    }
    // A few stray samples neither make an object nor fill a gap.
    let (object, stray) = ((total / 20).max(1), total / 400);
    let (mut seen, mut empty) = (0, 0);
    for (i, &count) in bins.iter().enumerate() {
        if count > stray {
            if empty >= GAP_BINS && seen >= object {
                return Some((i - empty) as f32 * BIN_MM + BIN_MM);
            }
            if empty >= GAP_BINS {
                seen = 0;
            }
            seen += count;
            empty = 0;
        } else {
            empty += 1;
        }
    }
    None
}

/// Clears everything from the background on. Views that show no background
/// use the limit of the last one that did. Returns the limit found.
pub fn keep_foreground(depth: &mut [f32], known: Option<f32>) -> Option<f32> {
    let found = background_start(depth);
    if let Some(limit) = found.or(known.map(|l| l + 60.0)) {
        depth.iter_mut().filter(|z| **z >= limit).for_each(|z| *z = 0.0);
    }
    found
}

/// Clears samples that few neighbors confirm: streaks past the outline of an
/// object, thin slivers and lone specks. `share` is the part of a 7 by 7 window
/// that must lie at a similar depth.
pub fn clear_ragged_edges(depth: &mut [f32], width: usize, share: f32) {
    let height = if width == 0 { 0 } else { depth.len() / width };
    if width < 14 || height < 14 {
        return;
    }
    // Judge blocks of 2 by 2 samples: the same answer at a quarter of the cost.
    let (w, h) = (width / 2, height / 2);
    let small: Vec<f32> = (0..w * h).map(|i| {
        let at = i / w * 2 * width + i % w * 2;
        [depth[at], depth[at + 1], depth[at + width], depth[at + width + 1]].into_iter().fold(0.0, f32::max)
    }).collect();
    const REACH: usize = 3;
    let needed = ((2 * REACH + 1).pow(2) as f32 * share) as usize;
    for y in 0..h {
        for x in 0..w {
            let z = small[y * w + x];
            if z <= 0.0 {
                continue;
            }
            let near = 0.02 * z;
            let (x0, x1) = (x.saturating_sub(REACH), (x + REACH).min(w - 1));
            let rows = y.saturating_sub(REACH)..=(y + REACH).min(h - 1);
            let agree: usize = rows.map(|r| small[r * w + x0..=r * w + x1].iter().filter(|v| (**v - z).abs() < near).count()).sum();
            if agree < needed {
                let at = y * 2 * width + x * 2;
                for i in [at, at + 1, at + width, at + width + 1] {
                    depth[i] = 0.0;
                }
            }
        }
    }
}

/// Notices a background that stands still while the tracked object turns: the
/// scanner is on a stand and the background must not join the model.
#[derive(Debug, Default)]
pub struct StillBackground {
    reference: Option<(Vec<f32>, Pose)>,
    hits: usize,
}

impl StillBackground {
    /// Adds a tracked frame. True once the background is known to stand still.
    pub fn push(&mut self, depth: &[f32], width: usize, k: Intrinsics, pose: Pose) -> bool {
        let Some((before, start)) = &self.reference else {
            self.reference = Some((depth.to_vec(), pose));
            return false;
        };
        let motion = pose.compose(&start.inverse());
        let (turn, _) = motion.to_rodrigues_trans();
        if linalg::norm(turn) < 0.12 {
            return false;
        }
        // Fit the largest flat part of the background, then ask where it would be
        // had it moved with the object. A wall seen while the object turns like a
        // clock hand barely changes: such views neither confirm nor deny.
        let ray = |i: usize| [((i % width) as f64 - k.cx) / k.fx, ((i / width) as f64 - k.cy) / k.fy, 1.0];
        let limit = background_start(before);
        let wall = limit.and_then(|limit| {
            let mut points: Vec<_> = before.iter().enumerate().filter(|(_, z)| **z >= limit)
                .map(|(i, &z)| linalg::scale(ray(i), f64::from(z))).collect();
            let enough = depth.len() / 40;
            let mut wall = plane(&points)?;
            for reach in [40.0, 15.0, 8.0] {
                points.retain(|p| linalg::dot(wall.normal, linalg::sub(*p, wall.point)).abs() < reach);
                if points.len() < enough {
                    return None;
                }
                wall = plane(&points)?;
            }
            Some(wall)
        });
        if let Some(wall) = wall {
            let base = -linalg::dot(wall.normal, wall.point);
            let normal = motion.apply_vec(wall.normal);
            let offset = base - linalg::dot(normal, motion.trans);
            let (mut compared, mut still) = (0usize, 0usize);
            for (i, (&old, &new)) in before.iter().zip(depth).enumerate() {
                let z = f64::from(old);
                if limit.is_none_or(|l| old < l) || new <= 0.0 || (linalg::dot(wall.normal, linalg::scale(ray(i), z)) + base).abs() > 8.0 {
                    continue;
                }
                let moved = -offset / linalg::dot(normal, ray(i));
                if (moved - z).abs() < 12.0 {
                    continue;
                }
                compared += 1;
                still += usize::from((new - old).abs() < 5.0);
            }
            if compared * 60 >= depth.len() {
                self.hits = if still * 10 >= compared * 7 { self.hits + 1 } else { 0 };
            } else if linalg::norm(turn) < 0.6 {
                return false;
            }
        }
        self.reference = Some((depth.to_vec(), pose));
        self.hits >= 2
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const W: usize = 160;
    const K: Intrinsics = Intrinsics { fx: 330.0, fy: 330.0, cx: 80.0, cy: 45.0 };

    /// A box seen in front of a tilted wall.
    fn scene(object: f32, wall: impl Fn(usize) -> f32) -> Vec<f32> {
        (0..W * 90).map(|i| if (60..120).contains(&(i % W)) { object + (i / W) as f32 * 0.5 } else { wall(i % W) }).collect()
    }

    fn turned(angle: f64) -> Pose {
        let r = Pose::from_rodrigues_trans([0.0, angle, 0.0], [0.0; 3]);
        let c = [0.0, 0.0, 300.0];
        Pose { rot: r.rot, trans: linalg::sub(c, r.apply(c)) }
    }

    #[test]
    fn only_a_separate_background_is_cut() {
        let mut view = scene(280.0, |x| 540.0 + x as f32 * 0.3);
        let limit = background_start(&view).unwrap();
        assert!((325.0..540.0).contains(&limit), "{limit}");
        assert_eq!(keep_foreground(&mut view, None), Some(limit));
        assert!(view.iter().all(|&z| z < 330.0) && view.iter().any(|&z| z > 0.0));
        // A table that runs from the object to the back is one surface.
        let table: Vec<f32> = (0..W * 90).map(|i| 250.0 + (i / W) as f32 * 3.0).collect();
        assert!(background_start(&table).is_none());
        // Stray samples in front do not hide the object.
        let mut noisy = scene(300.0, |_| 0.0);
        noisy[..20].fill(210.0);
        assert!(background_start(&noisy).is_none());
    }

    #[test]
    fn streaks_past_the_outline_go_and_the_object_stays() {
        let mut view = vec![0.0f32; W * 90];
        for y in 20..70 {
            view[y * W + 50..y * W + 110].fill(300.0);
        }
        for y in (22..70).step_by(8) {
            view[y * W + 110..y * W + 130].fill(300.0);
        }
        clear_ragged_edges(&mut view, W, 0.6);
        assert!((25..65).all(|y| view[y * W + 56..y * W + 104].iter().all(|&z| z == 300.0)));
        assert!((0..90).all(|y| view[y * W + 114..(y + 1) * W].iter().all(|&z| z == 0.0)));
    }

    #[test]
    fn a_fixed_wall_is_told_from_a_moving_scanner() {
        let mut fixed = StillBackground::default();
        let found = (0..5).map(|i| fixed.push(&scene(280.0, |_| 550.0), W, K, turned(0.15 * i as f64))).collect::<Vec<_>>();
        assert_eq!(found, [false, false, true, true, true]);
        // The scanner turns around the object: the wall changes with it.
        let mut moving = StillBackground::default();
        for i in 0..5 {
            let angle = 0.15 * i as f64;
            let wall = |x: usize| {
                let ray = (x as f64 - K.cx) / K.fx;
                let pose = turned(angle);
                let n = [pose.rot[0][2], pose.rot[1][2], pose.rot[2][2]];
                ((550.0 + linalg::dot(n, pose.trans)) / (n[0] * ray + n[2])) as f32
            };
            assert!(!moving.push(&scene(280.0, wall), W, K, turned(angle)));
        }
    }
}

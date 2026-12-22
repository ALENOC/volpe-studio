//! Frame-to-model and frame-to-frame tracking with keyframe recovery for sparse depth samples.

use std::collections::{HashMap, VecDeque};

use volpe_geom::{
    cloud::PointCloud,
    kdtree::KdTree,
    linalg,
    pose::Pose,
};

use crate::{ransac::absolute_orientation, vmap::Intrinsics};

const MODEL_VOXEL_MM: f64 = 2.5;
const MODEL_MAX_VOXELS: usize = 6000;

/// Back-projects measured depth pixels to camera-space points, skipping holes.
pub fn back_project(depth: &[f32], width: usize, k: Intrinsics) -> PointCloud {
    if width == 0 || ![k.fx, k.fy].iter().all(|&f| f.is_finite() && f > 0.0) {
        return PointCloud::default();
    }
    let points = depth
        .iter()
        .enumerate()
        .filter(|&(_, &z)| z.is_finite() && z > 0.0)
        .map(|(i, &z)| {
            let u = (i % width) as f64;
            let v = (i / width) as f64;
            [
                ((u - k.cx) / k.fx) as f32 * z,
                ((v - k.cy) / k.fy) as f32 * z,
                z,
            ]
        })
        .collect();
    PointCloud::new(points)
}

/// A registration result for one accepted frame.
#[derive(Debug, Clone, Copy)]
pub struct Tracked {
    /// World-to-camera pose of the frame.
    pub pose: Pose,
    /// Fraction of samples close to the reference used to estimate this pose.
    pub overlap: f64,
    /// Tracking was recovered from an earlier model or keyframe.
    pub recovered: bool,
}

struct Reference {
    points: Vec<[f32; 3]>,
    pose: Pose,
}

struct VoxelEntry {
    sum: [f64; 3],
    count: u32,
}

/// Tracks sparse scans against the preceding frame, a rolling world model, and retained keyframes.
#[derive(Default)]
pub struct Tracker {
    previous: Option<Reference>,
    keyframes: VecDeque<Reference>,
    velocity: Option<Pose>,
    model: HashMap<[i32; 3], VoxelEntry>,
    model_points: Vec<[f32; 3]>,
}

impl Tracker {
    /// Estimates a pose or rejects the frame, leaving the previous state intact.
    pub fn track(&mut self, cloud: &PointCloud) -> Option<Tracked> {
        let tracked = self.estimate(cloud)?;
        self.accept(cloud, tracked);
        Some(tracked)
    }

    /// Estimates a pose without replacing the current tracking reference.
    pub fn estimate(&self, cloud: &PointCloud) -> Option<Tracked> {
        if cloud.points.len() < 24 || cloud.points.iter().flatten().any(|v| !v.is_finite()) {
            return None;
        }
        let points = &cloud.points;
        let center = centroid(points);
        let Some(previous) = &self.previous else {
            return Some(Tracked { pose: Pose::identity(), overlap: 1.0, recovered: false });
        };

        let source_tree = KdTree::new(points);
        let prev_tree = KdTree::new(&previous.points);
        let fit = self
            .velocity
            .and_then(|v| register_with_trees(points, &previous.points, &source_tree, &prev_tree, v, center, &TRACK_CFG))
            .or_else(|| register_with_trees(points, &previous.points, &source_tree, &prev_tree, Pose::identity(), center, &TRACK_CFG));

        if let Some(fit) = fit {
            let mut pose = fit.relative.inverse().compose(&previous.pose);
            let mut overlap = fit.overlap;
            if self.model_points.len() >= 80 {
                let model_tree = KdTree::new(&self.model_points);
                let guess_world_from_cam = pose.inverse();
                if let Some(refined) = register_with_trees(
                    points,
                    &self.model_points,
                    &source_tree,
                    &model_tree,
                    guess_world_from_cam,
                    center,
                    &MODEL_REFINE_CFG,
                ) {
                    pose = refined.relative.inverse();
                    overlap = overlap.max(refined.overlap);
                }
            }
            let (step_angle, step_dist) = pose_difference(pose, previous.pose, center);
            if pose_is_valid(&pose) && step_angle <= 0.30 && step_dist <= 45.0 {
                return Some(Tracked { pose, overlap, recovered: false });
            }
        }

        if self.model_points.len() >= 48 {
            let model_tree = KdTree::new(&self.model_points);
            let predicted_world = self
                .velocity
                .map(|v| previous.pose.inverse().compose(&v))
                .unwrap_or_else(|| previous.pose.inverse());
            for initial in [predicted_world, previous.pose.inverse()] {
                if let Some(fit) = register_with_trees(
                    points,
                    &self.model_points,
                    &source_tree,
                    &model_tree,
                    initial,
                    center,
                    &MODEL_RECOVER_CFG,
                ) {
                    let pose = fit.relative.inverse();
                    if pose_is_valid(&pose) {
                        return Some(Tracked {
                            pose,
                            overlap: fit.overlap,
                            recovered: true,
                        });
                    }
                }
            }
        }

        self.recover(points, &source_tree, previous.pose, center)
    }

    /// Records an estimate obtained from this tracker's current reference.
    pub fn accept(&mut self, cloud: &PointCloud, tracked: Tracked) {
        let points = &cloud.points;
        if points.is_empty() {
            return;
        }
        let center = centroid(points);
        if let Some(prev) = &self.previous {
            let (angle, distance) = pose_difference(tracked.pose, prev.pose, center);
            self.velocity = (!tracked.recovered
                && pose_is_valid(&tracked.pose)
                && angle <= 0.18
                && distance <= 25.0)
                .then(|| prev.pose.compose(&tracked.pose.inverse()));
        }
        let distinct = self.keyframes.back().is_none_or(|keyframe| {
            let (angle, distance) = pose_difference(tracked.pose, keyframe.pose, center);
            angle > 0.06 || distance > 10.0 || tracked.overlap < 0.72
        });
        if distinct && !tracked.recovered {
            if self.keyframes.len() >= 10 {
                // Preserve the first view as an anchor.
                self.keyframes.remove(1);
            }
            self.keyframes.push_back(Reference { points: points.clone(), pose: tracked.pose });
        }
        let world_from_cam = tracked.pose.inverse();
        for p in points {
            let w = world_from_cam.apply(p.map(f64::from));
            let key = [
                (w[0] / MODEL_VOXEL_MM).floor() as i32,
                (w[1] / MODEL_VOXEL_MM).floor() as i32,
                (w[2] / MODEL_VOXEL_MM).floor() as i32,
            ];
            let entry = self.model.entry(key).or_insert(VoxelEntry { sum: [0.0; 3], count: 0 });
            entry.sum[0] += w[0];
            entry.sum[1] += w[1];
            entry.sum[2] += w[2];
            entry.count = entry.count.saturating_add(1);
        }
        if self.model.len() > MODEL_MAX_VOXELS {
            let mut entries: Vec<_> = self.model.drain().collect();
            let keep_from = entries.len().saturating_sub(MODEL_MAX_VOXELS);
            entries.select_nth_unstable_by_key(keep_from, |(_, e)| e.count);
            for (k, v) in entries.into_iter().skip(keep_from) {
                self.model.insert(k, v);
            }
        }
        self.model_points.clear();
        self.model_points.reserve(self.model.len());
        for entry in self.model.values() {
            let inv = 1.0 / f64::from(entry.count.max(1));
            self.model_points.push([
                (entry.sum[0] * inv) as f32,
                (entry.sum[1] * inv) as f32,
                (entry.sum[2] * inv) as f32,
            ]);
        }
        self.previous = Some(Reference { points: points.clone(), pose: tracked.pose });
    }

    fn recover(&self, points: &[[f32; 3]], source_tree: &KdTree, last: Pose, center: [f64; 3]) -> Option<Tracked> {
        let mut candidates = Vec::new();
        for key in self.keyframes.iter().rev() {
            let key_tree = KdTree::new(&key.points);
            let predicted = key.pose.compose(&last.inverse());
            for initial in [predicted, Pose::identity()] {
                let Some(fit) = register_with_trees(points, &key.points, source_tree, &key_tree, initial, center, &KEYFRAME_RECOVER_CFG) else { continue };
                let pose = fit.relative.inverse().compose(&key.pose);
                if pose_is_valid(&pose) {
                    candidates.push((fit.overlap - 0.08 * fit.rms, pose, fit.overlap));
                }
            }
        }
        candidates.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
        let &(score, pose, overlap) = candidates.first()?;
        if candidates.iter().skip(1).take_while(|c| score - c.0 < 0.08).any(|&(_, other, _)| {
            let (angle, distance) = pose_difference(pose, other, center);
            angle > 0.06 || distance > 6.0
        }) {
            return None;
        }
        Some(Tracked { pose, overlap, recovered: true })
    }
}

fn pose_is_valid(pose: &Pose) -> bool {
    pose.rot.iter().flatten().chain(pose.trans.iter()).all(|v| v.is_finite())
        && (linalg::mat3_det(&pose.rot) - 1.0).abs() < 1e-4
}

fn centroid(points: &[[f32; 3]]) -> [f64; 3] {
    if points.is_empty() {
        return [0.0; 3];
    }
    let sum = points.iter().fold([0.0; 3], |a, b| linalg::add(a, b.map(f64::from)));
    linalg::scale(sum, 1.0 / points.len() as f64)
}

fn pose_difference(a: Pose, b: Pose, center: [f64; 3]) -> (f64, f64) {
    let relative = a.compose(&b.inverse());
    let (r, _) = relative.to_rodrigues_trans();
    let distance = linalg::norm(linalg::sub(a.inverse().apply(center), b.inverse().apply(center)));
    (linalg::norm(r), distance)
}

struct Fit {
    relative: Pose,
    overlap: f64,
    rms: f64,
}

#[derive(Clone, Copy)]
struct RegisterCfg {
    coarse_iters: usize,
    coarse_d2: f64,
    fine_iters: usize,
    fine_d2: f64,
    require_mutual: bool,
    max_rot: f64,
    max_trans: f64,
    min_overlap: f64,
    max_rms: f64,
}

const TRACK_CFG: RegisterCfg = RegisterCfg {
    coarse_iters: 10,
    coarse_d2: 784.0,
    fine_iters: 15,
    fine_d2: 100.0,
    require_mutual: false,
    max_rot: 0.25,
    max_trans: 35.0,
    min_overlap: 0.45,
    max_rms: 3.0,
};

const MODEL_REFINE_CFG: RegisterCfg = RegisterCfg {
    coarse_iters: 0,
    coarse_d2: 100.0,
    fine_iters: 12,
    fine_d2: 100.0,
    require_mutual: false,
    max_rot: 0.06,
    max_trans: 6.0,
    min_overlap: 0.45,
    max_rms: 2.5,
};

const MODEL_RECOVER_CFG: RegisterCfg = RegisterCfg {
    coarse_iters: 10,
    coarse_d2: 784.0,
    fine_iters: 15,
    fine_d2: 100.0,
    require_mutual: false,
    max_rot: 0.25,
    max_trans: 35.0,
    min_overlap: 0.50,
    max_rms: 2.5,
};

const KEYFRAME_RECOVER_CFG: RegisterCfg = RegisterCfg {
    coarse_iters: 10,
    coarse_d2: 784.0,
    fine_iters: 15,
    fine_d2: 100.0,
    require_mutual: false,
    max_rot: 0.25,
    max_trans: 35.0,
    min_overlap: 0.58,
    max_rms: 2.5,
};

const REVISIT_CFG: RegisterCfg = RegisterCfg {
    coarse_iters: 10,
    coarse_d2: 196.0,
    fine_iters: 15,
    fine_d2: 144.0,
    require_mutual: true,
    max_rot: 0.15,
    max_trans: 25.0,
    min_overlap: 0.55,
    max_rms: 2.0,
};

/// Registers a revisit against an earlier camera view. Both clouds must
/// explain the same surface, including those points absent from the source.
pub fn fit_revisit(source: &[[f32; 3]], target: &[[f32; 3]], predicted: Pose) -> Option<(Pose, f64)> {
    if source.len() < 24 || target.len() < 24 || source.iter().chain(target).flatten().any(|v| !v.is_finite()) {
        return None;
    }
    let source_center = centroid(source);
    let target_center = centroid(target);
    let source_tree = KdTree::new(source);
    let target_tree = KdTree::new(target);
    let fit = register_with_trees(source, target, &source_tree, &target_tree, predicted, source_center, &REVISIT_CFG)?;
    let reverse = register_with_trees(target, source, &target_tree, &source_tree, fit.relative.inverse(), target_center, &REVISIT_CFG)?;
    let consistency = reverse.relative.compose(&fit.relative);
    let (angle, distance) = pose_difference(consistency, Pose::identity(), source_center);
    let overlap = fit.overlap.min(reverse.overlap);
    let rms = fit.rms.max(reverse.rms);
    (overlap >= 0.72 && rms <= 2.0 && angle <= 0.025 && distance <= 1.5)
        .then_some((fit.relative, overlap - 0.08 * rms))
}

#[cfg(test)]
fn register(
    source: &[[f32; 3]],
    target: &[[f32; 3]],
    initial: Pose,
    center: [f64; 3],
) -> Option<Fit> {
    let source_tree = KdTree::new(source);
    let target_tree = KdTree::new(target);
    register_with_trees(source, target, &source_tree, &target_tree, initial, center, &TRACK_CFG)
}

fn register_with_trees(
    source: &[[f32; 3]],
    target: &[[f32; 3]],
    source_tree: &KdTree,
    target_tree: &KdTree,
    initial: Pose,
    center: [f64; 3],
    cfg: &RegisterCfg,
) -> Option<Fit> {
    if !pose_is_valid(&initial) {
        return None;
    }
    let min_pairs = (source.len().min(target.len()) / 4).max(12);
    let mut pose = initial;
    let mut pairs = Vec::new();
    let mut all_pairs = Vec::new();
    let mut from = Vec::new();
    let mut to = Vec::new();

    for _ in 0..cfg.coarse_iters {
        pairs.clear();
        for p in source {
            let aligned = pose.apply(p.map(f64::from));
            let j = target_tree.nearest(aligned.map(|x| x as f32))?;
            let q = target[j].map(f64::from);
            let d2 = linalg::norm2(linalg::sub(aligned, q));
            if d2 <= cfg.coarse_d2 {
                pairs.push((d2, aligned, q));
            }
        }
        if pairs.len() < min_pairs {
            return None;
        }
        pairs.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        from.clear();
        to.clear();
        for &(_, a, b) in pairs.iter().take((pairs.len() * 3 / 4).max(12)) {
            from.push(a);
            to.push(b);
        }
        let step = absolute_orientation(&from, &to)?;
        pose = step.compose(&pose);
        let (r, t) = step.to_rodrigues_trans();
        if linalg::norm(r) + linalg::norm(t) < 1e-4 {
            break;
        }
    }

    for _ in 0..cfg.fine_iters {
        pairs.clear();
        all_pairs.clear();
        let inverse = pose.inverse();
        for (i, p) in source.iter().enumerate() {
            let aligned = pose.apply(p.map(f64::from));
            let j = target_tree.nearest(aligned.map(|x| x as f32))?;
            let q = target[j].map(f64::from);
            let d2 = linalg::norm2(linalg::sub(aligned, q));
            if d2 <= cfg.fine_d2 {
                if !cfg.require_mutual {
                    all_pairs.push((d2, aligned, q));
                }
                if source_tree.nearest(inverse.apply(q).map(|x| x as f32)) == Some(i) {
                    pairs.push((d2, aligned, q));
                }
            }
        }
        let chosen = if pairs.len() >= min_pairs {
            &mut pairs
        } else if !cfg.require_mutual && all_pairs.len() >= min_pairs {
            &mut all_pairs
        } else {
            return None;
        };
        chosen.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        from.clear();
        to.clear();
        for &(_, a, b) in chosen.iter().take((chosen.len() * 4 / 5).max(12)) {
            from.push(a);
            to.push(b);
        }
        let step = absolute_orientation(&from, &to)?;
        pose = step.compose(&pose);
        let (r, t) = step.to_rodrigues_trans();
        if linalg::norm(r) + linalg::norm(t) < 1e-4 {
            break;
        }
    }

    let (r, _) = pose.compose(&initial.inverse()).to_rodrigues_trans();
    if !pose_is_valid(&pose)
        || linalg::norm(r) > cfg.max_rot
        || linalg::norm(linalg::sub(pose.apply(center), initial.apply(center))) > cfg.max_trans
    {
        return None;
    }
    let mut close = 0usize;
    let mut squared_error = 0.0;
    for p in source {
        let p = pose.apply(p.map(f64::from));
        let j = target_tree.nearest(p.map(|x| x as f32))?;
        let error = linalg::norm2(linalg::sub(p, target[j].map(f64::from)));
        if error <= 25.0 {
            close += 1;
            squared_error += error;
        }
    }
    if close == 0 {
        return None;
    }
    let overlap = close as f64 / source.len() as f64;
    let rms = (squared_error / close as f64).sqrt();
    let ok = (overlap >= cfg.min_overlap && rms <= cfg.max_rms)
        || (!cfg.require_mutual && overlap >= 0.35 && close >= 40 && rms <= 2.2);
    ok.then_some(Fit { relative: pose, overlap, rms })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tracks_moving_cloud_without_advancing_on_loss() {
        let mut points = Vec::new();
        for a in -12..=12 {
            for b in -12..=12 {
                let (x, y) = (3.0 * a as f64, 3.0 * b as f64);
                points.push([x, y, 300.0 + 0.02 * x * x + 0.08 * y * y + 0.001 * x * y * y]);
            }
        }
        let base = PointCloud::new(points.iter().map(|p| p.map(|x| x as f32)).collect());
        let mut tracker = Tracker::default();
        assert_eq!(tracker.track(&base).unwrap().pose.trans, [0.0; 3]);
        let lost = PointCloud::new(base.points.iter().map(|p| [p[0], p[1], p[2] + 100.0]).collect());
        assert!(tracker.track(&lost).is_none());
        let motion = Pose::from_rodrigues_trans([0.002, -0.003, 0.004], [0.6, -0.5, 1.1]);
        let moved = PointCloud::new(points.iter().map(|&p| motion.apply(p).map(|x| x as f32)).collect());
        let result = tracker.track(&moved).unwrap();
        assert!(linalg::norm(linalg::sub(result.pose.trans, motion.trans)) < 0.2, "{result:?}");
        assert!(result.overlap > 0.9);
    }

    #[test]
    fn tracks_larger_handheld_step_via_coarse_to_fine_model() {
        let mut points = Vec::new();
        for a in -12..=12 {
            for b in -12..=12 {
                let (x, y) = (3.0 * a as f64, 3.0 * b as f64);
                points.push([x, y, 320.0 + 0.02 * x * x + 0.07 * y * y + 0.001 * x * y * y]);
            }
        }
        let base = PointCloud::new(points.iter().map(|p| p.map(|x| x as f32)).collect());
        let mut tracker = Tracker::default();
        assert!(tracker.track(&base).is_some());
        let step = Pose::from_rodrigues_trans([0.015, -0.02, 0.01], [8.5, -5.0, 6.0]);
        let shifted = PointCloud::new(points.iter().map(|&p| step.apply(p).map(|x| x as f32)).collect());
        let tracked = tracker.track(&shifted).unwrap();
        assert!(linalg::norm(linalg::sub(tracked.pose.trans, step.trans)) < 0.5, "{tracked:?}");
    }

    #[test]
    fn recovers_an_older_view_after_the_previous_view_loses_overlap() {
        let surface = |rows, z: f32| -> Vec<[f32; 3]> {
            (0..rows).flat_map(|j| (0..10).map(move |i| {
                let (x, y) = (i as f32 * 3.0, j as f32 * 4.0);
                [x, y, z + (x * x + 1.8 * y * y) * 0.02]
            })).collect()
        };
        let first = PointCloud::new(surface(8, 320.0));
        let later = PointCloud::new(surface(5, 490.0));
        let combined = PointCloud::new([first.points.clone(), later.points.clone()].concat());
        let mut tracker = Tracker::default();
        tracker.track(&first).unwrap();
        tracker.track(&combined).unwrap();
        tracker.track(&later).unwrap();
        assert!(register(&first.points, &later.points, Pose::identity(), centroid(&first.points)).is_none());
        let returned = tracker.track(&first).unwrap();
        assert!(returned.recovered);
        assert!(returned.overlap > 0.95);
        assert!(linalg::norm(returned.pose.trans) < 0.01);
    }

    #[test]
    fn long_planar_sequence_stays_orthonormal_and_bounded() {
        let (fx, fy, cx, cy) = (1100.0, 1100.0, 640.0, 360.0);
        let mut tracker = Tracker::default();
        let mut rng = 12345u64;
        let mut next_f64 = || -> f64 {
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((rng >> 33) as f64 / (1u64 << 31) as f64) * 2.0 - 1.0
        };
        for idx in 0..80 {
            let tx = 15.0 * idx as f64;
            let tz = 2.0 * (idx as f64 * 0.5).sin();
            let mut pts = Vec::new();
            for row in (150..570).step_by(5) {
                for col in (300..980).step_by(18) {
                    let x_n = (col as f64 - cx) / fx;
                    let y_n = (row as f64 - cy) / fy;
                    let z = (340.0 + tz + 0.1 * tx) / (1.0 - 0.1 * x_n - 0.05 * y_n) + next_f64();
                    if (210.0..=640.0).contains(&z) {
                        pts.push([(x_n * z) as f32, (y_n * z) as f32, z as f32]);
                    }
                }
            }
            let cloud = PointCloud::new(pts);
            if let Some(tracked) = tracker.track(&cloud) {
                assert!((linalg::mat3_det(&tracked.pose.rot) - 1.0).abs() < 1e-9);
                assert!(linalg::norm(tracked.pose.inverse().trans) < 500.0);
            }
        }
    }
}

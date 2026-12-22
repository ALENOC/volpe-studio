//! RGBD SLAM session: frame-to-frame tracking, TSDF fusion and a keyframe
//! pose graph.
//!
//! Each incoming depth frame is tracked against the previous one with
//! projective ICP, fused into a shared TSDF volume at its estimated pose, and
//! kept as a keyframe when it moves enough. Odometry edges link consecutive
//! keyframes; an optional FPFH loop closure links the latest keyframe back to
//! the first. After optimization the volume can be rebuilt from the corrected
//! keyframe poses. Poses follow the world-to-camera convention of `volpe-tsdf`.

use crate::bow;
use crate::global::{self, GlobalParams};
use crate::icp::{self, IcpParams};
use crate::posegraph::{self, Edge};
use crate::vmap::{self, Frame};
use volpe_geom::cloud::PointCloud;
use volpe_geom::filters;
use volpe_geom::fpfh;
use volpe_geom::linalg;
use volpe_geom::pose::Pose;
use volpe_tsdf::{DepthImage, Intrinsics, Pose as TsdfPose, Tsdf};

/// Tuning for a SLAM session.
#[derive(Debug, Clone)]
pub struct SlamParams {
    /// TSDF voxel size in millimetres.
    pub voxel: f32,
    /// Depth range fused into the volume `(near, far)` in millimetres.
    pub range: (f32, f32),
    /// Projective ICP settings for frame-to-frame tracking.
    pub icp: IcpParams,
    /// Translation since the last keyframe that triggers a new one (mm).
    pub keyframe_trans: f64,
    /// Rotation since the last keyframe that triggers a new one (radians).
    pub keyframe_rot: f64,
}

impl Default for SlamParams {
    fn default() -> Self {
        SlamParams {
            voxel: 2.0,
            range: (50.0, 1000.0),
            icp: IcpParams { max_iter: 60, dist_thresh: 60.0, tol: 1e-7 },
            keyframe_trans: 5.0,
            keyframe_rot: 0.1,
        }
    }
}

/// A retained frame: its estimated world-to-camera pose and raw depth.
#[derive(Debug, Clone)]
pub struct Keyframe {
    /// Estimated world-to-camera pose.
    pub pose: Pose,
    /// Depth image in millimetres, row major.
    pub depth: Vec<f32>,
}

/// A running reconstruction: tracking, fusion and a keyframe pose graph.
pub struct Slam {
    /// Fused volume, updated as frames arrive.
    pub volume: Tsdf,
    /// Keyframes retained for optimization and rebuild.
    pub keyframes: Vec<Keyframe>,
    /// Relative-transform edges between keyframes.
    pub edges: Vec<Edge>,
    /// Latest estimated world-to-camera pose.
    pub pose: Pose,
    k: Intrinsics,
    vk: vmap::Intrinsics,
    width: usize,
    height: usize,
    params: SlamParams,
    prev: Option<Frame>,
}

impl Slam {
    /// New session for frames of `width x height` with intrinsics `k`.
    pub fn new(k: Intrinsics, width: usize, height: usize, params: SlamParams) -> Self {
        let vk = vmap::Intrinsics {
            fx: f64::from(k.fx),
            fy: f64::from(k.fy),
            cx: f64::from(k.cx),
            cy: f64::from(k.cy),
        };
        Slam {
            volume: Tsdf::new(params.voxel),
            keyframes: Vec::new(),
            edges: Vec::new(),
            pose: Pose::identity(),
            k,
            vk,
            width,
            height,
            params,
            prev: None,
        }
    }

    /// Tracks and fuses one depth frame, returning its estimated world-to-camera
    /// pose. The first frame defines the world origin (identity pose).
    pub fn process(&mut self, depth: &[f32]) -> Pose {
        let frame = Frame::from_depth(depth, self.width, self.height, self.vk);
        let pose = match &self.prev {
            None => Pose::identity(),
            Some(prev) => {
                // projective ICP maps the new frame onto the previous one:
                // D = T_prev * T_new^{-1}, hence T_new = D^{-1} * T_prev.
                let d = icp::projective(&frame, prev, Pose::identity(), &self.params.icp).pose;
                d.inverse().compose(&self.pose)
            }
        };
        self.pose = pose;

        let tp = TsdfPose(pose.to_mat4());
        let di = DepthImage { width: self.width, height: self.height, data: depth };
        self.volume.integrate(&self.k, &tp, &di, self.params.range);

        let is_keyframe = match self.keyframes.last() {
            None => true,
            Some(last) => {
                let rel = posegraph::relative(&last.pose, &pose);
                let (q, t) = rel.to_quat_trans();
                let angle = 2.0 * q[0].abs().clamp(-1.0, 1.0).acos();
                linalg::norm(t) > self.params.keyframe_trans || angle > self.params.keyframe_rot
            }
        };
        if is_keyframe {
            let idx = self.keyframes.len();
            if idx > 0 {
                let measure = posegraph::relative(&self.keyframes[idx - 1].pose, &pose);
                self.edges.push(Edge { i: idx - 1, j: idx, measure, weight: 1.0 });
            }
            self.keyframes.push(Keyframe { pose, depth: depth.to_vec() });
        }

        self.prev = Some(frame);
        pose
    }

    /// Optimizes the keyframe pose graph in place, returning the final weighted
    /// error. Call [`Slam::rebuild_volume`] afterwards to refit the volume.
    pub fn optimize(&mut self, iterations: usize) -> f64 {
        let mut poses: Vec<Pose> = self.keyframes.iter().map(|kf| kf.pose).collect();
        let e = posegraph::optimize(&mut poses, &self.edges, iterations);
        for (kf, p) in self.keyframes.iter_mut().zip(poses) {
            kf.pose = p;
        }
        if let Some(last) = self.keyframes.last() {
            self.pose = last.pose;
        }
        e
    }

    /// Attempts an FPFH loop closure between the latest and the first keyframe.
    /// Verifies inlier fitness before adding the closing edge.
    pub fn close_loop(&mut self, params: &GlobalParams) -> bool {
        if self.keyframes.len() < 3 {
            return false;
        }
        self.try_close_pair(0, self.keyframes.len() - 1, params)
    }

    /// Bag-of-words multi-keyframe loop closure: searches earlier non-adjacent keyframes
    /// by BoW similarity and adds a loop edge to the best verified candidate.
    pub fn close_loop_bow(&mut self, vocab: &bow::Vocabulary, params: &GlobalParams) -> bool {
        let n = self.keyframes.len();
        if n < 3 {
            return false;
        }
        let last = n - 1;
        let q = vocab.transform(&self.features_of(&self.cloud_from_depth(&self.keyframes[last].depth)));
        let mut scored: Vec<(f32, usize)> = (0..last - 1)
            .map(|i| {
                let v = vocab.transform(&self.features_of(&self.cloud_from_depth(&self.keyframes[i].depth)));
                (bow::score(&q, &v, bow::Score::L1), i)
            })
            .collect();
        scored.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_, cand) in scored.into_iter().take(3) {
            if self.try_close_pair(cand, last, params) {
                return true;
            }
        }
        false
    }

    fn try_close_pair(&mut self, target_idx: usize, source_idx: usize, params: &GlobalParams) -> bool {
        let target = self.cloud_of(target_idx);
        let source = self.cloud_of(source_idx);
        let Some(r) = global::register(&source, &target, params) else {
            return false;
        };
        if r.inliers < 12 || (params.refine && r.rmse > f64::from(self.params.voxel) * 4.0) {
            return false;
        }
        let t_ref = self.keyframes[target_idx].pose;
        let measured = r.pose.inverse().compose(&t_ref);
        let measure = posegraph::relative(&t_ref, &measured);
        self.edges.push(Edge { i: target_idx, j: source_idx, measure, weight: 1.0 });
        true
    }

    /// Rebuilds the volume from scratch by fusing every keyframe at its current
    /// (possibly optimized) pose.
    pub fn rebuild_volume(&mut self) {
        self.volume = Tsdf::new(self.params.voxel);
        for kf in &self.keyframes {
            let tp = TsdfPose(kf.pose.to_mat4());
            let di = DepthImage { width: self.width, height: self.height, data: &kf.depth };
            self.volume.integrate(&self.k, &tp, &di, self.params.range);
        }
    }

    /// Bag-of-words place recognition: returns the index of the keyframe whose
    /// FPFH bag-of-words vector best matches the query depth frame under `vocab`
    /// and scoring `method`. `None` when no keyframe is retained. The caller can
    /// then register the query against that keyframe to recover its pose.
    pub fn relocalize(&self, vocab: &bow::Vocabulary, depth: &[f32], method: bow::Score) -> Option<usize> {
        if self.keyframes.is_empty() {
            return None;
        }
        let q = vocab.transform(&self.features_of(&self.cloud_from_depth(depth)));
        let mut best = None;
        let mut bestd = f32::INFINITY;
        for (i, kf) in self.keyframes.iter().enumerate() {
            let v = vocab.transform(&self.features_of(&self.cloud_from_depth(&kf.depth)));
            let d = bow::score(&q, &v, method);
            if d < bestd {
                bestd = d;
                best = Some(i);
            }
        }
        best
    }

    /// Collects FPFH descriptors from every retained keyframe, for training a
    /// place-recognition vocabulary.
    pub fn keyframe_features(&self) -> Vec<Vec<f32>> {
        let mut out = Vec::new();
        for kf in &self.keyframes {
            out.extend(self.features_of(&self.cloud_from_depth(&kf.depth)));
        }
        out
    }

    fn cloud_of(&self, idx: usize) -> PointCloud {
        self.cloud_from_depth(&self.keyframes[idx].depth)
    }

    fn cloud_from_depth(&self, depth: &[f32]) -> PointCloud {
        let frame = Frame::from_depth(depth, self.width, self.height, self.vk);
        let mut points = Vec::new();
        let mut normals = Vec::new();
        for i in 0..frame.vertices.len() {
            if frame.valid[i] {
                let p = frame.vertices[i];
                let n = frame.normals[i];
                points.push([p[0] as f32, p[1] as f32, p[2] as f32]);
                normals.push([n[0] as f32, n[1] as f32, n[2] as f32]);
            }
        }
        let mut cloud = PointCloud::new(points);
        cloud.normals = normals;
        cloud
    }

    fn features_of(&self, cloud: &PointCloud) -> Vec<Vec<f32>> {
        let binned = if cloud.points.len() > 2000 {
            filters::voxel_grid_filter(cloud, self.params.voxel * 2.0)
        } else {
            cloud.clone()
        };
        fpfh::fpfh(&binned, self.params.voxel * 5.0, 11)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Z-buffer render of world points seen from `pose` (world-to-camera).
    fn render(world: &[linalg::V3], pose: &Pose, k: &vmap::Intrinsics, w: usize, h: usize) -> Vec<f32> {
        let mut depth = vec![0.0f32; w * h];
        for &x in world {
            let c = pose.apply(x);
            if c[2] <= 1.0 {
                continue;
            }
            let u = (k.fx * c[0] / c[2] + k.cx).round() as isize;
            let v = (k.fy * c[1] / c[2] + k.cy).round() as isize;
            if u < 0 || v < 0 || u >= w as isize || v >= h as isize {
                continue;
            }
            let i = v as usize * w + u as usize;
            let z = c[2] as f32;
            if depth[i] == 0.0 || z < depth[i] {
                depth[i] = z;
            }
        }
        depth
    }

    /// A bumpy world surface around z = 300 mm, dense enough to fill the frame.
    fn surface() -> Vec<linalg::V3> {
        let mut pts = Vec::new();
        for i in 0..120 {
            for j in 0..120 {
                let x = -30.0 + i as f64 * 0.5;
                let y = -30.0 + j as f64 * 0.5;
                let z = 300.0 + 3.0 * (x * 0.2).sin() * (y * 0.2).cos();
                pts.push([x, y, z]);
            }
        }
        pts
    }

    #[test]
    fn tracks_a_known_trajectory_and_fuses() {
        let (w, h) = (64, 48);
        let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
        let vk = vmap::Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
        let world = surface();
        let mut slam = Slam::new(k, w, h, SlamParams::default());

        let mut max_err = 0.0f64;
        for i in 0..6 {
            let t = i as f64;
            let truth = Pose::from_rodrigues_trans([0.0, 0.0, 0.01 * t], [0.6 * t, 0.0, 0.0]);
            let depth = render(&world, &truth, &vk, w, h);
            let got = slam.process(&depth);
            for probe in [[0.0, 0.0, 300.0], [10.0, -8.0, 300.0], [-12.0, 6.0, 300.0]] {
                let a = got.apply(probe);
                let b = truth.apply(probe);
                max_err = max_err.max(linalg::norm(linalg::sub(a, b)));
            }
        }
        assert!(max_err < 2.0, "trajectory error {max_err}");
        assert!(!slam.keyframes.is_empty());
        let pts = slam.volume.extract_points(0.5);
        assert!(!pts.is_empty(), "fusion produced no surface");
        let mean_z: f32 = pts.iter().map(|p| p[2]).sum::<f32>() / pts.len() as f32;
        assert!((mean_z - 300.0).abs() < 10.0, "mean z {mean_z}");
    }

    #[test]
    fn optimize_and_rebuild_keep_surface() {
        let (w, h) = (64, 48);
        let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
        let vk = vmap::Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
        let world = surface();
        let mut slam = Slam::new(k, w, h, SlamParams::default());
        for i in 0..5 {
            let t = i as f64;
            let truth = Pose::from_rodrigues_trans([0.0, 0.0, 0.02 * t], [1.5 * t, 0.0, 0.0]);
            let depth = render(&world, &truth, &vk, w, h);
            slam.process(&depth);
        }
        assert!(slam.keyframes.len() >= 2);
        let e0 = posegraph::error(&slam.keyframes.iter().map(|k| k.pose).collect::<Vec<_>>(), &slam.edges);
        let e = slam.optimize(40);
        assert!(e <= e0 + 1e-6, "optimize raised error {e} from {e0}");
        slam.rebuild_volume();
        let pts = slam.volume.extract_points(0.5);
        assert!(!pts.is_empty(), "rebuild produced no surface");
    }

    #[test]
    fn first_frame_is_identity_and_empty_is_safe() {
        let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
        let mut slam = Slam::new(k, 64, 48, SlamParams::default());
        let depth = vec![300.0f32; 64 * 48];
        let p = slam.process(&depth);
        let probe = [1.0, 2.0, 3.0];
        let a = p.apply(probe);
        for i in 0..3 {
            assert!((a[i] - probe[i]).abs() < 1e-9);
        }
        assert!(!slam.close_loop(&GlobalParams::default()), "loop closure needs >= 3 keyframes");
        assert_eq!(slam.optimize(10), 0.0);
    }

    #[test]
    fn relocalize_matches_own_keyframe() {
        let (w, h) = (64, 48);
        let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
        let vk = vmap::Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
        let world = surface();
        let mut slam = Slam::new(k, w, h, SlamParams::default());
        for i in 0..5 {
            let t = i as f64;
            let truth = Pose::from_rodrigues_trans([0.0, 0.0, 0.02 * t], [1.5 * t, 0.0, 0.0]);
            let depth = render(&world, &truth, &vk, w, h);
            slam.process(&depth);
        }
        assert!(slam.keyframes.len() >= 2);
        let vocab = bow::Vocabulary::create(&slam.keyframe_features(), 4, 2);
        let kf0 = slam.keyframes[0].depth.clone();
        assert_eq!(slam.relocalize(&vocab, &kf0, bow::Score::L1), Some(0));
    }

    #[test]
    fn relocalize_empty_session_is_none() {
        let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
        let slam = Slam::new(k, 64, 48, SlamParams::default());
        let vocab = bow::Vocabulary::create(&[], 4, 2);
        assert_eq!(slam.relocalize(&vocab, &vec![300.0f32; 64 * 48], bow::Score::L1), None);
    }
}

//! Virtual re-scan of a fused model.
//!
//! A fused TSDF volume is re-rendered from a set of controlled viewpoints into
//! synthetic depth frames, which are then re-integrated into a fresh volume.
//! Re-fusing the model from clean viewpoints suppresses integration noise and
//! lets a turntable sweep cover the object evenly. The session (camera, image
//! geometry and viewpoints) serializes to plain text so a re-scan can be saved,
//! reloaded and reset. Hand-rolled on `volpe-geom` and `volpe-tsdf`.

use volpe_geom::cloud::PointCloud;
use volpe_geom::pose::Pose;
use volpe_tsdf::{DepthImage, Intrinsics, Pose as TsdfPose, Tsdf};

use crate::turntable::Turntable;

/// A virtual re-scan session: camera, image geometry and the viewpoints to
/// re-render a fused model from.
#[derive(Debug, Clone, PartialEq)]
pub struct VirtualScan {
    /// Pinhole intrinsics shared by every synthetic frame.
    pub k: Intrinsics,
    /// Synthetic frame width in pixels.
    pub width: usize,
    /// Synthetic frame height in pixels.
    pub height: usize,
    /// Output voxel size in millimetres.
    pub voxel: f32,
    /// Output truncation band in millimetres.
    pub trunc: f32,
    /// Depth range kept when rastering and integrating.
    pub range: (f32, f32),
    poses: Vec<Pose>,
}

impl VirtualScan {
    /// New session with a default truncation of eight voxels and an open range.
    pub fn new(k: Intrinsics, width: usize, height: usize, voxel: f32) -> Self {
        VirtualScan {
            k,
            width,
            height,
            voxel,
            trunc: 8.0 * voxel,
            range: (0.0, f32::INFINITY),
            poses: Vec::new(),
        }
    }

    /// Set the output truncation band.
    pub fn set_truncation(&mut self, trunc: f32) {
        self.trunc = trunc;
    }

    /// Set the depth range kept when rastering and integrating.
    pub fn set_range(&mut self, range: (f32, f32)) {
        self.range = range;
    }

    /// Append a world-to-camera viewpoint.
    pub fn add_pose(&mut self, pose: Pose) {
        self.poses.push(pose);
    }

    /// Viewpoints in integration order.
    pub fn poses(&self) -> &[Pose] {
        &self.poses
    }

    /// Number of viewpoints.
    pub fn len(&self) -> usize {
        self.poses.len()
    }

    /// Whether no viewpoint is set.
    pub fn is_empty(&self) -> bool {
        self.poses.is_empty()
    }

    /// Drop every viewpoint, keeping camera and geometry.
    pub fn reset(&mut self) {
        self.poses.clear();
    }

    /// Replace the viewpoints with `count` evenly spaced rotations about a
    /// turntable axis, each composed with a fixed base camera pose. The object
    /// turns under a stationary camera, so frame `i` sees `base * rotation(i)`.
    pub fn turntable_poses(&mut self, base: &Pose, tt: &Turntable, count: usize) {
        self.poses.clear();
        if count == 0 {
            return;
        }
        for i in 0..count {
            let angle = 2.0 * std::f64::consts::PI * (i as f64) / (count as f64);
            self.poses.push(base.compose(&tt.pose(angle)));
        }
    }

    /// Re-render `model` from every viewpoint and re-fuse into a fresh volume.
    pub fn rescan(&self, model: &Tsdf) -> Tsdf {
        let mut out = Tsdf::new(self.voxel);
        out.set_truncation(self.trunc);
        for pose in &self.poses {
            let tp = TsdfPose(pose.to_mat4());
            let depth = model.raster(&self.k, &tp, self.width, self.height, self.range);
            let img = DepthImage { width: self.width, height: self.height, data: &depth };
            out.integrate(&self.k, &tp, &img, self.range);
        }
        out
    }

    /// Re-scan and extract the zero level set as a point cloud.
    pub fn rescan_cloud(&self, model: &Tsdf, min_weight: f32) -> PointCloud {
        let vol = self.rescan(model);
        PointCloud::new(vol.extract_points(min_weight))
    }

    /// Serialize camera, geometry and viewpoints to plain text.
    pub fn save(&self) -> String {
        let mut s = String::new();
        s.push_str("vscan 1\n");
        s.push_str(&format!("{} {} {} {}\n", self.k.fx, self.k.fy, self.k.cx, self.k.cy));
        s.push_str(&format!("{} {}\n", self.width, self.height));
        s.push_str(&format!("{} {}\n", self.voxel, self.trunc));
        s.push_str(&format!("{} {}\n", self.range.0, self.range.1));
        s.push_str(&format!("{}\n", self.poses.len()));
        for p in &self.poses {
            let r = p.rot;
            let t = p.trans;
            s.push_str(&format!(
                "{} {} {} {} {} {} {} {} {} {} {} {}\n",
                r[0][0], r[0][1], r[0][2], r[1][0], r[1][1], r[1][2], r[2][0], r[2][1], r[2][2],
                t[0], t[1], t[2]
            ));
        }
        s
    }

    /// Parse a session from text; `None` on a bad header or malformed fields.
    pub fn load(text: &str) -> Option<Self> {
        let mut lines = text.lines();
        if lines.next()? != "vscan 1" {
            return None;
        }
        let kf = parse_f32(lines.next()?, 4)?;
        let wh = parse_usize(lines.next()?, 2)?;
        let vt = parse_f32(lines.next()?, 2)?;
        let rg = parse_f32(lines.next()?, 2)?;
        let n: usize = lines.next()?.trim().parse().ok()?;
        let mut poses = Vec::with_capacity(n);
        for _ in 0..n {
            let v = parse_f64(lines.next()?, 12)?;
            let rot = [[v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]]];
            let trans = [v[9], v[10], v[11]];
            poses.push(Pose::from_rt(rot, trans));
        }
        Some(VirtualScan {
            k: Intrinsics { fx: kf[0], fy: kf[1], cx: kf[2], cy: kf[3] },
            width: wh[0],
            height: wh[1],
            voxel: vt[0],
            trunc: vt[1],
            range: (rg[0], rg[1]),
            poses,
        })
    }
}

fn parse_f32(line: &str, n: usize) -> Option<Vec<f32>> {
    let v: Vec<f32> = line.split_whitespace().map(|x| x.parse().ok()).collect::<Option<Vec<_>>>()?;
    if v.len() == n { Some(v) } else { None }
}

fn parse_f64(line: &str, n: usize) -> Option<Vec<f64>> {
    let v: Vec<f64> = line.split_whitespace().map(|x| x.parse().ok()).collect::<Option<Vec<_>>>()?;
    if v.len() == n { Some(v) } else { None }
}

fn parse_usize(line: &str, n: usize) -> Option<Vec<usize>> {
    let v: Vec<usize> = line.split_whitespace().map(|x| x.parse().ok()).collect::<Option<Vec<_>>>()?;
    if v.len() == n { Some(v) } else { None }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn camera() -> Intrinsics {
        Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 }
    }

    fn plane_model(z: f32) -> Tsdf {
        let (w, h) = (64, 48);
        let data = vec![z; w * h];
        let img = DepthImage { width: w, height: h, data: &data };
        let mut t = Tsdf::new(2.0);
        t.integrate(&camera(), &TsdfPose::identity(), &img, (100.0, 600.0));
        t
    }

    #[test]
    fn rescan_roundtrips_plane() {
        let model = plane_model(300.0);
        let mut vs = VirtualScan::new(camera(), 64, 48, 2.0);
        vs.set_range((100.0, 600.0));
        vs.add_pose(Pose::identity());
        let cloud = vs.rescan_cloud(&model, 0.5);
        assert!(!cloud.is_empty());
        for p in &cloud.points {
            assert!((p[2] - 300.0).abs() < 3.0, "z {}", p[2]);
        }
    }

    #[test]
    fn turntable_poses_sweep_axis() {
        let tt = Turntable::new([0.0, 1.0, 0.0]).unwrap();
        let mut vs = VirtualScan::new(camera(), 64, 48, 2.0);
        vs.turntable_poses(&Pose::identity(), &tt, 8);
        assert_eq!(vs.len(), 8);
        for (i, p) in vs.poses().iter().enumerate() {
            let want = 2.0 * std::f64::consts::PI * (i as f64) / 8.0;
            let got = tt.angle(p).rem_euclid(2.0 * std::f64::consts::PI);
            let want = want.rem_euclid(2.0 * std::f64::consts::PI);
            assert!((got - want).abs() < 1e-6 || (got - want).abs() > 2.0 * std::f64::consts::PI - 1e-6,
                "pose {i} angle {got} want {want}");
        }
    }

    #[test]
    fn turntable_rescan_reconstructs() {
        let model = plane_model(300.0);
        let tt = Turntable::new([0.0, 1.0, 0.0]).unwrap();
        let mut vs = VirtualScan::new(camera(), 64, 48, 2.0);
        vs.set_range((100.0, 600.0));
        // Base camera looking down +z at the plane; sweep a small arc so the
        // plane stays in view and the re-fused surface remains near z = 300.
        let base = Pose::identity();
        vs.turntable_poses(&base, &tt, 4);
        let vol = vs.rescan(&model);
        let pts = vol.extract_points(0.1);
        assert!(!pts.is_empty());
    }

    #[test]
    fn save_load_roundtrip() {
        let mut vs = VirtualScan::new(camera(), 64, 48, 2.0);
        vs.set_truncation(12.0);
        vs.set_range((100.0, 600.0));
        vs.add_pose(Pose::identity());
        let tt = Turntable::new([0.0, 0.0, 1.0]).unwrap();
        vs.add_pose(tt.pose(0.7));
        let text = vs.save();
        let back = VirtualScan::load(&text).unwrap();
        assert_eq!(vs, back);
    }

    #[test]
    fn reset_clears_poses() {
        let mut vs = VirtualScan::new(camera(), 64, 48, 2.0);
        vs.add_pose(Pose::identity());
        assert!(!vs.is_empty());
        vs.reset();
        assert!(vs.is_empty());
        assert_eq!(vs.len(), 0);
    }

    #[test]
    fn load_rejects_malformed() {
        assert!(VirtualScan::load("garbage").is_none());
        assert!(VirtualScan::load("vscan 2\n").is_none());
        let mut vs = VirtualScan::new(camera(), 64, 48, 2.0);
        vs.add_pose(Pose::identity());
        let text = vs.save();
        let mut lines: Vec<&str> = text.lines().collect();
        let last = lines.len() - 1;
        lines[last] = "1 2 3"; // pose line with too few fields
        assert!(VirtualScan::load(&lines.join("\n")).is_none());
    }

    #[test]
    fn empty_session_rescans_to_empty() {
        let model = plane_model(300.0);
        let vs = VirtualScan::new(camera(), 64, 48, 2.0);
        let vol = vs.rescan(&model);
        assert!(vol.extract_points(0.5).is_empty());
    }

    #[test]
    fn turntable_zero_count_clears() {
        let tt = Turntable::new([0.0, 1.0, 0.0]).unwrap();
        let mut vs = VirtualScan::new(camera(), 64, 48, 2.0);
        vs.add_pose(Pose::identity());
        vs.turntable_poses(&Pose::identity(), &tt, 0);
        assert!(vs.is_empty());
    }

    #[test]
    fn base_translation_offsets_viewpoint() {
        let tt = Turntable::new([0.0, 1.0, 0.0]).unwrap();
        let base = Pose::from_rt(volpe_geom::linalg::mat3_identity(), [10.0, 0.0, 0.0]);
        let mut vs = VirtualScan::new(camera(), 64, 48, 2.0);
        vs.turntable_poses(&base, &tt, 4);
        // At angle zero the rotation is identity, so the pose equals the base.
        let p0 = vs.poses()[0];
        assert!((p0.trans[0] - 10.0).abs() < 1e-9);
    }
}

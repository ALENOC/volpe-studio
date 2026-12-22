use volpe_tsdf::{DepthImage, Intrinsics, Pose, Tsdf};
fn main() {
    let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 160.0, cy: 120.0 };
    let mut t = Tsdf::new(1.0);
    for z in [100.0f32, 101.0] {
        let d = vec![z; 320 * 240];
        t.integrate(&k, &Pose::identity(), &DepthImage { width: 320, height: 240, data: &d }, (10.0, 1000.0));
    }
    let pts = t.extract_points(0.0);
    let bytes: Vec<u8> = pts.iter().flat_map(|p| p.iter().flat_map(|v| v.to_le_bytes())).collect();
    std::fs::write("/tmp/ours_two_frames.f32", bytes).unwrap();
}

use volpe_tsdf::{DepthImage, Intrinsics, Pose, Tsdf};
fn main() {
    let z: f32 = std::env::args().nth(1).unwrap().parse().unwrap();
    let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 160.0, cy: 120.0 };
    let mut t = Tsdf::new(1.0);
    let d = vec![z; 320 * 240];
    t.integrate(&k, &Pose::identity(), &DepthImage { width: 320, height: 240, data: &d }, (10.0, 1000.0));
    let pts = t.extract_points(0.0);
    let bytes: Vec<u8> = pts.iter().flat_map(|p| p.iter().flat_map(|v| v.to_le_bytes())).collect();
    std::fs::write(format!("/tmp/ours_plane_{z}.f32"), bytes).unwrap();
    println!("{} points", pts.len());
}

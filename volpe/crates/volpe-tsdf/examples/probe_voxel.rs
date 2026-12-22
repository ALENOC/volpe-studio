use volpe_tsdf::{DepthImage, Intrinsics, Pose, Tsdf};
fn main() {
    let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 160.0, cy: 120.0 };
    let mut t = Tsdf::new(1.0);
    let d = vec![200.0f32; 320 * 240];
    t.integrate(&k, &Pose::identity(), &DepthImage { width: 320, height: 240, data: &d }, (10.0, 1000.0));
    for x in [102, 103, 104, 105] {
        let col: Vec<_> = (196..204).map(|z| t.voxel_at([x, 0, z])).collect();
        println!("x={}.5 y=0.5 z 196.5..203.5: {:?}", x, col);
    }
}

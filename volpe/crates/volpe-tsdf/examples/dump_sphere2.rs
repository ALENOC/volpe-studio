use volpe_tsdf::{DepthImage, Intrinsics, Pose, Tsdf};
fn sphere(cz: f64, r: f64) -> Vec<f32> {
    let mut d = Vec::new();
    for v in 0..240 { for u in 0..320 {
        let (dx, dy) = ((u as f64 - 160.0) / 300.0, (v as f64 - 120.0) / 300.0);
        let a = dx * dx + dy * dy + 1.0; let b = -2.0 * cz; let c = cz * cz - r * r; let disc = b * b - 4.0 * a * c;
        d.push(if disc >= 0.0 { ((-b - disc.max(0.0).sqrt()) / (2.0 * a)) as f32 } else { 0.0 });
    }}
    d
}
fn main() {
    let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 160.0, cy: 120.0 };
    let mut t = Tsdf::new(1.0);
    let d = sphere(120.0, 30.0);
    t.integrate(&k, &Pose::identity(), &DepthImage { width: 320, height: 240, data: &d }, (10.0, 1000.0));
    let mut p = Pose::identity(); p.0[0][3] = 3.3; p.0[1][3] = -2.1;
    t.integrate(&k, &p, &DepthImage { width: 320, height: 240, data: &d }, (10.0, 1000.0));
    let pts = t.extract_points(0.0);
    let bytes: Vec<u8> = pts.iter().flat_map(|p| p.iter().flat_map(|v| v.to_le_bytes())).collect();
    std::fs::write("/tmp/ours_sphere2.f32", bytes).unwrap();
}

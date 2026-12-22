//! Fuses synthetic depth maps and compares the surface with the known geometry.

use volpe_tsdf::{DepthImage, Intrinsics, Pose, Tsdf};

const W: usize = 320;
const H: usize = 240;
const K: Intrinsics = Intrinsics { fx: 300.0, fy: 300.0, cx: 160.0, cy: 120.0 };
const RANGE: (f32, f32) = (10.0, 1000.0);

fn plane(z: f64) -> Vec<f32> {
    vec![z as f32; W * H]
}

fn tilted(z0: f64, slope: f64) -> Vec<f32> {
    let mut d = Vec::with_capacity(W * H);
    for _v in 0..H {
        for u in 0..W {
            d.push((z0 / (1.0 - slope * (u as f64 - 160.0) / 300.0)) as f32);
        }
    }
    d
}

fn sphere(cz: f64, r: f64) -> Vec<f32> {
    let mut d = Vec::with_capacity(W * H);
    for v in 0..H {
        for u in 0..W {
            let (dx, dy) = ((u as f64 - 160.0) / 300.0, (v as f64 - 120.0) / 300.0);
            let a = dx * dx + dy * dy + 1.0;
            let b = -2.0 * cz;
            let c = cz * cz - r * r;
            let disc = b * b - 4.0 * a * c;
            d.push(if disc >= 0.0 { ((-b - disc.max(0.0).sqrt()) / (2.0 * a)) as f32 } else { 0.0 });
        }
    }
    d
}

fn fuse(frames: &[(Vec<f32>, Pose)]) -> Tsdf {
    let mut t = Tsdf::new(1.0);
    for (d, pose) in frames {
        t.integrate(&K, pose, &DepthImage { width: W, height: H, data: d }, RANGE);
    }
    t
}

fn shifted(tx: f64, ty: f64) -> Pose {
    let mut p = Pose::identity();
    p.0[0][3] = tx;
    p.0[1][3] = ty;
    p
}

fn to_center(p: &[f32; 3], c: [f64; 3]) -> f64 {
    (0..3).map(|i| (f64::from(p[i]) - c[i]).powi(2)).sum::<f64>().sqrt()
}

/// Seen in the middle of the ball, away from its grazing rim.
fn faces_camera(p: &[f32; 3], c: [f64; 3], r: f64) -> bool {
    f64::from(p[2]) < c[2] - 0.5 * r
}

#[test]
fn planes_come_back_at_their_depth() {
    for z in [100.0, 100.3] {
        let points = fuse(&[(plane(z), Pose::identity())]).extract_points(0.0);
        // The view covers W/fx by H/fy at depth z, one point per voxel column.
        let columns = (z * W as f64 / K.fx as f64) * (z * H as f64 / K.fy as f64);
        assert!((points.len() as f64 / columns - 1.0).abs() < 0.05, "{} points", points.len());
        assert!(points.iter().all(|p| (f64::from(p[2]) - z).abs() < 0.01));
    }
}

#[test]
fn two_surfaces_close_together_average() {
    let points = fuse(&[(plane(100.0), Pose::identity()), (plane(101.0), Pose::identity())]).extract_points(0.0);
    assert!(!points.is_empty() && points.iter().all(|p| (p[2] - 100.5).abs() < 1e-3));
}

#[test]
fn slopes_and_balls_keep_their_shape() {
    let points = fuse(&[(tilted(100.0, 0.3), Pose::identity())]).extract_points(0.0);
    assert!(points.len() > 5_000);
    assert!(points.iter().all(|p| (f64::from(p[2]) - 0.3 * f64::from(p[0]) - 100.0).abs() < 0.15));
    let center = [0.0, 0.0, 120.0];
    let points = fuse(&[(sphere(120.0, 30.0), Pose::identity())]).extract_points(0.0);
    let front: Vec<_> = points.iter().filter(|p| faces_camera(p, center, 30.0)).collect();
    assert!(front.len() > 1_000);
    assert!(front.iter().all(|p| (to_center(p, center) - 30.0).abs() < 0.25));
}

#[test]
fn a_moved_camera_places_the_ball_where_it_is() {
    // The same view from a camera moved by the pose: the ball moves the other way.
    let points = fuse(&[(sphere(120.0, 30.0), shifted(3.3, -2.1))]).extract_points(0.0);
    let center = [-3.3, 2.1, 120.0];
    let front: Vec<_> = points.iter().filter(|p| faces_camera(p, center, 30.0)).collect();
    assert!(front.len() > 1_000);
    assert!(front.iter().all(|p| (to_center(p, center) - 30.0).abs() < 0.25));
}

#[test]
fn surfaces_seen_at_an_angle_weigh_less() {
    let count = |d: Vec<f32>, w: f32| fuse(&[(d, Pose::identity())]).extract_points(w).len();
    assert!(count(plane(100.0), 0.999) > 5_000);
    assert!(count(tilted(100.0, 0.8), 0.5) > 5_000);
    assert_eq!(count(tilted(100.0, 0.8), 0.99), 0);
    assert!(count(sphere(120.0, 30.0), 0.9) < count(sphere(120.0, 30.0), 0.5));
}

#[test]
fn the_mesh_follows_the_ball_and_faces_out() {
    let center = [0.0, 0.0, 120.0];
    let m = fuse(&[(sphere(120.0, 30.0), Pose::identity())]).extract_mesh(0.0);
    let mut checked = 0;
    for t in &m.triangles {
        let [a, b, c] = t.map(|i| m.vertices[i as usize]);
        if ![a, b, c].iter().all(|p| faces_camera(p, center, 30.0)) {
            continue;
        }
        assert!((to_center(&a, center) - 30.0).abs() < 0.25);
        let (u, v): ([f32; 3], [f32; 3]) = (std::array::from_fn(|i| b[i] - a[i]), std::array::from_fn(|i| c[i] - a[i]));
        let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let out: f64 = (0..3).map(|i| f64::from(n[i]) * (f64::from(a[i]) - center[i])).sum();
        assert!(out > -1e-3, "a triangle faces inwards");
        checked += 1;
    }
    assert!(checked > 2_000);
}

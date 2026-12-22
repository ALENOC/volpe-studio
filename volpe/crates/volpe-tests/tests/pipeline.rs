//! End-to-end tests: each one crosses several crates, from calibration and depth fusion through geometry post-processing
//! and file IO. Run with `cargo test -p volpe-tests`.

use volpe_core::calib::parse_calib;
use volpe_geom::{cloud::PointCloud, consolidate, filters, kdtree::KdTree, linalg, normals, pose::Pose};
use volpe_io::{obj, ply, stl, xyz, Mesh};
use volpe_io::ply::PlyFormat;
use volpe_oneshot::decode::{self, Calib as DecodeCalib, Params as DecodeParams};
use volpe_oneshot::undistort::{self, Intrinsics as OneIntrinsics};
use volpe_tsdf::{DepthImage, Intrinsics, Pose as TsdfPose, Tsdf};

const CALIB: &str = "*DevID: JMM8TEST***CalibrateDate: 2026-01-01***Type: Fox\n\
     600.0 600.0 320.0 240.0 0.01 -0.02 0.001 0.002 0.0 0.0 0.0 0.0 10.0 0.0 0.0\n";

fn plane_depth(w: usize, h: usize, z: f32) -> Vec<f32> {
    vec![z; w * h]
}

fn fused_tsdf() -> Tsdf {
    let (w, h) = (64, 48);
    let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
    let data = plane_depth(w, h, 300.0);
    let depth = DepthImage { width: w, height: h, data: &data };
    let mut tsdf = Tsdf::new(2.0);
    tsdf.integrate(&k, &TsdfPose::identity(), &depth, (100.0, 600.0));
    tsdf
}

fn to_io_mesh(m: &volpe_tsdf::mesh::TriMesh) -> Mesh {
    Mesh {
        positions: m.vertices.clone(),
        normals: None,
        colors: None,
        uvs: None,
        faces: m.triangles.clone(),
    }
}

#[test]
fn calibration_to_undistortion() {
    let calib = parse_calib(CALIB).expect("calib parses");
    assert_eq!(calib.dev_id.as_deref(), Some("JMM8TEST"));
    assert_eq!(calib.cameras.len(), 1);
    let cam = &calib.cameras[0];
    let k = OneIntrinsics {
        fx: cam.fx as f32,
        fy: cam.fy as f32,
        cx: cam.cx as f32,
        cy: cam.cy as f32,
        k1: cam.dist[0],
        k2: cam.dist[1],
        p1: cam.dist[2],
        p2: cam.dist[3],
        k3: cam.dist[4],
    };
    let (w, h) = (32, 24);
    let map = undistort::build_map(&k, w, h);
    assert_eq!(map.x.len(), w * h);
    // remap with intrinsics whose principal point matches the small image, so
    // every output pixel samples inside the source: a constant image is preserved
    let small = OneIntrinsics { fx: 600.0, fy: 600.0, cx: 16.0, cy: 12.0, k1: cam.dist[0], k2: cam.dist[1], p1: cam.dist[2], p2: cam.dist[3], k3: cam.dist[4] };
    let smap = undistort::build_map(&small, w, h);
    let src = vec![128u8; w * h];
    let out = undistort::remap_gray(&src, &smap);
    assert_eq!(out.len(), w * h);
    assert!(out.iter().all(|&p| p == 128));
    // identity intrinsics map each pixel to itself
    let id = OneIntrinsics { fx: 100.0, fy: 100.0, cx: 16.0, cy: 12.0, k1: 0.0, k2: 0.0, p1: 0.0, p2: 0.0, k3: 0.0 };
    let (mx, my) = id.distort(10.0, 8.0);
    assert!((mx - 10.0).abs() < 1e-4 && (my - 8.0).abs() < 1e-4);
}

#[test]
fn tsdf_fusion_yields_surface() {
    let tsdf = fused_tsdf();
    let pts = tsdf.extract_points(0.5);
    assert!(!pts.is_empty(), "fusion produced no surface points");
    // the surface lies near the fused plane z = 300 mm
    let mean_z: f32 = pts.iter().map(|p| p[2]).sum::<f32>() / pts.len() as f32;
    assert!((mean_z - 300.0).abs() < 10.0, "mean z {mean_z}");
    let mesh = tsdf.extract_mesh(0.5);
    assert!(!mesh.vertices.is_empty());
    assert!(!mesh.triangles.is_empty());
    for t in &mesh.triangles {
        for &i in t {
            assert!((i as usize) < mesh.vertices.len());
        }
    }
}

#[test]
fn mesh_io_roundtrip_all_formats() {
    let tsdf = fused_tsdf();
    let mesh = to_io_mesh(&tsdf.extract_mesh(0.5));
    mesh.validate().expect("mesh valid");
    let n = mesh.vertex_count();

    let mut buf = Vec::new();
    ply::write(&mesh, PlyFormat::BinaryLittleEndian, &mut buf).unwrap();
    let back = ply::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(back.vertex_count(), n);
    assert_eq!(back.faces.len(), mesh.faces.len());

    let mut buf = Vec::new();
    ply::write(&mesh, PlyFormat::Ascii, &mut buf).unwrap();
    let back = ply::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(back.vertex_count(), n);

    let mut buf = Vec::new();
    stl::write(&mesh, &mut buf).unwrap();
    let back = stl::read(buf.as_slice()).unwrap();
    assert_eq!(back.faces.len(), mesh.faces.len());

    let mut buf = Vec::new();
    obj::write(&mesh, None, "2026-01-01", &mut buf).unwrap();
    let back = obj::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(back.vertex_count(), n);

    let mut buf = Vec::new();
    xyz::write(&mesh, &mut buf).unwrap();
    let back = xyz::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(back.vertex_count(), n);
}

#[test]
fn geometry_postprocessing_pipeline() {
    let tsdf = fused_tsdf();
    let pts = tsdf.extract_points(0.5);
    let mut cloud = PointCloud::new(pts);
    assert!(cloud.len() > 10);

    cloud.normals = normals::estimate_normals(&cloud, 12);
    assert!(cloud.has_normals());
    normals::orient_normals(&mut cloud, 12);
    // a plane fused at constant z has normals close to +/- z
    let vertical = cloud.normals.iter().filter(|n| n[2].abs() > 0.8).count();
    assert!(vertical as f32 / cloud.len() as f32 > 0.8);

    let tree = KdTree::new(&cloud.points);
    let q = cloud.points[0];
    assert_eq!(tree.nearest(q), Some(0));
    assert_eq!(tree.k_nearest(q, 5).len(), 5);

    let down = filters::voxel_grid_filter(&cloud, 4.0);
    assert!(down.len() <= cloud.len());
    let clean = filters::statistical_outlier_removal(&cloud, 6, 2.0);
    assert!(clean.len() <= cloud.len());
    let smooth = filters::gaussian_filter(&cloud, 2.0, 8);
    assert_eq!(smooth.len(), cloud.len());
    let dedup = filters::duplicate_removal(&cloud, 0.001);
    assert!(dedup.len() <= cloud.len());
}

/// Synthetic striped frame: vertical carrier at `pitch`, bead phase on each
/// carrier peak encoding a known code offset (independent of the decoder).
fn striped_frame(code: &[u8], offset: usize, pitch: f64, w: usize, h: usize) -> Vec<u8> {
    use std::f64::consts::PI;
    let tau = 2.0 * PI;
    let len = code.len();
    let kmax = ((w as f64 - 1.0) / pitch).floor() as usize;
    let mut phase = vec![0.0; kmax + 1];
    let mut acc = 0.4f64;
    for k in 0..=kmax {
        phase[k] = acc;
        acc += f64::from(code[(offset + k) % len]) * (tau / 3.0);
    }
    let mut gray = vec![0u8; w * h];
    for y in 0..h {
        for x in 0..w {
            let carrier = (tau * x as f64 / pitch).cos();
            let kn = (x as f64 / pitch).round() as usize;
            let d = (x as f64 - kn as f64 * pitch).abs();
            let mut bead = 0.0;
            if d < pitch / 2.0 && kn <= kmax {
                bead = (PI * d / pitch).cos() * (tau * y as f64 / 16.0 + phase[kn]).cos();
            }
            let v = 128.0 + 50.0 * carrier + 40.0 * bead;
            gray[y * w + x] = v.clamp(0.0, 255.0) as u8;
        }
    }
    gray
}

#[test]
fn decode_to_geometry_pipeline() {
    let code = decode::de_bruijn_z3(4);
    let pitch = 13.5;
    let (w, h) = (1280, 240);
    let gray = striped_frame(&code, 15, pitch, w, h);
    let calib = DecodeCalib {
        code: code.clone(),
        fx: 600.0,
        fy: 600.0,
        cx: 640.0,
        cy: 120.0,
        offset: 40.0,
        proj_pitch: pitch,
        proj_cx: 600.0,
    };
    let p = DecodeParams { bead_min: 15.5, bead_max: 16.5, bead_step: 0.05, ..Default::default() };
    let dec = decode::decode(&gray, w, h, &calib, &p).expect("decode succeeds");
    assert!(dec.points.len() > 20, "decoded points {}", dec.points.len());
    assert!(dec.points.iter().all(|p| p[2] > 0.0));

    let mut cloud = PointCloud::new(dec.points.clone());
    cloud.normals = normals::estimate_normals(&cloud, 8);
    assert!(cloud.has_normals());
    let down = filters::voxel_grid_filter(&cloud, 2.0);
    assert!(down.len() <= cloud.len());
    let clean = filters::statistical_outlier_removal(&cloud, 6, 2.0);
    assert!(clean.len() <= cloud.len());
}

#[test]
fn pose_interop_with_tsdf() {
    let g = Pose::from_rodrigues_trans([0.1, 0.2, 0.3], [10.0, 20.0, 300.0]);
    let m = g.to_mat4();
    let t = TsdfPose(m);
    let back = Pose::from_mat4(&t.0);
    let p = [1.0, 2.0, 3.0];
    let a = g.apply(p);
    let b = back.apply(p);
    for i in 0..3 {
        assert!((a[i] - b[i]).abs() < 1e-9);
    }
    // inverse roundtrip through the 4x4 representation
    let inv = t.inverse();
    let composed = linalg::mat4_mul(&m, &inv.0);
    for i in 0..4 {
        for j in 0..4 {
            assert!((composed[i][j] - if i == j { 1.0 } else { 0.0 }).abs() < 1e-9);
        }
    }
}

#[test]
fn registration_pipeline() {
    use volpe_recon::{icp, posegraph, ransac, vmap};

    // depth -> vertex/normal maps
    let k = vmap::Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
    let (w, h) = (64, 48);
    let mut depth = vec![0.0f32; w * h];
    for v in 0..h {
        for u in 0..w {
            let x = u as f64 - 32.0;
            let y = v as f64 - 24.0;
            depth[v * w + u] = (300.0 + 0.02 * x * x + 0.015 * y * y) as f32;
        }
    }
    let target = vmap::Frame::from_depth(&depth, w, h, k);
    assert!(target.valid.iter().filter(|&&v| v).count() > w * h / 2);

    // projective ICP recovers a known rigid motion
    let truth = Pose::from_rodrigues_trans([0.01, 0.02, -0.03], [3.0, 2.0, 4.0]);
    let inv = truth.inverse();
    let mut source = target.clone();
    for i in 0..source.vertices.len() {
        if source.valid[i] {
            source.vertices[i] = inv.apply(source.vertices[i]);
        }
    }
    let p = icp::IcpParams { max_iter: 80, dist_thresh: 60.0, tol: 1e-9 };
    let res = icp::projective(&source, &target, Pose::identity(), &p);
    let probe = [10.0, -8.0, 300.0];
    let got = res.pose.apply(probe);
    let want = truth.apply(probe);
    for i in 0..3 {
        assert!((got[i] - want[i]).abs() < 2.0, "icp got {got:?} want {want:?}");
    }

    // RANSAC absolute orientation on the same correspondences agrees with ICP
    let mut src = Vec::new();
    let mut dst = Vec::new();
    for i in 0..source.vertices.len() {
        if source.valid[i] {
            src.push(source.vertices[i]);
            dst.push(truth.apply(source.vertices[i]));
        }
    }
    let rp = ransac::RansacParams { iterations: 200, thresh: 1.0, min_inliers: 6 };
    let rres = ransac::estimate(&src, &dst, &rp).expect("ransac fit");
    let rgot = rres.pose.apply(probe);
    for i in 0..3 {
        assert!((rgot[i] - want[i]).abs() < 1e-3, "ransac got {rgot:?} want {want:?}");
    }

    // pose-graph: a closed loop of relative measurements, perturbed then optimized
    let nodes: Vec<Pose> = (0..5)
        .map(|i| {
            let a = i as f64 * 0.5;
            Pose::from_rodrigues_trans([0.0, 0.0, a], [a.cos() * 80.0, a.sin() * 80.0, 250.0])
        })
        .collect();
    let mut edges = Vec::new();
    for i in 0..5 {
        let j = (i + 1) % 5;
        edges.push(posegraph::Edge { i, j, measure: posegraph::relative(&nodes[i], &nodes[j]), weight: 1.0 });
    }
    let mut poses = nodes.clone();
    for i in 1..5 {
        poses[i] = poses[i].compose(&Pose::from_rodrigues_trans([0.04, -0.03, 0.05], [2.0, -1.0, 3.0]));
    }
    let e0 = posegraph::error(&poses, &edges);
    let e = posegraph::optimize(&mut poses, &edges, 60);
    assert!(e < e0 * 0.01, "pose-graph error {e} not reduced from {e0}");
}

#[test]
fn slam_session_to_mesh() {
    use volpe_recon::slam::{Slam, SlamParams};
    use volpe_recon::vmap;

    let (w, h) = (64, 48);
    let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
    let vk = vmap::Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };

    // bumpy world surface around z = 300 mm
    let mut world = Vec::new();
    for i in 0..120 {
        for j in 0..120 {
            let x = -30.0 + i as f64 * 0.5;
            let y = -30.0 + j as f64 * 0.5;
            let z = 300.0 + 3.0 * (x * 0.2).sin() * (y * 0.2).cos();
            world.push([x, y, z]);
        }
    }
    let render = |pose: &Pose| -> Vec<f32> {
        let mut depth = vec![0.0f32; w * h];
        for &p in &world {
            let c = pose.apply(p);
            if c[2] <= 1.0 {
                continue;
            }
            let u = (vk.fx * c[0] / c[2] + vk.cx).round() as isize;
            let v = (vk.fy * c[1] / c[2] + vk.cy).round() as isize;
            if u < 0 || v < 0 || u >= w as isize || v >= h as isize {
                continue;
            }
            let idx = v as usize * w + u as usize;
            let z = c[2] as f32;
            if depth[idx] == 0.0 || z < depth[idx] {
                depth[idx] = z;
            }
        }
        depth
    };

    let mut slam = Slam::new(k, w, h, SlamParams::default());
    let mut max_err = 0.0f64;
    for i in 0..6 {
        let t = i as f64;
        let truth = Pose::from_rodrigues_trans([0.0, 0.0, 0.01 * t], [0.6 * t, 0.0, 0.0]);
        let got = slam.process(&render(&truth));
        let a = got.apply([0.0, 0.0, 300.0]);
        let b = truth.apply([0.0, 0.0, 300.0]);
        max_err = max_err.max(linalg::norm(linalg::sub(a, b)));
    }
    assert!(max_err < 2.0, "slam trajectory error {max_err}");
    slam.optimize(40);
    slam.rebuild_volume();

    let mesh = to_io_mesh(&slam.volume.extract_mesh(0.5));
    mesh.validate().expect("slam mesh valid");
    assert!(!mesh.faces.is_empty());
    let mut buf = Vec::new();
    ply::write(&mesh, PlyFormat::BinaryLittleEndian, &mut buf).unwrap();
    let back = ply::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(back.vertex_count(), mesh.vertex_count());
}

#[test]
fn mesh_post_processing_pipeline() {
    use volpe_mesh::{decimate, holes, smooth};

    let mut mesh = to_io_mesh(&fused_tsdf().extract_mesh(0.5));
    mesh.validate().expect("fused mesh valid");
    let original = mesh.positions.len();

    smooth::taubin(&mut mesh, 3, 0.5, -0.53);
    mesh.validate().expect("smoothed mesh valid");

    let filled = holes::fill(&mut mesh, 64);
    mesh.validate().expect("filled mesh valid");

    let decimated = decimate::vertex_clustering(&mesh, 8.0);
    decimated.validate().expect("decimated mesh valid");
    assert!(decimated.positions.len() < original, "decimation did not reduce vertices");
    let _ = filled;

    let mut buf = Vec::new();
    ply::write(&decimated, PlyFormat::BinaryLittleEndian, &mut buf).unwrap();
    let back = ply::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(back.vertex_count(), decimated.vertex_count());
}

#[test]
fn global_registration_and_tsdf_roundtrip() {
    use volpe_recon::global::{self, GlobalParams};

    // a bumpy surface gives distinctive FPFH descriptors
    let mut pts = Vec::new();
    for i in 0..12 {
        for j in 0..12 {
            pts.push([i as f32, j as f32, 0.4 * ((i * j) % 7) as f32]);
        }
    }
    let mut src = PointCloud::new(pts);
    src.normals = normals::estimate_normals(&src, 10);
    normals::orient_normals(&mut src, 10);

    let truth = Pose::from_rodrigues_trans([0.1, 0.3, 0.2], [5.0, -2.0, 1.0]);
    let mut dst = PointCloud::default();
    dst.points = src.points.iter().map(|&p| {
        let q = truth.apply([f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]);
        [q[0] as f32, q[1] as f32, q[2] as f32]
    }).collect();
    dst.normals = src.normals.iter().map(|&n| {
        let q = truth.apply_vec([f64::from(n[0]), f64::from(n[1]), f64::from(n[2])]);
        [q[0] as f32, q[1] as f32, q[2] as f32]
    }).collect();

    let p = GlobalParams { feature_radius: 2.0, match_thresh: 0.05, ..Default::default() };
    let r = global::register(&src, &dst, &p).expect("global registration");
    assert!(r.matches >= 10);
    let mut max_err = 0.0f64;
    for &q in &src.points {
        let qd = [f64::from(q[0]), f64::from(q[1]), f64::from(q[2])];
        let a = r.pose.apply(qd);
        let b = truth.apply(qd);
        max_err = max_err.max(linalg::norm(linalg::sub(a, b)));
    }
    assert!(max_err < 0.5, "global registration error {max_err}");

    // TSDF raster reproduces the fused plane, deintegrate removes it
    let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
    let tsdf = fused_tsdf();
    let r = tsdf.raster(&k, &TsdfPose::identity(), 64, 48, (100.0, 600.0));
    assert!((r[24 * 64 + 32] - 300.0).abs() < 3.0, "raster centre {}", r[24 * 64 + 32]);

    let mut removed = fused_tsdf();
    let data = plane_depth(64, 48, 300.0);
    let depth = DepthImage { width: 64, height: 48, data: &data };
    removed.deintegrate(&k, &TsdfPose::identity(), &depth, (100.0, 600.0));
    let r2 = removed.raster(&k, &TsdfPose::identity(), 64, 48, (100.0, 600.0));
    assert!(r2.iter().all(|&v| v == 0.0), "deintegrate left surface behind");

    // reintegrate re-fuses the frame at a corrected pose
    let mut moved = fused_tsdf();
    let mut shifted = TsdfPose::identity();
    shifted.0[2][3] = 30.0;
    moved.reintegrate(&k, &TsdfPose::identity(), &shifted, &depth, (100.0, 600.0));
    let r3 = moved.raster(&k, &TsdfPose::identity(), 64, 48, (100.0, 600.0));
    assert!((r3[24 * 64 + 32] - 270.0).abs() < 3.0, "reintegrate centre {}", r3[24 * 64 + 32]);
    let r4 = moved.raster(&k, &shifted, 64, 48, (100.0, 600.0));
    assert!((r4[24 * 64 + 32] - 300.0).abs() < 3.0, "moved-frame centre {}", r4[24 * 64 + 32]);
}

#[test]
fn mesh_quality_and_reconstruction_pipeline() {
    use volpe_mesh::{connectivity, normals as mnormals, repair, sample, simplify, split, smooth, subdivide};
    use volpe_recon::poisson::{self, PoissonParams};
    use volpe_tsdf::mesh::marching_cubes;

    // dense marching cubes on a sphere field gives a closed surface
    let n = 20usize;
    let voxel = 0.1f32;
    let origin = [-1.0, -1.0, -1.0];
    let mut field = vec![0f32; n * n * n];
    for z in 0..n {
        for y in 0..n {
            for x in 0..n {
                let p = [origin[0] + x as f32 * voxel, origin[1] + y as f32 * voxel, origin[2] + z as f32 * voxel];
                field[x + n * (y + n * z)] = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt() - 0.6;
            }
        }
    }
    let sphere = to_io_mesh(&marching_cubes(&field, [n, n, n], origin, voxel, 0.0));
    sphere.validate().expect("sphere mesh valid");
    assert!(!sphere.faces.is_empty());

    // topology repair, angle-weighted vertex normals, connectivity regions
    let mut mesh = sphere.clone();
    repair::repair(&mut mesh, 1e-6);
    mnormals::compute(&mut mesh);
    assert_eq!(mesh.normals.as_ref().unwrap().len(), mesh.positions.len());
    assert!(!connectivity::regions(&mesh).is_empty());
    assert!(!connectivity::largest_region(&mesh).faces.is_empty());

    // QEM simplification reduces faces; Loop subdivision increases them
    let simplified = simplify::quadric(&mesh, mesh.faces.len() / 2);
    simplified.validate().expect("simplified valid");
    assert!(simplified.faces.len() < mesh.faces.len(), "QEM did not reduce faces");
    let subdivided = subdivide::loop_subdivide(&simplified);
    assert!(subdivided.faces.len() > simplified.faces.len());

    // surface sampling and voxel point sampling
    let pts = sample::sample_mesh(&mesh, 500, 7);
    assert_eq!(pts.len(), 500);
    assert!(sample::sample_points(&pts, 0.2).len() <= pts.len());

    // plane split conserves volume; metrics are positive
    let vol = split::volume(&mesh);
    assert!(vol > 0.0 && split::surface_area(&mesh) > 0.0);
    let (a, b) = split::split_plane(&mesh, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
    assert!((split::volume(&a) + split::volume(&b) - vol).abs() < 0.02 * vol.max(1.0));

    // smoothing filters keep positions finite
    let mut sm = mesh.clone();
    smooth::laplacian(&mut sm, 2, 0.5);
    smooth::remove_noise(&mut sm, 1);
    smooth::enhance_detail(&mut sm, 0.2);
    assert!(sm.positions.iter().all(|p| p.iter().all(|c| c.is_finite())));

    // screened Poisson reconstructs an oriented sphere point cloud
    let mut points = Vec::new();
    let mut norms = Vec::new();
    let count = 2000;
    let ga = std::f64::consts::PI * (3.0 - 5.0f64.sqrt());
    for i in 0..count {
        let y = 1.0 - 2.0 * (i as f64 + 0.5) / count as f64;
        let r = (1.0 - y * y).max(0.0).sqrt();
        let th = ga * i as f64;
        let d = [r * th.cos(), y, r * th.sin()];
        points.push([d[0] * 0.6, d[1] * 0.6, d[2] * 0.6]);
        norms.push(d);
    }
    let params = PoissonParams { resolution: 40, iterations: 250, ..Default::default() };
    let rec = poisson::reconstruct(&points, &norms, &params);
    assert!(rec.triangles.len() > 100, "poisson produced {} triangles", rec.triangles.len());
}

#[test]
fn depth_quality_pipeline() {
    use volpe_recon::depth;
    use volpe_recon::vmap::{Frame, Intrinsics as VIntrinsics};

    let (w, h) = (32, 24);
    let mut d = plane_depth(w, h, 300.0);
    d[10 + w * 12] = 900.0; // isolated flying pixel
    d[5 + w * 5] = 330.0; // salt noise

    // median blur tames both the salt noise and the flyer toward the plane
    let blurred = depth::median_blur(&d, w, h, 1);
    assert!((blurred[5 + w * 5] - 300.0).abs() < 1.0);
    assert!((blurred[10 + w * 12] - 300.0).abs() < 1.0);

    // edge-noise removal drops the isolated outliers outright
    let cleaned = depth::filter_edge_noise(&d, w, h, 0.05);
    assert!(cleaned[10 + w * 12] <= 0.0, "flying pixel should drop");
    assert!(cleaned[5 + w * 5] <= 0.0, "salt outlier should drop");

    // erosion strips the unreliable image fringe
    let eroded = depth::erode(&cleaned, w, h, 1);
    let before = cleaned.iter().filter(|&&v| v > 0.0).count();
    let after = eroded.iter().filter(|&&v| v > 0.0).count();
    assert!(after < before, "erosion should shrink the valid mask");

    // back-project the cleaned frame: surviving vertices are finite at ~300 mm
    let k = VIntrinsics { fx: 300.0, fy: 300.0, cx: 16.0, cy: 12.0 };
    let frame = Frame::from_depth(&eroded, w, h, k);
    let valid: Vec<usize> = (0..w * h).filter(|&i| frame.valid[i]).collect();
    assert!(!valid.is_empty());
    for i in valid {
        assert!(frame.vertices[i].iter().all(|c| c.is_finite()));
        assert!((frame.vertices[i][2] - 300.0).abs() < 1.0);
    }

    // multi-frame temporal median rejects a transient spike in one frame
    let a = plane_depth(w, h, 300.0);
    let b = plane_depth(w, h, 300.0);
    let mut c = plane_depth(w, h, 300.0);
    c[16 + w * 12] = 1200.0;
    let fused = depth::filter_multiframe(&[&a, &b, &c], w, h);
    assert!((fused[16 + w * 12] - 300.0).abs() < 1.0);
}

#[test]
fn measurement_pipeline() {
    use volpe_mesh::{measure, split};

    // unit cube [0,1]^3
    let positions = vec![
        [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
    ];
    let faces = vec![
        [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
        [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
    ];
    let cube = volpe_io::Mesh { positions, normals: None, colors: None, uvs: None, faces };

    // ray pick from below hits the bottom face at t = 1
    let hit = measure::ray_mesh([0.5, 0.5, -1.0], [0.0, 0.0, 1.0], &cube).expect("ray hits cube");
    assert!((hit.t - 1.0).abs() < 1e-9);
    assert!((hit.point[2] - 0.0).abs() < 1e-9);

    // point-to-point distance across the body diagonal
    let d = measure::distance([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
    assert!((d - 3.0f64.sqrt()).abs() < 1e-9);

    // mid-height cross-section is a unit square: each of the 4 vertical faces
    // contributes 2 triangle half-edges, so 8 segments with total perimeter 4
    let secs = measure::plane_section(&cube, [0.5, 0.5, 0.5], [0.0, 0.0, 1.0]);
    assert_eq!(secs.len(), 8);
    let perim: f64 = secs.iter().map(|s| measure::distance(
        [s[0][0] as f32, s[0][1] as f32, s[0][2] as f32],
        [s[1][0] as f32, s[1][1] as f32, s[1][2] as f32],
    )).sum();
    assert!((perim - 4.0).abs() < 1e-6, "perimeter {perim}");

    // closed-polygon area of the ordered square loop
    let square = [[0.0, 0.0, 0.5], [1.0, 0.0, 0.5], [1.0, 1.0, 0.5], [0.0, 1.0, 0.5]];
    assert!((measure::polygon_area(&square) - 1.0).abs() < 1e-9);

    // volume and surface area of the closed cube
    assert!((split::volume(&cube).abs() - 1.0).abs() < 1e-6);
    assert!((split::surface_area(&cube) - 6.0).abs() < 1e-6);

    // splitting at mid-height conserves volume across the two open halves
    let (lo, hi) = split::split_plane(&cube, [0.5, 0.5, 0.5], [0.0, 0.0, 1.0]);
    assert!((split::volume(&lo) + split::volume(&hi) - 1.0).abs() < 1e-6);
}

#[test]
fn data_model_tools_pipeline() {
    use volpe_io::image::{self, Image};
    use volpe_io::jpeg;
    use volpe_mesh::split;
    use zune_jpeg::zune_core::colorspace::ColorSpace;
    use zune_jpeg::zune_core::options::DecoderOptions;
    use zune_jpeg::JpegDecoder;

    // textured unit cube: attributes affine in position so interpolation is checkable
    let positions = vec![
        [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
    ];
    let faces = vec![
        [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
        [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
    ];
    let uvs = positions.iter().map(|p| [p[0], p[1]]).collect();
    let colors = positions.iter()
        .map(|p| [(p[0] * 255.0) as u8, (p[1] * 255.0) as u8, (p[2] * 255.0) as u8]).collect();
    let textured = volpe_io::Mesh {
        positions: positions.clone(), normals: Some(positions.clone()),
        colors: Some(colors), uvs: Some(uvs), faces: faces.clone(),
    };

    // clip keeping x >= 0.5, preserving texture attributes; geometry matches split_plane
    let clipped = split::clip_with_texture(&textured, [0.5, 0.0, 0.0], [1.0, 0.0, 0.0], true);
    assert!(!clipped.faces.is_empty());
    let plain = volpe_io::Mesh { positions, normals: None, colors: None, uvs: None, faces };
    let (hi, _lo) = split::split_plane(&plain, [0.5, 0.0, 0.0], [1.0, 0.0, 0.0]);
    assert_eq!(clipped.positions, hi.positions);
    assert_eq!(clipped.faces, hi.faces);
    let cu = clipped.uvs.as_ref().unwrap();
    let cn = clipped.normals.as_ref().unwrap();
    assert_eq!(cu.len(), clipped.positions.len());
    assert_eq!(clipped.colors.as_ref().unwrap().len(), clipped.positions.len());
    for (i, p) in clipped.positions.iter().enumerate() {
        assert!((cu[i][0] - p[0]).abs() < 1e-5 && (cu[i][1] - p[1]).abs() < 1e-5);
        assert!((cn[i][0] - p[0]).abs() < 1e-5);
    }

    // crop a ROI out of a texture image and export it as JPEG
    let (w, h) = (32usize, 24usize);
    let mut img = Image::new(w, h, 3, 255);
    for y in 0..h {
        for x in 0..w {
            let i = (y * w + x) * 3;
            img.samples[i] = (x * 8) as u16;
            img.samples[i + 1] = (y * 10) as u16;
            img.samples[i + 2] = 128;
        }
    }
    let roi = image::crop(&img, 8, 4, 16, 16).unwrap();
    assert_eq!((roi.width, roi.height), (16, 16));
    let mut bytes = Vec::new();
    jpeg::write(&roi, 90, &mut bytes).unwrap();
    assert_eq!(&bytes[..2], &[0xff, 0xd8]);
    assert_eq!(&bytes[bytes.len() - 2..], &[0xff, 0xd9]);

    // an independent decoder confirms the exported ROI
    let mut dec = JpegDecoder::new_with_options(
        &bytes, DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB));
    let out = dec.decode().unwrap();
    let info = dec.info().unwrap();
    assert_eq!((info.width, info.height), (16, 16));
    // ROI center is source pixel (16, 12) = [128, 120, 128]
    let c = (8 * 16 + 8) * 3;
    for (k, want) in [128i32, 120, 128].iter().enumerate() {
        assert!((i32::from(out[c + k]) - want).abs() <= 8, "ch {k}: {} vs {want}", out[c + k]);
    }
}

#[test]
fn renderer_selection_pipeline() {
    use volpe_mesh::select;

    // 3x3 vertex grid at x,y in {-40,0,40}; every face touches the center vertex.
    let mut positions = Vec::new();
    for iy in 0..3 {
        for ix in 0..3 {
            positions.push([(ix as f32 - 1.0) * 40.0, (iy as f32 - 1.0) * 40.0, 0.0]);
        }
    }
    let mut faces = Vec::new();
    for iy in 0..2 {
        for ix in 0..2 {
            let a = (iy * 3 + ix) as u32;
            faces.push([a, a + 1, a + 4]);
            faces.push([a, a + 4, a + 3]);
        }
    }
    let colors = positions.iter()
        .map(|p| if p[0] == 0.0 && p[1] == 0.0 { [200u8, 10, 10] } else { [10, 200, 10] })
        .collect();
    let m = Mesh { positions, faces, colors: Some(colors), ..Default::default() };

    // orthographic viewport: world [-50,50] spans 100x100 pixels, y down.
    let vp = [
        [0.02f32, 0.0, 0.0, 0.0],
        [0.0, 0.02, 0.0, 0.0],
        [0.0, 0.0, 0.001, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    let rect = [45.0, 45.0, 55.0, 55.0];
    let frustum = select::select_frustum(&vp, 100.0, 100.0, &m, rect);
    assert_eq!(select::count(&frustum), 1);
    let lasso = select::select_polygon(&vp, 100.0, 100.0, &m,
        &[[45.0, 45.0], [55.0, 45.0], [55.0, 55.0], [45.0, 55.0]]);
    assert_eq!(frustum, lasso);
    let sphere = select::select_sphere(&m, [0.0, 0.0, 0.0], 1.0);
    assert_eq!(frustum, sphere);
    let material = select::select_material(&m, [200, 10, 10], 8);
    assert_eq!(frustum, material);

    // boundary is the complement of the center pick; combine ops agree.
    let boundary = select::select_boundary(&m);
    assert_eq!(select::count(&boundary), 8);
    assert_eq!(select::reverse(&frustum), boundary);
    assert_eq!(select::union(&frustum, &boundary), select::all(&m));
    assert_eq!(select::intersect(&frustum, &boundary), select::empty(&m));
    assert_eq!(select::subtract(&select::all(&m), &frustum), boundary);

    // basement below z = 0 selects nothing (grid is flat at z = 0).
    assert_eq!(select::count(&select::select_basement(&m, [0.0; 3], [0.0, 0.0, 1.0])), 0);

    // face picking with back faces enabled returns every face.
    let picked = select::pick_faces(&vp, 100.0, 100.0, &m, [0.0, 0.0, 100.0, 100.0], true);
    assert_eq!(picked.len(), m.faces.len());
    let front = select::pick_faces(&vp, 100.0, 100.0, &m, [0.0, 0.0, 100.0, 100.0], false);
    // reversing every face's winding swaps front/back, so the two front counts partition.
    let rev = Mesh { faces: m.faces.iter().map(|f| [f[0], f[2], f[1]]).collect(), ..m.clone() };
    let front_rev = select::pick_faces(&vp, 100.0, 100.0, &rev, [0.0, 0.0, 100.0, 100.0], false);
    assert_eq!(front.len() + front_rev.len(), picked.len());

    // extract / delete partition two disjoint triangles, then round-trip via OBJ.
    let two = Mesh {
        positions: vec![
            [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0],
            [5.0, 0.0, 0.0], [6.0, 0.0, 0.0], [5.0, 1.0, 0.0],
        ],
        faces: vec![[0, 1, 2], [3, 4, 5]],
        ..Default::default()
    };
    let sel = vec![true, true, true, false, false, false];
    let kept = select::extract(&two, &sel);
    let removed = select::delete(&two, &sel);
    assert_eq!(kept.faces.len(), 1);
    assert_eq!(removed.faces.len(), 1);
    assert_eq!(kept.positions.len() + removed.positions.len(), two.positions.len());
    let mut buf = Vec::new();
    obj::write(&kept, None, "2026-11-29", &mut buf).unwrap();
    let back = obj::read(&buf[..]).unwrap();
    assert_eq!(back.positions.len(), 3);
    assert_eq!(back.faces.len(), 1);
}

#[test]
fn alignment_pipeline() {
    use volpe_geom::cloud::PointCloud;
    use volpe_geom::linalg::{self, V3};
    use volpe_geom::normals;
    use volpe_geom::pose::Pose;
    use volpe_recon::align;

    // an L-shaped surface with normals, moved by a known rigid pose
    let mut pts = Vec::new();
    for i in 0..12 {
        pts.push([i as f32, 0.0, 0.0]);
    }
    for j in 1..12 {
        pts.push([0.0, j as f32, 0.0]);
    }
    for i in 1..8 {
        for j in 1..8 {
            pts.push([i as f32, j as f32, 0.3 * ((i * j) % 5) as f32]);
        }
    }
    let mut src = PointCloud::new(pts);
    src.normals = normals::estimate_normals(&src, 10);
    normals::orient_normals(&mut src, 10);

    let truth = Pose::from_rodrigues_trans([0.08, 0.4, 0.12], [6.0, -3.0, 2.0]);
    let to_v3 = |p: [f32; 3]| -> V3 { [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])] };
    let mut dst = PointCloud::default();
    dst.points = src.points.iter().map(|&p| {
        let q = truth.apply(to_v3(p));
        [q[0] as f32, q[1] as f32, q[2] as f32]
    }).collect();
    dst.normals = src.normals.iter().map(|&n| {
        let q = truth.apply_vec(to_v3(n));
        [q[0] as f32, q[1] as f32, q[2] as f32]
    }).collect();

    // automatic registration recovers the pose without an initial guess
    let p = align::GlobalParams { feature_radius: 2.0, match_thresh: 0.05, ..Default::default() };
    let r = align::auto(&src, &dst, &p).expect("auto alignment");
    let mut max_err = 0.0f64;
    for &q in &src.points {
        max_err = max_err.max(linalg::dist(r.pose.apply(to_v3(q)), truth.apply(to_v3(q))));
    }
    assert!(max_err < 0.5, "auto max error {max_err}");

    // manual alignment from picked correspondences is exact and reports ~0 RMSE
    let fixed: Vec<V3> = vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]];
    let moving: Vec<V3> = fixed.iter().map(|&x| truth.inverse().apply(x)).collect();
    let m = align::manual(&fixed, &moving).expect("manual alignment");
    assert!(m.rmse < 1e-6, "manual rmse {}", m.rmse);
    for i in 0..fixed.len() {
        assert!(linalg::dist(m.pose.apply(moving[i]), fixed[i]) < 1e-6);
    }
}

#[test]
fn uv_atlas_to_obj_mtl_pipeline() {
    use volpe_mesh::uv;

    // unit cube: six cube-map charts, one per face orientation
    let cube = Mesh {
        positions: vec![
            [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
        ],
        normals: None,
        colors: None,
        uvs: None,
        faces: vec![
            [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
            [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
        ],
    };
    let atlas = uv::atlas(&cube, 0.02);
    assert_eq!(atlas.charts.len(), 6);
    for u in &atlas.face_uvs {
        for c in u {
            assert!((0.0..=1.0).contains(&c[0]) && (0.0..=1.0).contains(&c[1]));
        }
    }

    // bake into a vertex-split mesh and round-trip through OBJ + MTL
    let baked = uv::apply(&cube, &atlas);
    assert_eq!(baked.positions.len(), cube.faces.len() * 3);
    assert!(baked.uvs.is_some());
    let mut obj_buf = Vec::new();
    obj::write(&baked, Some("scan.mtl"), "2026-11-29 00:00:00", &mut obj_buf).unwrap();
    let text = String::from_utf8(obj_buf.clone()).unwrap();
    assert!(text.contains("mtllib scan.mtl\n") && text.contains("vt "));
    let back = obj::read(&obj_buf[..]).unwrap();
    assert_eq!(back, baked);

    let mut mtl_buf = Vec::new();
    obj::write_mtl(Some("scan.png"), &mut mtl_buf).unwrap();
    let mtl = String::from_utf8(mtl_buf).unwrap();
    assert!(mtl.contains("newmtl Material__0\n") && mtl.contains("map_Kd scan.png\n"));
}

#[test]
fn texture_image_pipeline() {
    use volpe_mesh::{texture, uv};

    // colored cube: each vertex a distinct color so the atlas blends visibly
    let positions = vec![
        [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
    ];
    let colors = Some(vec![
        [255, 0, 0], [0, 255, 0], [0, 0, 255], [255, 255, 0],
        [255, 0, 255], [0, 255, 255], [128, 128, 128], [255, 128, 0],
    ]);
    let cube = Mesh {
        positions,
        normals: None,
        colors,
        uvs: None,
        faces: vec![
            [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
            [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
        ],
    };
    let atlas = uv::atlas(&cube, 0.02);
    let img = texture::generate(&cube, &atlas, 64, 64);
    assert_eq!((img.width, img.height), (64, 64));
    assert_eq!(img.rgb.len(), 64 * 64 * 3);
    let covered = img.rgb.chunks(3).filter(|p| p.iter().any(|&b| b != 0)).count();
    assert!(covered > 500, "covered {covered}");

    // serialize the texture and a material that references it
    let mut ppm = Vec::new();
    texture::write_ppm(&img, &mut ppm).unwrap();
    assert!(ppm.starts_with(b"P6\n64 64\n255\n"));
    assert_eq!(ppm.len(), 64 * 64 * 3 + b"P6\n64 64\n255\n".len());
    let mut mtl = Vec::new();
    obj::write_mtl(Some("scan.ppm"), &mut mtl).unwrap();
    assert!(String::from_utf8(mtl).unwrap().contains("map_Kd scan.ppm\n"));
}

#[test]
fn texture_view_selection_pipeline() {
    use volpe_mesh::views::{self, Camera};

    // a triangle in the z = 0 plane whose normal points toward -Z
    let tri = Mesh {
        positions: vec![[-1.0, -1.0, 0.0], [0.0, 1.0, 0.0], [1.0, -1.0, 0.0]],
        normals: None,
        colors: None,
        uvs: None,
        faces: vec![[0, 1, 2]],
    };
    let intr = |pose: Pose| Camera { fx: 100.0, fy: 100.0, cx: 50.0, cy: 50.0, width: 100, height: 100, pose };
    // camera on +Z looking toward -Z sees the back; camera on -Z looking +Z sees the front
    let back = intr(Pose::from_rt([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], [0.0, 0.0, 3.0]));
    let front = intr(Pose::from_rt(linalg::mat3_identity(), [0.0, 0.0, 3.0]));

    assert_eq!(views::visible_faces(&tri, &back), vec![false]);
    assert_eq!(views::visible_faces(&tri, &front), vec![true]);
    // the front-facing camera wins the face; the back-facing one cannot see it
    assert_eq!(views::select_views(&tri, &[back, front]), vec![1]);
    assert!(front.project([0.0, 0.0, 0.0]).is_some());
}

#[test]
fn texture_projection_pipeline() {
    use volpe_mesh::views::{self, Camera};
    use volpe_mesh::{texture, uv};

    // front-facing triangle in the z = 0 plane (normal toward -Z)
    let tri = Mesh {
        positions: vec![[-1.0, -1.0, 0.0], [0.0, 1.0, 0.0], [1.0, -1.0, 0.0]],
        normals: None,
        colors: None,
        uvs: None,
        faces: vec![[0, 1, 2]],
    };
    let atlas = uv::atlas(&tri, 0.0);
    // camera on -Z looking toward +Z sees the front of the triangle
    let cam = Camera {
        fx: 100.0, fy: 100.0, cx: 50.0, cy: 50.0, width: 100, height: 100,
        pose: Pose::from_rt(linalg::mat3_identity(), [0.0, 0.0, 3.0]),
    };
    let mut src = texture::Image::new(100, 100);
    for p in src.rgb.chunks_mut(3) {
        p.copy_from_slice(&[10, 20, 30]);
    }

    // select the source view per face, then colorize the atlas from that view
    let views = views::select_views(&tri, &[cam]);
    assert_eq!(views, vec![0]);
    let img = texture::project(&tri, &atlas, &views, &[cam], &[src], 32, 32);
    let covered = img.rgb.chunks(3).filter(|p| p.iter().any(|&b| b != 0)).count();
    assert!(covered > 20, "covered {covered}");
    for p in img.rgb.chunks(3) {
        assert!(p == [0, 0, 0] || p == [10, 20, 30], "pixel {p:?}");
    }

    let mut ppm = Vec::new();
    texture::write_ppm(&img, &mut ppm).unwrap();
    assert!(ppm.starts_with(b"P6\n32 32\n255\n"));
}

#[test]
fn texture_hole_fill_pipeline() {
    use volpe_mesh::{texture, uv};

    // colored cube atlas: charts cover part of the image, the rest stays black
    let positions = vec![
        [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
    ];
    let colors = vec![
        [200, 30, 30], [30, 200, 30], [30, 30, 200], [200, 200, 30],
        [200, 30, 200], [30, 200, 200], [200, 120, 30], [120, 30, 200],
    ];
    let cube = Mesh {
        positions,
        normals: None,
        colors: Some(colors),
        uvs: None,
        faces: vec![
            [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
            [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
        ],
    };
    let atlas = uv::atlas(&cube, 0.02);
    let img = texture::generate(&cube, &atlas, 48, 48);
    let covered: Vec<bool> = img.rgb.chunks(3).map(|p| p.iter().any(|&b| b != 0)).collect();
    assert!(covered.iter().any(|&c| c), "nothing covered");
    assert!(covered.iter().any(|&c| !c), "no holes to fill");

    let filled = texture::fill_holes(&img, &covered);
    // every hole now carries a nearest covered color; no black pixel remains
    assert!(filled.rgb.chunks(3).all(|p| p.iter().any(|&b| b != 0)));
    // covered pixels are preserved exactly
    for (i, &c) in covered.iter().enumerate() {
        if c {
            assert_eq!(&filled.rgb[i * 3..i * 3 + 3], &img.rgb[i * 3..i * 3 + 3]);
        }
    }
}

#[test]
fn texture_color_adjust_pipeline() {
    use volpe_mesh::{texture, uv};

    let positions = vec![
        [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
    ];
    let faces = vec![
        [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
        [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
    ];
    let atlas_mesh = |colors: Vec<[u8; 3]>| Mesh {
        positions: positions.clone(), normals: None, colors: Some(colors), uvs: None,
        faces: faces.clone(),
    };
    let warm = atlas_mesh(vec![
        [200, 60, 40], [210, 70, 50], [190, 80, 60], [200, 90, 40],
        [180, 60, 70], [200, 70, 60], [210, 80, 50], [190, 60, 40],
    ]);
    let cool = atlas_mesh(vec![
        [40, 60, 200], [50, 70, 210], [60, 80, 190], [40, 90, 200],
        [70, 60, 180], [60, 70, 200], [50, 80, 210], [40, 60, 190],
    ]);
    let atlas = uv::atlas(&warm, 0.02);
    let img = texture::generate(&warm, &atlas, 48, 48);
    let reference = texture::generate(&cool, &atlas, 48, 48);

    let mean = |im: &texture::Image, k: usize| -> f64 {
        let n = (im.width * im.height) as f64;
        im.rgb.iter().skip(k).step_by(3).map(|&b| f64::from(b)).sum::<f64>() / n
    };
    let out = texture::color_adjust(&img, &reference);
    for k in 0..3 {
        assert!((mean(&out, k) - mean(&reference, k)).abs() < 2.0, "channel {k} mean not matched");
    }
}

#[test]
fn texture_poisson_blend_pipeline() {
    use volpe_mesh::{texture, uv};

    let positions = vec![
        [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
    ];
    let colors = vec![
        [200, 30, 30], [30, 200, 30], [30, 30, 200], [200, 200, 30],
        [200, 30, 200], [30, 200, 200], [200, 120, 30], [120, 30, 200],
    ];
    let cube = Mesh {
        positions, normals: None, colors: Some(colors), uvs: None,
        faces: vec![
            [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
            [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
        ],
    };
    let atlas = uv::atlas(&cube, 0.02);
    let dst = texture::generate(&cube, &atlas, 32, 32);
    let mut src = texture::Image::new(32, 32);
    for p in src.rgb.chunks_mut(3) {
        p.copy_from_slice(&[128, 128, 128]);
    }
    // blend a central 16x16 patch; the surrounding destination is the boundary
    let mut mask = vec![false; 32 * 32];
    for y in 8..24 {
        for x in 8..24 {
            mask[y * 32 + x] = true;
        }
    }
    let out = texture::poisson_blend(&dst, &src, &mask, 60);
    for i in 0..32 * 32 {
        if !mask[i] {
            assert_eq!(&out.rgb[i * 3..i * 3 + 3], &dst.rgb[i * 3..i * 3 + 3], "boundary pixel {i} changed");
        }
    }
}

#[test]
fn texture_seam_leveling_pipeline() {
    use volpe_mesh::{seam, texture, uv};

    let positions = vec![
        [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
    ];
    let cube = Mesh {
        positions, normals: None, colors: None, uvs: None,
        faces: vec![
            [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
            [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
        ],
    };
    let atlas = uv::atlas(&cube, 0.02);
    assert_eq!(seam::seam_vertices(&cube, &atlas).len(), 8);
    assert_eq!(seam::seam_edges(&cube, &atlas).len(), 12);

    // solid atlas, push chart 1 red up by 40, global leveling undoes it
    let mut img = texture::Image::new(48, 48);
    for p in img.rgb.chunks_mut(3) {
        p.copy_from_slice(&[80, 90, 100]);
    }
    let r1 = atlas.charts[1].rect;
    let inside = |x: usize, y: usize| {
        let u = (x as f64 + 0.5) / 48.0;
        let v = (y as f64 + 0.5) / 48.0;
        u >= r1[0] && u <= r1[0] + r1[2] && v >= r1[1] && v <= r1[1] + r1[3]
    };
    let mut shifted = img.clone();
    for y in 0..48 {
        for x in 0..48 {
            if inside(x, y) {
                shifted.rgb[(y * 48 + x) * 3] += 40;
            }
        }
    }
    let out = seam::level_seams(&cube, &atlas, &shifted, 400);
    let mut sum = 0.0;
    let mut cnt = 0;
    for y in 0..48 {
        for x in 0..48 {
            if inside(x, y) {
                let i = (y * 48 + x) * 3;
                sum += (out.rgb[i] as f64 - img.rgb[i] as f64).abs();
                cnt += 1;
            }
        }
    }
    assert!(cnt > 0 && sum / (cnt as f64) < 2.0);
}

#[test]
fn texture_view_refinement_pipeline() {
    use volpe_mesh::views::{self, Camera};

    // greedy vs MRF-refined selection on a cube seen by two cameras
    let cube = Mesh {
        positions: vec![
            [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
        ],
        normals: None, colors: None, uvs: None,
        faces: vec![
            [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
            [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
        ],
    };
    let intr = |pose: Pose| Camera { fx: 100.0, fy: 100.0, cx: 50.0, cy: 50.0, width: 100, height: 100, pose };
    let a = intr(Pose::from_rt(linalg::mat3_identity(), [0.0, 0.0, 3.0]));
    let b = intr(Pose::from_rt([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], [0.0, 0.0, -3.0]));
    let cams = [a, b];
    // zero smoothness reproduces the greedy selection exactly
    assert_eq!(views::refine_views(&cube, &cams, 0.0, 10), views::select_views(&cube, &cams));
    // positive smoothness still yields a valid view (or NO_VIEW) per face
    let refined = views::refine_views(&cube, &cams, 0.5, 20);
    assert_eq!(refined.len(), cube.faces.len());
    for l in refined {
        assert!(l == views::NO_VIEW || l < cams.len());
    }

    // a crafted Potts MRF: smoothness unifies two adjacent nodes and lowers energy
    let data = vec![vec![0.0, 0.1], vec![0.3, 0.0]];
    let adj = vec![vec![1], vec![0]];
    let lambda = 1.0;
    let labels = views::refine_labels(&data, &adj, lambda, 40);
    assert_eq!(labels, vec![1, 1]);
    let greedy = vec![0, 1];
    assert!(views::label_energy(&data, &adj, &labels, lambda) < views::label_energy(&data, &adj, &greedy, lambda));
}

#[test]
fn texture_multiview_orchestration_pipeline() {
    use volpe_mesh::views::Camera;
    use volpe_mesh::{texture, uv};

    let positions = vec![
        [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
    ];
    let faces = vec![
        [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
        [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
    ];
    let cube = Mesh { positions: positions.clone(), normals: None, colors: None, uvs: None, faces: faces.clone() };
    let atlas = uv::atlas(&cube, 0.02);
    let intr = |pose: Pose| Camera { fx: 100.0, fy: 100.0, cx: 50.0, cy: 50.0, width: 100, height: 100, pose };
    // front camera on -Z looking +Z sees the z = 0 faces; back camera on +Z
    // looking -Z sees the z = 1 faces
    let front = intr(Pose::from_rt(linalg::mat3_identity(), [0.0, 0.0, 3.0]));
    let back = intr(Pose::from_rt([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], [0.0, 0.0, 4.0]));
    let cams = [front, back];
    let solid = |c: [u8; 3]| {
        let mut im = texture::Image::new(100, 100);
        for p in im.rgb.chunks_mut(3) {
            p.copy_from_slice(&c);
        }
        im
    };
    let images = [solid([200, 30, 30]), solid([30, 30, 200])];

    let img = texture::texture_views(&cube, &atlas, &cams, &images, 48, 48, 0.5, 20);
    // both source views contribute their color to the atlas
    assert!(img.rgb.chunks(3).any(|p| p == [200, 30, 30]), "front view missing");
    assert!(img.rgb.chunks(3).any(|p| p == [30, 30, 200]), "back view missing");

    // chart interior from a white-colored render; padding outside charts stays black
    let white = Mesh { positions, normals: None, colors: Some(vec![[255, 255, 255]; 8]), uvs: None, faces };
    let chart_img = texture::generate(&white, &atlas, 48, 48);
    for (i, p) in chart_img.rgb.chunks(3).enumerate() {
        if p.iter().all(|&b| b == 0) {
            assert_eq!(&img.rgb[i * 3..i * 3 + 3], &[0, 0, 0], "padding pixel {i} not black");
        }
    }

    let mut ppm = Vec::new();
    texture::write_ppm(&img, &mut ppm).unwrap();
    assert!(ppm.starts_with(b"P6\n48 48\n255\n"));
}

#[test]
fn texture_hole_fill_bilinear_pipeline() {
    use volpe_mesh::views::Camera;
    use volpe_mesh::{texture, uv};

    // single front-facing triangle whose chart spans the full atlas, so the
    // projection sweeps the whole source width and crosses the red/blue boundary
    let tri = Mesh {
        positions: vec![[-0.5, -0.5, 2.0], [0.0, 0.5, 2.0], [0.5, -0.5, 2.0]],
        normals: None, colors: None, uvs: None, faces: vec![[0, 1, 2]],
    };
    let atlas = uv::atlas(&tri, 0.0);
    let cam = Camera {
        fx: 100.0, fy: 100.0, cx: 50.0, cy: 50.0, width: 100, height: 100,
        pose: Pose::identity(),
    };
    // hard red/blue split source: bilinear sampling blends the boundary
    let mut src = texture::Image::new(100, 100);
    for y in 0..100 {
        for x in 0..100 {
            let c = if x < 50 { [255, 0, 0] } else { [0, 0, 255] };
            let i = (y * 100 + x) * 3;
            src.rgb[i..i + 3].copy_from_slice(&c);
        }
    }
    let labels = volpe_mesh::views::select_views(&tri, &[cam]);
    let img = texture::project_bilinear(&tri, &atlas, &labels, &[cam], &[src], 64, 64);
    assert!(
        img.rgb.chunks(3).any(|p| p[0] > 0 && p[2] > 0),
        "bilinear projection should blend the source boundary"
    );

    // rank the uncovered atlas pixels into hole patches, largest first
    let covered: Vec<bool> = img.rgb.chunks(3).map(|p| p.iter().any(|&b| b != 0)).collect();
    let patches = texture::hole_patches(&covered, 64, 64);
    assert!(!patches.is_empty(), "expected uncovered atlas pixels");
    for w in patches.windows(2) {
        assert!(w[0].len() >= w[1].len(), "patches not sorted by descending size");
    }
    let filled = texture::fill_holes(&img, &covered);
    assert_eq!(filled.rgb.len(), img.rgb.len());
}

#[test]
fn uv_visibility_rotation_padding_pipeline() {
    use volpe_mesh::views::Camera;
    use volpe_mesh::{texture, uv};

    let positions = vec![
        [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
    ];
    let faces = vec![
        [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
        [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
    ];
    let cube = Mesh { positions, normals: None, colors: None, uvs: None, faces };
    let atlas = uv::atlas(&cube, 0.02);
    let cam = Camera {
        fx: 100.0, fy: 100.0, cx: 50.0, cy: 50.0, width: 100, height: 100,
        pose: Pose::from_rt(linalg::mat3_identity(), [0.0, 0.0, 3.0]),
    };

    // visibility-driven projection agrees with the z-buffer visibility mask
    let proj = uv::project_visible(&cube, &cam);
    let vis = volpe_mesh::views::visible_faces(&cube, &cam);
    for fi in 0..cube.faces.len() {
        assert_eq!(proj[fi].is_some(), vis[fi], "face {fi} visibility mismatch");
    }
    assert!(vis.iter().any(|&v| v), "front camera should see some cube faces");

    // optimal rotation tightens the bounding box of a chart's projected corners
    let chart = &atlas.charts[0];
    let pts: Vec<[f64; 2]> = chart.faces.iter().flat_map(|&fi| {
        atlas.face_uvs[fi].iter().map(|c| [f64::from(c[0]) * 100.0, f64::from(c[1]) * 100.0])
    }).collect();
    let angle = uv::best_rotate_angle(&pts);
    let area = |p: &[[f64; 2]]| {
        let xs: Vec<f64> = p.iter().map(|q| q[0]).collect();
        let ys: Vec<f64> = p.iter().map(|q| q[1]).collect();
        (xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max) - xs.iter().cloned().fold(f64::INFINITY, f64::min))
            * (ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max) - ys.iter().cloned().fold(f64::INFINITY, f64::min))
    };
    assert!(area(&uv::rotate_point_set(&pts, angle)) <= area(&pts) + 1e-6);

    // edge padding dilates a covered atlas band without touching covered pixels
    let src = texture::Image::new(100, 100);
    let labels = volpe_mesh::views::select_views(&cube, &[cam]);
    let img = texture::project(&cube, &atlas, &labels, &[cam], &[src], 32, 32);
    let covered: Vec<bool> = img.rgb.chunks(3).map(|p| p.iter().any(|&b| b != 0)).collect();
    let padded = uv::edge_padding(&img, &covered, 1);
    for i in 0..32 * 32 {
        if covered[i] {
            assert_eq!(&padded.rgb[i * 3..i * 3 + 3], &img.rgb[i * 3..i * 3 + 3]);
        }
    }
}

#[test]
fn mask_segment_matte_composite_pipeline() {
    use volpe_mesh::mask;
    use volpe_mesh::texture::{self, Image};

    // black frame with a white center object
    let (w, h) = (9, 9);
    let mut img = Image::new(w, h);
    for y in 3..6 {
        for x in 3..6 {
            let i = (y * w + x) * 3;
            img.rgb[i..i + 3].copy_from_slice(&[255, 255, 255]);
        }
    }

    // automatic border seeds -> segmentation isolates the center object
    let seeds = mask::border_seeds(w, h, 1);
    let hard = mask::segment(&img, &seeds);
    assert_eq!(hard.at(4, 4), 255, "white center is foreground");
    assert_eq!(hard.at(0, 0), 0, "black frame is background");
    assert_eq!(hard.at(1, 1), 0, "black interior ring is background");

    // matting feathers only the boundary band
    let soft = mask::matte(&hard, 1);
    assert_eq!(soft.at(4, 4), 255, "interior stays saturated");
    assert!(soft.at(2, 4) > 0 && soft.at(2, 4) < 255, "boundary softens");

    // composite over black: foreground keeps color, background goes black
    let comp = mask::apply_mask(&img, &soft);
    assert_eq!(comp.pixel(4, 4), [255, 255, 255]);
    assert_eq!(comp.pixel(0, 0), [0, 0, 0]);

    // on a uniform source the composite coverage tracks the mask alpha exactly,
    // so the valid region drives the texture hole-patch / edge-padding paths
    let mut uniform = Image::new(w, h);
    for p in uniform.rgb.chunks_mut(3) {
        p.copy_from_slice(&[255, 255, 255]);
    }
    let cut = mask::apply_mask(&uniform, &soft);
    let valid = mask::extract_valid_region(&soft, 1);
    let covered: Vec<bool> = cut.rgb.chunks(3).map(|p| p.iter().any(|&b| b != 0)).collect();
    assert_eq!(valid, covered, "mask valid region must equal uniform-source coverage");
    assert!(!texture::hole_patches(&valid, w, h).is_empty(), "background is a hole patch");
    let padded = volpe_mesh::uv::edge_padding(&cut, &valid, 1);
    for i in 0..w * h {
        if valid[i] {
            assert_eq!(&padded.rgb[i * 3..i * 3 + 3], &cut.rgb[i * 3..i * 3 + 3]);
        }
    }
}

#[test]
fn extrinsic_registration_pipeline() {
    use volpe_mesh::features;
    use volpe_mesh::texture::{self, Image};
    use volpe_mesh::views::Camera;
    use volpe_recon::extrinsic;

    // 3D-2D correspondences from a known pose; refine a perturbed guess back.
    let k = Intrinsics { fx: 8.0, fy: 8.0, cx: 8.0, cy: 8.0 };
    let mut pts = Vec::new();
    for ix in -1..=1 {
        for iy in -1..=1 {
            for iz in 0..2 {
                pts.push([f64::from(ix) * 0.4, f64::from(iy) * 0.4, 3.0 + f64::from(iz) * 0.6]);
            }
        }
    }
    let truth = Pose::from_rodrigues_trans([0.04, -0.02, 0.06], [0.1, 0.05, 0.2]);
    let obs: Vec<[f64; 2]> = pts
        .iter()
        .map(|&p| {
            let pc = truth.apply(p);
            [f64::from(k.fx) * pc[0] / pc[2] + f64::from(k.cx), f64::from(k.fy) * pc[1] / pc[2] + f64::from(k.cy)]
        })
        .collect();
    let initial = Pose::from_rodrigues_trans([0.1, 0.03, -0.04], [0.25, -0.05, 0.1]);
    let res = extrinsic::refine(&k, &pts, &obs, &initial, 80).expect("refine");
    assert!(res.rmse < 1e-2, "refined rmse {} too large", res.rmse);

    // 2D feature front-end: corners, normalized patch descriptors, exact matching.
    let (w, h) = (24, 24);
    let mut a = Image::new(w, h);
    for p in a.rgb.chunks_mut(3) {
        p.copy_from_slice(&[255, 255, 255]);
    }
    for y in 6..=17 {
        for x in 6..=17 {
            let i = (y * w + x) * 3;
            a.rgb[i..i + 3].copy_from_slice(&[0, 0, 0]);
        }
    }
    let b = a.clone();
    let ga = features::gray(&a);
    let gb = features::gray(&b);
    let ka = features::harris(&ga, w, h, 1, 0.04, 0.0);
    let kb = features::harris(&gb, w, h, 1, 0.04, 0.0);
    assert!(!ka.is_empty(), "square corners should respond");
    let da: Vec<Vec<f64>> = ka.iter().filter_map(|&(x, y, _)| features::descriptor(&ga, w, h, x, y, 2)).collect();
    let db: Vec<Vec<f64>> = kb.iter().filter_map(|&(x, y, _)| features::descriptor(&gb, w, h, x, y, 2)).collect();
    assert!(!da.is_empty());
    let m = features::match_nn(&da, &db);
    assert_eq!(m.len(), da.len());
    for (i, j, d) in m {
        assert_eq!(i, j, "identical images match self");
        assert!(d < 1e-9);
    }
    assert!(!features::match_radius(&da, &db, 0.5).is_empty());

    // Image-to-image warp from the truth view to the refined view of a depth
    // plane: the refined pose is sub-pixel close, so the warp reproduces the source.
    let mut src = Image::new(16, 16);
    for y in 0..16 {
        for x in 0..16 {
            let i = (y * 16 + x) * 3;
            src.rgb[i..i + 3].copy_from_slice(&[(x * 15) as u8, (y * 15) as u8, 120]);
        }
    }
    let depth = vec![3.0; 256];
    let src_cam = Camera { fx: 8.0, fy: 8.0, cx: 8.0, cy: 8.0, width: 16, height: 16, pose: truth };
    let dst_cam = Camera { fx: 8.0, fy: 8.0, cx: 8.0, cy: 8.0, width: 16, height: 16, pose: res.pose };
    let warped = texture::project_image_to_image(&src, &depth, &src_cam, &dst_cam);
    // Interior pixels avoid the sensor border, where forward-splat rounding can
    // drop a sample; the sub-pixel refined pose must reproduce them exactly.
    let mut interior = 0;
    for y in 1..15 {
        for x in 1..15 {
            let i = (y * 16 + x) * 3;
            assert_eq!(&warped.rgb[i..i + 3], &src.rgb[i..i + 3], "interior pixel ({x},{y}) shifted");
            interior += 1;
        }
    }
    assert_eq!(interior, 196);
    let same = (0..256).filter(|&i| warped.rgb[i * 3..i * 3 + 3] == src.rgb[i * 3..i * 3 + 3]).count();
    assert!(same >= 230, "warp should mostly reproduce the source, only {same}/256 match");
}

#[test]
fn mesh_metrics_pipeline() {
    use volpe_mesh::{metrics, split};

    // Closed slab [0,1] x [0,1] x [0,0.25]: wall thickness by inward ray cast and
    // a multi-plane cut that conserves volume across the four open quarters.
    let t = 0.25f32;
    let positions = vec![
        [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
        [0.0, 0.0, t], [1.0, 0.0, t], [1.0, 1.0, t], [0.0, 1.0, t],
    ];
    let faces = vec![
        [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
        [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
    ];
    let slab = Mesh { positions, normals: None, colors: None, uvs: None, faces };
    let th = metrics::face_thickness(&slab);
    assert!((th[2].unwrap() - 0.25).abs() < 1e-5, "top thickness {:?}", th[2]);
    assert!((th[10].unwrap() - 1.0).abs() < 1e-5, "side thickness {:?}", th[10]);
    let cuts = [([0.5, 0.0, 0.0], [1.0, 0.0, 0.0]), ([0.0, 0.5, 0.0], [0.0, 1.0, 0.0])];
    let pieces = split::split_planes(&slab, &cuts);
    assert_eq!(pieces.len(), 4);
    let total: f64 = pieces.iter().map(split::volume).sum();
    assert!((total - split::volume(&slab)).abs() < 1e-5, "quarter volumes {total}");

    // Open cylinder of radius 1: a developable surface, so Gaussian curvature is
    // ~0, mean curvature ~1/(2r)=0.5 and the principal pair is ~(1, 0).
    let seg = 64usize;
    let mut cpos = Vec::new();
    for ring in 0..2 {
        let z = ring as f32 * 2.0;
        for s in 0..seg {
            let a = 2.0 * std::f32::consts::PI * s as f32 / seg as f32;
            cpos.push([a.cos(), a.sin(), z]);
        }
    }
    let mut cfaces = Vec::new();
    for s in 0..seg {
        let u = (s + 1) % seg;
        cfaces.push([s as u32, u as u32, (seg + u) as u32]);
        cfaces.push([s as u32, (seg + u) as u32, (seg + s) as u32]);
    }
    let cyl = Mesh { positions: cpos, normals: None, colors: None, uvs: None, faces: cfaces };
    let cur = metrics::principal_curvature(&cyl);
    let matched = cur.iter().filter(|c| c.gaussian.abs() < 0.05 && (c.mean - 0.5).abs() < 0.05).count();
    assert!(matched > seg, "only {matched} developable vertices");
    for c in &cur {
        assert!(c.gaussian.abs() < 0.1, "gauss {}", c.gaussian);
    }

    // Geodesic distance over a triangulated quad: the diagonal edge is shorter
    // than two unit edges, and a disconnected vertex stays unreachable.
    let quad = Mesh {
        positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0], [9.0, 9.0, 9.0]],
        normals: None,
        colors: None,
        uvs: None,
        faces: vec![[0, 1, 2], [0, 2, 3]],
    };
    let d = metrics::geodesic_distance(&quad, 0);
    assert_eq!(d[0], 0.0);
    assert!((d[2] - 2.0f64.sqrt()).abs() < 1e-9, "diagonal geodesic {}", d[2]);
    assert!(d[4].is_infinite());
}

#[test]
fn point_consolidation_pipeline() {
    // A noisy planar patch: smoothing pulls a spike back toward the plane, and
    // normal-directed smoothing keeps the tangential layout intact.
    let mut pts = Vec::new();
    for x in 0..12 {
        for y in 0..12 {
            pts.push([x as f32, y as f32, 0.0]);
        }
    }
    let mut cloud = PointCloud::new(pts);
    cloud.normals = vec![[0.0, 0.0, 1.0]; cloud.len()];
    cloud.points[80][2] = 4.0;
    let smoothed = consolidate::smooth_geometry(&cloud, 9, 3);
    assert!(smoothed.points[80][2] < 4.0);
    let by_normal = consolidate::smooth_geometry_by_normal(&cloud, 9, 3);
    for i in 0..cloud.len() {
        assert!((by_normal.points[i][0] - cloud.points[i][0]).abs() < 1e-6);
        assert!((by_normal.points[i][1] - cloud.points[i][1]).abs() < 1e-6);
    }

    // Overlap between two shifted patches, then isolation of a lone outlier.
    let a = PointCloud::new((0..10).map(|x| [x as f32, 0.0, 0.0]).collect());
    let b = PointCloud::new((6..16).map(|x| [x as f32, 0.0, 0.0]).collect());
    let overlap = consolidate::detect_overlap(&a, &b, 0.5);
    assert_eq!(overlap, vec![6, 7, 8, 9]);

    let mut iso_cloud = a.clone();
    iso_cloud.points.push([500.0, 500.0, 500.0]);
    let iso = consolidate::calculate_isolation(&iso_cloud, 3);
    let dense_max = iso[..iso.len() - 1].iter().cloned().fold(0.0, f64::max);
    assert!(iso[iso.len() - 1] > 100.0 * dense_max.max(1.0));
}

#[test]
fn mesh_datamodel_pipeline() {
    use volpe_mesh::{model, octree};

    // Build an indexed mesh by insertion, attach texcoords and a material list.
    let mut m = Mesh::default();
    let a = model::insert_vertex(&mut m, [0.0, 0.0, 0.0]);
    let b = model::insert_vertex(&mut m, [1.0, 0.0, 0.0]);
    let c = model::insert_vertex(&mut m, [1.0, 1.0, 0.0]);
    let d = model::insert_vertex(&mut m, [0.0, 1.0, 0.0]);
    model::insert_triangle(&mut m, [a as u32, b as u32, c as u32]);
    model::insert_triangle(&mut m, [a as u32, c as u32, d as u32]);
    model::set_vertex_texcoord(&mut m, c, [1.0, 1.0]);
    assert_eq!(model::vertex_texcoord(&m, c), Some([1.0, 1.0]));
    let mats = model::Materials {
        list: vec![model::Material { name: "skin".into(), diffuse: [200, 180, 160], texture: Some("albedo.png".into()) }],
        face_material: vec![0, 0],
    };
    assert_eq!(mats.texture_paths(), vec!["albedo.png".to_string()]);
    assert_eq!(mats.material_of_face(0).unwrap().name, "skin");

    // Octree picking: nearest vertex, then pick and delete one cell.
    assert_eq!(octree::nearest_vertex(&m, [0.9, 0.1, 0.0]), Some(b));
    let tree = octree::Octree::new(&m.positions);
    assert_eq!(tree.radius([0.0, 0.0, 0.0], 0.1), vec![a]);
    let picked = octree::pick_cells(&m, [0.66, 0.33, 0.0], 0.2);
    assert_eq!(picked, vec![0]);
    let cut = octree::delete_cells(&m, &picked);
    assert_eq!(cut.faces.len(), 1);
    assert_eq!(cut.positions.len(), 3);
}

#[test]
fn uv_conformal_pipeline() {
    use volpe_mesh::uv;

    // A flat grid parameterized conformally is an exact similarity: every edge
    // keeps one UV-to-world length ratio. Then bake a cube-map atlas and check
    // the conformal map covers the same vertices.
    let side = 4usize;
    let mut positions = Vec::new();
    for y in 0..side {
        for x in 0..side {
            positions.push([x as f32, y as f32, 0.0]);
        }
    }
    let mut faces = Vec::new();
    for y in 0..side - 1 {
        for x in 0..side - 1 {
            let v = (y * side + x) as u32;
            faces.push([v, v + 1, v + 1 + side as u32]);
            faces.push([v, v + 1 + side as u32, v + side as u32]);
        }
    }
    let m = Mesh { positions, normals: None, colors: None, uvs: None, faces };
    let all: Vec<usize> = (0..m.faces.len()).collect();
    let uv = uv::lscm(&m, &all);
    assert_eq!(uv.len(), m.positions.len());
    let mut ratios = Vec::new();
    for f in &m.faces {
        let a = f[0] as usize;
        let b = f[1] as usize;
        let pa = m.positions[a];
        let pb = m.positions[b];
        let world = linalg::dist(
            [f64::from(pa[0]), f64::from(pa[1]), f64::from(pa[2])],
            [f64::from(pb[0]), f64::from(pb[1]), f64::from(pb[2])],
        );
        let ua = uv[&a];
        let ub = uv[&b];
        let planar = ((ua[0] - ub[0]).powi(2) + (ua[1] - ub[1]).powi(2)).sqrt();
        ratios.push(planar / world);
    }
    let mean = ratios.iter().sum::<f64>() / ratios.len() as f64;
    assert!(ratios.iter().all(|r| (r - mean).abs() < 1e-4 * mean));

    // the cube-map atlas still packs and bakes to a valid vertex-split mesh
    let atlas = uv::atlas(&m, 0.02);
    let baked = uv::apply(&m, &atlas);
    assert!(baked.validate().is_ok());
    assert_eq!(baked.positions.len(), m.faces.len() * 3);
}

#[test]
fn grid_fusion_pipeline() {
    use volpe_geom::gridfuse::{sample_fuse, GridFuse};

    // two overlapping scans fuse into running per-cell averages inside the box
    let a = PointCloud::new(vec![[0.2, 0.0, 0.0], [0.8, 0.0, 0.0]]);
    let b = PointCloud::new(vec![[0.4, 0.0, 0.0], [2.0, 0.0, 0.0]]);
    let mut f = GridFuse::new(1.0, [-1.0; 3], [1.0; 3]);
    assert_eq!(f.append(&a) + f.append(&b), 3);
    let out = f.finish();
    assert_eq!(out.len(), 1);
    assert!((out.points[0][0] - 0.4666667).abs() < 1e-5, "fused x {}", out.points[0][0]);

    // stride sampling caps each cloud before fusion; the result still filters
    let dense = PointCloud::new((0..500).map(|i| [i as f32 * 0.01, 0.0, 0.0]).collect());
    let sampled = sample_fuse(&[dense, b], 0.05, 40);
    assert!(sampled.len() <= 42, "sampled cells {}", sampled.len());
    let cleaned = filters::duplicate_removal(&sampled, 1e-4);
    assert_eq!(cleaned.len(), sampled.len());
}

#[test]
fn tsdf_cpu_toggles_pipeline() {
    let (w, h) = (64, 48);
    let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
    let data = plane_depth(w, h, 300.0);
    let depth = DepthImage { width: w, height: h, data: &data };
    let mut t = Tsdf::new(2.0);
    t.set_gaussian_weight(true);
    t.set_compute_normals(true);
    t.set_optimize_points(true);
    t.integrate_cached(0, &k, &TsdfPose::identity(), &depth, (100.0, 600.0));
    assert_eq!(t.cached_frames(), 1);

    let pts = t.extract_points(0.5);
    assert!(!pts.is_empty());
    let mut found = false;
    for p in &pts {
        let i = [(p[0] / 2.0).floor() as i32, (p[1] / 2.0).floor() as i32, (p[2] / 2.0).floor() as i32];
        if let Some(n) = t.normal_at(i) {
            assert!(n[2] < -0.9, "normal {n:?} must face the camera");
            found = true;
            break;
        }
    }
    assert!(found, "no voxel normal found");

    let mut shifted = TsdfPose::identity();
    shifted.0[2][3] = 30.0;
    assert!(t.move_cached(0, &shifted));
    let r = t.raster(&k, &shifted, w, h, (100.0, 600.0));
    assert!((r[24 * w + 32] - 300.0).abs() < 3.0, "center depth {}", r[24 * w + 32]);

    assert!(t.remove_cached(0));
    assert_eq!(t.cached_frames(), 0);
    assert!(t.extract_points(0.5).is_empty());
}

#[test]
fn virtual_rescan_pipeline() {
    use volpe_recon::turntable::Turntable;
    use volpe_recon::virtualscan::VirtualScan;

    let model = fused_tsdf();
    let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
    let mut vs = VirtualScan::new(k, 64, 48, 2.0);
    vs.set_range((100.0, 600.0));
    vs.add_pose(Pose::identity());

    let cloud = vs.rescan_cloud(&model, 0.5);
    assert!(!cloud.is_empty());
    for p in &cloud.points {
        assert!((p[2] - 300.0).abs() < 3.0, "z {}", p[2]);
    }

    let back = VirtualScan::load(&vs.save()).unwrap();
    assert_eq!(vs, back);

    let tt = Turntable::new([0.0, 1.0, 0.0]).unwrap();
    vs.turntable_poses(&Pose::identity(), &tt, 4);
    let swept = vs.rescan(&model);
    let pts = swept.extract_points(0.1);
    assert!(!pts.is_empty());

    let mesh = Mesh { positions: pts, ..Default::default() };
    let mut buf = Vec::new();
    xyz::write(&mesh, &mut buf).unwrap();
    let round = xyz::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(round.positions.len(), mesh.positions.len());
}

#[test]
fn bow_place_recognition_pipeline() {
    use volpe_geom::fpfh;
    use volpe_recon::bow::{Database, Score, Vocabulary};
    use volpe_recon::slam::{Slam, SlamParams};

    let place = |cx: f32| {
        let pts: Vec<[f32; 3]> = (0..40)
            .map(|i| {
                let a = i as f32 * 0.3;
                [cx + a.cos() * 5.0, a.sin() * 5.0, 300.0 + (i % 5) as f32]
            })
            .collect();
        PointCloud::new(pts)
    };
    let fa = fpfh::fpfh(&place(0.0), 8.0, 33);
    let fb = fpfh::fpfh(&place(50.0), 8.0, 33);
    let mut training = fa.clone();
    training.extend(fb.clone());
    let vocab = Vocabulary::create(&training, 4, 2);
    assert!(vocab.words() >= 1);

    let mut db = Database::new(vocab);
    let ida = db.add(&fa);
    let idb = db.add(&fb);
    assert_eq!(db.len(), 2);
    let hits = db.query(&fa, 1, Score::L1);
    assert_eq!(hits[0].id, ida);
    assert!(hits[0].score < 1e-3, "self match score {}", hits[0].score);
    assert_ne!(ida, idb);

    let k = Intrinsics { fx: 300.0, fy: 300.0, cx: 32.0, cy: 24.0 };
    let mut slam = Slam::new(k, 64, 48, SlamParams::default());
    let depth = plane_depth(64, 48, 300.0);
    slam.process(&depth);
    assert!(!slam.keyframes.is_empty());
    let sv = Vocabulary::create(&slam.keyframe_features(), 4, 2);
    assert_eq!(slam.relocalize(&sv, &depth, Score::L1), Some(0));
}

#[test]
fn multigroup_batch_pipeline() {
    use volpe_recon::global::GlobalParams;
    use volpe_recon::multigroup::{self, MultiGroupParams};

    let mut pts = Vec::new();
    for i in 0..12 {
        pts.push([i as f32, 0.0, 0.0]);
    }
    for j in 1..12 {
        pts.push([0.0, j as f32, 0.0]);
    }
    for i in 1..8 {
        for j in 1..8 {
            pts.push([i as f32, j as f32, 0.3 * ((i * j) % 5) as f32]);
        }
    }
    let mut base = PointCloud::new(pts);
    base.normals = normals::estimate_normals(&base, 10);
    normals::orient_normals(&mut base, 10);

    let moved = |pose: &Pose| {
        let mut out = PointCloud::default();
        out.points = base.points.iter().map(|&p| {
            let q = pose.apply([p[0] as f64, p[1] as f64, p[2] as f64]);
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        out.normals = base.normals.iter().map(|&n| {
            let q = pose.apply_vec([n[0] as f64, n[1] as f64, n[2] as f64]);
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        out
    };
    let groups = vec![
        moved(&Pose::identity()),
        moved(&Pose::from_rodrigues_trans([0.0, 0.0, 0.15], [2.0, -1.0, 0.5])),
        moved(&Pose::from_rodrigues_trans([0.1, 0.0, -0.1], [-1.5, 1.0, 1.0])),
    ];
    let params = MultiGroupParams {
        global: GlobalParams { feature_radius: 2.0, match_thresh: 0.05, ..Default::default() },
        ..Default::default()
    };
    let r = multigroup::optimize(&groups, &params);
    assert_eq!(r.poses.len(), 3);
    assert!(r.error < 1e-3, "error {}", r.error);

    let merged = multigroup::merge(&groups, &r.poses);
    assert_eq!(merged.points.len(), groups.iter().map(|g| g.points.len()).sum::<usize>());
    let mesh = Mesh { positions: merged.points, ..Default::default() };
    let mut buf = Vec::new();
    xyz::write(&mesh, &mut buf).unwrap();
    let round = xyz::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(round.positions.len(), mesh.positions.len());
}

#[test]
fn sift_features_to_3d_registration_and_fusion() {
    use volpe_geom::linalg::{self, V3};
    use volpe_recon::icp::IcpParams;
    use volpe_recon::ransac::RansacParams;
    use volpe_recon::sift::{self, Keypoint, SiftParams};
    use volpe_recon::vmap::Intrinsics as VIntrinsics;

    let (w, h) = (128usize, 96usize);
    let k = VIntrinsics { fx: 300.0, fy: 300.0, cx: w as f64 / 2.0, cy: h as f64 / 2.0 };

    // textured grayscale image: a few Gaussian blobs over a faint ripple
    let centers = [(24.0f32, 24.0f32), (64.0, 30.0), (40.0, 72.0), (96.0, 84.0), (80.0, 56.0), (30.0, 96.0)];
    let mut img = vec![0.0f32; w * h];
    for y in 0..h {
        for x in 0..w {
            let (xf, yf) = (x as f32, y as f32);
            let mut v = 0.05 + 0.02 * (xf * 0.5).sin() * (yf * 0.5).cos();
            for &(cx, cy) in &centers {
                let d2 = (xf - cx) * (xf - cx) + (yf - cy) * (yf - cy);
                v += (-d2 / (2.0 * 16.0)).exp();
            }
            img[y * w + x] = v.min(1.0);
        }
    }
    let p = SiftParams { min_contrast: 0.01, ..Default::default() };
    let (kp, desc) = sift::detect_and_compute(&img, w, h, &p);
    assert!(kp.len() >= 4, "keypoints {}", kp.len());
    assert!(desc.iter().all(|d| d.len() == 128));

    // bumpy source surface and a known rigid motion to the target view
    let mut src_depth = vec![0.0f32; w * h];
    for y in 0..h {
        for x in 0..w {
            src_depth[y * w + x] = 300.0 + 3.0 * (x as f32 * 0.2).sin() * (y as f32 * 0.2).cos();
        }
    }
    let truth = Pose::from_rodrigues_trans([0.01, 0.02, -0.02], [3.0, 2.0, 1.0]);
    let project = |q: V3| -> (f32, f32) {
        ((k.fx * q[0] / q[2] + k.cx) as f32, (k.fy * q[1] / q[2] + k.cy) as f32)
    };
    let mut dense = Vec::new();
    for y in 0..h {
        for x in 0..w {
            let z = f64::from(src_depth[y * w + x]);
            let sp = [(x as f64 - k.cx) / k.fx * z, (y as f64 - k.cy) / k.fy * z, z];
            dense.push(truth.apply(sp));
        }
    }
    let mut dst_depth = vec![0.0f32; w * h];
    for &q in &dense {
        if q[2] <= 0.0 { continue; }
        let (uf, vf) = project(q);
        let (u, v) = (uf.round() as i64, vf.round() as i64);
        if u < 0 || v < 0 || u >= w as i64 || v >= h as i64 { continue; }
        let i = v as usize * w + u as usize;
        if dst_depth[i] == 0.0 || q[2] < f64::from(dst_depth[i]) {
            dst_depth[i] = q[2] as f32;
        }
    }

    let mut src_kp = Vec::new();
    let mut src_desc = Vec::new();
    let mut dst_kp = Vec::new();
    for (i, key) in kp.iter().enumerate() {
        let Some((sp, _)) = sift::cvt_uv_to_point_normal(&src_depth, w, h, &k, key.x, key.y) else { continue };
        let (u, v) = project(truth.apply(sp));
        if u < 1.0 || v < 1.0 || u >= (w - 1) as f32 || v >= (h - 1) as f32 { continue; }
        src_kp.push(*key);
        src_desc.push(desc[i].clone());
        dst_kp.push(Keypoint { x: u, y: v, scale: key.scale, orientation: key.orientation, response: key.response });
    }
    let dst_desc = src_desc.clone();
    assert!(src_kp.len() >= 4);

    let r = sift::ransac_match_3d(&src_kp, &src_desc, &src_depth, &dst_kp, &dst_desc, &dst_depth, w, h, &k, 0.9, &RansacParams::default())
        .expect("ransac 3d match");
    assert!(r.rmse < 1.0, "ransac rmse {}", r.rmse);
    let it = sift::iterative_match_3d(&src_kp, &src_desc, &src_depth, &dst_kp, &dst_desc, &dst_depth, w, h, &k, 0.9, &RansacParams::default(), &IcpParams { max_iter: 40, dist_thresh: 30.0, tol: 1e-7 })
        .expect("iterative 3d match");
    assert!(it.rmse < 1.0, "iterative rmse {}", it.rmse);
    for key in &src_kp {
        let sp = sift::cvt_uv_to_point_normal(&src_depth, w, h, &k, key.x, key.y).unwrap().0;
        let err = linalg::norm(linalg::sub(it.pose.apply(sp), truth.apply(sp)));
        assert!(err < 1.0, "pose error {err}");
    }

    // fuse the target depth and export the registered source cloud (cross-crate IO)
    let tk = Intrinsics { fx: k.fx as f32, fy: k.fy as f32, cx: k.cx as f32, cy: k.cy as f32 };
    let depth = DepthImage { width: w, height: h, data: &dst_depth };
    let mut tsdf = Tsdf::new(2.0);
    tsdf.integrate(&tk, &TsdfPose::identity(), &depth, (100.0, 600.0));
    let cloud = tsdf.extract_points(0.5);
    assert!(!cloud.is_empty(), "tsdf extraction empty");

    let registered: Vec<[f32; 3]> = src_kp.iter().filter_map(|key| {
        let (sp, _) = sift::cvt_uv_to_point_normal(&src_depth, w, h, &k, key.x, key.y)?;
        let q = it.pose.apply(sp);
        Some([q[0] as f32, q[1] as f32, q[2] as f32])
    }).collect();
    let mesh = Mesh { positions: registered, ..Default::default() };
    let mut buf = Vec::new();
    xyz::write(&mesh, &mut buf).unwrap();
    let round = xyz::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(round.positions.len(), mesh.positions.len());
}

#[test]
fn triangulation_to_mesh_io() {
    use volpe_geom::triangulate::{self, P2};
    // jittered grid, triangulate, lift to a z=0 mesh and roundtrip through IO
    let mut s = 987654321u64;
    let mut next = || {
        s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((s >> 33) as f64 / (1u64 << 31) as f64) - 0.5
    };
    let mut pts: Vec<P2> = Vec::new();
    for y in 0..5 {
        for x in 0..6 {
            pts.push([x as f64 + 0.25 * next(), y as f64 + 0.25 * next()]);
        }
    }
    let tris = triangulate::delaunay(&pts);
    assert!(!tris.is_empty(), "delaunay empty");
    let positions: Vec<[f32; 3]> = pts.iter().map(|p| [p[0] as f32, p[1] as f32, 0.0]).collect();
    let faces: Vec<[u32; 3]> = tris.iter().map(|t| [t[0] as u32, t[1] as u32, t[2] as u32]).collect();
    let mesh = Mesh { positions, faces, ..Default::default() };
    let mut buf = Vec::new();
    ply::write(&mesh, PlyFormat::BinaryLittleEndian, &mut buf).unwrap();
    let back = ply::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(back.positions.len(), mesh.positions.len());
    assert_eq!(back.faces.len(), mesh.faces.len());

    // CVT relaxes sites inside the unit square domain
    let domain = [[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]];
    let sites = [[1.0, 1.0], [3.0, 1.0], [1.0, 3.0], [3.0, 3.0], [2.0, 2.0]];
    let relaxed = triangulate::cvt(&sites, &domain, 20);
    assert_eq!(relaxed.len(), sites.len());
    for p in &relaxed {
        assert!(p[0] >= -1e-9 && p[0] <= 4.0 + 1e-9);
        assert!(p[1] >= -1e-9 && p[1] <= 4.0 + 1e-9);
    }
}

#[test]
fn shape_descriptors_match_across_pose() {
    use volpe_geom::fpfh::match_features;
    use volpe_geom::shape::{self, DEFAULT_LFSH_BINS, DEFAULT_SHOT_BINS};
    let mut pts = Vec::new();
    for i in 0..9 {
        for j in 0..9 {
            let x = i as f32 + 0.3 * ((i * 7 + j * 3) % 5) as f32 / 5.0;
            let y = j as f32 + 0.3 * ((i * 3 + j * 7) % 5) as f32 / 5.0;
            let z = 0.7 * (x * 0.6).sin() * (y * 0.4).cos();
            pts.push([x, y, z]);
        }
    }
    let mut c = PointCloud::new(pts);
    c.normals = normals::estimate_normals(&c, 10);
    normals::orient_normals(&mut c, 10);
    let r = linalg::quat_to_mat3(linalg::quat_from_axis_angle([0.2, 1.0, 0.3], 0.5));
    let mut m = PointCloud::default();
    m.points = c.points.iter().map(|&p| {
        let q = linalg::mat3_vec(&r, [p[0] as f64, p[1] as f64, p[2] as f64]);
        [q[0] as f32, q[1] as f32, q[2] as f32]
    }).collect();
    m.normals = c.normals.iter().map(|&n| {
        let q = linalg::mat3_vec(&r, [n[0] as f64, n[1] as f64, n[2] as f64]);
        [q[0] as f32, q[1] as f32, q[2] as f32]
    }).collect();

    let s0 = shape::shot(&c, 2.5, DEFAULT_SHOT_BINS);
    let s1 = shape::shot(&m, 2.5, DEFAULT_SHOT_BINS);
    let matches = match_features(&s0, &s1, 0.1);
    let correct = matches.iter().filter(|mm| mm.source == mm.target).count();
    assert!(matches.len() >= 15, "too few shot matches: {}", matches.len());
    assert!(correct as f32 / matches.len() as f32 > 0.8, "shot correct {correct}/{}", matches.len());

    let l0 = shape::lfsh(&c, 2.5, DEFAULT_LFSH_BINS);
    let l1 = shape::lfsh(&m, 2.5, DEFAULT_LFSH_BINS);
    for i in 0..c.len() {
        let d = volpe_geom::fpfh::feature_distance(&l0[i], &l1[i]);
        assert!(d < 1e-3, "lfsh point {i} distance {d}");
    }
}

#[test]
fn sdf_imprint_reconstruct_pipeline() {
    use volpe_geom::sdf::Sdf;
    use volpe_recon::poisson::{self, PoissonParams};

    // oriented sphere samples (fibonacci layout)
    let radius = 0.6f64;
    let count = 1500;
    let ga = std::f64::consts::PI * (3.0 - 5.0f64.sqrt());
    let mut points = Vec::new();
    let mut norms = Vec::new();
    for i in 0..count {
        let y = 1.0 - 2.0 * (i as f64 + 0.5) / count as f64;
        let r = (1.0 - y * y).max(0.0).sqrt();
        let th = ga * i as f64;
        let d = [r * th.cos(), y, r * th.sin()];
        points.push([(d[0] * radius) as f32, (d[1] * radius) as f32, (d[2] * radius) as f32]);
        norms.push([d[0] as f32, d[1] as f32, d[2] as f32]);
    }
    let cloud = PointCloud { points, normals: norms, colors: Vec::new() };

    // imprint into a signed distance field and check the sign convention
    let mut sdf = Sdf::new([-1.0; 3], [1.0; 3], 0.08);
    sdf.imprint(&cloud, 0.25);
    assert!(sdf.distance_at([0.5, 0.0, 0.0]) < 0.0, "just inside negative");
    assert!(sdf.distance_at([0.8, 0.0, 0.0]) > 0.0, "outside positive");

    // zero-level surface samples feed a generic Poisson reconstruction
    let surf = sdf.extract_surface(0.5);
    assert!(surf.len() > 100, "too few surface samples: {}", surf.len());
    assert!(surf.has_normals());
    let pts: Vec<[f64; 3]> = surf.points.iter()
        .map(|&p| [p[0] as f64, p[1] as f64, p[2] as f64]).collect();
    let nrm: Vec<[f64; 3]> = surf.normals.iter()
        .map(|&n| [n[0] as f64, n[1] as f64, n[2] as f64]).collect();
    for p in &pts {
        let rad = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
        assert!((rad - radius).abs() < 0.15, "surface radius off: {rad}");
    }
    let params = PoissonParams { resolution: 36, iterations: 200, ..Default::default() };
    let rec = poisson::reconstruct(&pts, &nrm, &params);
    assert!(rec.triangles.len() > 50, "reconstruct produced {} triangles", rec.triangles.len());
}

#[test]
fn offset_and_graphcut_pipeline() {
    use volpe_mesh::{graphcut, offset, split};
    let mesh = volpe_io::Mesh {
        positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        normals: None,
        colors: None,
        uvs: None,
        faces: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
    };
    let v0 = split::volume(&mesh);
    let grown = offset::uniform_approximate(&mesh, 0.1);
    assert!(split::volume(&grown) > v0, "outward offset grows volume");
    let shrunk = offset::uniform_approximate(&mesh, -0.05);
    assert!(split::volume(&shrunk) < v0, "inward offset shrinks volume");

    let fg = [0.0, 0.0, 100.0, 100.0];
    let bg = [100.0, 100.0, 0.0, 0.0];
    let labels = graphcut::segment_mesh(&mesh, &fg, &bg, 0.01);
    assert_eq!(labels, vec![true, true, false, false]);
}

#[test]
fn nonrigid_and_cage_pipeline() {
    use volpe_mesh::cage::{self, Cage};
    use volpe_recon::nonrigid::{self, NonRigidParams};

    // non-rigid registration recovers a smooth out-of-plane bend
    let mut src = Vec::new();
    for ix in 0..12 {
        for iy in 0..12 {
            let (x, y) = (ix as f32, iy as f32);
            src.push([x, y, 0.3 * (x * 0.4).sin() * (y * 0.4).cos()]);
        }
    }
    let source = PointCloud::new(src.clone());
    let mut dst = src.clone();
    for p in &mut dst {
        p[2] += 0.6 * (f64::from(p[0]) * 0.5).sin() as f32;
    }
    let target = PointCloud::new(dst);
    let tree = KdTree::new(&target.points);
    let rms = |pts: &[[f64; 3]]| -> f64 {
        let mut s = 0.0;
        for &p in pts {
            let j = tree.nearest([p[0] as f32, p[1] as f32, p[2] as f32]).unwrap();
            let q = target.points[j];
            let d = [p[0] - f64::from(q[0]), p[1] - f64::from(q[1]), p[2] - f64::from(q[2])];
            s += d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        }
        (s / pts.len() as f64).sqrt()
    };
    let before = rms(&src.iter().map(|&p| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]).collect::<Vec<_>>());
    let params = NonRigidParams { node_radius: 2.0, smoothness: 0.05, iterations: 12, ..Default::default() };
    let warped = nonrigid::register(&source, &target, &params);
    let after = rms(&warped);
    assert!(after < before * 0.35, "non-rigid before {before} after {after}");

    // cage deformation reproduces a rigid cage translation exactly
    let rest = Cage {
        vertices: vec![
            [-1.0, -1.0, -1.0], [1.0, -1.0, -1.0], [1.0, 1.0, -1.0], [-1.0, 1.0, -1.0],
            [-1.0, -1.0, 1.0], [1.0, -1.0, 1.0], [1.0, 1.0, 1.0], [-1.0, 1.0, 1.0],
        ],
        faces: vec![
            [0, 3, 2], [0, 2, 1], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
            [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
        ],
    };
    let mut moved = rest.clone();
    for v in &mut moved.vertices {
        v[0] += 1.5;
        v[2] -= 0.5;
    }
    let pts = [[0.0, 0.0, 0.0], [0.4, -0.2, 0.3]];
    let out = cage::deform(&rest, &pts, &moved);
    for (p, q) in pts.iter().zip(&out) {
        assert!((f64::from(q[0]) - f64::from(p[0]) - 1.5).abs() < 1e-5);
        assert!((f64::from(q[2]) - f64::from(p[2]) + 0.5).abs() < 1e-5);
    }
}

#[test]
fn settings_and_system_pipeline() {
    use volpe_core::settings::{Settings, Unit};
    use volpe_core::system::{Level, Logger, RunGuard, SystemInfo};

    let dir = std::env::temp_dir().join(format!("volpe-cov-shell-{}", std::process::id()));

    // typed settings persist and reload, including recent lists and unit
    let mut s = Settings::default();
    s.unit = Unit::Inch;
    s.language = "it".to_string();
    s.tsdf_resolution = 0.5;
    s.push_recent_file("/scan/a.ply");
    s.push_recent_file("/scan/b.ply");
    s.push_recent_project("/proj/one");
    let conf = dir.join("app.conf");
    s.save(&conf).unwrap();
    let back = Settings::load(&conf);
    assert_eq!(back.unit, Unit::Inch);
    assert_eq!(back.language, "it");
    assert_eq!(back.tsdf_resolution, 0.5);
    assert_eq!(back.recent_files[0], "/scan/b.ply");
    assert_eq!(back.recent_projects, vec!["/proj/one".to_string()]);
    assert!((back.unit.mm_per_unit() - 25.4).abs() < 1e-9);

    // logger writes a filtered, leveled line to disk
    let log = Logger::new(Level::Info).with_file(dir.join("app.log"));
    assert!(log.info("session started"));
    assert!(!log.debug("verbose"));
    let text = std::fs::read_to_string(dir.join("app.log")).unwrap();
    assert!(text.contains("INFO] session started"));

    // host facts and single-instance guard
    let info = SystemInfo::gather();
    assert!(info.cpu_count >= 1 && !info.os.is_empty());
    let lock = dir.join("app.lock");
    let guard = RunGuard::acquire(&lock).unwrap();
    assert!(RunGuard::acquire(&lock).is_err());
    drop(guard);
    assert!(!lock.exists());

    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn scene_tree_and_undo_pipeline() {
    use std::cell::RefCell;
    use std::rc::Rc;
    use volpe_core::scene::{ObjectKind, ObjectTree};
    use volpe_core::undo::{Command, CommandStack};

    struct AddMesh {
        tree: Rc<RefCell<ObjectTree>>,
        id: Option<u64>,
    }
    impl Command for AddMesh {
        fn redo(&mut self) {
            let id = self.tree.borrow_mut().add("scan", ObjectKind::Mesh, None);
            self.id = Some(id);
        }
        fn undo(&mut self) {
            if let Some(id) = self.id.take() {
                self.tree.borrow_mut().remove(id);
            }
        }
        fn label(&self) -> &str {
            "add mesh"
        }
    }

    let tree = Rc::new(RefCell::new(ObjectTree::new()));
    let mut stack = CommandStack::new(8);
    stack.execute(Box::new(AddMesh { tree: tree.clone(), id: None }));
    stack.execute(Box::new(AddMesh { tree: tree.clone(), id: None }));
    assert_eq!(tree.borrow().mesh_items().len(), 2);
    assert_eq!(stack.undo_label(), Some("add mesh"));

    assert!(stack.undo());
    assert_eq!(tree.borrow().mesh_items().len(), 1);
    assert!(stack.redo());
    assert_eq!(tree.borrow().mesh_items().len(), 2);

    // visibility and active selection on the tree
    let first = tree.borrow().mesh_items()[0];
    tree.borrow_mut().set_visible(first, false);
    tree.borrow_mut().set_active(Some(first));
    assert!(!tree.borrow().find(first).unwrap().visible);
    assert_eq!(tree.borrow().active(), Some(first));
}

#[test]
fn project_container_pipeline() {
    use volpe_core::settings::Settings;
    use volpe_mesh::project::{ObjectData, Project};

    // fuse a plane, mesh it, and persist it inside a project with settings
    let tsdf = fused_tsdf();
    let mesh = to_io_mesh(&tsdf.extract_mesh(0.5));
    assert!(!mesh.faces.is_empty());

    let mut settings = Settings::default();
    settings.language = "it".to_string();
    settings.tsdf_resolution = 0.5;
    settings.push_recent_project("/scan/demo.vproj");

    let mut project = Project::new("demo");
    project.settings_text = settings.to_text();
    let pose = Pose::from_rt(linalg::mat3_identity(), [1.0, 2.0, 3.0]);
    let id = project.add_mesh("fused", mesh.clone(), pose);

    let dir = std::env::temp_dir().join(format!("volpe-cov-project-{}", std::process::id()));
    let path = dir.join("demo.vproj");
    project.save(&path).unwrap();
    let back = Project::load(&path).unwrap();
    std::fs::remove_dir_all(&dir).unwrap();

    assert_eq!(back.name, "demo");
    let restored = Settings::parse(&back.settings_text);
    assert_eq!(restored.language, "it");
    assert_eq!(restored.tsdf_resolution, 0.5);
    assert_eq!(restored.recent_projects, vec!["/scan/demo.vproj".to_string()]);

    let obj = back.find(id).unwrap();
    assert_eq!(obj.pose.trans, [1.0, 2.0, 3.0]);
    match &obj.data {
        ObjectData::Mesh(m) => {
            assert_eq!(m.positions.len(), mesh.positions.len());
            assert_eq!(m.faces, mesh.faces);
        }
        _ => panic!("expected mesh"),
    }
}

#[test]
fn mesh_tools_pipeline() {
    use volpe_mesh::tools;

    let mesh = to_io_mesh(&fused_tsdf().extract_mesh(0.5));
    assert!(!mesh.faces.is_empty());

    // mirror across x then mirror back: geometry and winding restored
    let mirrored = tools::mirror(&mesh, [1.0, 0.0, 0.0]);
    assert_eq!(mirrored.faces.len(), mesh.faces.len());
    let back = tools::mirror(&mirrored, [1.0, 0.0, 0.0]);
    assert_eq!(back.positions, mesh.positions);
    assert_eq!(back.faces, mesh.faces);

    // reorient onto a face sampled from the mesh itself, normal to +z
    let face: Vec<linalg::V3> = mesh.positions[..3]
        .iter()
        .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
        .collect();
    let reoriented = tools::reorient(&mesh, &face, [0.0, 0.0, 1.0]).unwrap();
    assert_eq!(reoriented.positions.len(), mesh.positions.len());

    // point-level outlier removal on the extracted cloud
    let pts = fused_tsdf().extract_points(0.5);
    let cloud = PointCloud::new(pts);
    let cleaned = filters::statistical_outlier_removal(&cloud, 8, 1.0);
    assert!(cleaned.len() <= cloud.len());
}

#[test]
fn calib_store_pipeline() {
    use volpe_core::calib::CalibStore;

    let dir = std::env::temp_dir().join(format!("volpe-cov-calib-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let store = CalibStore::new(&dir);
    let text = "*DevID: JMM8***Type: fox\n\
        300 300 32 24 0 0 0 0 0 0 0 0 0 0 0\n\
        600 600 64 48 0 0 0 0 0 0 0 0 1 2 3\n";
    store.import("SN1", text).unwrap();
    store.import("SN2", text).unwrap();
    assert_eq!(store.list(), vec!["SN1".to_string(), "SN2".to_string()]);
    let calib = store.load("SN1").unwrap();
    assert_eq!(calib.point_camera().unwrap().fx, 300.0);
    assert_eq!(calib.rgb_camera().unwrap().fx, 600.0);
    assert!(store.get("absent").is_none());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn session_pipeline() {
    use volpe_core::session::{ScanKind, Session, SessionEvent, SessionState, SlamState};

    let mut s = Session::new();
    s.set_kind(ScanKind::Multi).unwrap();
    s.set_framerate(60).unwrap();
    s.enable_ring_light(true);
    s.start_preview().unwrap();
    s.set_slam(SlamState::Tracking);
    s.start_record().unwrap();
    for k in 0..5 {
        s.push_frame(300.0 + k as f32).unwrap();
    }
    assert_eq!(s.recorded(), 5);
    s.pause().unwrap();
    s.resume().unwrap();
    s.stop_record().unwrap();
    s.optimize().unwrap();
    s.finish().unwrap();
    assert_eq!(s.state(), SessionState::Done);
    let events = s.take_events();
    assert!(events.contains(&SessionEvent::RingLight(true)));
    assert!(events.iter().any(|e| matches!(e, SessionEvent::RecordProgress { frames: 5 })));
    assert!(events.contains(&SessionEvent::StateChanged(SessionState::Done)));
}

#[test]
fn device_save_pipeline() {
    use volpe_oneshot::device::{self, Code, DeviceFile, Element, RawCameraLine};

    let bits: Vec<i8> = (0..4 * 10).map(|k| ((k % 3) as i8) - 1).collect();
    let f = DeviceFile {
        point_size: (640, 480),
        rgb_size: (1280.0, 720.0),
        line3: (1, 0),
        line4: (0, 1),
        cameras: [RawCameraLine([600.0; 15]), RawCameraLine([0.0; 15]), RawCameraLine([1.5; 15])],
        elements: vec![Element { id: 1, a: 0.5, b: -2.0 }],
        code: Code { rows: 4, cols: 10, bits },
    };
    let text = device::save(&f);
    assert_eq!(device::parse(&text).unwrap(), f);
    let res = device::load(&text);
    assert_eq!(res.file.as_ref(), Some(&f));
}

#[test]
fn scan_range_pipeline() {
    use volpe_oneshot::decode::{triangulate, Calib, Decoded, ScanRange, Stripe};

    let calib = Calib { code: vec![0, 1, 2], fx: 600.0, fy: 600.0, cx: 320.0, cy: 240.0, offset: 40.0, proj_pitch: 13.5, proj_cx: 300.0 };
    let mut stripes = Vec::new();
    for (i, &z) in [200.0_f64, 300.0, 450.0].iter().enumerate() {
        let idx = i as i32;
        let up = calib.proj_cx + idx as f64 * calib.proj_pitch;
        let x = up + calib.fx * calib.offset / z;
        stripes.push(Stripe { x, phase: 0.0, symbol: 0, index: idx });
    }
    let xs: Vec<f64> = stripes.iter().map(|s| s.x).collect();
    let idxs: Vec<i32> = stripes.iter().map(|s| s.index).collect();
    let points = triangulate(&xs, &idxs, &calib, 480);
    let dec = Decoded { stripes, points };
    let gated = dec.gate(&ScanRange::new(250.0, 400.0), &calib, 480);
    assert_eq!(gated.points.len(), 1);
    assert!((gated.points[0][2] - 300.0).abs() < 1e-3);
    assert_eq!(gated.stripes.len(), gated.points.len());
}

#[test]
fn core_math_pipeline() {
    // public symmetric 4x4 eigen: a = v * diag(vals) * v^T
    let a = [[4.0, 1.0, 0.0, 0.0], [1.0, 3.0, 0.0, 0.0], [0.0, 0.0, 2.0, 0.5], [0.0, 0.0, 0.5, 1.0]];
    let (vals, vecs) = linalg::sym4_eigen(&a);
    for i in 0..4 {
        for j in 0..4 {
            let mut s = 0.0;
            for k in 0..4 {
                s += vecs[i][k] * vals[k] * vecs[j][k];
            }
            assert!((s - a[i][j]).abs() < 1e-9);
        }
    }

    // public ICP normal-equation accumulator on a pure-translation correspondence
    let mut sys = linalg::IcpSystem::new();
    sys.add([0.0, 0.0, 5.0], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
    assert_eq!(sys.count(), 1);
    assert!((sys.matrix()[5][5] - 1.0).abs() < 1e-12);
    assert!((sys.rhs()[5] + 5.0).abs() < 1e-12);

    // recon absolute orientation delegates to the public eigen solver
    let truth = Pose::from_rodrigues_trans([0.02, -0.01, 0.03], [4.0, -3.0, 6.0]);
    let dst: Vec<linalg::V3> = (0..30)
        .map(|i| {
            let t = i as f64;
            [t - 15.0, (t * 0.7).sin() * 8.0, 300.0 + (t * 0.3).cos() * 5.0]
        })
        .collect();
    let src: Vec<linalg::V3> = dst.iter().map(|&q| truth.inverse().apply(q)).collect();
    let got = volpe_recon::ransac::absolute_orientation(&src, &dst).unwrap();
    for &s in &src {
        let g = got.apply(s);
        let w = truth.apply(s);
        for i in 0..3 {
            assert!((g[i] - w[i]).abs() < 1e-6, "got {g:?} want {w:?}");
        }
    }
}

#[test]
fn correspondence_finding_pipeline() {
    use volpe_geom::corres::{find_point_correspondences, MatchParams};

    let target: Vec<[f32; 3]> = (0..40)
        .map(|i| {
            let u = (i % 8) as f32;
            let v = (i / 8) as f32;
            [u * 2.0, v * 2.0, 0.0]
        })
        .collect();
    let shift = [0.3_f32, -0.2, 0.1];
    let source: Vec<[f32; 3]> = target.iter().map(|&q| [q[0] + shift[0], q[1] + shift[1], q[2] + shift[2]]).collect();
    let p = MatchParams { max_dist: 1.0, min_normal_dot: -1.0, mutual: true };
    let pairs = find_point_correspondences(&source, &target, None, None, &p);
    assert_eq!(pairs.len(), target.len());
    // every match is the identity index and recovers the known shift
    let mut mean = [0.0_f32; 3];
    for (i, j) in &pairs {
        assert_eq!(i, j);
        for k in 0..3 {
            mean[k] += source[*i][k] - target[*j][k];
        }
    }
    for k in 0..3 {
        mean[k] /= pairs.len() as f32;
        assert!((mean[k] - shift[k]).abs() < 1e-5, "mean {mean:?} shift {shift:?}");
    }
}

#[test]
fn core_io_pipeline() {
    use volpe_io::image::{self, Image};
    use volpe_io::json::{self, Camera, MatchInfo, Pose};

    // raster image round-trip across the codec (16-bit RGB)
    let mut img = Image::new(4, 3, 3, 65535);
    for (i, s) in img.samples.iter_mut().enumerate() {
        *s = ((i * 7919) % 65536) as u16;
    }
    let mut bytes = Vec::new();
    image::write(&img, &mut bytes).unwrap();
    assert_eq!(image::read(&bytes[..]).unwrap(), img);

    // camera + pose JSON round-trip
    let cam = Camera { fx: 512.0, fy: 512.0, cx: 320.0, cy: 240.0, width: 640, height: 480 };
    let mut cb = Vec::new();
    json::write_camera(&cam, &mut cb).unwrap();
    assert_eq!(json::read_camera(&cb[..]).unwrap(), cam);
    let pose = Pose { rotation: [1.0, 0.0, 0.0, 0.0], translation: [1.0, 2.0, 3.0] };
    let mut pb = Vec::new();
    json::write_pose(&pose, &mut pb).unwrap();
    assert_eq!(json::read_pose(&pb[..]).unwrap(), pose);

    // correspondences serialized as a match record survive a round-trip
    use volpe_geom::corres::{find_point_correspondences, MatchParams};
    let target: Vec<[f32; 3]> = (0..16).map(|i| [(i % 4) as f32, (i / 4) as f32, 0.0]).collect();
    let source = target.clone();
    let pairs = find_point_correspondences(&source, &target, None, None, &MatchParams::default());
    let m = MatchInfo { pairs: pairs.iter().map(|&(i, j)| [i, j]).collect() };
    let mut mb = Vec::new();
    json::write_match(&m, &mut mb).unwrap();
    assert_eq!(json::read_match(&mb[..]).unwrap(), m);
}

#[test]
fn core_filters_pipeline() {
    use volpe_mesh::views::{depth_image, Camera};
    use volpe_recon::{gradient, vmap};

    // a fronto-parallel quad at 300 mm rasterizes to a depth image
    let mesh = Mesh {
        positions: vec![[-30.0, -30.0, 300.0], [30.0, -30.0, 300.0], [30.0, 30.0, 300.0], [-30.0, 30.0, 300.0]],
        normals: None,
        colors: None,
        uvs: None,
        faces: vec![[0, 1, 2], [0, 2, 3]],
    };
    let cam = Camera { fx: 200.0, fy: 200.0, cx: 50.0, cy: 50.0, width: 100, height: 100, pose: Pose::identity() };
    let depth = depth_image(&mesh, &cam);
    assert!((depth[50 * 100 + 50] - 300.0).abs() < 0.5);

    // the depth image back-projects onto the quad plane through a vertex map
    let k = vmap::Intrinsics { fx: 200.0, fy: 200.0, cx: 50.0, cy: 50.0 };
    let frame = vmap::Frame::from_depth(&depth, 100, 100, k);
    let i = 50 * 100 + 50;
    assert!(frame.valid[i]);
    assert!((frame.vertices[i][2] - 300.0).abs() < 0.5);
    assert!(frame.vertices[i][0].abs() < 1.0 && frame.vertices[i][1].abs() < 1.0);

    // Sobel gradients are flat inside the quad and strong at its depth edge
    let g = gradient::sobel(&depth, 100, 100);
    assert!(g.magnitude[i] < 1.0, "interior {}", g.magnitude[i]);
    let peak = g.magnitude.iter().cloned().fold(0.0f32, f32::max);
    assert!(peak > 100.0, "edge peak {peak}");
}

#[test]
fn colorize_pipeline() {
    use volpe_recon::colorize::colorize_points;
    use volpe_recon::vmap::Intrinsics as ReconK;

    // 4x4 RGB ramp: red = x*80, green = y*80, blue 40
    let mut rgb = Vec::new();
    for y in 0..4u8 {
        for x in 0..4u8 {
            rgb.extend_from_slice(&[x * 80, y * 80, 40]);
        }
    }
    let k = ReconK { fx: 100.0, fy: 100.0, cx: 0.0, cy: 0.0 };
    let pts: Vec<[f64; 3]> = vec![[0.0, 0.0, 200.0], [2.0, 0.0, 200.0], [0.0, 2.0, 200.0], [2.0, 2.0, 200.0]];
    let colored = colorize_points(&pts, &k, &Pose::identity(), &rgb, 4, 4);
    let colors: Vec<[u8; 3]> = colored.iter().map(|c| c.unwrap()).collect();
    assert_eq!(colors, vec![[0, 0, 40], [80, 0, 40], [0, 80, 40], [80, 80, 40]]);

    // colored point cloud survives a binary PLY round-trip
    let mesh = Mesh {
        positions: pts.iter().map(|p| [p[0] as f32, p[1] as f32, p[2] as f32]).collect(),
        normals: None,
        colors: Some(colors),
        uvs: None,
        faces: vec![],
    };
    let mut buf = Vec::new();
    ply::write(&mesh, PlyFormat::BinaryLittleEndian, &mut buf).unwrap();
    let back = ply::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(back.colors, mesh.colors);
    assert_eq!(back.positions, mesh.positions);
}

#[test]
fn decode_quality_toggles_pipeline() {
    let code = decode::de_bruijn_z3(4);
    let pitch = 13.5;
    let (w, h) = (1280, 240);
    let gray = striped_frame(&code, 15, pitch, w, h);
    let calib = DecodeCalib {
        code: code.clone(),
        fx: 600.0,
        fy: 600.0,
        cx: 640.0,
        cy: 120.0,
        offset: 40.0,
        proj_pitch: pitch,
        proj_cx: 600.0,
    };
    let p = DecodeParams { bead_min: 15.5, bead_max: 16.5, bead_step: 0.05, ..Default::default() };

    let full = decode::decode_with(&gray, w, h, &calib, &p, &decode::Quality::default()).unwrap();
    let sparse_q = decode::Quality { sparse: 2, accurate: false, ..Default::default() };
    let sparse = decode::decode_with(&gray, w, h, &calib, &p, &sparse_q).unwrap();
    assert_eq!(sparse.stripes.len(), (full.stripes.len() + 1) / 2);
    assert!(sparse.stripes.iter().all(|s| s.x == s.x.round()));
    assert!(!sparse.points.is_empty());

    // sparse decoded cloud flows through geometry filtering and XYZ IO
    let cloud = PointCloud::new(sparse.points.clone());
    let down = filters::voxel_grid_filter(&cloud, 2.0);
    assert!(down.len() <= cloud.len());
    let mesh = Mesh {
        positions: sparse.points.clone(),
        normals: None,
        colors: None,
        uvs: None,
        faces: vec![],
    };
    let mut buf = Vec::new();
    xyz::write(&mesh, &mut buf).unwrap();
    let back = xyz::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(back.positions.len(), mesh.positions.len());
}

#[test]
fn decode_raster_depth_pipeline() {
    use volpe_io::image::{self, Image};
    let code = decode::de_bruijn_z3(4);
    let pitch = 13.5;
    let (w, h) = (1280, 240);
    let gray = striped_frame(&code, 15, pitch, w, h);
    let calib = DecodeCalib {
        code: code.clone(),
        fx: 600.0,
        fy: 600.0,
        cx: 640.0,
        cy: 120.0,
        offset: 40.0,
        proj_pitch: pitch,
        proj_cx: 600.0,
    };
    let p = DecodeParams { bead_min: 15.5, bead_max: 16.5, bead_step: 0.05, ..Default::default() };
    let dec = decode::decode(&gray, w, h, &calib, &p).unwrap();
    assert!(!dec.points.is_empty());

    // rasterize the decoded points to a depth image, then store it via the raster codec
    let depth = dec.raster_depth(w, h, &calib);
    let mut img = Image::new(w, h, 1, 65535);
    for (i, &z) in depth.iter().enumerate() {
        img.samples[i] = z.round().min(65535.0) as u16;
    }
    let mut bytes = Vec::new();
    image::write(&img, &mut bytes).unwrap();
    let back = image::read(&bytes[..]).unwrap();
    assert_eq!(back, img);

    let filled = back.samples.iter().filter(|&&s| s > 0).count();
    assert_eq!(filled, dec.points.len());
    let mid = h / 2;
    for y in 0..h {
        if y == mid {
            continue;
        }
        assert!(back.samples[y * w..(y + 1) * w].iter().all(|&s| s == 0));
    }
}

#[test]
fn fourpcs_and_posegraph_variants_pipeline() {
    use volpe_recon::global::{self, FourpcsParams};
    use volpe_recon::posegraph::{self, Edge};

    let mut pts = Vec::new();
    for i in 0..12 {
        pts.push([i as f32, 0.0, 0.0]);
    }
    for j in 1..12 {
        pts.push([0.0, j as f32, 0.0]);
    }
    for i in 1..8 {
        for j in 1..8 {
            pts.push([i as f32, j as f32, 0.3 * ((i * j) % 5) as f32]);
        }
    }
    let mut base = PointCloud::new(pts);
    base.normals = normals::estimate_normals(&base, 10);
    normals::orient_normals(&mut base, 10);

    let truth = Pose::from_rodrigues_trans([0.0, 0.0, 0.2], [3.0, -2.0, 1.0]);
    let mut dst = PointCloud::default();
    dst.points = base.points.iter().map(|&p| {
        let q = truth.apply([p[0] as f64, p[1] as f64, p[2] as f64]);
        [q[0] as f32, q[1] as f32, q[2] as f32]
    }).collect();
    dst.normals = base.normals.iter().map(|&n| {
        let q = truth.apply_vec([n[0] as f64, n[1] as f64, n[2] as f64]);
        [q[0] as f32, q[1] as f32, q[2] as f32]
    }).collect();

    // pose-free 4PCS registration recovers the known transform
    let r = global::fourpcs(&base, &dst, &FourpcsParams { delta: 1.0, ..Default::default() })
        .expect("4pcs registration");
    let mut max_err = 0.0f64;
    for &q in &base.points {
        let qd = [q[0] as f64, q[1] as f64, q[2] as f64];
        max_err = max_err.max(linalg::norm(linalg::sub(r.pose.apply(qd), truth.apply(qd))));
    }
    assert!(max_err < 0.5, "4pcs error {max_err}");

    // fuse the two scans into one frame, downsample and round-trip through xyz
    let mut aligned = PointCloud::default();
    aligned.points = base.points.iter().map(|&p| {
        let q = r.pose.apply([p[0] as f64, p[1] as f64, p[2] as f64]);
        [q[0] as f32, q[1] as f32, q[2] as f32]
    }).collect();
    let mut fused = PointCloud::default();
    fused.points = dst.points.iter().chain(aligned.points.iter()).copied().collect();
    let down = filters::voxel_grid_filter(&fused, 1.5);
    assert!(!down.points.is_empty());
    assert!(down.points.len() <= fused.points.len());
    let mesh = Mesh { positions: down.points, ..Default::default() };
    let mut buf = Vec::new();
    xyz::write(&mesh, &mut buf).unwrap();
    let round = xyz::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(round.positions.len(), mesh.positions.len());

    // pose-graph variants: connected components, outlier pruning, group reweight
    let ring: Vec<Pose> = (0..6)
        .map(|i| {
            let a = i as f64 * 0.4;
            Pose::from_rodrigues_trans([0.0, 0.0, a], [a.cos() * 100.0, a.sin() * 100.0, 200.0])
        })
        .collect();
    let mut edges = Vec::new();
    for i in 0..6 {
        let j = (i + 1) % 6;
        edges.push(Edge { i, j, measure: posegraph::relative(&ring[i], &ring[j]), weight: 1.0 });
    }
    let comps = posegraph::connected_groups(8, &edges);
    assert_eq!(comps.len(), 3, "components {comps:?}");
    assert_eq!(comps.iter().find(|v| v.contains(&0)).unwrap(), &vec![0, 1, 2, 3, 4, 5]);
    assert_eq!(comps.iter().find(|v| v.contains(&6)).unwrap(), &vec![6]);
    assert_eq!(comps.iter().find(|v| v.contains(&7)).unwrap(), &vec![7]);

    edges.push(Edge { i: 0, j: 3, measure: Pose::from_rodrigues_trans([1.0, 0.5, -0.7], [50.0, -40.0, 30.0]), weight: 1.0 });
    let mut poses = ring.clone();
    for i in 1..6 {
        poses[i] = poses[i].compose(&Pose::from_rodrigues_trans([0.05, -0.04, 0.06], [3.0, -2.0, 4.0]));
    }
    let e = posegraph::optimize_pruned(&mut poses, &edges, 50, 20.0);
    assert!(e < 1e-6, "pruned error {e}");

    let groups = vec![0, 0, 0, 1, 1, 1];
    let mut gposes = ring.clone();
    for i in 1..6 {
        gposes[i] = gposes[i].compose(&Pose::from_rodrigues_trans([0.03, 0.02, -0.05], [2.0, 1.0, -3.0]));
    }
    let ge = posegraph::optimize_groups(&mut gposes, &edges[..6], &groups, 60, 2.0, 1.0);
    assert!(ge < 1e-6, "group error {ge}");
}

#[test]
fn feature_tracker_map_to_mesh_pipeline() {
    use volpe_geom::linalg::{self, V3};
    use volpe_recon::tracker::{need_keyframe, Tracker, TrackerParams};
    use volpe_tsdf::Intrinsics as ReconK;

    let k = ReconK { fx: 500.0, fy: 500.0, cx: 320.0, cy: 240.0 };
    let proj = |pose: &Pose, p: V3| -> [f64; 2] {
        let pc = pose.apply(p);
        [
            f64::from(k.fx) * pc[0] / pc[2] + f64::from(k.cx),
            f64::from(k.fy) * pc[1] / pc[2] + f64::from(k.cy),
        ]
    };
    let look_at = |c: V3, target: V3| -> Pose {
        let f = linalg::normalize(linalg::sub(target, c));
        let r = linalg::normalize(linalg::cross([0.0, 1.0, 0.0], f));
        let u = linalg::cross(f, r);
        let rot = [r, u, f];
        let trans = linalg::scale(linalg::mat3_vec(&rot, c), -1.0);
        Pose::from_rt(rot, trans)
    };

    let target = [0.0, 0.0, 4.5];
    let mut truth = Vec::new();
    for ix in -1i32..=1 {
        for iy in -1i32..=1 {
            for iz in 0i32..=2 {
                let (x, y, z) = (f64::from(ix), f64::from(iy), f64::from(iz));
                truth.push([
                    x * 1.1 + 0.15 * y,
                    y * 0.9 - 0.1 * z,
                    3.5 + z * 0.9 + 0.2 * x * y + 0.12 * x * z,
                ]);
            }
        }
    }
    let p0 = look_at([0.0, 0.0, 0.0], target);
    let p1 = look_at([2.6, 0.9, 0.4], target);
    let p2 = look_at([-2.3, -1.1, 0.7], target);

    // Bootstrap a sparse map by two-view triangulation.
    let mut tr = Tracker::new(k, TrackerParams::default());
    let f0 = tr.add_keyframe(p0);
    let f1 = tr.add_keyframe(p1);
    for &p in &truth {
        let id = tr.triangulate(f0, proj(&p0, p), f1, proj(&p1, p)).unwrap();
        let d = linalg::norm(linalg::sub(tr.points[id], p));
        assert!(d < 1e-6, "triangulation drift {d}");
    }
    assert_eq!(tr.points.len(), truth.len());

    // Localize a third camera against the map by reprojection refinement (PnP).
    let f2 = tr.add_keyframe(p2);
    let mut matched = Vec::new();
    for id in 0..tr.points.len() {
        let uv = proj(&p2, tr.points[id]);
        tr.observe(f2, id, uv);
        matched.push((id, uv));
    }
    let (r, t) = p2.to_rodrigues_trans();
    let init = Pose::from_rodrigues_trans(
        [r[0] + 0.02, r[1] - 0.03, r[2] + 0.015],
        [t[0] + 0.08, t[1] - 0.06, t[2] + 0.05],
    );
    let recovered = tr.track(&matched, &init).unwrap();
    for &p in &truth {
        let d = linalg::norm(linalg::sub(recovered.apply(p), p2.apply(p)));
        assert!(d < 1e-3, "PnP pose drift {d}");
    }

    // Gauge-fixed bundle adjustment over the whole map. Pose 0 and the depth of
    // map point 0 stay at truth, anchoring the rigid and scale gauges.
    tr.poses[f2] = init;
    for (i, p) in tr.points.iter_mut().enumerate().skip(1) {
        let j = 0.01 * f64::from(i as i32 % 5 - 2);
        p[0] += 0.05 + j;
        p[1] -= 0.04 - j;
        p[2] += 0.06 + 0.5 * j;
    }
    let before = tr.rmse();
    let cost = tr.optimize();
    let after = tr.rmse();
    assert!(after < before * 1e-3, "BA rmse {before} -> {after}");
    assert!(cost < 1e-6, "BA cost {cost}");
    for (i, &p) in truth.iter().enumerate() {
        let d = linalg::norm(linalg::sub(tr.points[i], p));
        assert!(d < 1e-3, "BA point drift {d}");
    }

    // Keyframe insertion policy: weak tracking or a sharp match-count drop.
    assert!(need_keyframe(5, 20, 8, 0.9));
    assert!(!need_keyframe(20, 20, 8, 0.9));
    assert!(need_keyframe(10, 20, 8, 0.9));

    // The sparse map exports through the shared IO path.
    let mesh = Mesh {
        positions: tr.points.iter().map(|&p| [p[0] as f32, p[1] as f32, p[2] as f32]).collect(),
        ..Default::default()
    };
    let mut buf = Vec::new();
    xyz::write(&mesh, &mut buf).unwrap();
    let round = xyz::read(std::io::BufReader::new(buf.as_slice())).unwrap();
    assert_eq!(round.positions.len(), truth.len());
}

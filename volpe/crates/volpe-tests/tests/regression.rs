//! Regression tests of file, mesh, network and turntable features.

use volpe_cli::{
    align_meshes, inspect_mesh, measure_mesh, process_mesh, read_mesh, write_mesh, AlignArgs,
    AlignMethodCli, MeasureArgs, ProcessArgs,
};
use volpe_core::lan_transfer::LanReceiver;
use volpe_core::turntable::{AccessoryController, MotionController, Transport, TurntableError};
use volpe_io::Mesh;
use volpe_mesh::{holes, measure, select, smooth, tools};

struct ScriptedTransport {
    rx: Vec<Vec<u8>>,
    tx: Vec<Vec<u8>>,
}

impl ScriptedTransport {
    fn new(replies: &[&[u8]]) -> Self {
        Self { rx: replies.iter().map(|s| s.to_vec()).collect(), tx: Vec::new() }
    }
}

impl Transport for ScriptedTransport {
    fn write_all(&mut self, data: &[u8]) -> Result<(), TurntableError> {
        self.tx.push(data.to_vec());
        Ok(())
    }
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, TurntableError> {
        if self.rx.is_empty() {
            return Ok(0);
        }
        let next = self.rx.remove(0);
        let n = next.len().min(buf.len());
        buf[..n].copy_from_slice(&next[..n]);
        Ok(n)
    }
}

#[test]
fn motion_and_accessory_protocol_roundtrip() {
    let t = ScriptedTransport::new(&[
        b"OK STATUS,TgtVel:6.0,ActVel:5.8,Angle:45.0,TgtPos:90.0,PWM:100,Volt:11.9\n",
        b"OK PV,90.0,12.0\n",
    ]);
    let mut mc = MotionController::new(t);
    let st = mc.status().unwrap();
    assert!((st.angle - 45.0).abs() < 1e-6);
    mc.move_to(90.0, 12.0).unwrap();

    let t2 = ScriptedTransport::new(&[b"OK\n", b"OK\n"]);
    let mut ac = AccessoryController::new(t2);
    ac.set_gpio(1, true).unwrap();
    ac.volume_up().unwrap();
}

#[test]
fn lan_transfer_roundtrip_and_traversal_guard() {
    let dir = std::env::temp_dir().join(format!("volpe-cov-lan-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let rx = LanReceiver::bind("127.0.0.1:0", dir.clone()).unwrap();
    let addr = rx.local_addr().unwrap();
    let h = std::thread::spawn(move || rx.accept_one());
    LanReceiver::connect_send(addr, &[("scan.ply", b"ply\n")]).unwrap();
    let rep_recv = h.join().unwrap().unwrap();
    assert_eq!(rep_recv.received_files, vec![dir.join("scan.ply")]);
    assert_eq!(rep_recv.bytes_written, 4);
    assert!(dir.join("scan.ply").exists());

    // Traversal must be rejected both on sender and directly on raw wire packets in receive_stream.
    let rx2 = LanReceiver::bind("127.0.0.1:0", dir.clone()).unwrap();
    let addr2 = rx2.local_addr().unwrap();
    let h2 = std::thread::spawn(move || rx2.accept_one());
    assert!(LanReceiver::connect_send(addr2, &[("../escape.ply", b"bad")]).is_err());
    let rep2 = h2.join().unwrap().unwrap();
    assert!(rep2.received_files.is_empty());

    let mut malicious = Vec::new();
    let bad_name = b"../escape.ply";
    malicious.extend_from_slice(&volpe_core::lan_transfer::CMD_FILE_CHUNK.to_be_bytes());
    malicious.extend_from_slice(&(bad_name.len() as u16).to_be_bytes());
    malicious.extend_from_slice(&3u32.to_be_bytes());
    malicious.extend_from_slice(&3u64.to_be_bytes());
    malicious.extend_from_slice(&0u64.to_be_bytes());
    malicious.extend_from_slice(bad_name);
    malicious.extend_from_slice(b"bad");
    assert!(volpe_core::lan_transfer::receive_stream(&mut std::io::Cursor::new(malicious), &dir).is_err());
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn mesh_holes_smooth_transforms_and_measurements() {
    // Open tetrahedron box missing base face: fill_curved closes it.
    let mut m = Mesh {
        positions: vec![[0.0, 0.0, 1.0], [2.0, 0.0, 1.0], [1.0, 2.0, 1.0], [1.0, 1.0, 3.0]],
        faces: vec![[0, 3, 1], [1, 3, 2], [2, 3, 0]],
        ..Default::default()
    };
    assert_eq!(holes::fill_curved(&mut m, 6), 1);
    assert_eq!(m.faces.len(), 4);

    // Pinned smooth preserves boundary vertices.
    let mut grid = Mesh {
        positions: vec![[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [2.0, 2.0, 0.0], [0.0, 2.0, 0.0], [1.0, 1.0, 1.0]],
        faces: vec![[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]],
        ..Default::default()
    };
    let corners_before = grid.positions[0..4].to_vec();
    smooth::taubin_pinned(&mut grid, 4, 0.33, -0.34, true);
    assert_eq!(&grid.positions[0..4], &corners_before[..]);
    assert!(grid.positions[4][2] < 1.0);

    // 6-axis transform + drop to floor.
    let moved = tools::transform_6axis(&grid, [0.0, 0.0, 90.0], [0.0, 0.0, 5.0]);
    let (_, hi_before) = measure::bounding_box(&moved).unwrap();
    assert!(hi_before[2] > 5.0);
    let dropped = tools::drop_to_floor(&moved);
    let (lo_after, _) = measure::bounding_box(&dropped).unwrap();
    assert!(lo_after[2].abs() < 1e-4);

    // extract_any_vertex includes touching faces.
    let sel = vec![false, false, false, false, true];
    let touched = select::extract_any_vertex(&grid, &sel);
    assert_eq!(touched.faces.len(), 4);

    // Measurement primitives.
    let deg = measure::angle_deg([1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    assert!((deg - 90.0).abs() < 1e-6);
    assert!((measure::polyline_length(&[[0.0, 0.0, 0.0], [3.0, 0.0, 0.0], [3.0, 4.0, 0.0]]) - 7.0).abs() < 1e-6);
    assert!((measure::point_to_plane_distance([0.0, 0.0, 5.0], [0.0, 0.0, 2.0], [0.0, 0.0, 1.0]) - 3.0).abs() < 1e-6);
}

#[test]
fn cli_process_align_measure_and_info_roundtrip() {
    let dir = std::env::temp_dir().join(format!("volpe-cov-cli-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    // Closed box shifted to z in [5, 7].
    let src = dir.join("box.ply");
    let box_mesh = Mesh {
        positions: vec![
            [0.0, 0.0, 5.0], [2.0, 0.0, 5.0], [2.0, 2.0, 5.0], [0.0, 2.0, 5.0],
            [0.0, 0.0, 7.0], [2.0, 0.0, 7.0], [2.0, 2.0, 7.0], [0.0, 2.0, 7.0],
        ],
        faces: vec![
            [0, 2, 1], [0, 3, 2],
            [4, 5, 6], [4, 6, 7],
            [0, 1, 5], [0, 5, 4],
            [1, 2, 6], [1, 6, 5],
            [2, 3, 7], [2, 7, 6],
            [3, 0, 4], [3, 4, 7],
        ],
        ..Default::default()
    };
    write_mesh(&src, &box_mesh).unwrap();

    let info = inspect_mesh(&src).unwrap();
    assert_eq!(info.vertices, 8);
    assert_eq!(info.faces, 12);
    assert_eq!(info.boundary_edges, 0);
    assert!((info.volume_mm3 - 8.0).abs() < 1e-3);

    let out = dir.join("dropped.ply");
    let proc_rep = process_mesh(&ProcessArgs {
        input: src.clone(),
        output: out.clone(),
        outliers: false,
        poisson: false,
        detail: None,
        islands_ratio: None,
        fill_holes: None,
        curved_holes: false,
        smooth_iters: Some(1),
        pin_boundary: true,
        simplify_faces: None,
        drop_floor: true,
        weld_tol: None,
    })
    .unwrap();
    assert_eq!(proc_rep.faces, 12);
    let dropped = read_mesh(&out).unwrap();
    let (lo, _) = measure::bounding_box(&dropped).unwrap();
    assert!(lo[2].abs() < 1e-3);

    let mrep = measure_mesh(&MeasureArgs {
        input: src.clone(),
        section_plane: Some(([1.0, 1.0, 6.0], [0.0, 0.0, 1.0])),
        thickness: true,
        curvature: true,
    })
    .unwrap();
    assert_eq!(mrep.section_loops, Some(1));
    assert!((mrep.section_area_mm2.unwrap() - 4.0).abs() < 0.05);
    assert!(mrep.thickness_min_max_mean.is_some());
    assert!(mrep.curvature_mean_max_abs.is_some());

    // Self-alignment check on dense curved surface (cylinder patch).
    let mut dense_pos = Vec::new();
    let mut dense_faces = Vec::new();
    for iy in 0..8 {
        for ix in 0..8 {
            let x = ix as f32 * 4.0;
            let y = iy as f32 * 4.0;
            let z = 3.0 * (x * 0.25).sin() + 2.0 * (y * 0.2).cos();
            dense_pos.push([x, y, z]);
        }
    }
    for iy in 0..7u32 {
        for ix in 0..7u32 {
            let a = iy * 8 + ix;
            dense_faces.push([a, a + 1, a + 8]);
            dense_faces.push([a + 1, a + 9, a + 8]);
        }
    }
    let patch_a = dir.join("patch_a.ply");
    let patch_b = dir.join("patch_b.ply");
    let patch_mesh = Mesh { positions: dense_pos, faces: dense_faces, ..Default::default() };
    write_mesh(&patch_a, &patch_mesh).unwrap();
    let moved_patch = tools::transform_6axis(&patch_mesh, [0.0, 0.0, 8.0], [1.5, -1.0, 0.5]);
    write_mesh(&patch_b, &moved_patch).unwrap();
    let aligned_out = dir.join("aligned.ply");
    let arep = align_meshes(&AlignArgs {
        fixed: patch_a,
        moving: patch_b,
        method: AlignMethodCli::Fpfh,
        radius: 6.0,
        refine: true,
        output: Some(aligned_out.clone()),
        merge: false,
    })
    .unwrap();
    assert!(arep.rmse < 1.5, "rmse {}", arep.rmse);
    assert!(aligned_out.exists());

    std::fs::remove_dir_all(&dir).unwrap();
}

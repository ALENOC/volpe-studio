//! Operations behind the `volpe` command line, shared with the MCP server.
//!
//! Every operation returns a plain report struct; printing belongs to the front end.

pub mod ops;
pub mod quality;
pub mod reconstruct;

pub use ops::{
    align_meshes, check_scan, clean_scan, complete_scan, inspect_mesh, repair_scans, measure_mesh, process_mesh, AlignArgs, AlignMethodCli,
    AlignReportCli, InfoReport, MeasureArgs, MeasureReport, ProcessArgs,
};

use std::fs::File;
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::path::{Path, PathBuf};

use volpe_core::device::DeviceType;
use volpe_core::sonix::{FOX_CAMERA_A_PID, FOX_CAMERA_B_PID, SONIX_VID};
use volpe_device::v4l2::V4l2Source;
use volpe_device::{process, FrameSource, Pairer, Side};
use volpe_io::{obj, ply, stl, xyz, Mesh};
use volpe_oneshot::{decode::ScanRange, device, fox, undistort};
use volpe_tsdf::{DepthImage, Intrinsics, Pose, Tsdf};

/// Formats an error as the string used by all operations.
pub fn err<E: std::fmt::Display>(e: E) -> String {
    e.to_string()
}

fn ext(p: &Path) -> String {
    p.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase()
}

/// Reads a mesh or point cloud, format from the file extension.
pub fn read_mesh(p: &Path) -> Result<Mesh, String> {
    let f = BufReader::new(File::open(p).map_err(err)?);
    match ext(p).as_str() {
        "ply" => ply::read(f).map_err(err),
        "obj" => obj::read(f).map_err(err),
        "stl" => stl::read(f).map_err(err),
        "asc" | "xyz" | "txt" => xyz::read(f).map_err(err),
        e => Err(format!("unsupported input format: .{e}")),
    }
}

/// Writes a mesh or point cloud, format from the file extension.
pub fn write_mesh(p: &Path, m: &Mesh) -> Result<(), String> {
    let e = ext(p);
    if !matches!(e.as_str(), "ply" | "obj" | "stl" | "asc" | "xyz" | "txt") {
        return Err(format!("unsupported output format: .{e}"));
    }
    let w = BufWriter::new(File::create(p).map_err(err)?);
    match e.as_str() {
        "ply" => ply::write(m, ply::PlyFormat::BinaryLittleEndian, w).map_err(err),
        "obj" => obj::write(m, None, &timestamp(), w).map_err(err),
        "stl" => stl::write(m, w).map_err(err),
        "asc" | "xyz" | "txt" => xyz::write(m, w).map_err(err),
        _ => unreachable!(),
    }
}

/// Seconds since the epoch formatted as a UTC date (no time-zone database needed).
pub fn timestamp() -> String {
    let s = volpe_device::now_ms() / 1000;
    let days = s.div_euclid(86400);
    let rem = s.rem_euclid(86400);
    let (y, m, d) = civil_from_days(days);
    format!("{y}-{m:02}-{d:02} {:02}:{:02}:{:02}", rem / 3600, (rem / 60) % 60, rem % 60)
}

/// Civil date from days since 1970-01-01.
pub fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719468;
    let era = z.div_euclid(146097);
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// Reads a single-channel PFM file (top row first in the result).
pub fn read_pfm(p: &Path) -> Result<(usize, usize, Vec<f32>), String> {
    let mut bytes = Vec::new();
    File::open(p).map_err(err)?.read_to_end(&mut bytes).map_err(err)?;
    let mut fields = Vec::new();
    let mut pos = 0;
    while fields.len() < 4 && pos < bytes.len() {
        while pos < bytes.len() && bytes[pos].is_ascii_whitespace() {
            pos += 1;
        }
        let start = pos;
        while pos < bytes.len() && !bytes[pos].is_ascii_whitespace() {
            pos += 1;
        }
        fields.push(String::from_utf8_lossy(&bytes[start..pos]).to_string());
    }
    pos += 1;
    if fields.len() < 4 || fields[0] != "Pf" {
        return Err(format!("{}: not a gray PFM file", p.display()));
    }
    let w: usize = fields[1].parse().map_err(err)?;
    let h: usize = fields[2].parse().map_err(err)?;
    let little = fields[3].parse::<f32>().map_err(err)? < 0.0;
    let count = w.checked_mul(h).filter(|&n| n > 0)
        .ok_or_else(|| format!("{}: invalid PFM dimensions", p.display()))?;
    let data = count.checked_mul(4).and_then(|n| pos.checked_add(n))
        .and_then(|end| bytes.get(pos..end))
        .ok_or_else(|| format!("{}: truncated PFM data", p.display()))?;
    let mut out = vec![0f32; count];
    for row in 0..h {
        for x in 0..w {
            let i = (row * w + x) * 4;
            let b = [data[i], data[i + 1], data[i + 2], data[i + 3]];
            let v = if little { f32::from_le_bytes(b) } else { f32::from_be_bytes(b) };
            out[(h - 1 - row) * w + x] = v; // PFM rows go bottom to top
        }
    }
    Ok((w, h, out))
}

/// Writes a binary PGM (`P5`) or PPM (`P6`) file.
pub fn write_pnm(path: &Path, magic: &str, w: usize, h: usize, data: &[u8]) -> io::Result<()> {
    let mut f = BufWriter::new(File::create(path)?);
    write!(f, "{magic}\n{w} {h}\n255\n")?;
    f.write_all(data)
}

/// Result of decoding and writing a Fox depth map.
pub struct DecodeReport {
    /// Valid depth samples written to the map.
    pub points: usize,
    /// Point camera intrinsics to use when fusing the undistorted depth map.
    pub intrinsics: Intrinsics,
}

/// Decodes a camera-A PGM with its unit's calibration and writes a grayscale PFM.
pub fn decode_depth(
    calib: &Path,
    input: &Path,
    output: &Path,
    range: ScanRange,
) -> Result<DecodeReport, String> {
    let text = std::fs::read_to_string(calib).map_err(|e| format!("{}: {e}", calib.display()))?;
    let file = device::parse(&text).map_err(|_| format!("{}: unreadable calibration", calib.display()))?;
    let decoder = fox::Decoder::new(&file).map_err(err)?;
    let (width, height, gray) = read_gray_frame(input)?;
    let map = decoder.decode(&gray, width, height, range).map_err(err)?;
    let dest = File::create_new(output).map_err(|e| format!("{}: {e}", output.display()))?;
    if let Err(e) = write_depth_map(BufWriter::new(dest), &map) {
        let _ = std::fs::remove_file(output);
        return Err(format!("{}: {e}", output.display()));
    }
    let lens = undistort::Intrinsics::from_line(&file.cameras[0]);
    Ok(DecodeReport {
        points: map.depth.iter().filter(|&&z| z > 0.0).count(),
        intrinsics: Intrinsics { fx: lens.fx, fy: lens.fy, cx: lens.cx, cy: lens.cy },
    })
}

fn read_gray_frame(input: &Path) -> Result<(usize, usize, Vec<u8>), String> {
    let file = File::open(input).map_err(|e| format!("{}: {e}", input.display()))?;
    let image = volpe_io::image::read(BufReader::new(file)).map_err(err)?;
    if image.channels != 1 || image.maxval != 255 || image.samples.iter().any(|&v| v > 255) {
        return Err("depth input must be an 8-bit grayscale image with maxval 255".into());
    }
    let gray = image.samples.into_iter().map(|v| v as u8).collect();
    Ok((image.width, image.height, gray))
}

fn write_depth_map(mut dest: impl Write, map: &fox::DepthMap) -> io::Result<()> {
    write!(dest, "Pf\n{} {}\n-1.0\n", map.width, map.height)?;
    for row in map.depth.chunks_exact(map.width).rev() {
        for &z in row {
            dest.write_all(&z.to_le_bytes())?;
        }
    }
    dest.flush()
}

/// One camera found by [`probe`].
#[derive(Debug, Clone)]
pub struct CameraInfo {
    /// V4L2 node, for example `/dev/video2`.
    pub node: PathBuf,
    /// USB vendor id.
    pub vid: u16,
    /// USB product id.
    pub pid: u16,
    /// sysfs directory of the USB device.
    pub usb_dir: PathBuf,
}

/// Result of [`probe`].
#[derive(Debug, Clone)]
pub struct ProbeReport {
    /// Fox cameras found (A and B).
    pub cameras: Vec<CameraInfo>,
    /// Serial number read from camera A, `None` when blank or not read.
    pub serial: Option<String>,
    /// Why the serial number could not be read.
    pub serial_error: Option<String>,
    /// Device type derived from the serial number.
    pub device_type: Option<DeviceType>,
}

/// Lists the Fox cameras and reads the serial number.
pub fn probe() -> Result<ProbeReport, String> {
    let cams = volpe_uvc::discover(SONIX_VID, None).map_err(err)?;
    if cams.is_empty() {
        return Err("no Fox camera found (0c45:636a / 0c45:636b)".into());
    }
    let cameras = cams.iter().map(|c| CameraInfo { node: c.node.clone(), vid: c.vid, pid: c.pid, usb_dir: c.usb_dir.clone() }).collect();
    let mut report = ProbeReport { cameras, serial: None, serial_error: None, device_type: None };
    if let Some(a) = cams.iter().find(|c| c.pid == FOX_CAMERA_A_PID) {
        match volpe_uvc::read_fox_serial(a) {
            Ok(sn) => {
                report.device_type = sn.as_deref().map(volpe_core::device::device_type_from_sn);
                report.serial = sn;
            }
            Err(e) => report.serial_error = Some(err(e)),
        }
    }
    Ok(report)
}

/// One image pair saved by [`capture`].
#[derive(Debug, Clone)]
pub struct CapturedPair {
    /// Gray PGM file of camera A.
    pub a_path: PathBuf,
    /// BGR-to-RGB PPM file of camera B.
    pub b_path: PathBuf,
    /// Capture time of frame A, milliseconds since the Unix epoch.
    pub a_timestamp_ms: i64,
    /// Capture time of frame B, milliseconds since the Unix epoch.
    pub b_timestamp_ms: i64,
}

/// Captures `pairs` image pairs into `out` (A as PGM, B as PPM) at brightness `level`.
pub fn capture(out: &Path, pairs: usize, level: u8) -> Result<Vec<CapturedPair>, String> {
    std::fs::create_dir_all(out).map_err(err)?;
    let cams = volpe_uvc::discover(SONIX_VID, None).map_err(err)?;
    let find = |pid| cams.iter().find(|c| c.pid == pid).ok_or_else(|| format!("camera {pid:04x} not found"));
    let mut a = V4l2Source::open(find(FOX_CAMERA_A_PID)?, level).map_err(err)?;
    let mut b = V4l2Source::open(find(FOX_CAMERA_B_PID)?, level).map_err(err)?;
    let mut pairer = Pairer::new(60);
    let (mut na, mut nb) = (0u32, 0u32);
    let mut saved = Vec::new();
    let max_attempts = pairs.saturating_mul(16).saturating_add(64);
    let mut attempts = 0usize;
    while saved.len() < pairs {
        if attempts >= max_attempts {
            return Err("timed out waiting for synchronized Fox camera pairs".into());
        }
        attempts += 1;
        let got = match pairer.next_needed() {
            Side::A => {
                let fa = process(Side::A, na, &a.next_frame().map_err(err)?).map_err(err)?;
                na += 1;
                pairer.push(fa)
            }
            Side::B => {
                let fb = process(Side::B, nb, &b.next_frame().map_err(err)?).map_err(err)?;
                nb += 1;
                pairer.push(fb)
            }
        };
        if let Some(p) = got {
            let i = saved.len();
            let a_path = out.join(format!("pair_{i:04}_A.pgm"));
            let b_path = out.join(format!("pair_{i:04}_B.ppm"));
            write_pnm(&a_path, "P5", p.a.width, p.a.height, &p.a.data).map_err(err)?;
            let rgb: Vec<u8> = p.b.data.chunks_exact(3).flat_map(|c| [c[2], c[1], c[0]]).collect();
            write_pnm(&b_path, "P6", p.b.width, p.b.height, &rgb).map_err(err)?;
            saved.push(CapturedPair { a_path, b_path, a_timestamp_ms: p.a.timestamp_ms, b_timestamp_ms: p.b.timestamp_ms });
        }
    }
    Ok(saved)
}

/// Result of [`convert`] and [`fuse`].
#[derive(Debug, Clone, Copy)]
pub struct MeshReport {
    /// Vertices (points for a point cloud).
    pub vertices: usize,
    /// Triangles (0 for a point cloud).
    pub faces: usize,
}

/// Converts a mesh or point cloud between PLY, OBJ, STL, ASC and XYZ (by extension).
pub fn convert(input: &Path, output: &Path) -> Result<MeshReport, String> {
    let m = read_mesh(input)?;
    write_mesh(output, &m)?;
    Ok(MeshReport { vertices: m.vertex_count(), faces: m.faces.len() })
}

/// Input of [`fuse`].
#[derive(Debug, Clone)]
pub struct FuseArgs {
    /// Depth maps as gray PFM files, millimetres.
    pub depth_paths: Vec<PathBuf>,
    /// Camera intrinsics of the depth maps, pixels.
    pub k: Intrinsics,
    /// Voxel size in millimetres.
    pub voxel: f32,
    /// Minimum TSDF weight for extraction.
    pub min_weight: f32,
    /// Output file, format by extension.
    pub output: PathBuf,
    /// Extract a marching-cubes triangle mesh instead of a point cloud.
    pub mesh: bool,
}

/// Fuses depth maps (identity poses) and writes the point cloud or triangle mesh.
pub fn fuse(args: &FuseArgs) -> Result<MeshReport, String> {
    if args.depth_paths.is_empty() {
        return Err("no depth map given".into());
    }
    if !args.voxel.is_finite() || args.voxel <= 0.0 {
        return Err("voxel size must be finite and positive".into());
    }
    if !args.min_weight.is_finite() || args.min_weight < 0.0 {
        return Err("min weight must be finite and non-negative".into());
    }
    if ![args.k.fx, args.k.fy].iter().all(|f| f.is_finite() && *f > 0.0)
        || ![args.k.cx, args.k.cy].iter().all(|v| v.is_finite())
    {
        return Err("camera intrinsics must be finite and positive".into());
    }
    let mut t = Tsdf::new(args.voxel);
    for d in &args.depth_paths {
        let (w, h, data) = read_pfm(d)?;
        t.integrate(&args.k, &Pose::identity(), &DepthImage { width: w, height: h, data: &data }, (10.0, 2000.0));
    }
    let m = if args.mesh {
        let tri = t.extract_mesh(args.min_weight);
        Mesh { positions: tri.vertices, faces: tri.triangles, ..Default::default() }
    } else {
        Mesh { positions: t.extract_points(args.min_weight), ..Default::default() }
    };
    write_mesh(&args.output, &m)?;
    Ok(MeshReport { vertices: m.vertex_count(), faces: m.faces.len() })
}

/// Estimates voxel spacing in millimetres from measured point separation.
pub fn estimate_fusion_voxel(depth_paths: &[PathBuf], k: Intrinsics) -> Result<f32, String> {
    let k = volpe_recon::vmap::Intrinsics {
        fx: f64::from(k.fx), fy: f64::from(k.fy), cx: f64::from(k.cx), cy: f64::from(k.cy),
    };
    if ![k.fx, k.fy].iter().all(|&f| f.is_finite() && f > 0.0)
        || ![k.cx, k.cy].iter().all(|v| v.is_finite())
    {
        return Err("invalid camera intrinsics".into());
    }
    let mut spacings = Vec::new();
    for path in depth_paths {
        let (width, _, mut depth) = read_pfm(path)?;
        for z in &mut depth {
            if !(10.0..=2000.0).contains(z) {
                *z = 0.0;
            }
        }
        let cloud = volpe_recon::sparse::back_project(&depth, width, k);
        if cloud.points.len() < 3 {
            continue;
        }
        let tree = volpe_geom::kdtree::KdTree::new(&cloud.points);
        let sample_step = cloud.points.len().div_ceil(1024);
        for (index, &p) in cloud.points.iter().enumerate().step_by(sample_step) {
            let neighbors = tree.k_nearest(p, 4);
            if let Some(distance) = neighbors.into_iter().filter(|&j| j != index).find_map(|j| {
                let q = cloud.points[j];
                let delta = std::array::from_fn(|axis| f64::from(p[axis]) - f64::from(q[axis]));
                let d = volpe_geom::linalg::norm(delta);
                (d.is_finite() && d > 0.0).then_some(d)
            }) {
                spacings.push(distance);
            }
        }
    }
    if spacings.is_empty() {
        return Err("no valid point spacing in the supplied depth maps".into());
    }
    let middle = spacings.len() / 2;
    let median = *spacings.select_nth_unstable_by(middle, f64::total_cmp).1 as f32;
    Ok(median.max(0.05))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dates() {
        assert_eq!(civil_from_days(0), (1970, 1, 1));
        assert_eq!(civil_from_days(20785), (2026, 11, 28));
    }

    fn write_flat_pfm(path: &Path, w: usize, h: usize, depth: f32) {
        let mut f = File::create(path).unwrap();
        write!(f, "Pf\n{w} {h}\n-1.0\n").unwrap();
        for _ in 0..w * h {
            f.write_all(&depth.to_le_bytes()).unwrap();
        }
    }

    #[test]
    fn pfm_roundtrip_and_fuse() {
        let dir = std::env::temp_dir().join(format!("volpe-cli-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let (w, h) = (64usize, 48usize);
        write_flat_pfm(&dir.join("d.pfm"), w, h, 100.0);
        let (rw, rh, data) = read_pfm(&dir.join("d.pfm")).unwrap();
        assert_eq!((rw, rh, data.len()), (w, h, w * h));
        let out = dir.join("cloud.ply");
        let args = FuseArgs {
            depth_paths: vec![dir.join("d.pfm")],
            k: Intrinsics { fx: 60.0, fy: 60.0, cx: 32.0, cy: 24.0 },
            voxel: 1.0,
            min_weight: 0.0,
            output: out.clone(),
            mesh: false,
        };
        let estimated = estimate_fusion_voxel(&args.depth_paths, args.k).unwrap();
        assert!((estimated - 100.0 / 60.0).abs() < 0.001);
        let r = fuse(&args).unwrap();
        assert!(r.vertices > 100);
        assert_eq!(r.faces, 0);
        let m = read_mesh(&out).unwrap();
        assert!(m.positions.iter().all(|p| (p[2] - 100.0).abs() < 0.01));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn fuse_mesh() {
        let dir = std::env::temp_dir().join(format!("volpe-cli-mesh-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        write_flat_pfm(&dir.join("d.pfm"), 64, 48, 100.0);
        let out = dir.join("mesh.ply");
        let args = FuseArgs {
            depth_paths: vec![dir.join("d.pfm")],
            k: Intrinsics { fx: 60.0, fy: 60.0, cx: 32.0, cy: 24.0 },
            voxel: 1.0,
            min_weight: 0.0,
            output: out.clone(),
            mesh: true,
        };
        let r = fuse(&args).unwrap();
        assert!(r.vertices > 100 && r.faces > 100, "{r:?}");
        let m = read_mesh(&out).unwrap();
        assert_eq!(m.faces.len(), r.faces);
        m.validate().unwrap();
        std::fs::remove_dir_all(&dir).unwrap();
    }
}

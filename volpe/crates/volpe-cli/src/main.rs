//! `volpe`: command line front end of the Volpe Studio workspace.
//!
//! Commands:
//! - `volpe probe`: list the Fox cameras and read the serial number.
//! - `volpe capture --out DIR [--pairs N] [--level 1..9]`: save image pairs (A as PGM, B as PPM).
//! - `volpe decode --calib FILE [--near MM] [--far MM] IN.pgm OUT.pfm`: decode camera A.
//! - `volpe scan --calib FILE [--frames N] OUT.ply`: capture and reconstruct a burst.
//! - `volpe reconstruct --calib FILE OUT.ply FRAME...`: register saved images or depth maps,
//!   or track the `.frames` file of an earlier scan again.
//! - `volpe texture --calib FILE --mesh FILE OUT_DIR FRAME...`: export a textured OBJ.
//! - `volpe convert IN OUT`: convert between PLY, OBJ, STL, ASC and XYZ (by extension).
//! - `volpe fuse --fx F --fy F --cx F --cy F [--voxel MM] [--min-weight W] [--mesh] OUT DEPTH.pfm...`:
//!   fuse depth maps (PFM, millimetres, identity poses) and write the point cloud or mesh.
//! - `volpe check FILE`: how good a scan is and what to do next.
//! - `volpe clean [--share S] IN OUT`: drop background and loose pieces.
//! - `volpe repair [--voxel MM] OUT.ply SCAN.ply...`: undo a doubled scan or combine scans,
//!   from the frames stored beside them.
//! - `volpe complete OUT MAIN DONOR`: add to a scan only what it lacks.

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use volpe_cli::{
    align_meshes, capture, check_scan, clean_scan, complete_scan, convert, repair_scans, decode_depth, err, fuse, inspect_mesh, measure_mesh, probe,
    process_mesh, AlignArgs, AlignMethodCli, FuseArgs, MeasureArgs, ProcessArgs,
};
use volpe_cli::reconstruct;
use volpe_core::calib::{parse_calib, CalibStore};
use volpe_core::lan_transfer::{LanReceiver, DEFAULT_PORT};
use volpe_core::turntable::{AccessoryController, MotionController};
use volpe_device::serial::{discover, SerialTransport};
use volpe_oneshot::decode::ScanRange;
use volpe_oneshot::fox::DEFAULT_RANGE;
use volpe_tsdf::Intrinsics;

fn flag(args: &mut Vec<String>, name: &str) -> Option<String> {
    let i = args.iter().position(|a| a == name)?;
    if i + 1 >= args.len() {
        return None;
    }
    let v = args.remove(i + 1);
    args.remove(i);
    Some(v)
}

fn switch(args: &mut Vec<String>, name: &str) -> bool {
    match args.iter().position(|a| a == name) {
        Some(i) => {
            args.remove(i);
            true
        }
        None => false,
    }
}

fn range_flags(args: &mut Vec<String>) -> Result<ScanRange, String> {
    let mut range = DEFAULT_RANGE;
    if let Some(near) = flag(args, "--near") {
        range.near = near.parse().map_err(err)?;
    }
    if let Some(far) = flag(args, "--far") {
        range.far = far.parse().map_err(err)?;
    }
    Ok(range)
}

fn cmd_probe() -> Result<(), String> {
    let r = probe()?;
    for c in &r.cameras {
        println!("{} {:04x}:{:04x} {}", c.node.display(), c.vid, c.pid, c.usb_dir.display());
    }
    if let Some(sn) = &r.serial {
        println!("serial {sn} -> {:?}", r.device_type);
    } else if let Some(e) = &r.serial_error {
        println!("serial: {e}");
    } else if r.cameras.iter().any(|c| c.pid == volpe_core::sonix::FOX_CAMERA_A_PID) {
        println!("serial: blank");
    }
    Ok(())
}

fn cmd_capture(mut args: Vec<String>) -> Result<(), String> {
    let out = PathBuf::from(flag(&mut args, "--out").unwrap_or_else(|| "fox_capture".into()));
    let pairs: usize = flag(&mut args, "--pairs").map_or(Ok(10), |v| v.parse()).map_err(err)?;
    let lvl: u8 = flag(&mut args, "--level").map_or(Ok(volpe_core::brightness::DEFAULT_LEVEL), |v| v.parse()).map_err(err)?;
    let saved = capture(&out, pairs, lvl)?;
    for (i, p) in saved.iter().enumerate() {
        println!("pair {i}: A t={} B t={}", p.a_timestamp_ms, p.b_timestamp_ms);
    }
    Ok(())
}

fn cmd_convert(args: Vec<String>) -> Result<(), String> {
    let [input, output] = args.as_slice() else {
        return Err("usage: volpe convert IN OUT".into());
    };
    let r = convert(Path::new(input), Path::new(output))?;
    println!("{} vertices, {} faces -> {}", r.vertices, r.faces, output);
    Ok(())
}

fn cmd_decode(mut args: Vec<String>) -> Result<(), String> {
    let usage = "usage: volpe decode --calib FILE [--near MM] [--far MM] IN.pgm OUT.pfm";
    let calib = flag(&mut args, "--calib").ok_or(usage)?;
    let range = range_flags(&mut args)?;
    let [input, output] = args.as_slice() else { return Err(usage.into()) };
    let report = decode_depth(Path::new(&calib), Path::new(input), Path::new(output), range)?;
    let k = report.intrinsics;
    println!("{} depth samples -> {output}", report.points);
    println!("Fusion intrinsics: --fx {} --fy {} --cx {} --cy {}", k.fx, k.fy, k.cx, k.cy);
    Ok(())
}

fn cmd_reconstruct(mut args: Vec<String>, live: bool) -> Result<(), String> {
    let usage = if live {
        "usage: volpe scan --calib FILE [--color] [--fine] [--steady] [--ignore-background] [--track-texture] [--sensitivity 1-9] [--frames N] [--level N] [--voxel MM] [--near MM] [--far MM] OUT.ply"
    } else {
        "usage: volpe reconstruct --calib FILE [--color] [--fine] [--steady] [--ignore-background] [--track-texture] [--sensitivity 1-9] [--voxel MM] [--near MM] [--far MM] OUT.ply FRAME...|SCAN.frames"
    };
    let calib = flag(&mut args, "--calib").ok_or(usage)?;
    let color = switch(&mut args, "--color");
    let fine = switch(&mut args, "--fine");
    let stitching = switch(&mut args, "--steady");
    let foreground = switch(&mut args, "--ignore-background");
    let texture = switch(&mut args, "--track-texture");
    let sensitivity: u8 = flag(&mut args, "--sensitivity").map_or(Ok(5), |v| v.parse()).map_err(err)?;
    if !(1..=9).contains(&sensitivity) {
        return Err("sensitivity must be between 1 and 9".into());
    }
    let voxel = flag(&mut args, "--voxel").map_or(Ok(1.0), |v| v.parse()).map_err(err)?;
    let range = range_flags(&mut args)?;
    let mut frames = 16;
    let mut level = volpe_core::brightness::DEFAULT_LEVEL;
    if live {
        frames = flag(&mut args, "--frames").map_or(Ok(frames), |v| v.parse()).map_err(err)?;
        level = flag(&mut args, "--level").map_or(Ok(level), |v| v.parse()).map_err(err)?;
    }
    let (path, inputs) = args.split_first().ok_or(usage)?;
    let stored = matches!(inputs, [one] if one.ends_with(".frames"));
    if live && !inputs.is_empty() || !live && inputs.len() < 2 && !stored {
        return Err(usage.into());
    }
    let settings = reconstruct::Args {
        calibration: PathBuf::from(calib),
        output: PathBuf::from(path),
        voxel,
        range,
        color,
        options: reconstruct::Options { fine, sensitivity, stitching, texture, foreground, ..Default::default() },
    };
    let report = if live {
        reconstruct::capture(&settings, frames, level)?
    } else {
        let paths: Vec<_> = inputs.iter().map(PathBuf::from).collect();
        reconstruct::replay(&settings, &paths)?
    };
    println!("{} points from {} tracked frames ({} recovered, {} without depth, {} lost) -> {path}",
        report.points, report.tracked, report.recovered, report.no_depth, report.lost);
    if report.doubled > 3 {
        println!("{}% of the surface was recorded twice: volpe repair OUT.ply SCAN.ply", report.doubled);
    }
    if report.loop_closures > 0 {
        println!("{} loop constraints applied before fusion", report.loop_closures);
    }
    if color {
        println!("{} points with camera-B observations", report.colored_points);
    }
    Ok(())
}

fn cmd_texture(mut args: Vec<String>) -> Result<(), String> {
    let usage = "usage: volpe texture --calib FILE --mesh FILE [--near MM] [--far MM] OUT_DIR FRAME...";
    let calibration = PathBuf::from(flag(&mut args, "--calib").ok_or(usage)?);
    let mesh = PathBuf::from(flag(&mut args, "--mesh").ok_or(usage)?);
    let range = range_flags(&mut args)?;
    let (output, frames) = args.split_first().ok_or(usage)?;
    if frames.len() < 2 {
        return Err(usage.into());
    }
    let args = reconstruct::Args {
        calibration,
        output: output.into(),
        voxel: 1.0,
        range,
        color: true,
        options: Default::default(),
    };
    let paths: Vec<_> = frames.iter().map(PathBuf::from).collect();
    let result = reconstruct::texture::bake(&args, &volpe_cli::read_mesh(&mesh)?, &paths)?;
    println!("{} faces, {} registered views, {} observed texels -> {output}",
        result.faces, result.views, result.observed_texels);
    Ok(())
}

fn cmd_fuse(mut args: Vec<String>) -> Result<(), String> {
    let num = |args: &mut Vec<String>, n: &str| -> Result<f32, String> { flag(args, n).ok_or(format!("missing {n}"))?.parse().map_err(err) };
    let k = Intrinsics { fx: num(&mut args, "--fx")?, fy: num(&mut args, "--fy")?, cx: num(&mut args, "--cx")?, cy: num(&mut args, "--cy")? };
    let voxel: f32 = flag(&mut args, "--voxel").map_or(Ok(1.0), |v| v.parse()).map_err(err)?;
    let min_weight: f32 = flag(&mut args, "--min-weight").map_or(Ok(0.0), |v| v.parse()).map_err(err)?;
    let mesh = switch(&mut args, "--mesh");
    if args.len() < 2 {
        return Err("usage: volpe fuse --fx F --fy F --cx F --cy F [--mesh] OUT DEPTH.pfm...".into());
    }
    let output = PathBuf::from(args.remove(0));
    let fa = FuseArgs { depth_paths: args.iter().map(PathBuf::from).collect(), k, voxel, min_weight, output: output.clone(), mesh };
    let r = fuse(&fa)?;
    if mesh {
        println!("{} vertices, {} faces -> {}", r.vertices, r.faces, output.display());
    } else {
        println!("{} points -> {}", r.vertices, output.display());
    }
    Ok(())
}

fn cmd_info(args: Vec<String>) -> Result<(), String> {
    let [path] = args.as_slice() else {
        return Err("usage: volpe info FILE".into());
    };
    let r = inspect_mesh(Path::new(path))?;
    println!("vertices={} faces={} normals={} colors={} uvs={} boundary_edges={}",
        r.vertices, r.faces, r.has_normals, r.has_colors, r.has_uvs, r.boundary_edges);
    if let (Some(lo), Some(hi)) = (r.bbox_min, r.bbox_max) {
        println!("bbox_min=[{:.3}, {:.3}, {:.3}] bbox_max=[{:.3}, {:.3}, {:.3}]",
            lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
    }
    println!("area={:.3} mm2 volume={:.3} mm3", r.surface_area_mm2, r.volume_mm3);
    Ok(())
}

fn cmd_process(mut args: Vec<String>) -> Result<(), String> {
    let usage = "usage: volpe process [--outliers] [--poisson] [--detail 16-384] [--islands RATIO] [--fill-holes N] [--curved-holes] [--smooth ITERS] [--pin-boundary] [--simplify TARGET] [--drop-floor] [--weld TOL] IN OUT";
    let outliers = switch(&mut args, "--outliers");
    let poisson = switch(&mut args, "--poisson");
    let detail = flag(&mut args, "--detail").map(|v| v.parse::<usize>()).transpose().map_err(err)?;
    let islands_ratio = flag(&mut args, "--islands").map(|v| v.parse::<f64>()).transpose().map_err(err)?;
    let fill_holes = flag(&mut args, "--fill-holes").map(|v| v.parse::<usize>()).transpose().map_err(err)?;
    let curved_holes = switch(&mut args, "--curved-holes");
    let smooth_iters = flag(&mut args, "--smooth").map(|v| v.parse::<usize>()).transpose().map_err(err)?;
    let pin_boundary = switch(&mut args, "--pin-boundary");
    let simplify_faces = flag(&mut args, "--simplify").map(|v| v.parse::<usize>()).transpose().map_err(err)?;
    let drop_floor = switch(&mut args, "--drop-floor");
    let weld_tol = flag(&mut args, "--weld").map(|v| v.parse::<f64>()).transpose().map_err(err)?;
    let [input, output] = args.as_slice() else {
        return Err(usage.into());
    };
    let r = process_mesh(&ProcessArgs {
        input: PathBuf::from(input),
        output: PathBuf::from(output),
        outliers,
        poisson,
        detail,
        islands_ratio,
        fill_holes,
        curved_holes,
        smooth_iters,
        pin_boundary,
        simplify_faces,
        drop_floor,
        weld_tol,
    })?;
    println!("{} vertices, {} faces -> {output}", r.vertices, r.faces);
    Ok(())
}

fn cmd_check(args: Vec<String>) -> Result<(), String> {
    let [input] = args.as_slice() else {
        return Err("usage: volpe check FILE".into());
    };
    let c = check_scan(Path::new(input))?;
    println!("points={} triangles={} size={:.1} x {:.1} x {:.1} mm spacing={:.2} mm", c.points, c.triangles, c.size_mm[0], c.size_mm[1], c.size_mm[2], c.spacing_mm);
    if let Some(d) = c.doubled {
        println!("recorded twice: {:.1}% of the surface", d * 100.0);
    }
    println!("loose parts: {} ({:.1}%)", c.loose_parts, c.loose_share * 100.0);
    if c.triangles > 0 {
        println!("open edges: {}", c.open_edges);
    }
    if let Some((frames, jumps)) = c.frames {
        println!("stored frames: {frames}, sudden jumps: {jumps}");
    }
    c.advice.iter().for_each(|a| println!("- {}", a.text()));
    Ok(())
}

fn cmd_clean(mut args: Vec<String>) -> Result<(), String> {
    let share = flag(&mut args, "--share").map_or(Ok(0.2), |v| v.parse()).map_err(err)?;
    let [input, output] = args.as_slice() else {
        return Err("usage: volpe clean [--share 0-1] IN OUT".into());
    };
    println!("removed {} -> {output}", clean_scan(Path::new(input), Path::new(output), share)?);
    Ok(())
}

fn cmd_repair(mut args: Vec<String>) -> Result<(), String> {
    let voxel = flag(&mut args, "--voxel").map(|v| v.parse::<f32>()).transpose().map_err(err)?;
    let [output, scans @ ..] = args.as_slice() else {
        return Err("usage: volpe repair [--voxel MM] OUT.ply SCAN.ply...".into());
    };
    if scans.is_empty() {
        return Err("name at least one scan".into());
    }
    if Path::new(output).exists() {
        return Err(format!("{output} exists already"));
    }
    let scans: Vec<PathBuf> = scans.iter().map(PathBuf::from).collect();
    let done = repair_scans(&scans, voxel, Path::new(output), &|_| ())?;
    for (scan, (used, all)) in scans.iter().zip(&done.used) {
        println!("{}: {used} of {all} frames used", scan.display());
    }
    println!("recorded twice: {:.1}% before, {:.1}% now", done.before * 100.0, done.after * 100.0);
    println!("{} points -> {output}", done.mesh.positions.len());
    Ok(())
}

fn cmd_complete(args: Vec<String>) -> Result<(), String> {
    let [output, main, donor] = args.as_slice() else {
        return Err("usage: volpe complete OUT MAIN DONOR".into());
    };
    println!("added {} points -> {output}", complete_scan(Path::new(main), Path::new(donor), Path::new(output))?);
    Ok(())
}

fn cmd_align(mut args: Vec<String>) -> Result<(), String> {
    let usage = "usage: volpe align [--method fpfh|4pcs] [--radius MM] [--no-refine] [--out FILE] [--merge] FIXED MOVING";
    let method = match flag(&mut args, "--method").as_deref() {
        None | Some("fpfh") => AlignMethodCli::Fpfh,
        Some("4pcs") => AlignMethodCli::Fourpcs,
        Some(other) => return Err(format!("unknown alignment method {other}")),
    };
    let radius: f32 = flag(&mut args, "--radius").map_or(Ok(5.0), |v| v.parse()).map_err(err)?;
    let refine = !switch(&mut args, "--no-refine");
    let output = flag(&mut args, "--out").map(PathBuf::from);
    let merge = switch(&mut args, "--merge");
    let [fixed, moving] = args.as_slice() else {
        return Err(usage.into());
    };
    let r = align_meshes(&AlignArgs {
        fixed: PathBuf::from(fixed),
        moving: PathBuf::from(moving),
        method,
        radius,
        refine,
        output,
        merge,
    })?;
    println!("rmse={:.4} matches={} inliers={} rot={:?} trans={:?}",
        r.rmse, r.matches, r.inliers, r.rotation_axis_angle, r.translation);
    Ok(())
}

fn cmd_measure(mut args: Vec<String>) -> Result<(), String> {
    let usage = "usage: volpe measure [--section PX,PY,PZ,NX,NY,NZ] [--thickness] [--curvature] FILE";
    let thickness = switch(&mut args, "--thickness");
    let curvature = switch(&mut args, "--curvature");
    let section_plane = if let Some(spec) = flag(&mut args, "--section") {
        let nums: Result<Vec<f64>, _> = spec.split(',').map(|s| s.trim().parse::<f64>()).collect();
        let nums = nums.map_err(err)?;
        if nums.len() != 6 {
            return Err("--section requires 6 comma-separated values: px,py,pz,nx,ny,nz".into());
        }
        Some(([nums[0], nums[1], nums[2]], [nums[3], nums[4], nums[5]]))
    } else {
        None
    };
    let [input] = args.as_slice() else {
        return Err(usage.into());
    };
    let r = measure_mesh(&MeasureArgs {
        input: PathBuf::from(input),
        section_plane,
        thickness,
        curvature,
    })?;
    println!("area={:.3} mm2 volume={:.3} mm3", r.surface_area_mm2, r.volume_mm3);
    if let (Some(lo), Some(hi)) = (r.bbox_min, r.bbox_max) {
        println!("bbox_min={lo:?} bbox_max={hi:?}");
    }
    if let (Some(loops), Some(area), Some(perim)) = (r.section_loops, r.section_area_mm2, r.section_perimeter_mm) {
        println!("section: loops={loops} area={area:.3} mm2 perimeter={perim:.3} mm");
    }
    if let Some((lo, hi, mean)) = r.thickness_min_max_mean {
        println!("thickness: min={lo:.3} mean={mean:.3} max={hi:.3} mm");
    }
    if let Some((mean, max_abs)) = r.curvature_mean_max_abs {
        println!("curvature: mean={mean:.4} max_abs={max_abs:.4}");
    }
    Ok(())
}

fn cmd_calib(args: Vec<String>) -> Result<(), String> {
    let usage = "usage: volpe calib <parse FILE | validate FILE | list DIR | import SN FILE DIR>";
    let Some((sub, rest)) = args.split_first() else {
        return Err(usage.into());
    };
    match sub.as_str() {
        "parse" => {
            let [file] = rest else { return Err(usage.into()); };
            let text = std::fs::read_to_string(file).map_err(err)?;
            let c = parse_calib(&text).map_err(err)?;
            println!("dev_id={:?} date={:?} cameras={}", c.dev_id, c.calibrate_date, c.cameras.len());
            Ok(())
        }
        "validate" => {
            let [file] = rest else { return Err(usage.into()); };
            let text = std::fs::read_to_string(file).map_err(err)?;
            let lr = volpe_oneshot::device::load(&text);
            println!("rc={} messages={}", lr.rc, lr.messages.join("; "));
            Ok(())
        }
        "list" => {
            let [dir] = rest else { return Err(usage.into()); };
            for sn in CalibStore::new(dir).list() {
                println!("{sn}");
            }
            Ok(())
        }
        "import" => {
            let [sn, file, dir] = rest else { return Err(usage.into()); };
            let text = std::fs::read_to_string(file).map_err(err)?;
            let dst = CalibStore::new(dir).import(sn, &text).map_err(err)?;
            println!("{}", dst.display());
            Ok(())
        }
        _ => Err(usage.into()),
    }
}

fn cmd_turntable(args: Vec<String>) -> Result<(), String> {
    let usage = "usage: volpe turntable <discover | status PORT | move PORT DEG VEL | stop PORT | light PORT on|off>";
    let Some((sub, rest)) = args.split_first() else {
        return Err(usage.into());
    };
    match sub.as_str() {
        "discover" => {
            for p in discover().map_err(err)? {
                println!("{} vid={:?} pid={:?} product={:?}", p.node.display(), p.vid, p.pid, p.product);
            }
            Ok(())
        }
        "status" => {
            let [port] = rest else { return Err(usage.into()); };
            let t = SerialTransport::open(Path::new(port), 115200).map_err(err)?;
            let st = MotionController::new(t).status().map_err(err)?;
            println!("angle={:.2} act_vel={:.2} tgt_vel={:.2} volt={:.2}", st.angle, st.act_vel, st.tgt_vel, st.volt);
            Ok(())
        }
        "move" => {
            let [port, deg, vel] = rest else { return Err(usage.into()); };
            let deg: f64 = deg.parse().map_err(err)?;
            let vel: f64 = vel.parse().map_err(err)?;
            let t = SerialTransport::open(Path::new(port), 115200).map_err(err)?;
            MotionController::new(t).move_to(deg, vel).map_err(err)?;
            println!("ok");
            Ok(())
        }
        "stop" => {
            let [port] = rest else { return Err(usage.into()); };
            let t = SerialTransport::open(Path::new(port), 115200).map_err(err)?;
            MotionController::new(t).stop().map_err(err)?;
            println!("stopped");
            Ok(())
        }
        "light" => {
            let [port, state] = rest else { return Err(usage.into()); };
            let high = match state.as_str() {
                "on" | "1" => true,
                "off" | "0" => false,
                _ => return Err("light state must be on|off".into()),
            };
            let t = SerialTransport::open(Path::new(port), 115200).map_err(err)?;
            AccessoryController::new(t).set_gpio(1, high).map_err(err)?;
            println!("light={high}");
            Ok(())
        }
        _ => Err(usage.into()),
    }
}

fn cmd_receive(mut args: Vec<String>) -> Result<(), String> {
    let port: u16 = flag(&mut args, "--port").map_or(Ok(DEFAULT_PORT), |v| v.parse()).map_err(err)?;
    let out = PathBuf::from(flag(&mut args, "--out").unwrap_or_else(|| "received".into()));
    let rx = LanReceiver::bind(&format!("0.0.0.0:{port}"), out).map_err(err)?;
    let rep = rx.accept_one().map_err(err)?;
    println!("received {} file(s), {} bytes", rep.received_files.len(), rep.bytes_written);
    Ok(())
}

fn main() -> ExitCode {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        eprintln!(
            "usage: volpe <probe|capture|decode|scan|reconstruct|texture|convert|fuse|info|process|check|clean|repair|complete|align|measure|calib|turntable|receive> ...   (volpe {})",
            env!("CARGO_PKG_VERSION")
        );
        return ExitCode::from(2);
    }
    let cmd = args.remove(0);
    let r = match cmd.as_str() {
        "probe" => cmd_probe(),
        "capture" => cmd_capture(args),
        "decode" => cmd_decode(args),
        "scan" => cmd_reconstruct(args, true),
        "reconstruct" => cmd_reconstruct(args, false),
        "texture" => cmd_texture(args),
        "convert" => cmd_convert(args),
        "fuse" => cmd_fuse(args),
        "info" => cmd_info(args),
        "process" => cmd_process(args),
        "check" => cmd_check(args),
        "clean" => cmd_clean(args),
        "repair" => cmd_repair(args),
        "complete" => cmd_complete(args),
        "align" => cmd_align(args),
        "measure" => cmd_measure(args),
        "calib" => cmd_calib(args),
        "turntable" => cmd_turntable(args),
        "receive" => cmd_receive(args),
        "--version" | "version" => {
            println!("volpe {}", env!("CARGO_PKG_VERSION"));
            Ok(())
        }
        other => Err(format!("unknown command {other}")),
    };
    match r {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("volpe {cmd}: {e}");
            ExitCode::FAILURE
        }
    }
}

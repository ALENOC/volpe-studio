//! volpe-probe: inspects a connected Fox / Moose Lite scanner on Linux.
//!
//! Prints the two Sonix cameras (0c45:636a and 0c45:636b), the serial number read from the
//! camera A flash, the supported formats and controls, and saves a few MJPEG frames of each
//! camera to an output folder. Controls are only changed when `--level N` is given.
//!
//! `--backlight N` sets the UVC backlight compensation control, a candidate for the NIR
//! projector (maps to the V4L2 backlight compensation control).
//!
//! Usage: `volpe-probe [--out DIR] [--frames N] [--level 1..9] [--backlight N] [--no-capture]`

use std::fs;
use std::path::PathBuf;
use std::time::Instant;

use volpe_core::brightness;
use volpe_core::device::device_type_from_sn;
use volpe_core::sonix::{FOX_CAMERA_A_PID, FOX_CAMERA_B_PID, SONIX_SYS_XU_GUID, SONIX_VID};
use volpe_uvc::{discover, find_xu_unit_id, read_fox_serial, VideoDevice};
use v4l::buffer::Type;
use v4l::control::{Control, Value};
use v4l::framesize::FrameSizeEnum;
use v4l::io::traits::CaptureStream;
use v4l::prelude::*;
use v4l::video::capture::Parameters;
use v4l::video::Capture;
use v4l::FourCC;

struct Args {
    out: PathBuf,
    frames: usize,
    level: Option<u8>,
    backlight: Option<i64>,
    capture: bool,
}

fn parse_args() -> Result<Args, String> {
    let mut a = Args { out: PathBuf::from("fox_probe"), frames: 5, level: None, backlight: None, capture: true };
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--out" => a.out = it.next().ok_or("--out needs a value")?.into(),
            "--frames" => a.frames = it.next().ok_or("--frames needs a value")?.parse().map_err(|e| format!("{e}"))?,
            "--level" => a.level = Some(it.next().ok_or("--level needs a value")?.parse().map_err(|e| format!("{e}"))?),
            "--backlight" => a.backlight = Some(it.next().ok_or("--backlight needs a value")?.parse().map_err(|e| format!("{e}"))?),
            "--no-capture" => a.capture = false,
            "-h" | "--help" => {
                println!("volpe-probe [--out DIR] [--frames N] [--level 1..9] [--backlight N] [--no-capture]");
                std::process::exit(0);
            }
            other => return Err(format!("unknown argument {other}")),
        }
    }
    Ok(a)
}

fn describe(dev: &Device, cam: &VideoDevice, label: &str) {
    println!("== camera {label}: {} ({:04x}:{:04x}) usb={}", cam.node.display(), cam.vid, cam.pid, cam.usb_dir.display());
    if let Ok(caps) = dev.query_caps() {
        println!("   card={} driver={} bus={}", caps.card, caps.driver, caps.bus);
    }
    match dev.enum_formats() {
        Ok(formats) => {
            for f in formats {
                print!("   format {} ({}):", f.fourcc, f.description);
                if let Ok(sizes) = dev.enum_framesizes(f.fourcc) {
                    for s in sizes {
                        match s.size {
                            FrameSizeEnum::Discrete(d) => print!(" {}x{}", d.width, d.height),
                            FrameSizeEnum::Stepwise(st) => print!(" {}..{}x{}..{}", st.min_width, st.max_width, st.min_height, st.max_height),
                        }
                    }
                }
                println!();
            }
        }
        Err(e) => println!("   formats: error {e}"),
    }
    match dev.query_controls() {
        Ok(ctrls) => {
            for c in ctrls {
                let cur = match dev.control(c.id) {
                    Ok(Control { value: Value::Integer(v), .. }) => v.to_string(),
                    Ok(Control { value: Value::Boolean(v), .. }) => v.to_string(),
                    Ok(_) => "-".to_string(),
                    Err(_) => "?".to_string(),
                };
                println!(
                    "   ctrl 0x{:08x} {:<32} type={:?} min={} max={} step={} default={} current={}",
                    c.id, c.name, c.typ, c.minimum, c.maximum, c.step, c.default, cur
                );
            }
        }
        Err(e) => println!("   controls: error {e}"),
    }
}

fn find_ctrl(dev: &Device, names: &[&str]) -> Option<u32> {
    let ctrls = dev.query_controls().ok()?;
    ctrls
        .into_iter()
        .find(|c| names.iter().any(|n| c.name.to_lowercase().contains(n)))
        .map(|c| c.id)
}

fn apply_level(dev: &Device, n: u8) -> Result<(), String> {
    let lvl = brightness::level(n).ok_or("level must be 1..9")?;
    let exposure = brightness::dshow_exposure_to_v4l2_100us(lvl.exposure_log2);
    if let Some(id) = find_ctrl(dev, &["auto exposure", "exposure, auto"]) {
        // V4L2_EXPOSURE_MANUAL = 1
        let _ = dev.set_control(Control { id, value: Value::Integer(1) });
    }
    if let Some(id) = find_ctrl(dev, &["exposure time, absolute", "exposure (absolute)", "exposure_time_absolute"]) {
        dev.set_control(Control { id, value: Value::Integer(i64::from(exposure)) }).map_err(|e| format!("exposure: {e}"))?;
    }
    if let Some(id) = find_ctrl(dev, &["gain"]) {
        dev.set_control(Control { id, value: Value::Integer(i64::from(lvl.gain)) }).map_err(|e| format!("gain: {e}"))?;
    }
    println!("   level {n}: exposure_log2={} -> {exposure} x100us, gain={}", lvl.exposure_log2, lvl.gain);
    Ok(())
}

fn backlight(dev: &Device, set: Option<i64>) {
    let Ok(ctrls) = dev.query_controls() else { return };
    let Some(c) = ctrls.into_iter().find(|c| c.name.to_lowercase().contains("backlight")) else {
        println!("   BACKLIGHT: no backlight control on this camera");
        return;
    };
    if let Some(v) = set {
        match dev.set_control(Control { id: c.id, value: Value::Integer(v) }) {
            Ok(()) => println!("   BACKLIGHT: set to {v}"),
            Err(e) => println!("   BACKLIGHT: set {v} failed: {e}"),
        }
    }
    let cur = match dev.control(c.id) {
        Ok(Control { value: Value::Integer(v), .. }) => v.to_string(),
        _ => "?".to_string(),
    };
    println!("   BACKLIGHT: '{}' min={} max={} default={} current={cur}", c.name, c.minimum, c.maximum, c.default);
}

fn capture(dev: &Device, label: &str, out: &std::path::Path, frames: usize) -> Result<(), String> {
    let mut fmt = dev.format().map_err(|e| e.to_string())?;
    fmt.width = 1280;
    fmt.height = 720;
    fmt.fourcc = FourCC::new(b"MJPG");
    let fmt = dev.set_format(&fmt).map_err(|e| e.to_string())?;
    let _ = dev.set_params(&Parameters::with_fps(10));
    println!("   capture format {}x{} {}", fmt.width, fmt.height, fmt.fourcc);
    let mut stream = MmapStream::with_buffers(dev, Type::VideoCapture, 4).map_err(|e| e.to_string())?;
    let t0 = Instant::now();
    for i in 0..frames {
        let (buf, meta) = stream.next().map_err(|e| e.to_string())?;
        let used = (meta.bytesused as usize).min(buf.len());
        let name = out.join(format!("{label}_{i:02}.jpg"));
        fs::write(&name, &buf[..used]).map_err(|e| e.to_string())?;
        println!(
            "   frame {i}: seq={} bytes={used} ts={}.{:06} t+{:.3}s -> {}",
            meta.sequence,
            meta.timestamp.sec,
            meta.timestamp.usec,
            t0.elapsed().as_secs_f64(),
            name.display()
        );
    }
    Ok(())
}

fn main() {
    let args = match parse_args() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("{e}");
            std::process::exit(2);
        }
    };
    let cams = match discover(SONIX_VID, None) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("sysfs: {e}");
            std::process::exit(1);
        }
    };
    let a = cams.iter().find(|c| c.pid == FOX_CAMERA_A_PID);
    let b = cams.iter().find(|c| c.pid == FOX_CAMERA_B_PID);
    if a.is_none() && b.is_none() {
        eprintln!("No Fox / Moose Lite camera found (0c45:636a / 0c45:636b). Other Sonix nodes: {cams:?}");
        std::process::exit(1);
    }
    if let Some(a) = a {
        match fs::read(a.usb_dir.join("descriptors")) {
            Ok(d) => println!("Sonix XU unit id on camera A: {:?}", find_xu_unit_id(&d, &SONIX_SYS_XU_GUID)),
            Err(e) => println!("Sonix XU unit id on camera A: descriptors unreadable: {e}"),
        }
        match read_fox_serial(a) {
            Ok(Some(sn)) => println!("serial number: {sn} -> {:?}", device_type_from_sn(&sn)),
            Ok(None) => println!("serial number: flash blank"),
            Err(e) => println!("serial number: error {e} (try running with access to {})", a.node.display()),
        }
    }
    if args.capture {
        if let Err(e) = fs::create_dir_all(&args.out) {
            eprintln!("{}: {e}", args.out.display());
            std::process::exit(1);
        }
    }
    for (label, cam) in [("A", a), ("B", b)] {
        let Some(cam) = cam else {
            println!("== camera {label}: not found");
            continue;
        };
        let dev = match Device::with_path(&cam.node) {
            Ok(d) => d,
            Err(e) => {
                println!("== camera {label}: open {} failed: {e}", cam.node.display());
                continue;
            }
        };
        describe(&dev, cam, label);
        if let Some(n) = args.level {
            if let Err(e) = apply_level(&dev, n) {
                println!("   level: {e}");
            }
        }
        backlight(&dev, args.backlight);
        if args.capture {
            if let Err(e) = capture(&dev, label, &args.out, args.frames) {
                println!("   capture: {e}");
            }
        }
    }
}

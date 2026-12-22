//! Tool definitions and handlers. All tools are stateless: files in, files out.

use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};

use serde_json::{json, Value};
use volpe_cli::{
    align_meshes, check_scan, clean_scan, complete_scan, measure_mesh, process_mesh, repair_scans, AlignArgs, AlignMethodCli, FuseArgs, MeasureArgs,
    ProcessArgs,
};
use volpe_core::calib::CalibStore;
use volpe_core::settings::{default_path, Settings};
use volpe_mesh::picture::{self, View};
use volpe_tsdf::Intrinsics;

/// Why a tool call could not produce a result.
#[derive(Debug)]
pub enum ToolError {
    /// No tool with that name (JSON-RPC -32602).
    Unknown(String),
    /// Missing or malformed arguments (JSON-RPC -32602).
    Invalid(String),
    /// The operation ran and failed (tool result with isError).
    Failed(String),
}

fn req_str<'a>(args: &'a Value, key: &str) -> Result<&'a str, ToolError> {
    args.get(key).and_then(Value::as_str).filter(|s| !s.is_empty()).ok_or_else(|| ToolError::Invalid(format!("missing string argument {key}")))
}

fn req_f32(args: &Value, key: &str) -> Result<f32, ToolError> {
    args.get(key).and_then(Value::as_f64).map(|v| v as f32).ok_or_else(|| ToolError::Invalid(format!("missing number argument {key}")))
}

fn opt_f32(args: &Value, key: &str, default: f32) -> Result<f32, ToolError> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(default),
        Some(v) => v.as_f64().map(|v| v as f32).ok_or_else(|| ToolError::Invalid(format!("argument {key} must be a number"))),
    }
}

fn opt_usize(args: &Value, key: &str, default: usize) -> Result<usize, ToolError> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(default),
        Some(v) => v.as_u64().map(|v| v as usize).ok_or_else(|| ToolError::Invalid(format!("argument {key} must be a positive integer"))),
    }
}

fn opt_bool(args: &Value, key: &str, default: bool) -> Result<bool, ToolError> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(default),
        Some(v) => v.as_bool().ok_or_else(|| ToolError::Invalid(format!("argument {key} must be a boolean"))),
    }
}

fn opt_f64(args: &Value, key: &str) -> Result<Option<f64>, ToolError> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => v
            .as_f64()
            .filter(|x| x.is_finite())
            .map(Some)
            .ok_or_else(|| ToolError::Invalid(format!("argument {key} must be a finite number"))),
    }
}

fn opt_usize_opt(args: &Value, key: &str) -> Result<Option<usize>, ToolError> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => v
            .as_u64()
            .map(|x| Some(x as usize))
            .ok_or_else(|| ToolError::Invalid(format!("argument {key} must be a non-negative integer"))),
    }
}

fn opt_str<'a>(args: &'a Value, key: &str) -> Result<Option<&'a str>, ToolError> {
    match args.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => v
            .as_str()
            .map(Some)
            .ok_or_else(|| ToolError::Invalid(format!("argument {key} must be a string"))),
    }
}

fn path_list(args: &Value, key: &str) -> Result<Vec<PathBuf>, ToolError> {
    let arr = args.get(key).and_then(Value::as_array).ok_or_else(|| ToolError::Invalid(format!("missing array argument {key}")))?;
    if arr.is_empty() {
        return Err(ToolError::Invalid(format!("argument {key} is empty")));
    }
    arr.iter()
        .map(|v| v.as_str().map(PathBuf::from).ok_or_else(|| ToolError::Invalid(format!("argument {key} must contain strings"))))
        .collect()
}

fn failed<E: std::fmt::Display>(e: E) -> ToolError {
    ToolError::Failed(e.to_string())
}

/// The tool list for `tools/list`.
pub fn list() -> Value {
    let obj = |properties: Value, required: Value| json!({"type": "object", "properties": properties, "required": required, "additionalProperties": false});
    json!([
        {
            "name": "probe",
            "description": "List the Fox scanner cameras (0c45:636a gray, 0c45:636b texture) and read the serial number. Requires the scanner to be connected.",
            "inputSchema": obj(json!({}), json!([]))
        },
        {
            "name": "capture",
            "description": "Capture image pairs from the Fox scanner: camera A as gray PGM, camera B as RGB PPM, 1280x720. Requires the scanner to be connected. Blocks until all pairs are saved.",
            "inputSchema": obj(json!({
                "out_dir": {"type": "string", "description": "Directory for the pair_NNNN_A.pgm / pair_NNNN_B.ppm files, created if missing"},
                "pairs": {"type": "integer", "minimum": 1, "description": "Number of pairs to save (default 10)"},
                "level": {"type": "integer", "minimum": 1, "maximum": 9, "description": "Brightness level 1..9 (default 6)"}
            }), json!(["out_dir"]))
        },
        {
            "name": "convert",
            "description": "Convert a mesh or point cloud between PLY, OBJ, STL, ASC and XYZ. Formats are chosen by file extension.",
            "inputSchema": obj(json!({
                "input": {"type": "string", "description": "Input file (.ply .obj .stl .asc .xyz .txt)"},
                "output": {"type": "string", "description": "Output file (.ply .obj .stl .asc .xyz .txt)"}
            }), json!(["input", "output"]))
        },
        {
            "name": "fuse",
            "description": "Fuse depth maps (gray PFM files, millimetres, identity poses) with TSDF and write a point cloud or a marching-cubes triangle mesh. Formats by extension.",
            "inputSchema": obj(json!({
                "depth_paths": {"type": "array", "items": {"type": "string"}, "minItems": 1, "description": "Gray PFM depth maps in millimetres"},
                "fx": {"type": "number", "description": "Focal length x in pixels"},
                "fy": {"type": "number", "description": "Focal length y in pixels"},
                "cx": {"type": "number", "description": "Principal point x in pixels"},
                "cy": {"type": "number", "description": "Principal point y in pixels"},
                "voxel": {"type": "number", "exclusiveMinimum": 0, "description": "Voxel size in millimetres (default 1.0)"},
                "min_weight": {"type": "number", "description": "Minimum TSDF weight for extraction (default 0)"},
                "output": {"type": "string", "description": "Output file (.ply .obj .stl .asc .xyz .txt)"},
                "mesh": {"type": "boolean", "description": "true for a triangle mesh, false for a point cloud (default false)"}
            }), json!(["depth_paths", "fx", "fy", "cx", "cy", "output"]))
        },
        {
            "name": "mesh_info",
            "description": "Read a mesh or point cloud and report vertex and face counts, attribute presence and bounding box in millimetres.",
            "inputSchema": obj(json!({
                "input": {"type": "string", "description": "Input file (.ply .obj .stl .asc .xyz .txt)"}
            }), json!(["input"]))
        },
        {
            "name": "calib_parse",
            "description": "Parse a calibration text file (calib_<SN>.txt): header items and one 15-number line per camera (intrinsics, distortion, rotation, translation).",
            "inputSchema": obj(json!({
                "path": {"type": "string", "description": "Calibration file"}
            }), json!(["path"]))
        },
        {
            "name": "device_validate",
            "description": "Load and validate a single-shot device parameter file (calib.txt): return code, diagnostic messages and a summary of the content.",
            "inputSchema": obj(json!({
                "path": {"type": "string", "description": "Device parameter file"}
            }), json!(["path"]))
        },
        {
            "name": "brightness_levels",
            "description": "The 9 Fox brightness levels with exposure and gain applied to both cameras, plus the default and initial levels.",
            "inputSchema": obj(json!({}), json!([]))
        },
        {
            "name": "process_mesh",
            "description": "Run headless point-cloud or mesh processing (outliers, Poisson, islands, hole filling, smoothing, simplification, floor align, weld).",
            "inputSchema": obj(json!({
                "input": {"type": "string"},
                "output": {"type": "string"},
                "outliers": {"type": "boolean"},
                "poisson": {"type": "boolean"},
                "detail": {"type": "integer", "minimum": 16, "maximum": 384, "description": "Surface grid cells along the longest side, used with poisson (default 48; 160 is fine, 384 is slow and needs a dense scan)"},
                "islands_ratio": {"type": "number", "minimum": 0},
                "fill_holes": {"type": "integer", "minimum": 3},
                "curved_holes": {"type": "boolean"},
                "smooth_iters": {"type": "integer", "minimum": 1},
                "pin_boundary": {"type": "boolean"},
                "simplify_faces": {"type": "integer", "minimum": 4},
                "drop_floor": {"type": "boolean"},
                "weld_tol": {"type": "number", "minimum": 0}
            }), json!(["input", "output"]))
        },
        {
            "name": "check_scan",
            "description": "Say how good a scan or model is: share of the surface recorded twice, loose parts, open edges, sudden jumps between stored frames, and what to do next. Start here.",
            "inputSchema": obj(json!({
                "input": {"type": "string", "description": "Scan or model file"}
            }), json!(["input"]))
        },
        {
            "name": "view_model",
            "description": "Look at a scan or model: returns one PNG sheet with shaded pictures from several sides (Z is up, blue marks the inside of an open surface). Use it to judge a result. The user must allow pictures in the settings.",
            "inputSchema": obj(json!({
                "input": {"type": "string", "description": "Scan or model file"},
                "views": {"type": "array", "items": {"type": "string", "enum": ["front", "right", "back", "left", "top", "bottom", "front_left", "back_right"]}, "minItems": 1, "maxItems": 8, "description": "Sides, in reading order (default front, right, back, left)"},
                "size": {"type": "integer", "minimum": 64, "maximum": 1024, "description": "Side of each picture in pixels (default 400)"},
                "colors": {"type": "boolean", "description": "Show the scanned colors instead of plain clay (default false)"}
            }), json!(["input"]))
        },
        {
            "name": "repair_scan",
            "description": "Undo a scan that shows the object twice, or combine several scans of one object into one with the best detail. Every frame stored beside the scans (.frames) is put in place again. Writes a PLY point cloud and its frames. Takes one to several minutes.",
            "inputSchema": obj(json!({
                "scans": {"type": "array", "items": {"type": "string"}, "minItems": 1, "description": "Scan files (.ply) with their .frames file beside them"},
                "output": {"type": "string", "description": "New .ply file"},
                "voxel": {"type": "number", "minimum": 0.1, "maximum": 10, "description": "Point spacing in millimetres (default: that of the scans; 0.4 shows fine detail)"}
            }), json!(["scans", "output"]))
        },
        {
            "name": "complete_scan",
            "description": "Fill only the missing areas of one point cloud, for example its underside, with points of another scan of the same object. The scans are aligned automatically.",
            "inputSchema": obj(json!({
                "main": {"type": "string", "description": "Scan to complete; its points stay as they are"},
                "donor": {"type": "string", "description": "Scan that shows the missing areas"},
                "output": {"type": "string"}
            }), json!(["main", "donor", "output"]))
        },
        {
            "name": "clean_scan",
            "description": "Remove background and loose pieces from a point cloud or mesh by keeping the large connected parts.",
            "inputSchema": obj(json!({
                "input": {"type": "string"},
                "output": {"type": "string"},
                "share": {"type": "number", "minimum": 0, "maximum": 1, "description": "Keep parts at least this large compared with the largest (default 0.2)"}
            }), json!(["input", "output"]))
        },
        {
            "name": "align_meshes",
            "description": "Align moving mesh onto fixed mesh using FPFH+RANSAC or 4PCS with optional ICP refinement and output save.",
            "inputSchema": obj(json!({
                "fixed": {"type": "string"},
                "moving": {"type": "string"},
                "method": {"type": "string", "enum": ["fpfh", "4pcs"]},
                "radius": {"type": "number", "exclusiveMinimum": 0},
                "refine": {"type": "boolean"},
                "output": {"type": "string"},
                "merge": {"type": "boolean"}
            }), json!(["fixed", "moving"]))
        },
        {
            "name": "measure_mesh",
            "description": "Measure surface area, volume, bounding box, optional planar cross-section, wall thickness, and curvature.",
            "inputSchema": obj(json!({
                "input": {"type": "string"},
                "section_point": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "section_normal": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "thickness": {"type": "boolean"},
                "curvature": {"type": "boolean"}
            }), json!(["input"]))
        },
        {
            "name": "calib_store",
            "description": "Manage local offline calibration files by serial number (list, import, load).",
            "inputSchema": obj(json!({
                "action": {"type": "string", "enum": ["list", "import", "load"]},
                "dir": {"type": "string"},
                "sn": {"type": "string"},
                "path": {"type": "string"}
            }), json!(["action", "dir"]))
        },
        {
            "name": "turntable_discover",
            "description": "List available USB serial ports (e.g. CH343 turntable controller adapters) without modifying hardware state.",
            "inputSchema": obj(json!({}), json!([]))
        }
    ])
}

/// Arguments that name files or folders.
const PATHS: [&str; 11] = ["input", "output", "out_dir", "path", "dir", "fixed", "moving", "depth_paths", "scans", "main", "donor"];

/// Where a path really leads, following the links of the part that exists.
fn resolve(path: &Path) -> Option<PathBuf> {
    let full = std::path::absolute(path).ok()?;
    let mut rest = Vec::new();
    let mut base = full.as_path();
    loop {
        if let Ok(real) = base.canonicalize() {
            return Some(rest.iter().rev().fold(real, |p, name| p.join(name)));
        }
        // A dangling link or "..": there is no telling where it would lead.
        if base.symlink_metadata().is_ok() {
            return None;
        }
        rest.push(base.file_name()?.to_owned());
        base = base.parent()?;
    }
}

/// Refuses what the user switched off in the settings of Volpe Studio.
fn permit(name: &str, args: &Value, s: &Settings) -> Result<(), ToolError> {
    let refuse = |text: String| Err(ToolError::Failed(format!("{text} (Volpe Studio, Settings > AI assistants)")));
    if !s.mcp_enabled {
        return refuse("the user has switched these tools off".into());
    }
    if !s.mcp_scanner && matches!(name, "probe" | "capture" | "turntable_discover") {
        return refuse("the user does not allow using the scanner".into());
    }
    if !s.mcp_images && name == "view_model" {
        return refuse("the user has not allowed pictures of the models".into());
    }
    if s.mcp_folder.trim().is_empty() {
        return Ok(());
    }
    let Ok(root) = Path::new(s.mcp_folder.trim()).canonicalize() else {
        return refuse(format!("the allowed folder {} does not exist", s.mcp_folder));
    };
    let used = PATHS.iter().filter_map(|key| args.get(key)).flat_map(|v| match v {
        Value::Array(items) => items.iter().filter_map(Value::as_str).collect(),
        _ => v.as_str().into_iter().collect::<Vec<_>>(),
    });
    for path in used {
        if !resolve(Path::new(path)).is_some_and(|p| p.starts_with(&root)) {
            return refuse(format!("{path} is outside the allowed folder {}", root.display()));
        }
    }
    Ok(())
}

/// Files a tool is about to write.
fn targets(name: &str, args: &Value) -> Vec<PathBuf> {
    let text = |key: &str| args.get(key).and_then(Value::as_str).map(PathBuf::from);
    let mut out: Vec<PathBuf> = text("output").into_iter().collect();
    match name {
        "repair_scan" => out.extend(text("output").map(|p| p.with_extension("frames"))),
        "calib_store" if args.get("action").and_then(Value::as_str) == Some("import") => {
            out.extend(text("dir").zip(args.get("sn").and_then(Value::as_str)).map(|(d, sn)| d.join(format!("calib_{sn}.txt"))));
        }
        "capture" => out.extend(text("out_dir").map(|p| p.join("pair_0000_A.pgm"))),
        _ => {}
    }
    out
}

/// Files written since the server started: only these may be replaced.
fn written() -> std::sync::MutexGuard<'static, HashSet<PathBuf>> {
    static OWN: OnceLock<Mutex<HashSet<PathBuf>>> = OnceLock::new();
    OWN.get_or_init(Mutex::default).lock().unwrap_or_else(|e| e.into_inner())
}

/// Runs one tool within the limits set by the user and never over a file that
/// was there before. `Ok` becomes the tool result payload, `Failed` becomes
/// isError. `progress` receives the share of a long task that is done.
pub fn call(name: &str, args: &Value, progress: &dyn Fn(f32)) -> Result<Value, ToolError> {
    let limits = if cfg!(test) { Settings { mcp_images: true, ..Settings::default() } } else { Settings::load(&default_path()) };
    permit(name, args, &limits)?;
    let files = targets(name, args);
    for file in &files {
        if file.symlink_metadata().is_ok() && !resolve(file).is_some_and(|p| written().contains(&p)) {
            return Err(ToolError::Failed(format!("{} exists already and is not replaced: choose another name", file.display())));
        }
    }
    let result = run(name, args, progress)?;
    written().extend(files.iter().filter_map(|f| resolve(f)));
    Ok(result)
}

fn run(name: &str, args: &Value, progress: &dyn Fn(f32)) -> Result<Value, ToolError> {
    match name {
        "probe" => probe(),
        "capture" => capture(args),
        "convert" => convert(args),
        "fuse" => fuse(args),
        "mesh_info" => mesh_info(args),
        "calib_parse" => calib_parse(args),
        "device_validate" => device_validate(args),
        "brightness_levels" => Ok(brightness_levels()),
        "process_mesh" => process_mesh_tool(args),
        "check_scan" => check_scan_tool(args),
        "repair_scan" => repair_scan_tool(args, progress),
        "complete_scan" => complete_scan_tool(args),
        "clean_scan" => clean_scan_tool(args),
        "view_model" => view_model(args),
        "align_meshes" => align_meshes_tool(args),
        "measure_mesh" => measure_mesh_tool(args),
        "calib_store" => calib_store_tool(args),
        "turntable_discover" => turntable_discover_tool(),
        other => Err(ToolError::Unknown(format!("unknown tool {other}"))),
    }
}

fn probe() -> Result<Value, ToolError> {
    let r = volpe_cli::probe().map_err(failed)?;
    Ok(json!({
        "cameras": r.cameras.iter().map(|c| json!({
            "node": c.node.display().to_string(),
            "vid": format!("{:04x}", c.vid),
            "pid": format!("{:04x}", c.pid),
            "usb_dir": c.usb_dir.display().to_string(),
        })).collect::<Vec<_>>(),
        "serial": r.serial,
        "serial_error": r.serial_error,
        "device_type": r.device_type.map(|t| json!({"id": t.as_u8(), "name": t.name()})),
    }))
}

fn capture(args: &Value) -> Result<Value, ToolError> {
    let out = PathBuf::from(req_str(args, "out_dir")?);
    let pairs = opt_usize(args, "pairs", 10)?;
    let level = opt_usize(args, "level", usize::from(volpe_core::brightness::DEFAULT_LEVEL))?;
    if pairs < 1 {
        return Err(ToolError::Invalid("argument pairs must be at least 1".into()));
    }
    let level = u8::try_from(level).ok().filter(|&l| volpe_core::brightness::level(l).is_some()).ok_or_else(|| ToolError::Invalid("argument level must be 1..9".into()))?;
    let saved = volpe_cli::capture(&out, pairs, level).map_err(failed)?;
    Ok(json!({
        "out_dir": out.display().to_string(),
        "pairs": saved.iter().map(|p| json!({
            "a_path": p.a_path.display().to_string(),
            "b_path": p.b_path.display().to_string(),
            "a_timestamp_ms": p.a_timestamp_ms,
            "b_timestamp_ms": p.b_timestamp_ms,
        })).collect::<Vec<_>>(),
    }))
}

fn convert(args: &Value) -> Result<Value, ToolError> {
    let input = req_str(args, "input")?;
    let output = req_str(args, "output")?;
    let r = volpe_cli::convert(Path::new(input), Path::new(output)).map_err(failed)?;
    Ok(json!({"vertices": r.vertices, "faces": r.faces, "output": output}))
}

fn fuse(args: &Value) -> Result<Value, ToolError> {
    let voxel = opt_f32(args, "voxel", 1.0)?;
    if voxel <= 0.0 {
        return Err(ToolError::Invalid("argument voxel must be positive".into()));
    }
    let fa = FuseArgs {
        depth_paths: path_list(args, "depth_paths")?,
        k: Intrinsics { fx: req_f32(args, "fx")?, fy: req_f32(args, "fy")?, cx: req_f32(args, "cx")?, cy: req_f32(args, "cy")? },
        voxel,
        min_weight: opt_f32(args, "min_weight", 0.0)?,
        output: PathBuf::from(req_str(args, "output")?),
        mesh: opt_bool(args, "mesh", false)?,
    };
    let r = volpe_cli::fuse(&fa).map_err(failed)?;
    Ok(json!({"vertices": r.vertices, "faces": r.faces, "mesh": fa.mesh, "output": fa.output.display().to_string()}))
}

fn mesh_info(args: &Value) -> Result<Value, ToolError> {
    let input = req_str(args, "input")?;
    let m = volpe_cli::read_mesh(Path::new(input)).map_err(failed)?;
    let bbox = if m.positions.is_empty() {
        None
    } else {
        let mut min = [f32::MAX; 3];
        let mut max = [f32::MIN; 3];
        for p in &m.positions {
            for i in 0..3 {
                min[i] = min[i].min(p[i]);
                max[i] = max[i].max(p[i]);
            }
        }
        Some(json!({"min": min, "max": max}))
    };
    Ok(json!({
        "vertices": m.vertex_count(),
        "faces": m.faces.len(),
        "has_normals": m.normals.is_some(),
        "has_colors": m.colors.is_some(),
        "has_uvs": m.uvs.is_some(),
        "bbox_mm": bbox,
    }))
}

fn calib_parse(args: &Value) -> Result<Value, ToolError> {
    let path = req_str(args, "path")?;
    let text = std::fs::read_to_string(path).map_err(failed)?;
    let c = volpe_core::calib::parse_calib(&text).map_err(failed)?;
    Ok(json!({
        "dev_id": c.dev_id,
        "calibrate_date": c.calibrate_date,
        "calib_type": c.calib_type,
        "cameras": c.cameras.iter().map(|k| json!({
            "fx": k.fx, "fy": k.fy, "cx": k.cx, "cy": k.cy,
            "dist": k.dist, "rotation": k.rotation, "translation": k.translation,
        })).collect::<Vec<_>>(),
    }))
}

fn device_validate(args: &Value) -> Result<Value, ToolError> {
    let path = req_str(args, "path")?;
    let text = std::fs::read_to_string(path).map_err(failed)?;
    let r = volpe_oneshot::device::load(&text);
    Ok(json!({
        "rc": r.rc,
        "ok": r.rc == 0,
        "messages": r.messages,
        "summary": r.file.map(|f| json!({
            "point_size": f.point_size,
            "rgb_size": f.rgb_size,
            "elements": f.elements.len(),
            "code_rows": f.code.rows,
            "code_cols": f.code.cols,
        })),
    }))
}

fn brightness_levels() -> Value {
    let levels: Vec<Value> = (1..=9u8)
        .map(|n| {
            let l = volpe_core::brightness::level(n).expect("level 1..=9");
            json!({
                "level": n,
                "exposure_log2": l.exposure_log2,
                "gain": l.gain,
                "exposure_100us": volpe_core::brightness::dshow_exposure_to_v4l2_100us(l.exposure_log2),
            })
        })
        .collect();
    json!({
        "default_level": volpe_core::brightness::DEFAULT_LEVEL,
        "initial_level": volpe_core::brightness::INITIAL_LEVEL,
        "backlight": volpe_core::brightness::KYT_BACKLIGHT,
        "levels": levels,
    })
}

fn turntable_discover_tool() -> Result<Value, ToolError> {
    let ports = volpe_device::serial::discover().map_err(failed)?;
    Ok(json!({
        "ports": ports.iter().map(|p| json!({
            "node": p.node.display().to_string(),
            "vid": p.vid.map(|v| format!("{v:04x}")),
            "pid": p.pid.map(|v| format!("{v:04x}")),
            "product": p.product,
        })).collect::<Vec<_>>(),
    }))
}

fn calib_store_tool(args: &Value) -> Result<Value, ToolError> {
    let action = req_str(args, "action")?;
    let dir = PathBuf::from(req_str(args, "dir")?);
    let store = CalibStore::new(&dir);
    match action {
        "list" => Ok(json!({ "serials": store.list() })),
        "import" => {
            let sn = req_str(args, "sn")?;
            let path = req_str(args, "path")?;
            let text = std::fs::read_to_string(path).map_err(failed)?;
            let dst = store.import(sn, &text).map_err(failed)?;
            Ok(json!({ "sn": sn, "path": dst.display().to_string() }))
        }
        "load" => {
            let sn = req_str(args, "sn")?;
            let cal = store.load(sn).map_err(failed)?;
            Ok(json!({ "sn": sn, "cameras": cal.cameras.len(), "dev_id": cal.dev_id }))
        }
        other => Err(ToolError::Invalid(format!("unknown calib_store action {other}"))),
    }
}

fn check_scan_tool(args: &Value) -> Result<Value, ToolError> {
    let c = check_scan(Path::new(req_str(args, "input")?)).map_err(failed)?;
    Ok(json!({
        "points": c.points,
        "triangles": c.triangles,
        "size_mm": c.size_mm,
        "point_spacing_mm": c.spacing_mm,
        "recorded_twice_percent": c.doubled.map(|d| (d * 1000.0).round() / 10.0),
        "loose_parts": c.loose_parts,
        "loose_percent": (c.loose_share * 1000.0).round() / 10.0,
        "open_edges": c.open_edges,
        "stored_frames": c.frames.map(|f| f.0),
        "sudden_jumps": c.frames.map(|f| f.1),
        "advice": c.advice.iter().map(|a| a.text()).collect::<Vec<_>>(),
    }))
}

fn repair_scan_tool(args: &Value, progress: &dyn Fn(f32)) -> Result<Value, ToolError> {
    let scans: Vec<PathBuf> = args.get("scans").and_then(Value::as_array)
        .and_then(|a| a.iter().map(|v| v.as_str().map(PathBuf::from)).collect())
        .filter(|v: &Vec<PathBuf>| !v.is_empty())
        .ok_or_else(|| ToolError::Invalid("scans must be a list of files".into()))?;
    let voxel = opt_f64(args, "voxel")?.map(|v| v as f32);
    let done = repair_scans(&scans, voxel, Path::new(req_str(args, "output")?), progress).map_err(failed)?;
    Ok(json!({
        "points": done.mesh.positions.len(),
        "frames": scans.iter().zip(&done.used).map(|(s, (used, all))| json!({"scan": s, "used": used, "stored": all})).collect::<Vec<_>>(),
        "recorded_twice_percent_before": (done.before * 1000.0).round() / 10.0,
        "recorded_twice_percent": (done.after * 1000.0).round() / 10.0,
    }))
}

fn complete_scan_tool(args: &Value) -> Result<Value, ToolError> {
    let path = |key| req_str(args, key).map(Path::new);
    let added = complete_scan(path("main")?, path("donor")?, path("output")?).map_err(failed)?;
    Ok(json!({"points_added": added}))
}

fn clean_scan_tool(args: &Value) -> Result<Value, ToolError> {
    let share = opt_f64(args, "share")?.unwrap_or(0.2);
    let removed = clean_scan(Path::new(req_str(args, "input")?), Path::new(req_str(args, "output")?), share).map_err(failed)?;
    Ok(json!({"removed": removed}))
}

/// Text form of binary data used in the protocol.
fn base64(data: &[u8]) -> String {
    const SIGNS: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(data.len().div_ceil(3) * 4);
    for chunk in data.chunks(3) {
        let bits = chunk.iter().fold(0u32, |all, b| all << 8 | u32::from(*b)) << (8 * (3 - chunk.len()));
        for i in 0..4 {
            out.push(if i <= chunk.len() { char::from(SIGNS[(bits >> (18 - 6 * i) & 63) as usize]) } else { '=' });
        }
    }
    out
}

/// Key under which a picture travels to the protocol layer.
pub const PICTURE: &str = "image_png";

fn view_model(args: &Value) -> Result<Value, ToolError> {
    let views = match args.get("views") {
        None | Some(Value::Null) => vec![View::Front, View::Right, View::Back, View::Left],
        Some(v) => v.as_array().and_then(|a| a.iter().map(|v| v.as_str().and_then(View::parse)).collect())
            .ok_or_else(|| ToolError::Invalid("views must be a list of known sides".into()))?,
    };
    let mesh = volpe_cli::read_mesh(Path::new(req_str(args, "input")?)).map_err(failed)?;
    let image = picture::sheet(&mesh, &views, opt_usize(args, "size", 400)?, opt_bool(args, "colors", false)?).map_err(failed)?;
    let mut png = Vec::new();
    volpe_io::png::write(&image, &mut png).map_err(failed)?;
    let names: Vec<&str> = views.iter().filter_map(|v| View::ALL.iter().find(|(_, w)| w == v)).map(|(n, _)| *n).collect();
    Ok(json!({"views": names, "width": image.width, "height": image.height, PICTURE: base64(&png)}))
}

fn process_mesh_tool(args: &Value) -> Result<Value, ToolError> {
    let islands_ratio = opt_f64(args, "islands_ratio")?;
    if islands_ratio.is_some_and(|r| r < 0.0) {
        return Err(ToolError::Invalid("islands_ratio must be >= 0".into()));
    }
    let weld_tol = opt_f64(args, "weld_tol")?;
    if weld_tol.is_some_and(|t| t < 0.0) {
        return Err(ToolError::Invalid("weld_tol must be >= 0".into()));
    }
    let pa = ProcessArgs {
        input: PathBuf::from(req_str(args, "input")?),
        output: PathBuf::from(req_str(args, "output")?),
        outliers: opt_bool(args, "outliers", false)?,
        poisson: opt_bool(args, "poisson", false)?,
        detail: opt_usize_opt(args, "detail")?,
        islands_ratio,
        fill_holes: opt_usize_opt(args, "fill_holes")?,
        curved_holes: opt_bool(args, "curved_holes", false)?,
        smooth_iters: opt_usize_opt(args, "smooth_iters")?,
        pin_boundary: opt_bool(args, "pin_boundary", true)?,
        simplify_faces: opt_usize_opt(args, "simplify_faces")?,
        drop_floor: opt_bool(args, "drop_floor", false)?,
        weld_tol,
    };
    let r = process_mesh(&pa).map_err(failed)?;
    Ok(json!({ "vertices": r.vertices, "faces": r.faces, "output": pa.output.display().to_string() }))
}

fn align_meshes_tool(args: &Value) -> Result<Value, ToolError> {
    let method = match opt_str(args, "method")? {
        None | Some("fpfh") => AlignMethodCli::Fpfh,
        Some("4pcs") => AlignMethodCli::Fourpcs,
        Some(other) => return Err(ToolError::Invalid(format!("unknown method {other}"))),
    };
    let radius = opt_f32(args, "radius", 5.0)?;
    if !radius.is_finite() || radius <= 0.0 {
        return Err(ToolError::Invalid("radius must be finite and positive".into()));
    }
    let aa = AlignArgs {
        fixed: PathBuf::from(req_str(args, "fixed")?),
        moving: PathBuf::from(req_str(args, "moving")?),
        method,
        radius,
        refine: opt_bool(args, "refine", true)?,
        output: opt_str(args, "output")?.map(PathBuf::from),
        merge: opt_bool(args, "merge", false)?,
    };
    let r = align_meshes(&aa).map_err(failed)?;
    Ok(json!({
        "rmse": r.rmse,
        "matches": r.matches,
        "inliers": r.inliers,
        "rotation_axis_angle": r.rotation_axis_angle,
        "translation": r.translation,
        "written_vertices": r.written_vertices,
        "written_faces": r.written_faces,
    }))
}

fn parse_vec3_opt(args: &Value, key: &str) -> Result<Option<[f64; 3]>, ToolError> {
    let Some(v) = args.get(key).filter(|v| !v.is_null()) else { return Ok(None) };
    let arr = v.as_array().filter(|a| a.len() == 3).ok_or_else(|| ToolError::Invalid(format!("{key} must be a 3-element array")))?;
    let mut out = [0.0; 3];
    for (i, elem) in arr.iter().enumerate() {
        out[i] = elem.as_f64().filter(|x| x.is_finite()).ok_or_else(|| ToolError::Invalid(format!("{key}[{i}] must be a finite number")))?;
    }
    Ok(Some(out))
}

fn measure_mesh_tool(args: &Value) -> Result<Value, ToolError> {
    let pt = parse_vec3_opt(args, "section_point")?;
    let nrm = parse_vec3_opt(args, "section_normal")?;
    let section_plane = match (pt, nrm) {
        (Some(p), Some(n)) => Some((p, n)),
        (None, None) => None,
        _ => return Err(ToolError::Invalid("provide both section_point and section_normal".into())),
    };
    let r = measure_mesh(&MeasureArgs {
        input: PathBuf::from(req_str(args, "input")?),
        section_plane,
        thickness: opt_bool(args, "thickness", false)?,
        curvature: opt_bool(args, "curvature", false)?,
    })
    .map_err(failed)?;
    Ok(json!({
        "surface_area_mm2": r.surface_area_mm2,
        "volume_mm3": r.volume_mm3,
        "bbox_min": r.bbox_min,
        "bbox_max": r.bbox_max,
        "section_loops": r.section_loops,
        "section_area_mm2": r.section_area_mm2,
        "section_perimeter_mm": r.section_perimeter_mm,
        "thickness_min_max_mean": r.thickness_min_max_mean,
        "curvature_mean_max_abs": r.curvature_mean_max_abs,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(name: &str, args: &Value) -> Result<Value, ToolError> {
        super::call(name, args, &|_| ())
    }

    #[test]
    fn originals_are_never_replaced_and_models_can_be_seen() {
        let dir = std::env::temp_dir().join(format!("volpe-mcp-originals-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let (scan, out) = (dir.join("scan.ply"), dir.join("out.ply"));
        let mesh = volpe_io::Mesh { positions: vec![[0.0, 0.0, 0.0], [9.0, 0.0, 0.0], [0.0, 0.0, 9.0]], faces: vec![[0, 1, 2]], ..Default::default() };
        volpe_cli::write_mesh(&scan, &mesh).unwrap();
        let before = std::fs::read(&scan).unwrap();
        assert!(matches!(call("clean_scan", &json!({"input": scan, "output": scan})), Err(ToolError::Failed(_))));
        assert_eq!(std::fs::read(&scan).unwrap(), before);
        // What the server wrote itself may be improved.
        call("clean_scan", &json!({"input": scan, "output": out})).unwrap();
        call("clean_scan", &json!({"input": scan, "output": out})).unwrap();
        std::fs::write(dir.join("new.frames"), "x").unwrap();
        assert!(matches!(call("repair_scan", &json!({"scans": [scan], "output": dir.join("new.ply")})), Err(ToolError::Failed(m)) if m.contains("new.frames")));
        let seen = call("view_model", &json!({"input": scan, "views": ["front"], "size": 64})).unwrap();
        assert!(seen[PICTURE].as_str().unwrap().starts_with("iVBORw0KGgo"));
        assert_eq!(base64(b"any"), "YW55");
        assert_eq!(base64(b"an"), "YW4=");
        assert!(permit("view_model", &json!({}), &Settings::default()).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn the_user_sets_the_limits() {
        let dir = std::env::temp_dir().join(format!("volpe-mcp-limits-{}", std::process::id()));
        let inside = dir.join("allowed");
        std::fs::create_dir_all(&inside).unwrap();
        std::fs::write(dir.join("secret.ply"), "").unwrap();
        std::os::unix::fs::symlink(&dir, inside.join("link")).unwrap();
        std::os::unix::fs::symlink(dir.join("gone.ply"), inside.join("dangling.ply")).unwrap();
        let mut s = Settings::default();
        let ok = |s: &Settings, name: &str, args: Value| permit(name, &args, s).is_ok();
        assert!(ok(&s, "probe", json!({})) && ok(&s, "mesh_info", json!({"input": "/x.ply"})));
        s.mcp_scanner = false;
        assert!(!ok(&s, "capture", json!({})) && ok(&s, "mesh_info", json!({"input": "/x.ply"})));
        s.mcp_folder = inside.display().to_string();
        let at = |name: &str| json!({"input": inside.join(name)});
        assert!(ok(&s, "mesh_info", at("new/a.ply")));
        for name in ["../secret.ply", "link/secret.ply", "dangling.ply", "none/../../secret.ply"] {
            assert!(!ok(&s, "mesh_info", at(name)), "{name}");
        }
        assert!(!ok(&s, "fuse", json!({"depth_paths": [inside.join("a.pfm"), "/etc/b.pfm"]})));
        s.mcp_enabled = false;
        assert!(!ok(&s, "brightness_levels", json!({})));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn every_tool_has_a_schema() {
        let tools = list();
        let arr = tools.as_array().unwrap();
        assert_eq!(arr.len(), 18);
        for t in arr {
            assert!(t["name"].is_string());
            assert!(t["description"].is_string());
            assert_eq!(t["inputSchema"]["type"], "object");
        }
    }

    #[test]
    fn unknown_tool_and_bad_args() {
        assert!(matches!(call("nope", &json!({})), Err(ToolError::Unknown(_))));
        assert!(matches!(call("convert", &json!({})), Err(ToolError::Invalid(_))));
        assert!(matches!(call("fuse", &json!({"depth_paths": [], "fx": 1, "fy": 1, "cx": 1, "cy": 1, "output": "x.ply"})), Err(ToolError::Invalid(_))));
        assert!(matches!(call("mesh_info", &json!({"input": "/nonexistent.ply"})), Err(ToolError::Failed(_))));
    }

    #[test]
    fn brightness_table() {
        let v = brightness_levels();
        assert_eq!(v["levels"].as_array().unwrap().len(), 9);
        assert_eq!(v["default_level"], 6);
        assert_eq!(v["levels"][0]["exposure_log2"], -9);
        assert_eq!(v["levels"][0]["gain"], 20);
    }

    #[test]
    fn mesh_info_bbox() {
        let dir = std::env::temp_dir().join(format!("volpe-mcp-info-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("m.ply");
        let m = volpe_io::Mesh { positions: vec![[-1.0, 0.0, 2.0], [3.0, 5.0, 2.0]], ..Default::default() };
        volpe_cli::write_mesh(&p, &m).unwrap();
        let v = call("mesh_info", &json!({"input": p.display().to_string()})).unwrap();
        assert_eq!(v["vertices"], 2);
        assert_eq!(v["faces"], 0);
        assert_eq!(v["bbox_mm"]["min"], json!([-1.0, 0.0, 2.0]));
        assert_eq!(v["bbox_mm"]["max"], json!([3.0, 5.0, 2.0]));
        std::fs::remove_dir_all(&dir).unwrap();
    }
}

//! Panel state and worker messages.

use std::{path::PathBuf, sync::Arc};

use eframe::egui;
use volpe_cli::{CapturedPair, MeshReport, ProbeReport};
use volpe_core::calib::CalibFile;
use volpe_core::scene::{ObjectKind, ObjectTree};
use volpe_geom::pose::Pose;
use volpe_io::Mesh;
use volpe_mesh::project::ProjectView;
use volpe_oneshot::device::DeviceFile;

use crate::lang::{say, tr};
use crate::layers::Layer;
use crate::pnm::Pnm;
use crate::raster::camera::{OrbitCamera, Projection};
use crate::raster::render::{Background, ColorScheme, DisplayMode, ShadingMode, Texture};
use crate::settings::Settings;

/// Startup flow: splash -> home -> editor. Offline-first workspace entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    Splash,
    Home,
    Workspace,
}

/// Top-level work mode, chosen in the mode bar.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WorkMode {
    Easy,
    Table,
    Edit,
}

/// Right-hand panel page.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Panel {
    Adjust,
    Process,
    Align,
    Orient,
}

/// Viewport tool latched in the left rail.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tool {
    Select,
    Clip,
    Move,
    Measure,
}

/// Page of the settings dialog.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsPage {
    General,
    Shortcuts,
    Language,
    Scanner,
    Assistants,
}

/// Specialized Volpe panels that open in their own window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Extra {
    Calibration,
    Frames,
    Photos,
    FrameTools,
    DepthFusion,
    Inspection,
    Registration,
    Engine,
}

/// Action waiting for an answer about unsaved changes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Pending {
    New,
    OpenDialog,
    Open(PathBuf),
    Quit,
}

/// Dialog shown over the window.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Modal {
    Unsaved(Pending),
    Process,
    Settings(SettingsPage),
    Export,
    Receive,
    Scanner,
    Turntable,
    Guide,
    About,
    Rename,
}

/// Handheld versus turntable acquisition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScanMode {
    Easy,
    Table,
}

pub struct ScanState {
    pub mode: ScanMode,
    pub distance_guide: bool,
    pub color: bool,
    pub auto_brightness: bool,
    pub auto_bright_last: Option<std::time::Instant>,
    pub frames: usize,
    pub output: String,
    pub replay_paths: String,
    pub saved: Option<PathBuf>,
    pub fine: bool,
    /// Follow printed texture as well as shape; needs the color camera.
    pub texture: bool,
    /// Reopen the preview with the current options once the running one has closed.
    pub restart: bool,
    pub busy: bool,
    pub status: String,
    pub live: Option<volpe_cli::reconstruct::live::LiveScan>,
    pub live_update: Option<volpe_cli::reconstruct::live::Update>,
    pub preview: Option<egui::TextureHandle>,
    pub live_view: Option<crate::panels::scan::LiveView>,
    pub countdown_active: bool,
    pub countdown_left: f32,
    pub countdown_last: Option<std::time::Instant>,
    pub turntable_port: String,
    pub turntable_step_deg: f64,
    pub turntable_vel_dps: f64,
    pub turntable_busy: bool,
    pub turntable_status: String,
    /// Open turntable connection, once made.
    pub table: Option<crate::table::Link>,
    pub table_ready: bool,
    pub table_moving: bool,
    pub table_found: Vec<volpe_device::ble::BleDevice>,
    pub table_searching: bool,
    pub table_kind: crate::table::Kind,
    /// Index of the chosen course: rings, arcs, custom.
    pub table_course: usize,
    /// Move the turntable while recording.
    pub table_follows: bool,
    pub table_tilt: f64,
}

/// How boundary loops are closed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GapFill {
    Flat,
    Domed,
    Smooth,
}

/// Selectable processing steps for the current model.
pub struct ProcessState {
    /// Drop background and loose parts of a point cloud.
    pub main_part: bool,
    pub noise: bool,
    pub noise_neighbors: usize,
    pub noise_deviation: f64,
    pub fusion: bool,
    /// Reconstruction grid cells along the longest side.
    pub fusion_cells: usize,
    pub islands: bool,
    pub repair: bool,
    pub gap: GapFill,
    pub simplify: bool,
    pub target_faces: usize,
    pub denoise: bool,
    pub denoise_custom: bool,
    pub smooth_iters: usize,
    pub texture: bool,
    pub open: [bool; 6],
    pub move_deg: [f64; 3],
    pub move_mm: [f64; 3],
    /// Names of the running steps, logged when they succeed.
    pub pending_log: String,
    pub busy: bool,
    pub status: String,
    pub texture_out: String,
    pub texture_saved: Option<PathBuf>,
}

pub struct DataState {
    pub project: String,
    pub project_path: String,
    pub rename: String,
    pub rename_project: String,
}

pub struct DeviceState {
    pub report: Option<ProbeReport>,
    pub busy: bool,
    pub status: String,
}

pub struct CaptureState {
    pub level: u8,
    pub pairs: usize,
    pub out: String,
    pub done: Vec<CapturedPair>,
    pub thumbs: Vec<egui::TextureHandle>,
    pub busy: bool,
    pub status: String,
}

pub struct FuseState {
    /// One PFM path per line.
    pub paths: String,
    pub fx: String,
    pub fy: String,
    pub cx: String,
    pub cy: String,
    pub voxel: String,
    pub min_weight: String,
    pub output: String,
    pub mesh: bool,
    pub busy: bool,
    pub status: String,
    pub last: Option<MeshReport>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum SelectionTool {
    Rectangle,
    Lasso,
    Polygon,
    Ellipse,
    Connected,
    Sphere,
}

pub enum SceneSelection {
    Vertices(Vec<bool>),
    Faces(Vec<bool>),
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum SelectCombine {
    Replace,
    Add,
    Subtract,
}

impl SceneSelection {
    pub fn flags(&self) -> &[bool] {
        match self {
            Self::Vertices(flags) | Self::Faces(flags) => flags,
        }
    }

    pub fn combine(&mut self, next: &SceneSelection, mode: SelectCombine) {
        match (self, next) {
            (Self::Vertices(dst), Self::Vertices(src)) | (Self::Faces(dst), Self::Faces(src)) => {
                if dst.len() != src.len() {
                    *dst = src.clone();
                    return;
                }
                for (d, &s) in dst.iter_mut().zip(src) {
                    match mode {
                        SelectCombine::Replace => *d = s,
                        SelectCombine::Add => *d |= s,
                        SelectCombine::Subtract => *d &= !s,
                    }
                }
            }
            (dst, src) => {
                *dst = match src {
                    Self::Vertices(v) => Self::Vertices(v.clone()),
                    Self::Faces(f) => Self::Faces(f.clone()),
                };
            }
        }
    }
}

pub struct ViewState {
    pub busy: bool,
    pub status: String,
    pub camera: OrbitCamera,
    pub texture: Option<egui::TextureHandle>,
    pub tex_rev: u64,
    pub tex_size: [usize; 2],
    pub dirty: bool,
    pub show_grid: bool,
    pub scheme: Option<ColorScheme>,
    pub background: Background,
    pub display_mode: DisplayMode,
    pub shading_mode: ShadingMode,
    pub backface_cull: bool,
    pub show_boundaries: bool,
    pub show_bbox: bool,
    pub show_clip_plane: bool,
    pub point_size: usize,
    pub spheres: bool,
    pub tex_map: bool,
    pub lod: bool,
    pub lod_cache_rev: u64,
    pub lod_cache_layer: Option<usize>,
    pub lod_cache_mesh: Option<Arc<Mesh>>,
    pub four_view: bool,
    pub show_gizmo: bool,
    pub select_mode: bool,
    pub selection: Option<SceneSelection>,
    pub select_tool: SelectionTool,
    pub visible_selection: bool,
    pub select_extract_any: bool,
    pub select_radius: f32,
    pub select_color: [u8; 3],
    pub select_tolerance: u8,
    pub basement_offset: f32,
    pub sel_drag: Option<[egui::Pos2; 2]>,
    pub show_axes: bool,
    pub measure_mode: bool,
    pub measure_pts: Vec<[f32; 3]>,
    pub rotate_mode: bool,
    pub rotate_recorded: bool,
    pub align_mode: bool,
    pub sel_poly: Option<Vec<egui::Pos2>>,
    /// Vertices of the polygon being clicked, relative to the viewport origin.
    pub polygon: Vec<egui::Pos2>,
    pub tool: Tool,
    pub show_dims: bool,
    /// Cut plane drawn with the clip tool: point and normal.
    pub cut: Option<([f32; 3], [f32; 3])>,
    /// Surface path between the last two measured points.
    pub surface_path: Vec<[f32; 3]>,
    pub measured_area: Option<f64>,
    /// Size of the active object along X, Y and Z.
    pub extent: Option<[f32; 3]>,
    pub mini: [MiniView; 2],
    /// Frame being looked at, drawn over the model.
    pub frame_cloud: Option<Mesh>,
}

/// One of the two side-by-side views used to match points by hand.
#[derive(Default)]
pub struct MiniView {
    pub camera: Option<OrbitCamera>,
    pub texture: Option<egui::TextureHandle>,
    pub key: Option<(u64, [usize; 2], OrbitCamera, u64)>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MeasureTool {
    Distance,
    Surface,
    Angle,
    Polyline,
    Area,
    Volume,
    PointToPlane,
}

impl MeasureTool {
    pub fn label(self) -> &'static str {
        match self {
            MeasureTool::Distance => tr("2-Point Distance"),
            MeasureTool::Angle => tr("3-Point Angle"),
            MeasureTool::Polyline => tr("Multi-Segment Polyline"),
            MeasureTool::PointToPlane => tr("Point to Plane"),
            MeasureTool::Surface => tr("Along Surface"),
            MeasureTool::Area => tr("Enclosed Area"),
            MeasureTool::Volume => tr("Object Volume"),
        }
    }
}

pub struct ExportState {
    /// File extension of the chosen format.
    pub format: &'static str,
    pub lan_port: String,
    pub lan_dir: String,
    pub lan_busy: bool,
    pub lan_status: String,
    pub busy: bool,
}

/// A computed planar cross-section: area, perimeter and loop vertex count.
pub struct SectionResult {
    pub area_mm2: f64,
    pub perimeter_mm: f64,
    pub vertices: usize,
}

/// Scene revision, drawn cut and number of selected items.
pub type PartKey = (u64, Option<([f32; 3], [f32; 3])>, usize);

pub struct MeasureState {
    pub tool: MeasureTool,
    pub entries: Vec<volpe_mesh::measure::Measurement>,
    pub csv_path: String,
    pub status: String,
    pub sec_point: [String; 3],
    pub sec_normal: [String; 3],
    pub section: Option<SectionResult>,
    pub section_polylines: Vec<Vec<[f32; 3]>>,
    pub plane_point: [String; 3],
    pub plane_normal: [String; 3],
    pub thickness: Option<(f64, f64, f64)>,
    pub curvature: Option<(f64, f64)>,
    pub bbox: Option<([f32; 3], [f32; 3], [f32; 3])>,
    /// Scene revision with its volume, surface area and whether the surface is closed.
    pub solid: Option<(u64, f64, f64, bool)>,
    /// Volume of the selected part, or of both sides of the drawn cut, with the state it was measured in.
    pub parts: Option<(PartKey, Vec<f64>)>,
}

/// Pose-free registration algorithm chosen in the Align tab.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AlignMethod {
    Fpfh,
    Fourpcs,
}

impl AlignMethod {
    pub fn label(self) -> &'static str {
        match self {
            AlignMethod::Fpfh => "FPFH + RANSAC",
            AlignMethod::Fourpcs => "4PCS",
        }
    }
}

/// Which layer the align picking mode adds surface points to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PickSide {
    Fixed,
    Moving,
}

impl PickSide {
    pub fn label(self) -> &'static str {
        match self {
            PickSide::Fixed => tr("Fixed (scene)"),
            PickSide::Moving => tr("Moving"),
        }
    }
}

/// Outcome of an alignment run, kept so the pose can be applied or merged.
#[derive(Debug, Clone, Copy)]
pub struct AlignReport {
    pub pose: Pose,
    pub rmse: f64,
    pub matches: usize,
    pub inliers: usize,
}

pub struct AlignState {
    pub manual: bool,
    pub moving_path: String,
    pub moving: Option<Mesh>,
    pub moving_layer: Option<usize>,
    pub moving_busy: bool,
    pub show_moving: bool,
    pub method: AlignMethod,
    pub radius: String,
    pub refine: bool,
    pub pick_side: PickSide,
    pub fixed_pts: Vec<[f32; 3]>,
    pub moving_pts: Vec<[f32; 3]>,
    pub pose: Option<Pose>,
    pub rmse: f64,
    pub matches: usize,
    pub inliers: usize,
    pub clip_point: [String; 3],
    pub clip_normal: [String; 3],
    pub clip_positive: bool,
    pub clip_moving: bool,
    pub reorient_target: [String; 3],
    pub busy: bool,
    pub status: String,
}

pub struct CalibState {
    pub calib_path: String,
    pub calib: Option<CalibFile>,
    pub calib_busy: bool,
    pub device_path: String,
    pub device: Option<DeviceFile>,
    pub device_report: String,
    pub device_busy: bool,
    pub pgm_path: String,
    pub depth_path: String,
    pub before: Option<egui::TextureHandle>,
    pub after: Option<egui::TextureHandle>,
    pub prev_busy: bool,
    pub store_dir: String,
    pub stored: Vec<(String, PathBuf)>,
    pub status: String,
}

pub struct SettingsState {
    pub values: Settings,
    pub path: PathBuf,
    pub saved_revision: u64,
}

/// Everything the panels read and write.
pub struct State {
    pub phase: Phase,
    pub splash_frames: u32,
    pub mode: WorkMode,
    pub panel: Panel,
    pub modal: Option<Modal>,
    pub extra: Option<Extra>,
    pub show_hints: bool,
    /// Result of the last check of the MCP server.
    pub mcp_status: Option<Result<usize, String>>,
    /// Completed operations with their local time.
    pub history: Vec<(String, String)>,
    pub frames: Option<crate::panels::frames::FrameEditor>,
    pub photos: crate::panels::photos::PhotoState,
    pub home_filter: String,
    pub shortcut_filter: String,
    /// System memory in use (percent) and own memory (MB), refreshed by the app.
    pub memory: Option<(u32, u64)>,
    /// Follow-up to run once the project has been saved.
    pub after_save: Option<Pending>,
    edit_rev: u64,
    saved_rev: u64,
    pub settings_backup: Option<Settings>,
    pub scan: ScanState,
    pub process: ProcessState,
    pub data: DataState,
    pub device: DeviceState,
    pub capture: CaptureState,
    pub fuse: FuseState,
    pub view: ViewState,
    pub export: ExportState,
    pub measure: MeasureState,
    pub align: AlignState,
    pub calib: CalibState,
    pub settings: SettingsState,
    pub layers: Vec<Layer>,
    pub groups: ObjectTree,
    pub active_layer: Option<usize>,
    pub project_settings: String,
    pub project_epoch: u64,
    pub scene: Option<Arc<Mesh>>,
    pub scene_texture: Option<Arc<Texture>>,
    pub scene_rev: u64,
    scene_undo: Vec<SceneSnapshot>,
    scene_redo: Vec<SceneSnapshot>,
    pub logo: Option<egui::TextureHandle>,
    pub status: String,
}

struct SceneSnapshot {
    layers: Vec<Layer>,
    groups: ObjectTree,
    active: Option<usize>,
    moving: Option<Mesh>,
    moving_pose: Option<volpe_geom::pose::Pose>,
    moving_layer: Option<usize>,
}

/// Rigid motion that turns one mesh into the other, if that is all that changed.
fn rigid_motion(old: &Mesh, new: &Mesh) -> Option<Pose> {
    let count = old.positions.len();
    let same = old.faces == new.faces && old.uvs == new.uvs && old.colors == new.colors;
    if !same || count != new.positions.len() || count < 3 {
        return None;
    }
    let step = count.div_ceil(2000);
    let pick = |m: &Mesh| -> Vec<[f64; 3]> { m.positions.iter().step_by(step).map(|p| p.map(f64::from)).collect() };
    let (from, to) = (pick(old), pick(new));
    let pose = volpe_recon::ransac::absolute_orientation(&from, &to)?;
    from.iter().zip(&to).all(|(a, b)| volpe_geom::linalg::dist(pose.apply(*a), *b) < 0.01).then_some(pose)
}

impl State {
    pub fn new(values: Settings, path: PathBuf) -> Self {
        let initial_calib = if !values.calib_path.trim().is_empty()
            && std::path::Path::new(values.calib_path.trim()).is_file()
        {
            values.calib_path.trim().to_string()
        } else {
            String::new()
        };
        State {
            phase: Phase::Splash,
            splash_frames: 0,
            mode: WorkMode::Edit,
            panel: Panel::Process,
            modal: None,
            extra: None,
            show_hints: values.guidance_tips,
            mcp_status: None,
            history: Vec::new(),
            frames: None,
            photos: crate::panels::photos::PhotoState { interval: 1.5, shots: 24, ..Default::default() },
            home_filter: String::new(),
            shortcut_filter: String::new(),
            memory: None,
            after_save: None,
            edit_rev: 0,
            saved_rev: 0,
            settings_backup: None,
            scan: ScanState {
                mode: ScanMode::Easy, distance_guide: true, color: values.slam_mode == 1,
                auto_brightness: true, auto_bright_last: None,
                frames: values.scan_frame_limit as usize,
                output: String::new(), replay_paths: String::new(),
                saved: None, fine: false, texture: values.slam_mode == 1, restart: false, busy: false, status: String::new(),
                live: None, live_update: None, preview: None, live_view: None,
                countdown_active: false, countdown_left: 0.0, countdown_last: None,
                turntable_port: values.turntable_port.clone(),
                turntable_step_deg: values.turntable_step as f64,
                turntable_vel_dps: values.turntable_speed.max(1) as f64 * 6.0,
                turntable_busy: false, turntable_status: String::new(),
                table: None, table_ready: false, table_moving: false, table_found: Vec::new(), table_searching: false,
                table_kind: crate::table::Kind::Simple, table_course: 0, table_follows: true, table_tilt: 0.0,
            },
            process: ProcessState {
                main_part: false, noise: true, noise_neighbors: 50, noise_deviation: 3.0,
                fusion: true, fusion_cells: 96, islands: true,
                repair: false, gap: GapFill::Flat,
                simplify: false, target_faces: 400_000,
                denoise: false, denoise_custom: false, smooth_iters: 10,
                texture: false, open: [false; 6],
                move_deg: [0.0; 3], move_mm: [0.0; 3], pending_log: String::new(),
                busy: false, status: String::new(),
                texture_out: "textured-model".into(), texture_saved: None,
            },
            data: DataState { project: "Untitled".into(), project_path: String::new(), rename: String::new(), rename_project: String::new() },
            device: DeviceState { report: None, busy: false, status: String::new() },
            capture: CaptureState {
                level: values.brightness,
                pairs: 4,
                out: "capture".into(),
                done: Vec::new(),
                thumbs: Vec::new(),
                busy: false,
                status: String::new(),
            },
            fuse: FuseState {
                paths: String::new(),
                fx: "600".into(),
                fy: "600".into(),
                cx: "320".into(),
                cy: "240".into(),
                voxel: values.tsdf_resolution.to_string(),
                min_weight: values.tsdf_min_weight.to_string(),
                output: "fuse.ply".into(),
                mesh: true,
                busy: false,
                status: String::new(),
                last: None,
            },
            view: ViewState {
                busy: false,
                status: String::new(),
                camera: OrbitCamera::default(),
                texture: None,
                tex_rev: 0,
                tex_size: [0, 0],
                dirty: true,
                show_grid: false,
                scheme: None,
                background: Background::Solid,
                display_mode: DisplayMode::Face,
                shading_mode: ShadingMode::Smooth,
                backface_cull: false,
                show_boundaries: false,
                show_bbox: true,
                show_clip_plane: false,
                point_size: (values.point_size.round() as usize).clamp(1, 6),
                spheres: false,
                tex_map: true,
                lod: false,
                lod_cache_rev: 0,
                lod_cache_layer: None,
                lod_cache_mesh: None,
                four_view: false,
                show_gizmo: true,
                select_mode: true,
                selection: None,
                select_tool: SelectionTool::Lasso,
                visible_selection: false,
                select_extract_any: false,
                select_radius: 10.0,
                select_color: [255; 3],
                select_tolerance: 20,
                basement_offset: 0.0,
                sel_drag: None,
                show_axes: false,
                measure_mode: false,
                measure_pts: Vec::new(),
                rotate_mode: false,
                rotate_recorded: false,
                align_mode: false,
                sel_poly: None,
                polygon: Vec::new(),
                tool: Tool::Select,
                show_dims: false,
                cut: None,
                surface_path: Vec::new(),
                measured_area: None,
                extent: None,
                mini: Default::default(),
                frame_cloud: None,
            },
            export: ExportState {
                format: "ply",
                lan_port: values.lan_port.to_string(),
                lan_dir: "received".into(),
                lan_busy: false,
                lan_status: String::new(),
                busy: false,
            },
            measure: MeasureState {
                tool: MeasureTool::Distance,
                entries: Vec::new(),
                csv_path: "measurements.csv".into(),
                status: String::new(),
                sec_point: ["0".into(), "0".into(), "0".into()],
                sec_normal: ["0".into(), "0".into(), "1".into()],
                section: None,
                section_polylines: Vec::new(),
                plane_point: ["0".into(), "0".into(), "0".into()],
                plane_normal: ["0".into(), "0".into(), "1".into()],
                thickness: None,
                curvature: None,
                bbox: None,
                solid: None,
                parts: None,
            },
            align: AlignState {
                manual: false,
                moving_path: String::new(),
                moving: None,
                moving_layer: None,
                moving_busy: false,
                show_moving: true,
                method: AlignMethod::Fpfh,
                radius: "5".into(),
                refine: true,
                pick_side: PickSide::Fixed,
                fixed_pts: Vec::new(),
                moving_pts: Vec::new(),
                pose: None,
                rmse: 0.0,
                matches: 0,
                inliers: 0,
                clip_point: ["0".into(), "0".into(), "0".into()],
                clip_normal: ["0".into(), "0".into(), "1".into()],
                clip_positive: true,
                clip_moving: false,
                reorient_target: ["0".into(), "0".into(), "1".into()],
                busy: false,
                status: String::new(),
            },
            calib: CalibState {
                calib_path: initial_calib.clone(),
                calib: None,
                calib_busy: false,
                device_path: initial_calib,
                device: None,
                device_report: String::new(),
                device_busy: false,
                pgm_path: String::new(),
                depth_path: String::new(),
                before: None,
                after: None,
                prev_busy: false,
                store_dir: String::new(),
                stored: Vec::new(),
                status: String::new(),
            },
            settings: SettingsState {
                saved_revision: values.revision,
                values,
                path,
            },
            layers: Vec::new(),
            groups: ObjectTree::new(),
            active_layer: None,
            project_settings: String::new(),
            project_epoch: 0,
            scene: None,
            scene_texture: None,
            scene_rev: 0,
            scene_undo: Vec::new(),
            scene_redo: Vec::new(),
            logo: None,
            status: tr("Ready").into(),
        }
    }

    /// Picks the interface text for the current language.
    pub fn t(&self, en: &'static str, it: &'static str) -> &'static str {
        match self.settings.values.language.as_str() {
            "it" => it,
            "en" => en,
            other => crate::lang::find(other, en).unwrap_or(en),
        }
    }

    /// Records a completed operation for the status bar and the History menu.
    pub fn log(&mut self, text: impl Into<String>) {
        let text = text.into();
        self.status = text.clone();
        self.history.push((text, crate::system::clock()));
        if self.history.len() > 30 {
            self.history.remove(0);
        }
    }

    pub fn rename_project(&mut self, name: String) {
        if self.data.project != name {
            self.data.project = name;
            self.edit_rev += 1;
        }
    }

    pub fn modified(&self) -> bool {
        self.edit_rev != self.saved_rev
    }

    pub fn mark_saved(&mut self) {
        self.saved_rev = self.edit_rev;
    }

    /// Latches a viewport tool and the pick mode it needs.
    pub fn set_tool(&mut self, tool: Tool) {
        self.view.tool = tool;
        self.view.select_mode = tool == Tool::Select;
        self.view.measure_mode = tool == Tool::Measure;
        self.view.rotate_mode = tool == Tool::Move;
        self.view.align_mode = false;
        self.view.sel_drag = None;
        self.view.sel_poly = None;
        self.view.polygon.clear();
        self.view.cut = None;
        self.clear_measure();
        self.view.dirty = true;
    }

    pub fn clear_measure(&mut self) {
        self.view.measure_pts.clear();
        self.view.surface_path.clear();
        self.view.measured_area = None;
    }

    pub fn set_panel(&mut self, panel: Panel) {
        self.panel = panel;
        self.align.status.clear();
        self.process.status.clear();
        self.align.fixed_pts.clear();
        self.align.moving_pts.clear();
        self.set_tool(self.view.tool);
        if panel == Panel::Orient {
            self.view.select_mode = false;
            self.view.measure_mode = false;
            self.view.rotate_mode = false;
            self.view.align_mode = true;
            self.align.pick_side = PickSide::Fixed;
        }
    }

    pub fn new_project(&mut self) {
        self.data.project = "Untitled".into();
        self.data.project_path.clear();
        self.measure.entries.clear();
        self.measure.section = None;
        self.measure.section_polylines.clear();
        self.load_layers(Vec::new(), ObjectTree::new(), String::new(), None);
        self.history.clear();
    }

    pub fn duplicate_active_layer(&mut self) {
        let Some(index) = self.active_layer else { return };
        if !self.load_objects(&[index]) {
            return;
        }
        let layer = &self.layers[index];
        let name = say("{} copy", &[&layer.name]);
        let tex = layer.texture.clone();
        let mesh = layer.local_mesh();
        let pose = layer.pose();
        self.add_layer(name, mesh, tex);
        if pose != Pose::identity() {
            if let Some(new_idx) = self.active_layer {
                self.layers[new_idx].set_pose(pose);
                self.sync_active();
            }
        }
    }

    pub fn rotate_active_layer(&mut self, dx: f64, dy: f64, right: [f64; 3], center: [f64; 3], record_undo: bool) {
        let Some(index) = self.active_layer else { return };
        if record_undo {
            self.remember_scene();
        }
        self.layers[index].rotate_by([0.0, 0.0, 1.0], -dx * 0.01, center);
        self.layers[index].rotate_by(right, dy * 0.01, center);
        self.sync_active();
    }

    /// Adds the scans of an imported project as separate objects.
    pub fn import_scans(&mut self, project: volpe_mesh::scanproj::Imported) {
        for scan in project.scans {
            let mut frames = scan.frames.into_iter().map(|f| f.mesh);
            let Some(first) = frames.next() else { continue };
            let mesh = frames.fold(first, |all, next| volpe_mesh::tools::merge(&all, &next));
            self.add_layer(scan.name, mesh, None);
            if let (Some(color), Some(layer)) = (scan.color, self.active_layer.and_then(|i| self.layers.get_mut(i))) {
                layer.color = color;
            }
        }
        if self.data.project == "Untitled" {
            self.data.project = project.name;
        }
        self.status = project.warnings.first().cloned().unwrap_or_default();
    }

    /// Display colors and frame files, stored with the project settings.
    pub fn layer_notes(&self) -> String {
        let mut out: String = self.project_settings.lines().filter(|l| !l.starts_with("layer=")).map(|l| format!("{l}\n")).collect();
        for layer in &self.layers {
            let [r, g, b] = layer.color;
            let frames = layer.frames.as_ref().map(|p| p.to_string_lossy().replace(['\n', '\r'], "")).unwrap_or_default();
            out.push_str(&format!("layer={},{},{},{},{}\n", &layer.id(), &r, &g, &b, &frames));
        }
        out
    }

    /// Restores what `layer_notes` stored.
    pub fn apply_layer_notes(&mut self) {
        for line in self.project_settings.lines() {
            let Some(rest) = line.strip_prefix("layer=") else { continue };
            let parts: Vec<&str> = rest.splitn(5, ',').collect();
            let [id, r, g, b, frames] = parts[..] else { continue };
            let (Ok(id), Ok(r), Ok(g), Ok(b)) = (id.parse::<u64>(), r.parse(), g.parse(), b.parse()) else { continue };
            if let Some(layer) = self.layers.iter_mut().find(|l| l.id() == id) {
                layer.color = [r, g, b];
                layer.frames = Some(PathBuf::from(frames)).filter(|p| p.is_file());
            }
        }
    }

    /// Applies one world-space pose per layer as a single undoable edit.
    pub fn move_layers(&mut self, poses: Vec<(usize, Pose)>) {
        self.remember_scene();
        for (index, pose) in poses {
            if let Some(layer) = self.layers.get_mut(index) {
                layer.move_by(pose);
            }
        }
        self.sync_active();
    }

    /// Slides the active object by a world-space offset in millimetres.
    pub fn shift_active_layer(&mut self, offset: [f64; 3], record_undo: bool) {
        let Some(index) = self.active_layer else { return };
        if record_undo {
            self.remember_scene();
        }
        self.layers[index].move_by(Pose { trans: offset, ..Pose::identity() });
        self.sync_active();
    }

    pub fn load_layers(
        &mut self, layers: Vec<Layer>, groups: ObjectTree, settings: String, view: Option<ProjectView>,
    ) {
        self.layers = layers;
        self.groups = groups;
        self.project_epoch = self.project_epoch.wrapping_add(1);
        self.project_settings = settings;
        self.apply_layer_notes();
        self.frames = None;
        self.view.frame_cloud = None;
        self.scene_undo.clear();
        self.scene_redo.clear();
        self.align.moving = None;
        self.align.moving_layer = None;
        self.reset_alignment();
        self.active_layer = if self.groups.active().is_some() {
            None
        } else {
            view.and_then(|v| v.active_object)
                .and_then(|id| self.layers.iter().position(|layer| layer.id() == id))
                .or_else(|| (!self.layers.is_empty()).then_some(0))
        };
        self.saved_rev = self.edit_rev;
        self.view.camera = OrbitCamera::default();
        self.view.four_view = false;
        if let Some(view) = view {
            self.view.camera = OrbitCamera {
                yaw: view.yaw,
                pitch: view.pitch,
                dist: view.distance,
                target: view.target,
                fov_y: view.fov_y,
                projection: if view.orthographic { Projection::Orthographic } else { Projection::Perspective },
            };
            self.view.four_view = view.four_view;
        } else {
            self.fit_layers();
        }
        self.sync_active();
    }

    pub fn project_view(&self) -> ProjectView {
        let camera = self.view.camera;
        ProjectView {
            active_object: self.active_layer.map(|i| self.layers[i].id()),
            yaw: camera.yaw,
            pitch: camera.pitch,
            distance: camera.dist,
            target: camera.target,
            fov_y: camera.fov_y,
            orthographic: camera.projection == Projection::Orthographic,
            four_view: self.view.four_view,
        }
    }

    pub fn add_layer(&mut self, name: String, mesh: Mesh, texture: Option<Arc<Texture>>) {
        let id = match self.layers.iter().map(Layer::id).max() {
            Some(id) if id < u64::MAX - 1 => id + 1,
            Some(_) => {
                self.view.status = tr("No project object IDs remain").into();
                return;
            }
            None => 0,
        };
        self.remember_scene();
        let mut layer = Layer::new(id, name.replace(['\n', '\r', '\t'], " "), mesh, texture);
        layer.parent = self.groups.active().or_else(|| self.active_layer.and_then(|i| self.layers[i].parent));
        self.layers.push(layer);
        self.groups.set_active(None);
        self.active_layer = Some(self.layers.len() - 1);
        self.reset_alignment();
        self.sync_active();
        self.fit_layers();
    }

    pub fn import_surfaces(&mut self, name: String, mut asset: volpe_cli::reconstruct::texture::ObjSurfaces) {
        let count = asset.surfaces.len();
        let vertices: usize = asset.surfaces.iter().map(|surface| surface.mesh.positions.len()).sum();
        let faces: usize = asset.surfaces.iter().map(|surface| surface.mesh.faces.len()).sum();
        let has_image = asset.surfaces.iter().any(|surface| surface.image.is_some());
        self.view.status = say("Loaded {} vertices, {} faces", &[&vertices, &faces]);
        if let Some(warning) = asset.warnings.first() {
            self.view.status.push_str(&say(". Texture: {}", &[&warning]));
        }
        if count == 1 {
            let surface = asset.surfaces.pop().unwrap();
            self.add_layer(name, surface.mesh, surface.image.map(Texture::from_atlas).map(Arc::new));
        } else if count > 1 {
            let start = self.layers.iter().map(Layer::id).max().map_or(0, |id| id + 1);
            if start.checked_add(count as u64).is_none() {
                self.view.status = tr("No project object IDs remain").into();
                return;
            }
            let mut groups = self.groups.clone();
            let group_name = name.replace(['\n', '\r', '\t'], " ");
            let parent = self.groups.active().or_else(|| self.selected_parent());
            let Some(group) = groups.try_add(group_name, ObjectKind::Group, parent) else {
                self.view.status = tr("No project group IDs remain").into();
                return;
            };
            self.remember_scene();
            self.groups = groups;
            self.layers.extend(asset.surfaces.into_iter().enumerate().map(|(i, surface)| {
                let name = surface.name.replace(['\n', '\r', '\t'], " ");
                let mut layer = Layer::new(start + i as u64, name, surface.mesh, surface.image.map(Texture::from_atlas).map(Arc::new));
                layer.parent = Some(group);
                layer
            }));
            self.select_group(group);
            self.fit_layers();
        }
        if has_image {
            self.view.tex_map = true;
        }
    }

    pub fn select_layer(&mut self, index: usize) {
        if index < self.layers.len() && Some(index) != self.active_layer {
            self.groups.set_active(None);
            self.active_layer = Some(index);
            self.reset_alignment();
            self.sync_active();
        }
    }

    pub fn rename_active(&mut self, name: String) {
        let name = name.trim().replace(['\n', '\r', '\t'], " ");
        if name.is_empty() {
            return;
        }
        if let Some(id) = self.groups.active().filter(|&id| self.groups.find(id).is_some_and(|group| group.name != name)) {
            self.remember_scene();
            self.groups.set_name(id, name.clone());
            self.data.rename = name;
        } else if let Some(i) = self.active_layer.filter(|&i| self.layers[i].name != name) {
            self.remember_scene();
            self.layers[i].name = name.clone();
            self.data.rename = name;
        }
    }

    pub fn add_group(&mut self) {
        let parent = self.groups.active();
        let mut groups = self.groups.clone();
        if let Some(id) = groups.try_add(tr("New group"), ObjectKind::Group, parent) {
            self.remember_scene();
            self.groups = groups;
            self.select_group(id);
        } else {
            self.status = tr("No project group IDs remain").into();
        }
    }

    pub fn select_group(&mut self, id: u64) {
        if self.groups.active() != Some(id) && self.groups.find(id).is_some() {
            self.groups.set_active(Some(id));
            self.active_layer = None;
            self.reset_alignment();
            self.sync_active();
        }
    }

    pub fn set_group_visible(&mut self, id: u64, visible: bool) {
        if self.groups.find(id).is_some_and(|group| group.visible != visible) {
            self.remember_scene();
            self.groups.set_visible(id, visible);
            self.scene_changed();
        }
    }

    pub fn layer_visible(&self, layer: &Layer) -> bool {
        layer.parked.is_none() && layer.visible && self.groups.branch_visible(layer.parent)
    }

    pub fn selected_parent(&self) -> Option<u64> {
        if let Some(group) = self.groups.active().and_then(|id| self.groups.find(id)) {
            group.parent
        } else {
            self.active_layer.and_then(|i| self.layers[i].parent)
        }
    }

    pub fn can_move_selection(&self, parent: Option<u64>) -> bool {
        if let Some(id) = self.groups.active() {
            self.groups.can_move(id, parent)
        } else {
            self.active_layer.is_some() && self.selected_parent() != parent
                && parent.is_none_or(|id| self.groups.find(id).is_some())
        }
    }

    pub fn move_selection(&mut self, parent: Option<u64>) {
        if self.can_move_selection(parent) {
            self.remember_scene();
            if let Some(group) = self.groups.active() {
                self.groups.move_to(group, parent);
            } else if let Some(index) = self.active_layer {
                self.layers[index].parent = parent;
            }
            self.scene_changed();
        }
    }

    pub fn remove_group(&mut self, contents: bool) {
        let Some(id) = self.groups.active() else { return };
        let parent = self.selected_parent();
        self.remember_scene();
        if contents {
            self.layers.retain(|layer| !self.groups.in_branch(id, layer.parent));
            self.groups.remove(id);
        } else {
            for layer in self.layers.iter_mut().filter(|layer| layer.parent == Some(id)) {
                layer.parent = parent;
            }
            self.groups.dissolve(id);
        }
        self.groups.set_active(parent);
        self.active_layer = if parent.is_none() && !self.layers.is_empty() { Some(0) } else { None };
        self.reset_alignment();
        self.sync_active();
    }

    pub fn set_layer_visible(&mut self, index: usize, visible: bool) {
        if self.layers.get(index).is_some_and(|layer| layer.visible != visible) {
            self.remember_scene();
            self.layers[index].visible = visible;
            self.scene_changed();
        }
    }

    /// Takes objects out of memory, also from the undo steps that share their geometry.
    pub fn unload_objects(&mut self, indices: &[usize]) {
        for &index in indices {
            let Some(layer) = self.layers.get_mut(index).filter(|l| l.parked.is_none()) else { continue };
            let before = layer.clone();
            if let Err(e) = layer.park() {
                self.status = e;
                break;
            }
            self.spread(index, |l| l.shares_geometry(&before));
        }
        self.align.moving = None;
        self.view.lod_cache_mesh = None;
        self.view.lod_cache_layer = None;
        self.reset_alignment();
        self.sync_active();
    }

    /// Brings objects back into memory. False when one could not be read.
    pub fn load_objects(&mut self, indices: &[usize]) -> bool {
        for &index in indices {
            let Some(layer) = self.layers.get_mut(index) else { continue };
            let Some(parked) = layer.parked.clone() else { continue };
            if let Err(e) = layer.unpark() {
                self.status = e;
                return false;
            }
            self.spread(index, |l| l.parked.as_ref().is_some_and(|p| Arc::ptr_eq(p, &parked)));
            if self.active_layer == Some(index) {
                self.sync_active();
            }
        }
        self.scene_changed();
        true
    }

    fn spread(&mut self, index: usize, same: impl Fn(&Layer) -> bool) {
        let source = self.layers[index].clone();
        for step in self.scene_undo.iter_mut().chain(&mut self.scene_redo) {
            step.layers.iter_mut().filter(|l| same(l)).for_each(|l| l.follow(&source));
        }
    }

    /// Objects in the selected group, or the selected object.
    pub fn chosen_objects(&self) -> Vec<usize> {
        match self.groups.active() {
            Some(id) => (0..self.layers.len()).filter(|&i| self.groups.in_branch(id, self.layers[i].parent)).collect(),
            None => self.active_layer.into_iter().collect(),
        }
    }

    /// Applies an edit that only moved the object, keeping track of its position.
    pub fn edit_moved(&mut self, mesh: Mesh) {
        let motion = self.scene.as_deref().and_then(|old| rigid_motion(old, &mesh));
        match (motion, self.active_layer) {
            (Some(pose), Some(index)) => self.move_layers(vec![(index, pose)]),
            _ => self.edit_scene(Some(mesh)),
        }
    }

    /// Positions an object that was just added, within the same undo step.
    pub fn place_new_layer(&mut self, pose: Pose) {
        if let Some(layer) = self.active_layer.and_then(|i| self.layers.get_mut(i)).filter(|_| pose != Pose::identity()) {
            layer.set_pose(pose);
            self.sync_active();
        }
    }

    /// Replaces scans rebuilt from their frames as one undoable edit. Surfaces
    /// arrive in scan coordinates; `None` removes the object.
    pub fn replace_scans(&mut self, scans: Vec<(u64, Option<(Mesh, PathBuf)>)>) {
        self.remember_scene();
        let active = self.active_layer.and_then(|i| self.layers.get(i)).map(Layer::id);
        for (id, content) in scans {
            let Some(index) = self.layers.iter().position(|l| l.id() == id) else { continue };
            match content {
                Some((mesh, path)) => {
                    let layer = &mut self.layers[index];
                    let mesh = volpe_mesh::tools::transform(&mesh, &layer.pose());
                    layer.replace_geometry(mesh, None);
                    layer.frames = Some(path);
                }
                None => drop(self.layers.remove(index)),
            }
        }
        self.active_layer = active.and_then(|id| self.layers.iter().position(|l| l.id() == id));
        self.reset_alignment();
        self.sync_active();
    }

    pub fn edit_scene(&mut self, mesh: Option<Mesh>) {
        self.replace_active(mesh, self.scene_texture.clone());
    }

    pub fn replace_active(&mut self, mesh: Option<Mesh>, texture: Option<Arc<Texture>>) {
        let Some(index) = self.active_layer else { return };
        let texture = texture.filter(|_| mesh.as_ref().is_some_and(|mesh| mesh.uvs.is_some()));
        let parked = self.layers[index].parked.is_some();
        if !parked && self.scene.as_deref() == mesh.as_ref() && match (&self.scene_texture, &texture) {
            (Some(current), Some(next)) => Arc::ptr_eq(current, next),
            (None, None) => true,
            _ => false,
        } {
            return;
        }
        self.remember_scene();
        match mesh {
            Some(mesh) => self.layers[index].replace_geometry(mesh, texture),
            None => {
                self.layers.remove(index);
                self.active_layer = self.layers.len().checked_sub(1).map(|last| index.min(last));
                self.reset_alignment();
            }
        }
        self.sync_active();
    }

    pub fn can_undo_scene(&self) -> bool {
        !self.scene_undo.is_empty()
    }

    pub fn can_redo_scene(&self) -> bool {
        !self.scene_redo.is_empty()
    }

    pub fn undo_scene(&mut self) {
        if let Some(snapshot) = self.scene_undo.pop() {
            self.edit_rev += 1;
            let current = self.swap_scene(snapshot);
            self.scene_redo.push(current);
        }
    }

    pub fn redo_scene(&mut self) {
        if let Some(snapshot) = self.scene_redo.pop() {
            self.edit_rev += 1;
            let current = self.swap_scene(snapshot);
            self.scene_undo.push(current);
        }
    }

    fn remember_scene(&mut self) {
        self.edit_rev += 1;
        if self.scene_undo.len() >= 12 {
            self.scene_undo.remove(0);
        }
        self.scene_undo.push(SceneSnapshot {
            layers: self.layers.clone(), groups: self.groups.clone(), active: self.active_layer,
            moving: self.align.moving.clone(), moving_pose: self.align.pose, moving_layer: self.align.moving_layer,
        });
        self.scene_redo.clear();
    }

    fn swap_scene(&mut self, snapshot: SceneSnapshot) -> SceneSnapshot {
        let previous = SceneSnapshot {
            layers: std::mem::replace(&mut self.layers, snapshot.layers),
            groups: std::mem::replace(&mut self.groups, snapshot.groups),
            active: std::mem::replace(&mut self.active_layer, snapshot.active),
            moving: std::mem::replace(&mut self.align.moving, snapshot.moving),
            moving_pose: std::mem::replace(&mut self.align.pose, snapshot.moving_pose),
            moving_layer: std::mem::replace(&mut self.align.moving_layer, snapshot.moving_layer),
        };
        self.sync_active();
        previous
    }

    fn sync_active(&mut self) {
        let selected = self.active_layer.and_then(|i| self.layers.get(i));
        self.data.rename = selected.map(|layer| layer.name.clone())
            .or_else(|| self.groups.active().and_then(|id| self.groups.find(id)).map(|group| group.name.clone()))
            .unwrap_or_default();
        self.scene = selected.filter(|layer| layer.parked.is_none()).map(|layer| Arc::clone(&layer.mesh));
        self.scene_texture = selected.and_then(|layer| layer.texture.clone());
        self.view.extent = self.scene.as_deref().and_then(volpe_mesh::measure::bounding_box)
            .map(|(lo, hi)| std::array::from_fn(|i| hi[i] - lo[i]));
        self.scene_changed();
    }

    fn reset_alignment(&mut self) {
        if self.align.moving_layer.take().is_some() {
            self.align.moving = None;
        }
        self.align.pose = None;
        self.align.moving_pts.clear();
    }

    pub fn stage_alignment_layer(&mut self, index: usize) {
        if Some(index) == self.active_layer {
            return;
        }
        if let Some(layer) = self.layers.get(index).filter(|l| l.parked.is_none()) {
            self.set_alignment_moving(layer.mesh.as_ref().clone(), Some(index));
        }
    }

    pub fn set_alignment_moving(&mut self, mesh: Mesh, layer: Option<usize>) {
        self.align.moving = Some(mesh);
        self.align.moving_layer = layer;
        self.align.pose = None;
        self.align.moving_pts.clear();
        self.scene_changed();
    }

    pub fn apply_alignment_pose(&mut self, pose: Pose) {
        if self.align.moving.is_none() {
            return;
        }
        self.remember_scene();
        if let Some(i) = self.align.moving_layer {
            self.layers[i].move_by(pose);
            self.align.moving = Some(self.layers[i].mesh.as_ref().clone());
        } else if let Some(mesh) = &self.align.moving {
            self.align.moving = Some(volpe_mesh::tools::transform(mesh, &pose));
        }
        self.align.pose = None;
        self.align.moving_pts.clear();
        self.scene_changed();
    }

    pub fn clip_alignment_layer(&mut self, mesh: Mesh) {
        self.remember_scene();
        if let Some(i) = self.align.moving_layer {
            let texture = self.layers[i].texture.clone();
            self.layers[i].replace_geometry(mesh.clone(), texture);
        }
        self.align.moving = Some(mesh);
        self.align.moving_pts.clear();
        self.scene_changed();
    }

    pub fn can_merge_alignment(&self) -> bool {
        self.scene.is_some() && self.align.moving.is_some() && self.scene_texture.is_none()
            && self.align.moving_layer.and_then(|i| self.layers[i].texture.as_ref()).is_none()
    }

    pub fn merge_alignment(&mut self, mesh: Mesh) {
        if !self.can_merge_alignment() {
            return;
        }
        let Some(fixed) = self.active_layer else { return };
        self.remember_scene();
        self.layers[fixed].replace_geometry(mesh, None);
        if let Some(moving) = self.align.moving_layer.take() {
            self.layers.remove(moving);
            self.active_layer = Some(if moving < fixed { fixed - 1 } else { fixed });
        }
        self.align.moving = None;
        self.reset_alignment();
        self.sync_active();
    }

    /// Visible objects that can become one: at least two, without textures and
    /// all of the same kind (point clouds or surfaces).
    pub fn mergeable(&self) -> Vec<usize> {
        let shown: Vec<_> = (0..self.layers.len()).filter(|&i| self.layer_visible(&self.layers[i])).collect();
        let cloud = |i: usize| self.layers[i].mesh.faces.is_empty();
        let fits = shown.len() >= 2 && self.active_layer.is_some_and(|i| shown.contains(&i))
            && shown.iter().all(|&i| self.layers[i].texture.is_none() && cloud(i) == cloud(shown[0]));
        if fits { shown } else { Vec::new() }
    }

    /// Joins the visible objects into the selected one, where they now stand.
    pub fn merge_visible(&mut self) {
        let shown = self.mergeable();
        let Some(target) = self.active_layer.filter(|_| !shown.is_empty()) else { return };
        self.remember_scene();
        let first = self.layers[target].mesh.as_ref().clone();
        let mesh = shown.iter().filter(|&&i| i != target)
            .fold(first, |all, &i| volpe_mesh::tools::merge(&all, &self.layers[i].mesh));
        self.layers[target].replace_geometry(mesh, None);
        for &i in shown.iter().rev().filter(|&&i| i != target) {
            self.layers.remove(i);
        }
        self.active_layer = Some(target - shown.iter().filter(|&&i| i < target).count());
        self.align.moving = None;
        self.align.moving_layer = None;
        self.reset_alignment();
        self.sync_active();
    }

    pub fn fit_layers(&mut self) {
        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        for p in self.layers.iter().filter(|l| self.layer_visible(l)).flat_map(|l| &l.mesh.positions) {
            for axis in 0..3 {
                min[axis] = min[axis].min(p[axis]);
                max[axis] = max[axis].max(p[axis]);
            }
        }
        if min[0].is_finite() {
            self.view.camera.fit(&[min, max]);
            self.view.dirty = true;
        }
    }

    fn scene_changed(&mut self) {
        self.scene_rev += 1;
        self.view.selection = None;
        self.view.sel_drag = None;
        self.view.sel_poly = None;
        self.view.polygon.clear();
        self.view.cut = None;
        self.view.frame_cloud = None;
        self.clear_measure();
        self.align.fixed_pts.clear();
        self.view.dirty = true;
    }

    /// True while any background job is running.
    pub fn any_busy(&self) -> bool {
        self.device.busy
            || self.scan.busy
            || self.scan.turntable_busy
            || self.process.busy
            || self.photos.busy
            || self.frames.as_ref().is_some_and(|f| f.busy)
            || self.capture.busy
            || self.fuse.busy
            || self.view.busy
            || self.export.busy
            || self.export.lan_busy
            || self.align.busy
            || self.align.moving_busy
            || self.calib.calib_busy
            || self.calib.device_busy
            || self.calib.prev_busy
    }

    pub fn clear_all_busy(&mut self) {
        self.device.busy = false;
        self.scan.busy = false;
        self.scan.turntable_busy = false;
        self.process.busy = false;
        self.photos.busy = false;
        self.scan.table_searching = false;
        if let Some(f) = &mut self.frames {
            f.busy = false;
        }
        self.capture.busy = false;
        self.fuse.busy = false;
        self.view.busy = false;
        self.export.busy = false;
        self.export.lan_busy = false;
        self.align.busy = false;
        self.align.moving_busy = false;
        self.calib.calib_busy = false;
        self.calib.device_busy = false;
        self.calib.prev_busy = false;
    }
}

/// Results delivered by worker threads.
pub enum WorkerMsg {
    Probe(Result<ProbeReport, String>),
    Capture(Result<Vec<CapturedPair>, String>),
    Scan(PathBuf, Result<volpe_cli::reconstruct::Report, String>),
    Processed(u64, Result<Mesh, String>),
    TextureSaved(PathBuf, Result<volpe_cli::reconstruct::texture::TextureReport, String>),
    Fuse(Result<MeshReport, String>),
    VoxelEstimated(Result<f32, String>),
    ModelLoaded(u64, PathBuf, Result<volpe_cli::reconstruct::texture::ObjSurfaces, String>),
    ProjectLoaded(u64, PathBuf, Result<volpe_mesh::project::Project, String>),
    Exported(Result<MeshReport, String>),
    Calib(Result<CalibFile, String>),
    Device(Result<volpe_oneshot::device::LoadResult, String>),
    Undistorted(Result<(Pnm, Pnm), String>),
    DepthDecoded(Result<volpe_cli::DecodeReport, String>),
    AlignMoving(Result<Mesh, String>),
    Aligned(u64, Result<AlignReport, String>),
    /// Object completed with points of others, and how many were added.
    Completed(u64, Result<(Mesh, usize), String>),
    BatchAligned(u64, Result<(usize, f64, Vec<(usize, Pose)>), String>),
    TurntableStatus(Result<String, String>),
    Table(crate::table::Report),
    TablesFound(Result<Vec<volpe_device::ble::BleDevice>, String>),
    Frames(u64, Result<crate::panels::frames::FrameResult, String>),
    PhotoLoaded(PathBuf, Result<volpe_mesh::texture::Image, String>),
    ScansImported(u64, Result<volpe_mesh::scanproj::Imported, String>),
    LanReceived(Result<volpe_core::lan_transfer::TransferReport, String>),
    CalibImported(Result<String, String>),
    DialogResult(crate::dialog::DialogTarget, Result<Option<PathBuf>, String>),
    WorkerPanicked(String),
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model(x: f32) -> Mesh {
        Mesh { positions: vec![[x, 0.0, 0.0]], ..Mesh::default() }
    }

    #[test]
    fn scene_history_restores_the_moving_layer_after_a_merge() {
        let mut s = State::new(Settings::default(), PathBuf::new());
        s.add_layer("fixed".into(), model(1.0), None);
        s.align.moving = Some(model(2.0));
        s.edit_scene(Some(model(3.0)));
        s.align.moving = None;
        s.undo_scene();
        assert_eq!(s.scene.as_deref(), Some(&model(1.0)));
        assert_eq!(s.align.moving, Some(model(2.0)));
        s.redo_scene();
        assert_eq!(s.scene.as_deref(), Some(&model(3.0)));
        assert_eq!(s.align.moving, None);
        s.undo_scene();
        s.edit_scene(Some(model(4.0)));
        assert!(!s.can_redo_scene());
    }

    #[test]
    fn visible_objects_become_one_and_can_be_split_again() {
        let mut s = State::new(Settings::default(), PathBuf::new());
        for (name, x) in [("a", 1.0), ("hidden", 2.0), ("b", 3.0), ("c", 4.0)] {
            s.add_layer(name.into(), model(x), None);
        }
        s.set_layer_visible(1, false);
        s.select_layer(2);
        s.merge_visible();
        let names: Vec<_> = s.layers.iter().map(|l| l.name.as_str()).collect();
        assert_eq!(names, ["hidden", "b"]);
        assert_eq!(s.active_layer, Some(1));
        assert_eq!(s.scene.as_ref().unwrap().positions.len(), 3);
        assert!(s.mergeable().is_empty());
        s.undo_scene();
        assert_eq!(s.layers.len(), 4);
    }

    #[test]
    fn project_layers_keep_untouched_texture_pose_and_cloud_data() {
        use volpe_geom::cloud::PointCloud;
        use volpe_mesh::{project::{ObjectData, Project}, texture::Image};

        let atlas = Image { width: 1, height: 1, rgb: vec![30, 60, 90] };
        let mut p = Project::new("Cloud and texture");
        let mut mesh = model(2.0);
        mesh.uvs = Some(vec![[0.0, 0.0]]);
        p.add_textured_mesh("Textured layer", mesh.clone(), Pose::identity(), atlas.clone());
        let cloud = PointCloud::new(vec![[4.0, 0.0, 0.0]]);
        let pose = Pose::from_rodrigues_trans([0.0; 3], [10.0, 0.0, 0.0]);
        let cloud_id = p.add_cloud("Cloud layer", cloud.clone(), pose);

        let mut s = State::new(Settings::default(), PathBuf::new());
        s.load_layers(p.objects.into_iter().map(Layer::from_object).collect(), p.groups, "keep=true\n".into(), None);
        s.select_layer(1);
        assert_eq!(s.scene.as_deref(), Some(&model(14.0)));
        s.edit_scene(Some(model(16.0)));
        s.set_layer_visible(1, false);
        s.select_layer(0);
        let first = s.layers[0].to_object().unwrap();
        assert_eq!(first.texture, Some(atlas));
        assert!(matches!(first.data, ObjectData::Mesh(m) if m == mesh));
        let changed = s.layers[1].to_object().unwrap();
        assert_eq!(changed.id, cloud_id);
        assert_eq!(changed.pose, pose);
        assert!(!changed.visible);
        assert!(matches!(changed.data, ObjectData::Cloud(c) if c.points == vec![[6.0, 0.0, 0.0]]));
        s.undo_scene();
        s.undo_scene();
        let restored = s.layers[1].to_object().unwrap();
        assert!(restored.visible);
        assert!(matches!(restored.data, ObjectData::Cloud(c) if c == cloud));
        assert_eq!(s.project_settings, "keep=true\n");
    }

    #[test]
    fn project_reopens_selected_object_and_view() {
        use volpe_mesh::project::Project;

        let mut state = State::new(Settings::default(), PathBuf::new());
        state.add_layer("First".into(), model(1.0), None);
        state.add_layer("Selected".into(), model(3.0), None);
        state.view.camera.orbit(17.0, -31.0);
        state.view.camera.target = [12.0, -6.0, 7.0];
        state.view.camera.projection = Projection::Orthographic;
        state.view.four_view = true;
        let expected = state.project_view();

        let mut project = Project::new("Saved view");
        project.settings_text = "view=keep\n".into();
        project.objects = state.layers.iter().rev().map(|l| l.to_object().unwrap()).collect();
        project.view = Some(expected);
        let text = project.to_text();
        assert!(Project::parse(&text.replace("view 1 ", "view 1 NaN ")).is_err());
        let reopened = Project::parse(&text).unwrap();
        state.load_layers(
            reopened.objects.into_iter().map(Layer::from_object).collect(),
            reopened.groups,
            reopened.settings_text,
            reopened.view,
        );
        assert_eq!(state.active_layer, Some(0));
        assert_eq!(state.scene.as_deref(), Some(&model(3.0)));
        assert_eq!(state.project_view(), expected);
        assert_eq!(state.project_settings, "view=keep\n");
    }

    #[test]
    fn nested_groups_reopen_and_undo_visibility_and_removal() {
        use volpe_mesh::project::Project;

        let mut state = State::new(Settings::default(), PathBuf::new());
        state.add_layer("Outside".into(), model(1.0), None);
        state.add_group();
        let parent = state.groups.active().unwrap();
        state.rename_active("Parent".into());
        state.add_group();
        let child = state.groups.active().unwrap();
        state.rename_active("Child".into());
        state.add_layer("Inside".into(), model(9.0), None);
        assert_eq!(state.layers[1].parent, Some(child));
        state.select_group(parent);
        assert!(!state.can_move_selection(Some(child)));
        state.set_group_visible(parent, false);
        assert!(state.layer_visible(&state.layers[0]));
        assert!(!state.layer_visible(&state.layers[1]));
        assert!(state.layers[1].visible);

        let mut project = Project::new("Nested");
        project.groups = state.groups.clone();
        project.objects = state.layers.iter().map(|l| l.to_object().unwrap()).collect();
        project.view = Some(state.project_view());
        let text = project.to_text();
        assert!(Project::parse(&text.replace("group\t0\t-\t", "group\t0\t1\t")).is_err());
        assert!(Project::parse(&text.replace("parent 1", "parent 99")).is_err());
        let reopened = Project::parse(&text).unwrap();
        state.load_layers(
            reopened.objects.into_iter().map(Layer::from_object).collect(),
            reopened.groups,
            reopened.settings_text,
            reopened.view,
        );
        assert_eq!(state.groups.active(), Some(parent));
        assert!(state.active_layer.is_none());
        assert_eq!(state.groups.find(child).unwrap().parent, Some(parent));
        assert!(!state.layer_visible(&state.layers[1]));
        state.remove_group(false);
        assert!(state.layer_visible(&state.layers[1]));
        assert_eq!(state.groups.find(child).unwrap().parent, None);
        state.undo_scene();
        assert!(!state.layer_visible(&state.layers[1]));
        state.remove_group(true);
        assert_eq!(state.layers.len(), 1);
        state.undo_scene();
        assert_eq!(state.layers[1].mesh.as_ref(), &model(9.0));
        assert_eq!(state.layers[1].parent, Some(child));
    }

    #[test]
    fn applying_alignment_updates_project_pose_with_an_undo() {
        let mut s = State::new(Settings::default(), PathBuf::new());
        s.add_layer("moving".into(), model(1.0), None);
        s.add_layer("fixed".into(), model(10.0), None);
        s.stage_alignment_layer(0);
        let motion = Pose::from_rodrigues_trans([0.0; 3], [9.0, 0.0, 0.0]);
        s.apply_alignment_pose(motion);
        assert_eq!(s.layers[0].mesh.positions[0], [10.0, 0.0, 0.0]);
        let moved = s.layers[0].to_object().unwrap();
        assert_eq!(moved.pose, motion);
        assert!(matches!(moved.data, volpe_mesh::project::ObjectData::Mesh(m) if m == model(1.0)));
        s.undo_scene();
        assert_eq!(s.layers[0].mesh.positions[0], [1.0, 0.0, 0.0]);
        assert_eq!(s.active_layer, Some(1));
    }

    fn corner(x: f32) -> Mesh {
        Mesh { positions: vec![[x, 0.0, 0.0], [x + 1.0, 0.0, 0.0], [x, 2.0, 0.0], [x, 0.0, 3.0]], faces: vec![[0, 1, 2], [0, 2, 3]], ..Mesh::default() }
    }

    #[test]
    fn unloaded_objects_free_memory_and_come_back_unchanged() {
        let mut s = State::new(Settings::default(), PathBuf::new());
        let texture = Arc::new(Texture { width: 1, height: 1, pixels: vec![[9, 8, 7]] });
        let mesh = Mesh { uvs: Some(vec![[0.1, 0.9]; 4]), normals: Some(vec![[0.0, 0.0, 1.0]; 4]), ..corner(1.0) };
        s.add_layer("a".into(), mesh.clone(), Some(texture));
        s.shift_active_layer([5.0, 0.0, 0.0], true);
        s.shift_active_layer([0.0, 1.0, 0.0], true);
        let world = s.layers[0].mesh.as_ref().clone();
        let watch = Arc::downgrade(&s.layers[0].mesh);
        s.unload_objects(&[0]);
        assert!(watch.upgrade().is_none() && s.scene.is_none());
        assert_eq!(s.layers[0].count(), 2);
        assert!(!s.layer_visible(&s.layers[0]));
        let saved = s.layers[0].to_object().unwrap();
        assert!(matches!(&saved.data, volpe_mesh::project::ObjectData::Mesh(m) if *m == mesh) && saved.texture.is_some());
        // Undo while unloaded, then load: every step returns to its own position.
        s.undo_scene();
        assert!(s.load_objects(&[0]));
        assert_eq!(s.scene.as_ref().unwrap().positions[0], [6.0, 0.0, 0.0]);
        s.redo_scene();
        assert_eq!(s.scene.as_deref(), Some(&world));
        assert_eq!(s.scene_texture.as_ref().unwrap().pixels, [[9, 8, 7]]);
        s.unload_objects(&[0]);
        s.edit_scene(None);
        assert!(s.layers.is_empty());
        s.undo_scene();
        assert!(s.load_objects(&[0]));
        assert_eq!(s.scene.as_deref(), Some(&world));
    }

    #[test]
    fn rigid_edits_keep_the_scan_position() {
        let mut s = State::new(Settings::default(), PathBuf::new());
        s.add_layer("a".into(), corner(0.0), None);
        let moved = volpe_mesh::tools::transform_6axis(&corner(0.0), [10.0, 0.0, 0.0], [0.0, 0.0, 90.0]);
        s.edit_moved(moved.clone());
        assert!(s.layers[0].pose() != Pose::identity());
        // A surface rebuilt in scan coordinates lands where the object is.
        s.replace_scans(vec![(0, Some((corner(0.0), PathBuf::from("x.frames"))))]);
        for (a, b) in s.scene.as_ref().unwrap().positions.iter().zip(&moved.positions) {
            assert!((0..3).all(|i| (a[i] - b[i]).abs() < 1e-3));
        }
        // Turning the faces around moves nothing but must not be lost.
        let mut flipped = s.scene.as_ref().unwrap().as_ref().clone();
        flipped.faces.iter_mut().for_each(|f| f.swap(1, 2));
        s.edit_moved(flipped.clone());
        assert_eq!(s.scene.as_deref(), Some(&flipped));
        s.edit_moved(corner(500.0));
        s.undo_scene();
        assert!(s.layers[0].frames.is_some());
        assert!(rigid_motion(&corner(0.0), &Mesh { positions: vec![[0.0; 3]; 4], ..Mesh::default() }).is_none());
    }
}

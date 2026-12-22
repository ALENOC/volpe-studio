//! Typed application settings with plain key=value file persistence.
//!
//! Covers the settings-manager role: scan and fusion parameters, smoothing,
//! Poisson reconstruction, frame rate, language, theme, measurement unit,
//! turntable motion, recent file/project lists and working paths. No external
//! dependencies; lists are pipe-separated on disk.

/// Measurement unit for distances shown in the UI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unit {
    Millimeter,
    Inch,
}

impl Unit {
    /// Parses `mm`/`millimeter` or `inch`/`in`; anything else is millimeter.
    pub fn parse(s: &str) -> Unit {
        match s.trim().to_ascii_lowercase().as_str() {
            "inch" | "in" => Unit::Inch,
            _ => Unit::Millimeter,
        }
    }

    /// Short token used on disk.
    pub fn token(self) -> &'static str {
        match self {
            Unit::Millimeter => "mm",
            Unit::Inch => "inch",
        }
    }

    /// Millimeters per one display unit.
    pub fn mm_per_unit(self) -> f64 {
        match self {
            Unit::Millimeter => 1.0,
            Unit::Inch => 25.4,
        }
    }

    /// Formats a millimeter distance in this unit, e.g. "25.400 mm" or "1.000 in".
    pub fn display(self, mm: f64) -> String {
        let value = mm / self.mm_per_unit();
        let suffix = match self {
            Unit::Millimeter => "mm",
            Unit::Inch => "in",
        };
        format!("{value:.3} {suffix}")
    }
}

/// Maximum number of entries kept in each recent list.
pub const RECENT_CAP: usize = 10;

/// All persisted application settings.
#[derive(Debug, Clone, PartialEq)]
pub struct Settings {
    pub use_gpu_mode: bool,
    pub fuzzy_decode: bool,
    pub extended_frame_limit: u32,
    pub fast_scan: bool,
    pub slam_mode: u32,
    pub tsdf_resolution: f32,
    pub tsdf_min_weight: f32,
    pub point_size: f32,
    pub frame_rate_high: u32,
    pub frame_rate_medium: u32,
    pub frame_rate_low: u32,
    pub smooth_param1: f32,
    pub smooth_param2: f32,
    pub poisson_resolution: f32,
    pub poisson_samples_per_node: f32,
    pub poisson_trim_value: f32,
    pub poisson_island_area_ratio: f32,
    pub voxel_leaf: f32,
    pub language: String,
    pub dark_theme: bool,
    pub unit: Unit,
    pub turntable_speed: u32,
    pub turntable_step: u32,
    pub oem_type: u32,
    pub brightness: u8,
    pub project_path: String,
    pub saved_dir: String,
    pub recent_files: Vec<String>,
    pub recent_projects: Vec<String>,
    pub line_width: f32,
    pub vertex_color: [u8; 3],
    pub edge_color: [u8; 3],
    pub selected_color: [u8; 3],
    pub countdown_secs: u8,
    pub preview_in_hand_mode: bool,
    pub guidance_tips: bool,
    pub repetitive_pattern_opt: bool,
    pub use_original_cloud_after_opt: bool,
    pub auto_fusion_level: u8,
    pub manual_fusion_level: u8,
    pub auto_reorient_axis: bool,
    pub scan_frame_limit: u32,
    pub stitching_enhancement: bool,
    /// Handheld scans keep only the object in front.
    pub ignore_background: bool,
    pub scan_near_mm: f32,
    pub scan_far_mm: f32,
    pub turntable_port: String,
    /// Stops of the custom two-axis course as `tilt,rotation; ...`.
    pub turntable_course: String,
    /// How faint a scanned surface may be, from 1 to 9.
    pub sensitivity: u8,
    pub calib_path: String,
    pub lan_port: u16,
    /// Assistants may run the tools of the MCP server.
    pub mcp_enabled: bool,
    /// The MCP server may use the connected scanner.
    pub mcp_scanner: bool,
    /// The MCP server may send pictures of the models to the assistant.
    pub mcp_images: bool,
    /// Folder the MCP server is limited to, empty for no limit.
    pub mcp_folder: String,
    /// Bumped on every mutation so observers can detect changes.
    pub revision: u64,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            use_gpu_mode: false,
            fuzzy_decode: false,
            extended_frame_limit: 0,
            fast_scan: false,
            slam_mode: 0,
            tsdf_resolution: 1.0,
            tsdf_min_weight: 1.0,
            point_size: 1.0,
            frame_rate_high: 30,
            frame_rate_medium: 15,
            frame_rate_low: 8,
            smooth_param1: 0.5,
            smooth_param2: 0.5,
            poisson_resolution: 8.0,
            poisson_samples_per_node: 1.5,
            poisson_trim_value: 0.0,
            poisson_island_area_ratio: 0.0,
            voxel_leaf: 1.0,
            language: "en".to_string(),
            dark_theme: true,
            unit: Unit::Millimeter,
            turntable_speed: 5,
            turntable_step: 10,
            oem_type: 0,
            brightness: crate::brightness::DEFAULT_LEVEL,
            project_path: String::new(),
            saved_dir: String::new(),
            recent_files: Vec::new(),
            recent_projects: Vec::new(),
            line_width: 1.0,
            vertex_color: [240, 151, 77],
            edge_color: [60, 60, 70],
            selected_color: [230, 60, 60],
            countdown_secs: 3,
            preview_in_hand_mode: true,
            guidance_tips: true,
            repetitive_pattern_opt: false,
            use_original_cloud_after_opt: false,
            auto_fusion_level: 2,
            manual_fusion_level: 4,
            auto_reorient_axis: true,
            scan_frame_limit: 320,
            stitching_enhancement: false,
            ignore_background: false,
            scan_near_mm: 200.0,
            scan_far_mm: 650.0,
            turntable_port: String::new(),
            turntable_course: "0,0; 0,360; 30,360; 30,0".into(),
            sensitivity: 5,
            calib_path: String::new(),
            lan_port: 8765,
            mcp_enabled: true,
            mcp_scanner: true,
            mcp_images: false,
            mcp_folder: String::new(),
            revision: 0,
        }
    }
}

/// Inserts `path` at the front of `list`, removing duplicates and capping length.
fn push_recent(list: &mut Vec<String>, path: &str) {
    let clean = path.trim();
    if clean.is_empty() || clean.contains(['\n', '\r']) {
        return;
    }
    list.retain(|p| p != clean);
    list.insert(0, clean.to_string());
    list.truncate(RECENT_CAP);
}

fn escape_recent(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for b in s.bytes() {
        match b {
            b'%' => out.push_str("%25"),
            b'|' => out.push_str("%7C"),
            b'\n' => out.push_str("%0A"),
            b'\r' => out.push_str("%0D"),
            _ => out.push(b as char),
        }
    }
    out
}

fn unescape_recent(s: &str) -> String {
    let bytes = s.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            if let Ok(hex) = std::str::from_utf8(&bytes[i + 1..i + 3]) {
                if let Ok(val) = u8::from_str_radix(hex, 16) {
                    out.push(val);
                    i += 3;
                    continue;
                }
            }
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// `$XDG_CONFIG_HOME`, falling back to `~/.config`.
pub fn config_root() -> std::path::PathBuf {
    use std::path::PathBuf;
    std::env::var_os("XDG_CONFIG_HOME").map(PathBuf::from).filter(|p| p.is_absolute()).unwrap_or_else(|| {
        std::env::var_os("HOME").map(PathBuf::from).unwrap_or_else(|| PathBuf::from(".")).join(".config")
    })
}

/// Settings file shared by the programs: `volpe-studio/settings.conf` in [`config_root`].
pub fn default_path() -> std::path::PathBuf {
    config_root().join("volpe-studio").join("settings.conf")
}

impl Settings {
    /// Records a recently opened file and bumps the revision.
    pub fn push_recent_file(&mut self, path: &str) {
        push_recent(&mut self.recent_files, path);
        self.revision += 1;
    }

    /// Records a recently opened project and bumps the revision.
    pub fn push_recent_project(&mut self, path: &str) {
        push_recent(&mut self.recent_projects, path);
        self.revision += 1;
    }

    /// Marks the settings changed (for observers) without altering values.
    pub fn touch(&mut self) {
        self.revision += 1;
    }

    /// Loads settings from `text`; unknown keys and invalid values are ignored.
    pub fn parse(text: &str) -> Settings {
        let mut s = Settings::default();
        for line in text.lines() {
            let Some((k, v)) = line.split_once('=') else { continue };
            let (k, v) = (k.trim(), v.trim());
            let b = |s: &mut bool| *s = v == "1" || v.eq_ignore_ascii_case("true");
            match k {
                "use_gpu_mode" => b(&mut s.use_gpu_mode),
                "fuzzy_decode" => b(&mut s.fuzzy_decode),
                "fast_scan" => b(&mut s.fast_scan),
                "dark_theme" => b(&mut s.dark_theme),
                "extended_frame_limit" => set_u32(&mut s.extended_frame_limit, v),
                "slam_mode" => set_u32(&mut s.slam_mode, v),
                "frame_rate_high" => set_pos_u32(&mut s.frame_rate_high, v),
                "frame_rate_medium" => set_pos_u32(&mut s.frame_rate_medium, v),
                "frame_rate_low" => set_pos_u32(&mut s.frame_rate_low, v),
                "turntable_speed" => set_pos_u32(&mut s.turntable_speed, v),
                "turntable_step" => set_pos_u32(&mut s.turntable_step, v),
                "oem_type" => set_u32(&mut s.oem_type, v),
                "tsdf_resolution" => set_pos_f32(&mut s.tsdf_resolution, v),
                "tsdf_min_weight" => set_nonneg_f32(&mut s.tsdf_min_weight, v),
                "point_size" => set_pos_f32(&mut s.point_size, v),
                "smooth_param1" => set_nonneg_f32(&mut s.smooth_param1, v),
                "smooth_param2" => set_nonneg_f32(&mut s.smooth_param2, v),
                "poisson_resolution" => set_pos_f32(&mut s.poisson_resolution, v),
                "poisson_samples_per_node" => set_pos_f32(&mut s.poisson_samples_per_node, v),
                "poisson_trim_value" => set_nonneg_f32(&mut s.poisson_trim_value, v),
                "poisson_island_area_ratio" => set_nonneg_f32(&mut s.poisson_island_area_ratio, v),
                "voxel_leaf" => set_pos_f32(&mut s.voxel_leaf, v),
                "brightness" => {
                    if let Ok(n) = v.parse::<u8>() {
                        if (1..=9).contains(&n) {
                            s.brightness = n;
                        }
                    }
                }
                "unit" => s.unit = Unit::parse(v),
                "language" => {
                    if !v.is_empty() {
                        s.language = v.to_string();
                    }
                }
                "project_path" => s.project_path = v.to_string(),
                "saved_dir" => s.saved_dir = v.to_string(),
                "recent_files" => s.recent_files = split_list(v),
                "recent_projects" => s.recent_projects = split_list(v),
                "line_width" => set_pos_f32(&mut s.line_width, v),
                "vertex_color" => set_rgb(&mut s.vertex_color, v),
                "edge_color" => set_rgb(&mut s.edge_color, v),
                "selected_color" => set_rgb(&mut s.selected_color, v),
                "countdown_secs" => {
                    if let Ok(n) = v.parse::<u8>() {
                        s.countdown_secs = n.min(30);
                    }
                }
                "preview_in_hand_mode" => b(&mut s.preview_in_hand_mode),
                "guidance_tips" => b(&mut s.guidance_tips),
                "repetitive_pattern_opt" => b(&mut s.repetitive_pattern_opt),
                "use_original_cloud_after_opt" => b(&mut s.use_original_cloud_after_opt),
                "auto_fusion_level" => {
                    if let Ok(n) = v.parse::<u8>() {
                        if (1..=5).contains(&n) {
                            s.auto_fusion_level = n;
                        }
                    }
                }
                "manual_fusion_level" => {
                    if let Ok(n) = v.parse::<u8>() {
                        if (1..=5).contains(&n) {
                            s.manual_fusion_level = n;
                        }
                    }
                }
                "auto_reorient_axis" => b(&mut s.auto_reorient_axis),
                "scan_frame_limit" => {
                    if let Ok(n) = v.parse::<u32>() {
                        if (1..=800).contains(&n) {
                            s.scan_frame_limit = n;
                        }
                    }
                }
                "stitching_enhancement" => b(&mut s.stitching_enhancement),
                "ignore_background" => b(&mut s.ignore_background),
                "scan_near_mm" => set_pos_f32(&mut s.scan_near_mm, v),
                "scan_far_mm" => set_pos_f32(&mut s.scan_far_mm, v),
                "turntable_port" => s.turntable_port = v.to_string(),
                "turntable_course" => s.turntable_course = v.to_string(),
                "sensitivity" => {
                    if let Ok(n) = v.parse::<u8>() {
                        s.sensitivity = n.clamp(1, 9);
                    }
                }
                "calib_path" => s.calib_path = v.to_string(),
                "mcp_enabled" => b(&mut s.mcp_enabled),
                "mcp_scanner" => b(&mut s.mcp_scanner),
                "mcp_images" => b(&mut s.mcp_images),
                "mcp_folder" => s.mcp_folder = v.to_string(),
                "lan_port" => {
                    if let Ok(n) = v.parse::<u16>() {
                        if n > 0 {
                            s.lan_port = n;
                        }
                    }
                }
                // gui.conf backward-compat aliases
                "voxel" => set_pos_f32(&mut s.tsdf_resolution, v),
                "min_weight" => set_nonneg_f32(&mut s.tsdf_min_weight, v),
                "theme" => s.dark_theme = v != "light",
                _ => {}
            }
        }
        if s.scan_far_mm <= s.scan_near_mm {
            s.scan_near_mm = 200.0;
            s.scan_far_mm = 650.0;
        }
        s
    }

    /// Serializes to key=value lines (lists pipe-separated).
    pub fn to_text(&self) -> String {
        let mut t = String::new();
        let bool_tok = |x: bool| if x { "1" } else { "0" };
        t.push_str(&format!("use_gpu_mode={}\n", bool_tok(self.use_gpu_mode)));
        t.push_str(&format!("fuzzy_decode={}\n", bool_tok(self.fuzzy_decode)));
        t.push_str(&format!("extended_frame_limit={}\n", self.extended_frame_limit));
        t.push_str(&format!("fast_scan={}\n", bool_tok(self.fast_scan)));
        t.push_str(&format!("slam_mode={}\n", self.slam_mode));
        t.push_str(&format!("tsdf_resolution={}\n", self.tsdf_resolution));
        t.push_str(&format!("tsdf_min_weight={}\n", self.tsdf_min_weight));
        t.push_str(&format!("point_size={}\n", self.point_size));
        t.push_str(&format!("frame_rate_high={}\n", self.frame_rate_high));
        t.push_str(&format!("frame_rate_medium={}\n", self.frame_rate_medium));
        t.push_str(&format!("frame_rate_low={}\n", self.frame_rate_low));
        t.push_str(&format!("smooth_param1={}\n", self.smooth_param1));
        t.push_str(&format!("smooth_param2={}\n", self.smooth_param2));
        t.push_str(&format!("poisson_resolution={}\n", self.poisson_resolution));
        t.push_str(&format!("poisson_samples_per_node={}\n", self.poisson_samples_per_node));
        t.push_str(&format!("poisson_trim_value={}\n", self.poisson_trim_value));
        t.push_str(&format!("poisson_island_area_ratio={}\n", self.poisson_island_area_ratio));
        t.push_str(&format!("voxel_leaf={}\n", self.voxel_leaf));
        t.push_str(&format!("language={}\n", self.language));
        t.push_str(&format!("dark_theme={}\n", bool_tok(self.dark_theme)));
        t.push_str(&format!("unit={}\n", self.unit.token()));
        t.push_str(&format!("turntable_speed={}\n", self.turntable_speed));
        t.push_str(&format!("turntable_step={}\n", self.turntable_step));
        t.push_str(&format!("oem_type={}\n", self.oem_type));
        t.push_str(&format!("brightness={}\n", self.brightness));
        t.push_str(&format!("project_path={}\n", self.project_path));
        t.push_str(&format!("saved_dir={}\n", self.saved_dir));
        let rf: Vec<String> = self.recent_files.iter().map(|s| escape_recent(s)).collect();
        let rp: Vec<String> = self.recent_projects.iter().map(|s| escape_recent(s)).collect();
        t.push_str(&format!("recent_files={}\n", rf.join("|")));
        t.push_str(&format!("recent_projects={}\n", rp.join("|")));
        t.push_str(&format!("line_width={}\n", self.line_width));
        t.push_str(&format!("vertex_color={},{},{}\n", self.vertex_color[0], self.vertex_color[1], self.vertex_color[2]));
        t.push_str(&format!("edge_color={},{},{}\n", self.edge_color[0], self.edge_color[1], self.edge_color[2]));
        t.push_str(&format!("selected_color={},{},{}\n", self.selected_color[0], self.selected_color[1], self.selected_color[2]));
        t.push_str(&format!("countdown_secs={}\n", self.countdown_secs));
        t.push_str(&format!("preview_in_hand_mode={}\n", bool_tok(self.preview_in_hand_mode)));
        t.push_str(&format!("guidance_tips={}\n", bool_tok(self.guidance_tips)));
        t.push_str(&format!("repetitive_pattern_opt={}\n", bool_tok(self.repetitive_pattern_opt)));
        t.push_str(&format!("use_original_cloud_after_opt={}\n", bool_tok(self.use_original_cloud_after_opt)));
        t.push_str(&format!("auto_fusion_level={}\n", self.auto_fusion_level));
        t.push_str(&format!("manual_fusion_level={}\n", self.manual_fusion_level));
        t.push_str(&format!("auto_reorient_axis={}\n", bool_tok(self.auto_reorient_axis)));
        t.push_str(&format!("scan_frame_limit={}\n", self.scan_frame_limit));
        t.push_str(&format!("stitching_enhancement={}\n", bool_tok(self.stitching_enhancement)));
        t.push_str(&format!("ignore_background={}\n", bool_tok(self.ignore_background)));
        t.push_str(&format!("scan_near_mm={}\n", self.scan_near_mm));
        t.push_str(&format!("scan_far_mm={}\n", self.scan_far_mm));
        t.push_str(&format!("turntable_port={}\n", self.turntable_port));
        t.push_str(&format!("turntable_course={}\n", self.turntable_course.replace(['\n', '\r'], " ")));
        t.push_str(&format!("sensitivity={}\n", self.sensitivity));
        t.push_str(&format!("calib_path={}\n", self.calib_path));
        t.push_str(&format!("lan_port={}\n", self.lan_port));
        t.push_str(&format!("mcp_enabled={}\n", bool_tok(self.mcp_enabled)));
        t.push_str(&format!("mcp_scanner={}\n", bool_tok(self.mcp_scanner)));
        t.push_str(&format!("mcp_images={}\n", bool_tok(self.mcp_images)));
        t.push_str(&format!("mcp_folder={}\n", self.mcp_folder.replace(['\n', '\r'], " ")));
        t
    }

    /// Loads from a file; a missing or unreadable file gives the defaults.
    pub fn load(p: &std::path::Path) -> Settings {
        match std::fs::read_to_string(p) {
            Ok(text) => Settings::parse(&text),
            Err(_) => Settings::default(),
        }
    }

    /// Writes to a file, creating the parent directory.
    pub fn save(&self, p: &std::path::Path) -> Result<(), String> {
        if let Some(dir) = p.parent() {
            std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
        }
        // Replaced in one step: the MCP server may be reading it.
        let target = p.canonicalize().unwrap_or_else(|_| p.to_path_buf());
        let draft = target.with_extension(format!("{}.tmp", std::process::id()));
        std::fs::write(&draft, self.to_text()).and_then(|()| std::fs::rename(&draft, &target)).map_err(|e| e.to_string())
    }
}

fn set_u32(dst: &mut u32, v: &str) {
    if let Ok(n) = v.parse::<u32>() {
        *dst = n;
    }
}

fn set_pos_u32(dst: &mut u32, v: &str) {
    if let Ok(n) = v.parse::<u32>() {
        if n > 0 {
            *dst = n;
        }
    }
}

fn set_pos_f32(dst: &mut f32, v: &str) {
    if let Ok(x) = v.parse::<f32>() {
        if x > 0.0 && x.is_finite() {
            *dst = x;
        }
    }
}

fn set_nonneg_f32(dst: &mut f32, v: &str) {
    if let Ok(x) = v.parse::<f32>() {
        if x >= 0.0 && x.is_finite() {
            *dst = x;
        }
    }
}

fn set_rgb(dst: &mut [u8; 3], v: &str) {
    let mut parts = v.split(',');
    let (Some(a), Some(b), Some(c), None) = (parts.next(), parts.next(), parts.next(), parts.next()) else {
        return;
    };
    if let (Ok(r), Ok(g), Ok(bl)) = (a.trim().parse::<u8>(), b.trim().parse::<u8>(), c.trim().parse::<u8>()) {
        *dst = [r, g, bl];
    }
}

fn split_list(v: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for part in v.split('|') {
        let part = unescape_recent(part.trim());
        if !part.is_empty() && !part.contains(['\n', '\r']) && !out.iter().any(|p| p == &part) {
            out.push(part);
        }
    }
    out.truncate(RECENT_CAP);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip() {
        let mut s = Settings::default();
        s.tsdf_resolution = 0.5;
        s.language = "it".to_string();
        s.unit = Unit::Inch;
        s.dark_theme = false;
        s.fast_scan = true;
        s.mcp_scanner = false;
        s.mcp_folder = "/tmp/a=b".into();
        s.calib_path = "/tmp/calib_JMM8000001.txt".to_string();
        s.push_recent_file("/a.ply");
        s.push_recent_project("/proj");
        let text = s.to_text();
        let back = Settings::parse(&text);
        assert_eq!(back.tsdf_resolution, 0.5);
        assert_eq!(back.language, "it");
        assert_eq!(back.unit, Unit::Inch);
        assert!(!back.dark_theme);
        assert!(back.fast_scan && back.mcp_enabled && !back.mcp_scanner);
        assert_eq!(back.mcp_folder, "/tmp/a=b");
        assert_eq!(back.recent_files, vec!["/a.ply".to_string()]);
        assert_eq!(back.recent_projects, vec!["/proj".to_string()]);
    }

    #[test]
    fn invalid_values_ignored() {
        let s = Settings::parse(
            "tsdf_resolution=-1\npoint_size=abc\nbrightness=99\nframe_rate_high=0\nunit=furlong\n",
        );
        let d = Settings::default();
        assert_eq!(s.tsdf_resolution, d.tsdf_resolution);
        assert_eq!(s.point_size, d.point_size);
        assert_eq!(s.brightness, d.brightness);
        assert_eq!(s.frame_rate_high, d.frame_rate_high);
        assert_eq!(s.unit, Unit::Millimeter);
    }

    #[test]
    fn recent_dedup_cap_and_order() {
        let mut s = Settings::default();
        for i in 0..(RECENT_CAP + 3) {
            s.push_recent_file(&format!("/f{i}"));
        }
        assert_eq!(s.recent_files.len(), RECENT_CAP);
        assert_eq!(s.recent_files[0], format!("/f{}", RECENT_CAP + 2));
        // re-push an existing entry moves it to the front without duplicating
        let existing = s.recent_files[3].clone();
        s.push_recent_file(&existing);
        assert_eq!(s.recent_files[0], existing);
        assert_eq!(s.recent_files.iter().filter(|p| **p == existing).count(), 1);
        assert!(s.revision > 0);
    }

    #[test]
    fn parse_preserves_recent_order() {
        let s = Settings::parse("recent_files=/c|/a|/b|/a\n");
        assert_eq!(s.recent_files, vec!["/c".to_string(), "/a".to_string(), "/b".to_string()]);
    }

    #[test]
    fn unit_conversion() {
        assert_eq!(Unit::parse("inch"), Unit::Inch);
        assert_eq!(Unit::parse("MM"), Unit::Millimeter);
        assert!((Unit::Inch.mm_per_unit() - 25.4).abs() < 1e-9);
        assert_eq!(Unit::Millimeter.mm_per_unit(), 1.0);
        assert_eq!(Unit::Millimeter.display(25.4), "25.400 mm");
        assert_eq!(Unit::Inch.display(25.4), "1.000 in");
        assert_eq!(Unit::Inch.display(50.8), "2.000 in");
    }

    #[test]
    fn file_roundtrip_and_missing() {
        let dir = std::env::temp_dir().join(format!("volpe-core-settings-{}", std::process::id()));
        let p = dir.join("app.conf");
        let mut s = Settings::default();
        s.voxel_leaf = 2.0;
        s.save(&p).unwrap();
        assert_eq!(Settings::load(&p).voxel_leaf, 2.0);
        std::fs::remove_dir_all(&dir).unwrap();
        assert_eq!(Settings::load(std::path::Path::new("/nonexistent/volpe/app.conf")), Settings::default());
    }
}

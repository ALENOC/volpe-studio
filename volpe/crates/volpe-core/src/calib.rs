//! Hardware calibration text files (`calib_<SN>.txt`, `calib.txt`, `calibnear.txt`, `calibfar.txt`).
//!
//! Header lines start with `*` and hold `DevID:`, `CalibrateDate:` and `Type:` items
//! separated by `***`. Each camera is one line of exactly 15 numbers separated by spaces.
//! Fields store pinhole intrinsics, lens distortion and rigid extrinsics.

use std::fmt;
use std::path::{Path, PathBuf};

/// Parameters of one camera, from one 15-number line.
#[derive(Debug, Clone, PartialEq)]
pub struct CameraParam {
    /// Focal length x in pixels.
    pub fx: f64,
    /// Focal length y in pixels.
    pub fy: f64,
    /// Principal point x in pixels.
    pub cx: f64,
    /// Principal point y in pixels.
    pub cy: f64,
    /// Distortion coefficients (k1, k2, p1, p2, k3).
    pub dist: [f32; 5],
    /// Rotation vector (three components, radians).
    pub rotation: [f64; 3],
    /// Translation vector (three components, millimetres).
    pub translation: [f64; 3],
}

/// Content of a calibration file.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct CalibFile {
    /// Value of the `DevID:` header item.
    pub dev_id: Option<String>,
    /// Value of the `CalibrateDate:` header item.
    pub calibrate_date: Option<String>,
    /// Value of the `Type:` header item.
    pub calib_type: Option<String>,
    /// Cameras in file order.
    pub cameras: Vec<CameraParam>,
}

/// Error returned by [`parse_calib`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CalibError {
    /// The text has no 15-number camera line.
    NoCamera,
    /// A file could not be read or written.
    Io(String),
}

impl fmt::Display for CalibError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CalibError::NoCamera => write!(f, "calibration file has no camera line"),
            CalibError::Io(msg) => write!(f, "calibration io error: {msg}"),
        }
    }
}

impl std::error::Error for CalibError {}

/// Parses the text of a calibration file.
pub fn parse_calib(text: &str) -> Result<CalibFile, CalibError> {
    let mut out = CalibFile::default();
    for raw in text.lines() {
        let line = raw.trim();
        if line.starts_with('*') {
            parse_header(line, &mut out);
        } else if let Some(cam) = parse_camera(line) {
            out.cameras.push(cam);
        }
    }
    if out.cameras.is_empty() {
        Err(CalibError::NoCamera)
    } else {
        Ok(out)
    }
}

fn parse_header(line: &str, out: &mut CalibFile) {
    for piece in line.split("***") {
        let item = piece.trim_matches(|c: char| c == '*' || c.is_whitespace());
        let fields: [(&str, &mut Option<String>); 3] = [
            ("DevID:", &mut out.dev_id),
            ("CalibrateDate:", &mut out.calibrate_date),
            ("Type:", &mut out.calib_type),
        ];
        for (key, slot) in fields {
            if let Some(rest) = item.strip_prefix(key) {
                *slot = Some(rest.trim().to_string());
            }
        }
    }
}

fn parse_camera(line: &str) -> Option<CameraParam> {
    let values: Vec<f64> = line
        .split_whitespace()
        .map(str::parse::<f64>)
        .collect::<Result<_, _>>()
        .ok()?;
    if values.len() != 15 || values.iter().any(|v| !v.is_finite()) {
        return None;
    }
    let v = &values;
    Some(CameraParam {
        fx: v[0],
        fy: v[1],
        cx: v[2],
        cy: v[3],
        dist: [v[4] as f32, v[5] as f32, v[6] as f32, v[7] as f32, v[8] as f32],
        rotation: [v[9], v[10], v[11]],
        translation: [v[12], v[13], v[14]],
    })
}

impl CalibFile {
    /// Camera at `index` in file order.
    pub fn camera(&self, index: usize) -> Option<&CameraParam> {
        self.cameras.get(index)
    }

    /// The point (depth/IR) camera: the first line in the file.
    pub fn point_camera(&self) -> Option<&CameraParam> {
        self.cameras.first()
    }

    /// The RGB camera: the second line when present, else the first.
    pub fn rgb_camera(&self) -> Option<&CameraParam> {
        self.cameras.get(1).or_else(|| self.cameras.first())
    }
}

/// A local directory of calibration text files keyed by device serial number.
///
/// Files are named `calib_<SN>.txt`. Covers listing, importing and loading
/// plain-text calibration files per device serial number.
#[derive(Debug, Clone)]
pub struct CalibStore {
    dir: PathBuf,
}

fn sn_path(dir: &Path, sn: &str) -> Result<PathBuf, CalibError> {
    if sn.is_empty() || sn == "." || sn == ".." || sn.contains('/') || sn.contains('\\') {
        return Err(CalibError::Io(format!("invalid serial number: {sn:?}")));
    }
    Ok(dir.join(format!("calib_{sn}.txt")))
}

impl CalibStore {
    /// Opens a store rooted at `dir` (created lazily on import).
    pub fn new(dir: impl Into<PathBuf>) -> Self {
        CalibStore { dir: dir.into() }
    }

    /// The directory backing this store.
    pub fn dir(&self) -> &Path {
        &self.dir
    }

    /// Path of the calibration file for `sn`.
    pub fn path_for(&self, sn: &str) -> Result<PathBuf, CalibError> {
        sn_path(&self.dir, sn)
    }

    /// Serial numbers present in the store, sorted and deduplicated.
    pub fn list(&self) -> Vec<String> {
        let mut sns = Vec::new();
        let Ok(entries) = std::fs::read_dir(&self.dir) else { return sns };
        for entry in entries.flatten() {
            let name = entry.file_name();
            let Some(name) = name.to_str() else { continue };
            if let Some(rest) = name.strip_prefix("calib_") {
                if let Some(sn) = rest.strip_suffix(".txt") {
                    if !sn.is_empty() {
                        sns.push(sn.to_string());
                    }
                }
            }
        }
        sns.sort();
        sns.dedup();
        sns
    }

    /// Validates and writes `text` as the calibration for `sn`.
    pub fn import(&self, sn: &str, text: &str) -> Result<PathBuf, CalibError> {
        parse_calib(text)?;
        let path = sn_path(&self.dir, sn)?;
        std::fs::create_dir_all(&self.dir).map_err(|e| CalibError::Io(e.to_string()))?;
        std::fs::write(&path, text).map_err(|e| CalibError::Io(e.to_string()))?;
        Ok(path)
    }

    /// Copies an existing calibration file into the store under `sn`.
    pub fn copy_from(&self, sn: &str, src: &Path) -> Result<PathBuf, CalibError> {
        let text = std::fs::read_to_string(src).map_err(|e| CalibError::Io(e.to_string()))?;
        self.import(sn, &text)
    }

    /// Reads and parses the calibration for `sn`.
    pub fn load(&self, sn: &str) -> Result<CalibFile, CalibError> {
        let path = sn_path(&self.dir, sn)?;
        let text = std::fs::read_to_string(&path).map_err(|e| CalibError::Io(e.to_string()))?;
        parse_calib(&text)
    }

    /// Loads the calibration for `sn`, or `None` when absent or invalid.
    pub fn get(&self, sn: &str) -> Option<CalibFile> {
        self.load(sn).ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = "*DevID: JMM8***CalibrateDate: 2026-01-01***Type: fox\n\
        300 300 32 24 0 0 0 0 0 0 0 0 0 0 0\n\
        600 600 64 48 0 0 0 0 0 0 0 0 1 2 3\n";

    fn temp_store(tag: &str) -> (CalibStore, PathBuf) {
        let dir = std::env::temp_dir().join(format!("volpe-calib-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        (CalibStore::new(&dir), dir)
    }

    #[test]
    fn parse_two_cameras_and_selection() {
        let c = parse_calib(SAMPLE).unwrap();
        assert_eq!(c.cameras.len(), 2);
        assert_eq!(c.dev_id.as_deref(), Some("JMM8"));
        assert_eq!(c.point_camera().unwrap().fx, 300.0);
        assert_eq!(c.rgb_camera().unwrap().fx, 600.0);
        assert_eq!(c.rgb_camera().unwrap().translation, [1.0, 2.0, 3.0]);
        assert!(c.camera(2).is_none());
    }

    #[test]
    fn rgb_falls_back_to_first() {
        let one = "*DevID: X\n300 300 32 24 0 0 0 0 0 0 0 0 0 0 0\n";
        let c = parse_calib(one).unwrap();
        assert_eq!(c.rgb_camera().unwrap().fx, 300.0);
    }

    #[test]
    fn store_import_list_load_roundtrip() {
        let (store, dir) = temp_store("roundtrip");
        store.import("SNB", SAMPLE).unwrap();
        store.import("SNA", SAMPLE).unwrap();
        assert_eq!(store.list(), vec!["SNA".to_string(), "SNB".to_string()]);
        let loaded = store.load("SNA").unwrap();
        assert_eq!(loaded.cameras.len(), 2);
        assert!(store.get("SNA").is_some());
        assert!(store.get("MISSING").is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn store_copy_from_file() {
        let (store, dir) = temp_store("copy");
        std::fs::create_dir_all(&dir).unwrap();
        let src = dir.join("source.txt");
        std::fs::write(&src, SAMPLE).unwrap();
        store.copy_from("SNC", &src).unwrap();
        assert_eq!(store.list(), vec!["SNC".to_string()]);
        assert_eq!(store.load("SNC").unwrap().cameras.len(), 2);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn store_rejects_bad_sn_and_text() {
        let (store, dir) = temp_store("reject");
        assert!(store.import("../evil", SAMPLE).is_err());
        assert!(store.import("a/b", SAMPLE).is_err());
        assert!(store.import("", SAMPLE).is_err());
        assert!(store.import("SN", "not a calib").is_err());
        assert!(store.load("absent").is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }
}

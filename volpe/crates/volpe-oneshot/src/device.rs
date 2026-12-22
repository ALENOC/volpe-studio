//! Device parameter file (`calib.txt`) and coded pattern validation.

use crate::scan::{atoi, Scanner};

/// One 15-number camera or projector line, as written in the file.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RawCameraLine(pub [f32; 15]);

/// Entry of the element table (`%d %f %f`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Element {
    /// Element id.
    pub id: i32,
    /// First parameter.
    pub a: f32,
    /// Second parameter.
    pub b: f32,
}

/// Coded pattern: `rows` x `cols` bits, stored row major (value -1 marks an invalid bit).
#[derive(Debug, Clone, PartialEq)]
pub struct Code {
    /// Rows of the pattern (4 or 6).
    pub rows: usize,
    /// Columns of the pattern (normally 216 or 343).
    pub cols: usize,
    /// Bits, `bits[r * cols + c]`.
    pub bits: Vec<i8>,
}

const FOX_COLUMNS: usize = 246;
const FOX_LEVELS: [i32; 6] = [1, 3, 2, 4, 1, 2];

impl Code {
    /// Bit at row `r`, column `c`.
    pub fn bit(&self, r: usize, c: usize) -> i8 {
        self.bits[r * self.cols + c]
    }

    /// Column label: bits of rows 0, 1, 2 as a 3-bit number.
    pub fn label(&self, c: usize) -> i32 {
        i32::from(self.bit(0, c)) + 2 * i32::from(self.bit(1, c)) + 4 * i32::from(self.bit(2, c))
    }

    /// 4-bit window of column `c` starting at row `r` (cyclic).
    pub fn window(&self, r: usize, c: usize) -> i32 {
        let b = |k: usize| i32::from(self.bit((r + k) % self.rows, c));
        b(0) + 2 * b(1) + 4 * b(2) + 8 * b(3)
    }

    /// Gets the six-symbol Fox sequence in projector column order.
    ///
    /// Each symbol is the left rotation of the six-level master column.
    /// The rotations have distinct parity patterns, so the bits retain
    /// enough information to identify each symbol.
    pub fn fox_symbols(&self) -> Option<Vec<u8>> {
        let rows = FOX_LEVELS.len();
        if self.rows != rows || self.cols != FOX_COLUMNS || self.bits.len() != rows * self.cols {
            return None;
        }
        (0..self.cols)
            .map(|column| {
                (0..rows)
                    .find(|&shift| {
                        (0..rows).all(|row| {
                            let level = FOX_LEVELS[(row + shift) % rows];
                            i32::from(self.bit(row, column)) == (level - 1) % 2
                        })
                    })
                    .map(|shift| shift as u8)
            })
            .collect()
    }
}

/// Parsed device file.
#[derive(Debug, Clone, PartialEq)]
pub struct DeviceFile {
    /// Line 1: image size of the point (depth) camera.
    pub point_size: (i32, i32),
    /// Line 2, as stored. On the Fox, the first value is twice the projector column pitch.
    pub rgb_size: (f32, f32),
    /// Line 3.
    pub line3: (i32, i32),
    /// Line 4.
    pub line4: (i32, i32),
    /// Lines 5 to 7.
    pub cameras: [RawCameraLine; 3],
    /// Element table.
    pub elements: Vec<Element>,
    /// Coded pattern.
    pub code: Code,
}

/// Diagnostic messages produced when loading a device file.
pub mod msg {
    /// Unreadable file.
    pub const LOAD_FAILED: &str = "The device file has no window table or no pattern.";
    /// Column count warning.
    pub const WRONG_COLS: &str = "The pattern should have 216 or 343 columns.";
    /// Same window, different label.
    pub const DUPLICATE: &str = "The same pattern window appears with two labels.";
    /// Not exactly six windows.
    pub const SIX_ELEMENTS: &str = "The pattern must be made of exactly six windows.";
}

/// Outcome of loading a device file.
#[derive(Debug, Clone, PartialEq)]
pub struct LoadResult {
    /// 0 ok, 1 code rejected, 2 unreadable.
    pub rc: i32,
    /// Diagnostic messages, in order.
    pub messages: Vec<&'static str>,
    /// The parsed file when it was readable.
    pub file: Option<DeviceFile>,
}

const MAX_LINE: usize = 0x400;

/// Why a device file could not be read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParseError {
    /// A value is missing or unreadable, or the file ends early.
    Read,
    /// Element table or code is empty.
    Empty,
}

/// Reads the device file text.
pub fn parse(text: &str) -> Result<DeviceFile, ParseError> {
    parse_inner(text).ok_or(ParseError::Read)?
}

fn parse_inner(text: &str) -> Option<Result<DeviceFile, ParseError>> {
    let mut s = Scanner::new(text);
    let point_size = (s.int()?, s.int()?);
    let rgb_size = (s.float()?, s.float()?);
    let line3 = (s.int()?, s.int()?);
    let line4 = (s.int()?, s.int()?);
    let mut cameras = [RawCameraLine([0.0; 15]); 3];
    for cam in &mut cameras {
        for v in cam.0.iter_mut() {
            *v = s.float()?;
        }
    }
    let n1 = s.int()?;
    let mut elements = Vec::new();
    for _ in 0..n1.max(0) {
        elements.push(Element { id: s.int()?, a: s.float()?, b: s.float()? });
    }
    let n2 = s.int()?;
    s.skip_ws();
    let mut lines: Vec<Vec<i32>> = Vec::new();
    for _ in 0..n2.max(0) {
        let line = s.line(MAX_LINE)?;
        lines.push(line.split(' ').map(atoi).collect());
    }
    if elements.is_empty() || lines.is_empty() {
        return Some(Err(ParseError::Empty));
    }
    let rows = if lines.iter().all(|l| l.len() == 6) { 6 } else { 4 };
    let cols = lines.len();
    let mut bits = vec![-1i8; rows * cols];
    for (c, l) in lines.iter().enumerate() {
        for r in 0..rows {
            bits[r * cols + c] = match l.get(r) {
                Some(&v) => ((v.wrapping_sub(1)) % 2) as i8,
                None => -1,
            };
        }
    }
    Some(Ok(DeviceFile { point_size, rgb_size, line3, line4, cameras, elements, code: Code { rows, cols, bits } }))
}

/// Checks the coded pattern.
///
/// A column count other than 216 or 343 only produces a warning; the check then continues
/// on the real columns.
pub fn validate(code: &Code, messages: &mut Vec<&'static str>) -> bool {
    if code.fox_symbols().is_some() {
        return true;
    }
    if code.cols != 216 && code.cols != 343 {
        messages.push(msg::WRONG_COLS);
    }
    for r in 0..code.rows {
        let mut table = [-1i32; 16];
        for c in 0..code.cols {
            let idx = code.window(r, c);
            if !(0..16).contains(&idx) {
                messages.push(msg::SIX_ELEMENTS);
                return false;
            }
            let lab = code.label(c);
            let slot = &mut table[idx as usize];
            if *slot < 0 {
                *slot = lab;
            }
            if *slot != lab {
                messages.push(msg::DUPLICATE);
                return false;
            }
        }
        if table.iter().filter(|&&v| v >= 0).count() != 6 {
            messages.push(msg::SIX_ELEMENTS);
            return false;
        }
    }
    true
}

/// Serializes a parsed device file back to text.
///
/// Recognized Fox columns are written with their six levels. Other code bits
/// are written as canonical raw values (`-1 -> 0`, `0 -> 1`, `1 -> 2`).
/// Floats use their shortest round-trip form. Source metadata is omitted.
pub fn save(file: &DeviceFile) -> String {
    use std::fmt::Write;
    let mut out = String::new();
    let _ = writeln!(out, "{} {}", file.point_size.0, file.point_size.1);
    let _ = writeln!(out, "{} {}", file.rgb_size.0, file.rgb_size.1);
    let _ = writeln!(out, "{} {}", file.line3.0, file.line3.1);
    let _ = writeln!(out, "{} {}", file.line4.0, file.line4.1);
    for cam in &file.cameras {
        for (i, v) in cam.0.iter().enumerate() {
            if i > 0 {
                out.push(' ');
            }
            let _ = write!(out, "{v}");
        }
        out.push('\n');
    }
    let _ = writeln!(out, "{}", file.elements.len());
    for e in &file.elements {
        let _ = writeln!(out, "{} {} {}", e.id, e.a, e.b);
    }
    let _ = writeln!(out, "{}", file.code.cols);
    let fox_symbols = file.code.fox_symbols();
    for c in 0..file.code.cols {
        for r in 0..file.code.rows {
            if r > 0 {
                out.push(' ');
            }
            let level = match &fox_symbols {
                Some(symbols) => FOX_LEVELS[(r + usize::from(symbols[c])) % FOX_LEVELS.len()],
                None => i32::from(file.code.bit(r, c)) + 1,
            };
            let _ = write!(out, "{level}");
        }
        out.push('\n');
    }
    out
}

/// Loads a device file, returning a code and diagnostic messages.
pub fn load(text: &str) -> LoadResult {
    let mut messages = Vec::new();
    let file = match parse(text) {
        Ok(f) => f,
        Err(e) => {
            if e == ParseError::Empty {
                messages.push(msg::LOAD_FAILED);
            }
            return LoadResult { rc: 2, messages, file: None };
        }
    };
    let rc = if validate(&file.code, &mut messages) { 0 } else { 1 };
    LoadResult { rc, messages, file: Some(file) }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(rows: usize, cols: usize) -> DeviceFile {
        let mut bits = Vec::new();
        for r in 0..rows {
            for c in 0..cols {
                bits.push(((r + c) % 3) as i8 - 1);
            }
        }
        DeviceFile {
            point_size: (640, 480),
            rgb_size: (1280.0, 720.0),
            line3: (1, 0),
            line4: (-2, 3),
            cameras: [
                RawCameraLine([600.5, -1.25, 320.0, 240.0, 0.0, 1.0, 0.5, -0.5, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0]),
                RawCameraLine([0.0; 15]),
                RawCameraLine([1.5, 2.5, 3.5, 4.5, 5.5, 6.5, 7.5, 8.5, 9.5, 10.5, 11.5, 12.5, 13.5, 14.5, 15.5]),
            ],
            elements: vec![Element { id: 1, a: 0.25, b: -3.5 }, Element { id: 2, a: 100.0, b: 0.0 }],
            code: Code { rows, cols, bits },
        }
    }

    #[test]
    fn save_parse_roundtrip_4rows() {
        let f = sample(4, 12);
        let text = save(&f);
        assert_eq!(parse(&text).unwrap(), f);
    }

    #[test]
    fn save_parse_roundtrip_6rows() {
        let f = sample(6, 9);
        assert_eq!(parse(&save(&f)).unwrap(), f);
    }

    #[test]
    fn save_load_preserves_file() {
        let f = sample(4, 8);
        let res = load(&save(&f));
        assert_eq!(res.file.as_ref(), Some(&f));
    }

    #[test]
    fn save_is_idempotent() {
        let f = sample(6, 10);
        let once = save(&f);
        let twice = save(&parse(&once).unwrap());
        assert_eq!(once, twice);
    }

    #[test]
    fn fox_pattern_retains_symbols_and_levels() {
        let raw_columns = [
            "1 3 2 4 1 2",
            "3 2 4 1 2 1",
            "2 4 1 2 1 3",
            "4 1 2 1 3 2",
            "1 2 1 3 2 4",
            "2 1 3 2 4 1",
        ];
        let legacy = save(&sample(6, 9));
        let (header, _) = legacy.split_once("\n9\n").unwrap();
        let columns = (raw_columns.join("\n") + "\n").repeat(41);
        let text = format!("{header}\n246\n{columns}\n*Type:Factory\n").replace('\n', "\r\n");
        let file = parse(&text).unwrap();
        assert_eq!(file.code.fox_symbols().unwrap(), [0, 1, 2, 3, 4, 5].repeat(41));
        assert!(save(&file).ends_with(&columns));

        let mut bad = file.code;
        bad.bits[0] = -1;
        assert!(bad.fox_symbols().is_none());
    }
}

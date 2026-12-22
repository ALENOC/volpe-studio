//! JSON serialization for camera, pose, rotation and match records.
//!
//! A small hand-rolled JSON reader/writer (no external dependencies) plus typed
//! helpers for the calibration and registration records exchanged between
//! tracking and registration stages. Numbers are stored as `f64`; objects keep
//! insertion order.

use std::io::{BufRead, Write};

use crate::IoError;

/// A parsed JSON value.
#[derive(Debug, Clone, PartialEq)]
pub enum Json {
    /// null.
    Null,
    /// true / false.
    Bool(bool),
    /// A number.
    Num(f64),
    /// A string.
    Str(String),
    /// An array.
    Arr(Vec<Json>),
    /// An object with ordered members.
    Obj(Vec<(String, Json)>),
}

impl Json {
    /// Looks up an object member by key.
    pub fn get(&self, key: &str) -> Option<&Json> {
        match self {
            Json::Obj(m) => m.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }

    /// Reads a number member.
    pub fn num(&self, key: &str) -> Result<f64, IoError> {
        match self.get(key) {
            Some(Json::Num(n)) => Ok(*n),
            _ => Err(IoError::Format(format!("missing number {key}"))),
        }
    }

    /// Reads an array member.
    pub fn arr(&self, key: &str) -> Result<&[Json], IoError> {
        match self.get(key) {
            Some(Json::Arr(a)) => Ok(a),
            _ => Err(IoError::Format(format!("missing array {key}"))),
        }
    }

    /// Serializes to compact JSON text.
    pub fn to_text(&self) -> String {
        let mut s = String::new();
        self.write(&mut s);
        s
    }

    fn write(&self, s: &mut String) {
        match self {
            Json::Null => s.push_str("null"),
            Json::Bool(b) => s.push_str(if *b { "true" } else { "false" }),
            Json::Num(n) => {
                if n.is_finite() {
                    s.push_str(&format!("{n}"));
                } else {
                    s.push_str("null");
                }
            }
            Json::Str(t) => write_string(t, s),
            Json::Arr(a) => {
                s.push('[');
                for (i, v) in a.iter().enumerate() {
                    if i > 0 {
                        s.push(',');
                    }
                    v.write(s);
                }
                s.push(']');
            }
            Json::Obj(m) => {
                s.push('{');
                for (i, (k, v)) in m.iter().enumerate() {
                    if i > 0 {
                        s.push(',');
                    }
                    write_string(k, s);
                    s.push(':');
                    v.write(s);
                }
                s.push('}');
            }
        }
    }

    /// Parses JSON text.
    pub fn parse(text: &str) -> Result<Json, IoError> {
        let b = text.as_bytes();
        let mut p = 0usize;
        let v = parse_value(b, &mut p, 0)?;
        skip_ws(b, &mut p);
        if p != b.len() {
            return Err(IoError::Format("trailing characters after JSON".into()));
        }
        Ok(v)
    }
}

fn write_string(t: &str, s: &mut String) {
    s.push('"');
    for c in t.chars() {
        match c {
            '"' => s.push_str("\\\""),
            '\\' => s.push_str("\\\\"),
            '\n' => s.push_str("\\n"),
            '\t' => s.push_str("\\t"),
            '\r' => s.push_str("\\r"),
            c if (c as u32) < 0x20 => s.push_str(&format!("\\u{:04x}", c as u32)),
            c => s.push(c),
        }
    }
    s.push('"');
}

fn skip_ws(b: &[u8], p: &mut usize) {
    while *p < b.len() && matches!(b[*p], b' ' | b'\t' | b'\n' | b'\r') {
        *p += 1;
    }
}

const MAX_JSON_DEPTH: usize = 128;

fn parse_value(b: &[u8], p: &mut usize, depth: usize) -> Result<Json, IoError> {
    if depth >= MAX_JSON_DEPTH {
        return Err(IoError::Format("JSON nesting depth limit exceeded".into()));
    }
    skip_ws(b, p);
    if *p >= b.len() {
        return Err(IoError::Format("unexpected end of JSON".into()));
    }
    match b[*p] {
        b'{' => parse_obj(b, p, depth + 1),
        b'[' => parse_arr(b, p, depth + 1),
        b'"' => Ok(Json::Str(parse_string(b, p)?)),
        b't' => lit(b, p, "true", Json::Bool(true)),
        b'f' => lit(b, p, "false", Json::Bool(false)),
        b'n' => lit(b, p, "null", Json::Null),
        _ => parse_num(b, p),
    }
}

fn lit(b: &[u8], p: &mut usize, word: &str, v: Json) -> Result<Json, IoError> {
    if b[*p..].starts_with(word.as_bytes()) {
        *p += word.len();
        Ok(v)
    } else {
        Err(IoError::Format("invalid JSON literal".into()))
    }
}

fn parse_num(b: &[u8], p: &mut usize) -> Result<Json, IoError> {
    let start = *p;
    while *p < b.len() && matches!(b[*p], b'0'..=b'9' | b'+' | b'-' | b'.' | b'e' | b'E') {
        *p += 1;
    }
    let text = std::str::from_utf8(&b[start..*p]).map_err(|_| IoError::Format("bad number".into()))?;
    text.parse::<f64>()
        .map(Json::Num)
        .map_err(|_| IoError::Format(format!("invalid number {text}")))
}

fn parse_string(b: &[u8], p: &mut usize) -> Result<String, IoError> {
    *p += 1; // opening quote
    let mut s = String::new();
    while *p < b.len() {
        let c = b[*p];
        *p += 1;
        match c {
            b'"' => return Ok(s),
            b'\\' => {
                if *p >= b.len() {
                    return Err(IoError::Format("unterminated escape".into()));
                }
                let e = b[*p];
                *p += 1;
                match e {
                    b'"' => s.push('"'),
                    b'\\' => s.push('\\'),
                    b'/' => s.push('/'),
                    b'n' => s.push('\n'),
                    b't' => s.push('\t'),
                    b'r' => s.push('\r'),
                    b'b' => s.push('\u{0008}'),
                    b'f' => s.push('\u{000C}'),
                    b'u' => {
                        let code = parse_hex4(b, p)?;
                        if (0xD800..=0xDBFF).contains(&code)
                            && b.get(*p..*p + 2) == Some(b"\\u")
                        {
                            *p += 2;
                            let low = parse_hex4(b, p)?;
                            if (0xDC00..=0xDFFF).contains(&low) {
                                let cp = 0x10000 + ((code - 0xD800) << 10) + (low - 0xDC00);
                                s.push(char::from_u32(cp).unwrap_or('\u{FFFD}'));
                            } else {
                                s.push('\u{FFFD}');
                                s.push(char::from_u32(low).unwrap_or('\u{FFFD}'));
                            }
                        } else {
                            s.push(char::from_u32(code).unwrap_or('\u{FFFD}'));
                        }
                    }
                    _ => return Err(IoError::Format("invalid escape".into())),
                }
            }
            _ => {
                // collect a run of raw bytes up to the next quote or backslash
                let start = *p - 1;
                while *p < b.len() && b[*p] != b'"' && b[*p] != b'\\' {
                    *p += 1;
                }
                s.push_str(std::str::from_utf8(&b[start..*p]).map_err(|_| IoError::Format("bad utf8".into()))?);
            }
        }
    }
    Err(IoError::Format("unterminated string".into()))
}

fn parse_hex4(b: &[u8], p: &mut usize) -> Result<u32, IoError> {
    if *p + 4 > b.len() {
        return Err(IoError::Format("short unicode escape".into()));
    }
    let hex = std::str::from_utf8(&b[*p..*p + 4])
        .map_err(|_| IoError::Format("bad unicode escape".into()))?;
    let code = u32::from_str_radix(hex, 16)
        .map_err(|_| IoError::Format("bad unicode escape".into()))?;
    *p += 4;
    Ok(code)
}

fn parse_arr(b: &[u8], p: &mut usize, depth: usize) -> Result<Json, IoError> {
    *p += 1;
    let mut out = Vec::new();
    skip_ws(b, p);
    if *p < b.len() && b[*p] == b']' {
        *p += 1;
        return Ok(Json::Arr(out));
    }
    loop {
        out.push(parse_value(b, p, depth)?);
        skip_ws(b, p);
        match b.get(*p) {
            Some(b',') => *p += 1,
            Some(b']') => {
                *p += 1;
                return Ok(Json::Arr(out));
            }
            _ => return Err(IoError::Format("expected , or ] in array".into())),
        }
    }
}

fn parse_obj(b: &[u8], p: &mut usize, depth: usize) -> Result<Json, IoError> {
    *p += 1;
    let mut out = Vec::new();
    skip_ws(b, p);
    if *p < b.len() && b[*p] == b'}' {
        *p += 1;
        return Ok(Json::Obj(out));
    }
    loop {
        skip_ws(b, p);
        if b.get(*p) != Some(&b'"') {
            return Err(IoError::Format("expected string key".into()));
        }
        let key = parse_string(b, p)?;
        skip_ws(b, p);
        if b.get(*p) != Some(&b':') {
            return Err(IoError::Format("expected : after key".into()));
        }
        *p += 1;
        out.push((key, parse_value(b, p, depth)?));
        skip_ws(b, p);
        match b.get(*p) {
            Some(b',') => *p += 1,
            Some(b'}') => {
                *p += 1;
                return Ok(Json::Obj(out));
            }
            _ => return Err(IoError::Format("expected , or } in object".into())),
        }
    }
}

fn nums(v: &[Json]) -> Result<Vec<f64>, IoError> {
    v.iter()
        .map(|j| match j {
            Json::Num(n) => Ok(*n),
            _ => Err(IoError::Format("expected number in array".into())),
        })
        .collect()
}

/// Pinhole camera intrinsics and raster size.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    /// Focal length x.
    pub fx: f64,
    /// Focal length y.
    pub fy: f64,
    /// Principal point x.
    pub cx: f64,
    /// Principal point y.
    pub cy: f64,
    /// Image width.
    pub width: u32,
    /// Image height.
    pub height: u32,
}

/// A rotation as a unit quaternion `[w, x, y, z]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rotation {
    /// Quaternion components `[w, x, y, z]`.
    pub quaternion: [f64; 4],
}

/// A rigid pose: rotation quaternion plus translation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    /// Rotation quaternion `[w, x, y, z]`.
    pub rotation: [f64; 4],
    /// Translation `[x, y, z]`.
    pub translation: [f64; 3],
}

/// A set of index correspondences between two point sets.
#[derive(Debug, Clone, PartialEq)]
pub struct MatchInfo {
    /// Pairs of source and destination indices.
    pub pairs: Vec<[usize; 2]>,
}

fn write_json<W: Write>(v: &Json, mut w: W) -> Result<(), IoError> {
    w.write_all(v.to_text().as_bytes())?;
    Ok(())
}

fn read_json<R: BufRead>(mut r: R) -> Result<Json, IoError> {
    let mut s = String::new();
    r.read_to_string(&mut s)?;
    Json::parse(&s)
}

/// Writes a camera record.
pub fn write_camera<W: Write>(c: &Camera, w: W) -> Result<(), IoError> {
    let v = Json::Obj(vec![
        ("fx".into(), Json::Num(c.fx)),
        ("fy".into(), Json::Num(c.fy)),
        ("cx".into(), Json::Num(c.cx)),
        ("cy".into(), Json::Num(c.cy)),
        ("width".into(), Json::Num(f64::from(c.width))),
        ("height".into(), Json::Num(f64::from(c.height))),
    ]);
    write_json(&v, w)
}

/// Reads a camera record.
pub fn read_camera<R: BufRead>(r: R) -> Result<Camera, IoError> {
    let v = read_json(r)?;
    let dim = |key: &str| -> Result<u32, IoError> {
        let d = v.num(key)?;
        if !d.is_finite() || d < 0.0 || d.fract() != 0.0 || d > f64::from(u32::MAX) {
            return Err(IoError::Format(format!("invalid camera dimension '{key}'")));
        }
        Ok(d as u32)
    };
    Ok(Camera {
        fx: v.num("fx")?,
        fy: v.num("fy")?,
        cx: v.num("cx")?,
        cy: v.num("cy")?,
        width: dim("width")?,
        height: dim("height")?,
    })
}

/// Writes a rotation record.
pub fn write_rotation<W: Write>(rot: &Rotation, w: W) -> Result<(), IoError> {
    let v = Json::Obj(vec![(
        "quaternion".into(),
        Json::Arr(rot.quaternion.iter().map(|&x| Json::Num(x)).collect()),
    )]);
    write_json(&v, w)
}

/// Reads a rotation record.
pub fn read_rotation<R: BufRead>(r: R) -> Result<Rotation, IoError> {
    let v = read_json(r)?;
    let q = nums(v.arr("quaternion")?)?;
    if q.len() != 4 {
        return Err(IoError::Format("quaternion needs 4 components".into()));
    }
    Ok(Rotation { quaternion: [q[0], q[1], q[2], q[3]] })
}

/// Writes a pose record.
pub fn write_pose<W: Write>(p: &Pose, w: W) -> Result<(), IoError> {
    let v = Json::Obj(vec![
        ("rotation".into(), Json::Arr(p.rotation.iter().map(|&x| Json::Num(x)).collect())),
        ("translation".into(), Json::Arr(p.translation.iter().map(|&x| Json::Num(x)).collect())),
    ]);
    write_json(&v, w)
}

/// Reads a pose record.
pub fn read_pose<R: BufRead>(r: R) -> Result<Pose, IoError> {
    let v = read_json(r)?;
    let q = nums(v.arr("rotation")?)?;
    let t = nums(v.arr("translation")?)?;
    if q.len() != 4 || t.len() != 3 {
        return Err(IoError::Format("pose needs 4 rotation and 3 translation values".into()));
    }
    Ok(Pose { rotation: [q[0], q[1], q[2], q[3]], translation: [t[0], t[1], t[2]] })
}

/// Writes a match record.
pub fn write_match<W: Write>(m: &MatchInfo, w: W) -> Result<(), IoError> {
    let pairs = m
        .pairs
        .iter()
        .map(|p| Json::Arr(vec![Json::Num(p[0] as f64), Json::Num(p[1] as f64)]))
        .collect();
    write_json(&Json::Obj(vec![("pairs".into(), Json::Arr(pairs))]), w)
}

/// Reads a match record.
pub fn read_match<R: BufRead>(r: R) -> Result<MatchInfo, IoError> {
    let v = read_json(r)?;
    let mut pairs = Vec::new();
    for p in v.arr("pairs")? {
        let a = match p {
            Json::Arr(a) => nums(a)?,
            _ => return Err(IoError::Format("match pair must be an array".into())),
        };
        if a.len() != 2 || a[0] < 0.0 || a[1] < 0.0 {
            return Err(IoError::Format("match pair needs two non-negative indices".into()));
        }
        pairs.push([a[0] as usize, a[1] as usize]);
    }
    Ok(MatchInfo { pairs })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn json_value_round_trip() {
        let text = r#"{"a":1.5,"b":[true,false,null],"c":"hi\n","d":{"e":-2}}"#;
        let v = Json::parse(text).unwrap();
        assert_eq!(Json::parse(&v.to_text()).unwrap(), v);
        assert_eq!(v.num("a").unwrap(), 1.5);
        assert_eq!(v.get("c"), Some(&Json::Str("hi\n".into())));
    }

    #[test]
    fn camera_round_trip() {
        let c = Camera { fx: 512.5, fy: 513.25, cx: 320.0, cy: 240.0, width: 640, height: 480 };
        let mut buf = Vec::new();
        write_camera(&c, &mut buf).unwrap();
        assert_eq!(read_camera(&buf[..]).unwrap(), c);
    }

    #[test]
    fn rotation_round_trip() {
        let rot = Rotation { quaternion: [1.0, 0.0, 0.0, 0.0] };
        let mut buf = Vec::new();
        write_rotation(&rot, &mut buf).unwrap();
        assert_eq!(read_rotation(&buf[..]).unwrap(), rot);
    }

    #[test]
    fn pose_round_trip() {
        let p = Pose { rotation: [0.9239, 0.0, 0.3827, 0.0], translation: [10.0, -5.0, 7.5] };
        let mut buf = Vec::new();
        write_pose(&p, &mut buf).unwrap();
        assert_eq!(read_pose(&buf[..]).unwrap(), p);
    }

    #[test]
    fn match_round_trip() {
        let m = MatchInfo { pairs: vec![[0, 3], [1, 2], [5, 5]] };
        let mut buf = Vec::new();
        write_match(&m, &mut buf).unwrap();
        assert_eq!(read_match(&buf[..]).unwrap(), m);
    }

    #[test]
    fn empty_match_round_trip() {
        let m = MatchInfo { pairs: Vec::new() };
        let mut buf = Vec::new();
        write_match(&m, &mut buf).unwrap();
        assert_eq!(read_match(&buf[..]).unwrap(), m);
    }

    #[test]
    fn rejects_malformed() {
        assert!(Json::parse("{").is_err());
        assert!(Json::parse("[1,]").is_err());
        assert!(Json::parse("{\"a\":1} trailing").is_err());
        assert!(read_pose(&b"{\"rotation\":[1,2,3]}"[..]).is_err());
        assert!(read_match(&b"{\"pairs\":[[-1,2]]}"[..]).is_err());
    }
}

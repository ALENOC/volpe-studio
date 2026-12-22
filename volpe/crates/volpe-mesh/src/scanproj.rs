//! Import of `.scanproj` scan projects: an XML index plus one `.rscan` geometry
//! container per scan.
//!
//! A container holds a 64-bit offset to its first record, then records of a
//! 32-bit little-endian length and a protocol-buffer message: a file header
//! followed by one message per frame. The file is padded with zeros. The header
//! has fields that announce compression and encryption, but records are always
//! written plain, so the fields are only used to explain a failure.
//!
//! Mobile projects (`.jmis`) are archives of such containers with a small JSON
//! index (`.scanjmis`) per scan and text files that place the frames.

use std::collections::{BTreeMap, HashMap};
use std::path::Path;

use volpe_geom::pose::Pose;
use volpe_io::{archive, json::Json, Mesh};

/// One scan of a project with its frames in capture order.
#[derive(Debug, Clone)]
pub struct Scan {
    pub name: String,
    pub color: Option<[u8; 3]>,
    pub frames: Vec<ScanFrame>,
}

/// Geometry of one frame, already placed in the scan's coordinates.
#[derive(Debug, Clone)]
pub struct ScanFrame {
    pub mesh: Mesh,
    pub key: bool,
}

/// What could be read from a project.
#[derive(Debug, Clone, Default)]
pub struct Imported {
    pub name: String,
    pub scans: Vec<Scan>,
    /// Scans that were skipped, with the reason.
    pub warnings: Vec<String>,
}

type Fields<'a> = Vec<(u32, Field<'a>)>;

#[derive(Clone, Copy)]
enum Field<'a> {
    Int(u64),
    Word(u32),
    Bytes(&'a [u8]),
}

impl<'a> Field<'a> {
    fn int(self) -> u64 {
        match self {
            Field::Int(v) => v,
            Field::Word(v) => u64::from(v),
            Field::Bytes(_) => 0,
        }
    }

    fn float(self) -> f32 {
        if let Field::Word(v) = self { f32::from_bits(v) } else { 0.0 }
    }

    fn bytes(self) -> &'a [u8] {
        if let Field::Bytes(b) = self { b } else { &[] }
    }
}

fn varint(data: &[u8], at: &mut usize) -> Result<u64, String> {
    let mut value = 0u64;
    for shift in (0..64).step_by(7) {
        let byte = *data.get(*at).ok_or("truncated number")?;
        *at += 1;
        value |= u64::from(byte & 0x7f) << shift;
        if byte < 0x80 {
            return Ok(value);
        }
    }
    Err("number too long".into())
}

/// Calls `each` for every field of a message.
fn walk<'a>(data: &'a [u8], mut each: impl FnMut(u32, Field<'a>) -> Result<(), String>) -> Result<(), String> {
    let mut at = 0;
    while at < data.len() {
        let tag = varint(data, &mut at)?;
        let mut take = |n: usize| -> Result<&'a [u8], String> {
            let end = at.checked_add(n).filter(|&e| e <= data.len()).ok_or("truncated field")?;
            let part = &data[at..end];
            at = end;
            Ok(part)
        };
        let field = match tag & 7 {
            1 => Field::Int(u64::from_le_bytes(take(8)?.try_into().unwrap())),
            5 => Field::Word(u32::from_le_bytes(take(4)?.try_into().unwrap())),
            0 => Field::Int(varint(data, &mut at)?),
            2 => {
                let len = varint(data, &mut at)?;
                let len = usize::try_from(len).map_err(|_| "field too long")?;
                let end = at.checked_add(len).filter(|&e| e <= data.len()).ok_or("truncated field")?;
                let part = &data[at..end];
                at = end;
                Field::Bytes(part)
            }
            other => return Err(format!("unknown field type {other}")),
        };
        each((tag >> 3) as u32, field)?;
    }
    Ok(())
}

fn fields(data: &[u8]) -> Result<Fields<'_>, String> {
    let mut out = Vec::new();
    walk(data, |id, field| {
        out.push((id, field));
        Ok(())
    })?;
    Ok(out)
}

fn get<'a>(fields: &Fields<'a>, id: u32) -> Option<Field<'a>> {
    fields.iter().find(|f| f.0 == id).map(|f| f.1)
}

/// Reads a list message whose items are `N` numbered values.
fn list<T: Copy + Default, const N: usize>(data: &[u8], value: fn(Field<'_>) -> T) -> Result<Vec<[T; N]>, String> {
    let mut out = Vec::new();
    walk(data, |id, item| {
        if id == 1 {
            let mut row = [T::default(); N];
            walk(item.bytes(), |id, field| {
                if let Some(slot) = row.get_mut((id as usize).wrapping_sub(1)) {
                    *slot = value(field);
                }
                Ok(())
            })?;
            out.push(row);
        }
        Ok(())
    })?;
    Ok(out)
}

/// Row-major rotation followed by the translation.
fn pose(data: &[u8]) -> Result<Pose, String> {
    let mut v = [0.0f64; 12];
    walk(data, |id, field| {
        if let Some(slot) = v.get_mut((id as usize).wrapping_sub(1)) {
            *slot = f64::from(field.float());
        }
        Ok(())
    })?;
    if v.iter().any(|c| !c.is_finite()) {
        return Err("invalid frame position".into());
    }
    Ok(Pose::from_rt([[v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]]], [v[9], v[10], v[11]]))
}

/// Frame geometry in camera coordinates with the poses stored beside it.
struct Raw {
    mesh: Mesh,
    /// Placement by registration, then by later edits.
    poses: [Pose; 2],
    key: bool,
    id: Option<u32>,
}

impl Raw {
    fn place(self) -> ScanFrame {
        let [first, second] = self.poses;
        let pose = second.compose(&first);
        let mesh = if pose == Pose::identity() { self.mesh } else { crate::tools::transform(&self.mesh, &pose) };
        ScanFrame { mesh, key: self.key }
    }
}

fn frame(data: &[u8]) -> Result<Raw, String> {
    let parts = fields(data)?;
    let header = fields(get(&parts, 1).ok_or("frame without header")?.bytes())?;
    let geometry = fields(get(&parts, 2).ok_or("frame without geometry")?.bytes())?;
    let mut mesh = Mesh { positions: list(get(&geometry, 2).ok_or("frame without points")?.bytes(), |f| f.float())?, ..Mesh::default() };
    let count = mesh.positions.len();
    let optional = |id: u32| get(&geometry, id).map(|f| f.bytes()).filter(|b| !b.is_empty());
    if let Some(bytes) = optional(3) {
        mesh.normals = Some(list(bytes, |f| f.float())?).filter(|n: &Vec<_>| n.len() == count);
    }
    if let Some(bytes) = optional(6) {
        mesh.colors = Some(list(bytes, |f| f.int().min(255) as u8)?).filter(|c: &Vec<_>| c.len() == count);
    }
    if let Some(bytes) = optional(5) {
        let faces: Vec<[u32; 6]> = list(bytes, |f| f.int().min(u64::from(u32::MAX)) as u32)?;
        mesh.faces = faces.into_iter().map(|f| [f[0], f[1], f[2]]).collect();
    }
    mesh.validate().map_err(|e| e.to_string())?;
    let stored = |id| get(&header, id).map_or(Ok(Pose::identity()), |m| pose(m.bytes()));
    Ok(Raw {
        mesh,
        poses: [stored(4)?, stored(5)?],
        key: get(&header, 2).is_some_and(|f| f.int() != 0),
        id: get(&parts, 6).map(|f| f.int() as u32),
    })
}

/// Reads the frames of one `.rscan` container.
pub fn read_container(data: &[u8]) -> Result<Vec<ScanFrame>, String> {
    Ok(read_raw(data)?.into_iter().map(Raw::place).collect())
}

fn read_raw(data: &[u8]) -> Result<Vec<Raw>, String> {
    let start = data.get(..8).ok_or("file too short")?;
    let mut at = usize::try_from(u64::from_le_bytes(start.try_into().unwrap())).map_err(|_| "invalid container")?;
    let mut next = || -> Result<Option<&[u8]>, String> {
        let Some(len) = at.checked_add(4).and_then(|end| data.get(at..end)) else { return Ok(None) };
        let len = u32::from_le_bytes(len.try_into().unwrap()) as usize;
        if len == 0 {
            return Ok(None);
        }
        let record = data.get(at + 4..at + 4 + len).ok_or("the container is truncated")?;
        at += 4 + len;
        Ok(Some(record))
    };
    let header = fields(next()?.ok_or("container without header")?)?;
    if !get(&header, 1).is_some_and(|v| v.bytes().starts_with(b"rscan_")) {
        return Err("not a scan container".into());
    }
    let flag = |id| get(&header, id).map_or(0, |f| f.int());
    let coded = flag(2) != 0 || flag(3) != 0;
    let count = flag(6) as usize;
    let mut frames = Vec::new();
    while frames.len() < count {
        match next()? {
            Some(record) => frames.push(frame(record).map_err(|e| if coded {
                format!("the scan is marked as compressed or protected and cannot be read ({e})")
            } else {
                e
            })?),
            None => return Err(format!("the container holds {} of {count} frames", frames.len())),
        }
    }
    Ok(frames)
}

/// Attributes of every `<name ...>` element, with entities resolved.
fn elements<'a>(xml: &'a str, name: &'a str) -> impl Iterator<Item = Vec<(String, String)>> + 'a {
    xml.match_indices('<').filter_map(move |(at, _)| {
        let rest = xml[at + 1..].strip_prefix(name)?;
        if !rest.starts_with(|c: char| c.is_whitespace() || c == '/' || c == '>') {
            return None;
        }
        let mut rest = rest.trim_start();
        let mut out = Vec::new();
        while let Some((key, after)) = rest.split_once('=') {
            if key.contains(['<', '>']) {
                break;
            }
            let after = after.trim_start();
            let quote = after.chars().next().filter(|c| matches!(c, '"' | '\''))?;
            let (value, tail) = after[1..].split_once(quote)?;
            let value = value.replace("&lt;", "<").replace("&gt;", ">").replace("&quot;", "\"").replace("&apos;", "'").replace("&amp;", "&");
            out.push((key.trim().to_owned(), value));
            rest = tail.trim_start();
        }
        Some(out)
    })
}

/// Whether `open` handles this kind of file.
pub fn supported(path: &Path) -> bool {
    path.to_str().is_some_and(|p| matches!(extension(p).as_str(), "rscan" | "scanproj" | "jmis" | "scanjmis"))
}

/// Files of a project, on disk or inside an archive.
enum Files<'a> {
    Folder(&'a Path),
    Archive(HashMap<String, Vec<u8>>),
}

impl Files<'_> {
    fn read(&self, name: &str) -> Result<std::borrow::Cow<'_, [u8]>, String> {
        match self {
            Files::Folder(root) => {
                let path = root.join(name);
                std::fs::read(&path).map(Into::into).map_err(|e| format!("{}: {e}", path.display()))
            }
            Files::Archive(files) => files.get(name).map(|f| f[..].into()).ok_or_else(|| format!("{name}: not in the archive")),
        }
    }

    /// Relative names of all files that can belong to a mobile project.
    fn names(&self) -> Vec<String> {
        fn walk(folder: &Path, prefix: &str, depth: usize, out: &mut Vec<String>) {
            for item in std::fs::read_dir(folder).into_iter().flatten().flatten() {
                let (Ok(kind), Ok(name)) = (item.file_type(), item.file_name().into_string()) else { continue };
                let name = format!("{prefix}{name}");
                if kind.is_dir() && depth > 0 {
                    walk(&item.path(), &format!("{name}/"), depth - 1, out);
                } else if kind.is_file() && relevant(&name) {
                    out.push(name);
                }
            }
        }
        let mut out = Vec::new();
        match self {
            Files::Folder(root) => walk(root, "", 5, &mut out),
            Files::Archive(files) => out.extend(files.keys().cloned()),
        }
        out.sort();
        out
    }
}

/// Lower-case extension of a path inside a project.
fn extension(name: &str) -> String {
    let file = name.rsplit('/').next().unwrap_or(name);
    file.rsplit_once('.').map(|(_, e)| e.to_ascii_lowercase()).unwrap_or_default()
}

fn relevant(name: &str) -> bool {
    matches!(extension(name).as_str(), "rscan" | "scanproj" | "scanjmis" | "pose" | "ini" | "baseplane")
}

/// Folder of a file, with a trailing slash unless it is the root.
fn folder(name: &str) -> &str {
    name.rfind('/').map_or("", |at| &name[..=at])
}

fn stem(name: &str) -> &str {
    let file = name.rsplit('/').next().unwrap_or(name);
    file.rsplit_once('.').map_or(file, |(stem, _)| stem)
}

/// Rigid part of a row-major 4x4 matrix.
fn matrix(v: &[f64]) -> Option<Pose> {
    let v: &[f64; 16] = v.try_into().ok()?;
    v.iter().all(|c| c.is_finite())
        .then(|| Pose::from_rt([[v[0], v[1], v[2]], [v[4], v[5], v[6]], [v[8], v[9], v[10]]], [v[3], v[7], v[11]]))
}

/// Frame positions: one line per frame with its id and a 4x4 matrix.
fn frame_poses(text: &str) -> BTreeMap<u32, Pose> {
    let mut out = BTreeMap::new();
    for line in text.lines() {
        let mut words = line.split_whitespace();
        let Some(id) = words.next().and_then(|w| w.parse().ok()) else { continue };
        let values: Vec<f64> = words.map_while(|w| w.parse().ok()).collect();
        if let Some(pose) = values.get(..16).and_then(matrix) {
            out.entry(id).or_insert(pose);
        }
    }
    out
}

/// Position of a scan inside an aligned project: `Mat` in section `0`.
fn aligned_pose(text: &str) -> Option<Pose> {
    let mut inside = false;
    for line in text.lines().map(str::trim) {
        if line.starts_with('[') {
            inside = line == "[0]";
        } else if let Some((_, value)) = line.split_once('=').filter(|(key, _)| inside && key.trim() == "Mat") {
            let values: Vec<f64> = value.trim().trim_matches('"').split(',').map_while(|w| w.trim().parse().ok()).collect();
            return matrix(&values);
        }
    }
    None
}

/// Support surface to remove: a point, a normal and a height.
struct Base([f64; 7]);

impl Base {
    fn parse(text: &str) -> Option<Self> {
        let values: Vec<f64> = text.split_whitespace().map_while(|w| w.parse().ok()).take(7).collect();
        let v: [f64; 7] = values.try_into().ok()?;
        (v.iter().all(|c| c.is_finite()) && v[3..6].iter().any(|c| *c != 0.0)).then_some(Self(v))
    }

    /// Drops what lies below the plane or within its height.
    fn remove(&self, mesh: Mesh) -> Mesh {
        let v = &self.0;
        let below = mesh.positions.iter()
            .map(|p| (0..3).map(|i| (f64::from(p[i]) - v[i]) * v[3 + i]).sum::<f64>() < v[6]).collect();
        crate::select::delete(&mesh, &below)
    }
}

/// Places the frames by id. Frames without a position were lost while scanning.
fn place(frames: Vec<Raw>, poses: &BTreeMap<u32, Pose>, aligned: Pose, base: Option<&Base>) -> Vec<ScanFrame> {
    let known = |i: usize, f: &Raw| poses.get(&f.id.unwrap_or(i as u32)).copied();
    let usable = frames.iter().enumerate().any(|(i, f)| known(i, f).is_some());
    let placed = frames.into_iter().enumerate().filter_map(|(i, mut frame)| {
        if usable {
            frame.poses = [known(i, &frame)?, Pose::identity()];
        }
        frame.poses[1] = aligned.compose(&frame.poses[1]);
        let mut frame = frame.place();
        if let Some(base) = base {
            frame.mesh = base.remove(frame.mesh);
        }
        (!frame.mesh.positions.is_empty()).then_some(frame)
    });
    placed.collect()
}

/// Opens a scan project (`.scanproj`), a mobile project (`.jmis` archive or its
/// unpacked `.scanjmis` index) or a single `.rscan` container.
pub fn open(path: &Path) -> Result<Imported, String> {
    let read = || std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()));
    let title = path.file_stem().and_then(|s| s.to_str()).unwrap_or("Project").to_owned();
    let file = path.file_name().and_then(|n| n.to_str()).ok_or("invalid file name")?;
    let here = Files::Folder(path.parent().unwrap_or(Path::new("")));
    match extension(file).as_str() {
        "rscan" => {
            let frames = read_container(&read()?)?;
            Ok(Imported { name: title.clone(), scans: vec![Scan { name: title, color: None, frames }], warnings: Vec::new() })
        }
        "jmis" => {
            let data = read()?;
            if !archive::is_archive(&data) {
                return Err("the mobile project is not a zip or 7z archive".into());
            }
            let entries = archive::extract(&data, relevant).map_err(|e| e.to_string())?;
            drop(data);
            let files = Files::Archive(entries.into_iter().map(|e| (e.name, e.data)).collect());
            let index = files.names().into_iter().find(|n| extension(n) == "scanproj");
            match index {
                Some(index) => desktop(&files, &index, title),
                None => mobile(&files, title),
            }
        }
        "scanjmis" => mobile(&here, title),
        _ => desktop(&here, file, title),
    }
}

fn desktop(files: &Files<'_>, index: &str, title: String) -> Result<Imported, String> {
    let xml = files.read(index)?;
    let xml = std::str::from_utf8(&xml).map_err(|_| "the project index is not text")?;
    let value = |attributes: &[(String, String)], key: &str| attributes.iter().find(|a| a.0 == key).map(|a| a.1.clone());
    let root = elements(xml, "RulerProject").next().ok_or("not a scan project")?;
    let folder = folder(index);
    // Projects received from a phone keep the frame positions apart.
    let extra = |name: &str| match files {
        Files::Archive(_) => files.read(&format!("{folder}DecodeData/{name}")).ok().map(|d| String::from_utf8_lossy(&d).into_owned()),
        Files::Folder(_) => None,
    };
    let poses = extra("pose.rscan").map(|t| frame_poses(&t)).unwrap_or_default();
    let base = extra("BasePlane.rscan").and_then(|t| Base::parse(&t));
    let mut out = Imported { name: value(&root, "Name").filter(|n| !n.is_empty()).unwrap_or(title), ..Imported::default() };
    for scan in elements(xml, "Scan") {
        let id = value(&scan, "Uuid").unwrap_or_default();
        let name = value(&scan, "AliasName").or_else(|| value(&scan, "Name")).filter(|n| !n.is_empty()).unwrap_or_else(|| "Scan".into());
        // The id becomes a file name: accept nothing that could leave the folder.
        if id.is_empty() || !id.chars().all(|c| c.is_ascii_hexdigit() || matches!(c, '-' | '{' | '}')) {
            out.warnings.push(format!("{name}: invalid scan id"));
            continue;
        }
        let color = value(&scan, "Color").and_then(|c| u32::from_str_radix(c.strip_prefix('#')?, 16).ok())
            .map(|c| [(c >> 16) as u8, (c >> 8) as u8, c as u8]);
        match files.read(&format!("{folder}Scans/{id}.rscan")).and_then(|data| read_raw(&data)) {
            Ok(frames) => out.scans.push(Scan { name, color, frames: place(frames, &poses, Pose::identity(), base.as_ref()) }),
            Err(e) => out.warnings.push(format!("{name}: {e}")),
        }
    }
    finish(out)
}

fn finish(mut out: Imported) -> Result<Imported, String> {
    out.scans.retain(|s| !s.frames.is_empty());
    if out.scans.is_empty() {
        return Err(out.warnings.first().cloned().unwrap_or_else(|| "the project holds no scans".into()));
    }
    Ok(out)
}

fn mobile(files: &Files<'_>, title: String) -> Result<Imported, String> {
    let names = files.names();
    let of = |kind: &str| -> Vec<&String> { names.iter().filter(|n| extension(n) == kind).collect() };
    let indexes = of("scanjmis");
    // The index nearest to the root describes the whole project.
    let root = indexes.iter().min_by_key(|n| n.matches('/').count()).ok_or("the archive holds no scan project")?;
    let text = files.read(root)?;
    let info = Json::parse(String::from_utf8_lossy(&text).trim_start_matches('\u{feff}')).map_err(|e| format!("{root}: {e}"))?;
    // Single scan, list of scans, or scans aligned to each other.
    let aligned = info.num("Type").unwrap_or(0.0) >= 2.0;
    let scans = of("rscan");
    let has_scans = scans.iter().any(|n| folder(n).ends_with("raw_pointcloud/"));
    let mut out = Imported { name: title, ..Imported::default() };
    for name in scans {
        let place_in = folder(name);
        let kind = place_in.trim_end_matches('/').rsplit('/').next().unwrap_or("");
        let parent = folder(place_in.trim_end_matches('/'));
        let combined = kind.starts_with("alignData") || kind.ends_with("_aligncloud") || stem(name).ends_with("_aligncloud");
        let textured = format!("{parent}texture_mesh/");
        // Skip results that repeat a better version of the same surface.
        if combined && has_scans || kind == "mesh" && names.iter().any(|n| n.starts_with(&textured) && extension(n) == "rscan") {
            continue;
        }
        let home = indexes.iter().map(|n| folder(n)).filter(|f| name.starts_with(f)).max_by_key(|f| f.len()).unwrap_or("");
        let label = indexes.iter().find(|n| folder(n) == home).map_or(stem(name), |n| stem(n));
        let label = if matches!(kind, "mesh" | "texture_mesh") { format!("{label} mesh") } else { label.to_owned() };
        let beside = |kind: &str| {
            let found = names.iter().find(|n| extension(n) == kind && n.starts_with(home))?;
            files.read(found).ok().map(|d| String::from_utf8_lossy(&d).into_owned())
        };
        let frames = match files.read(name).and_then(|data| read_raw(&data)) {
            Ok(frames) => frames,
            Err(e) => {
                out.warnings.push(format!("{label}: {e}"));
                continue;
            }
        };
        let frames = if kind == "raw_pointcloud" {
            let poses = beside("pose").map(|t| frame_poses(&t)).unwrap_or_default();
            let base = beside("baseplane").and_then(|t| Base::parse(&t));
            let position = if aligned { beside("ini").and_then(|t| aligned_pose(&t)) } else { None };
            place(frames, &poses, position.unwrap_or_else(Pose::identity), base.as_ref())
        } else {
            frames.into_iter().map(Raw::place).collect()
        };
        out.scans.push(Scan { name: label, color: None, frames });
    }
    finish(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tag(out: &mut Vec<u8>, id: u8, body: &[u8]) {
        out.push(id << 3 | 2);
        let mut n = body.len();
        while n > 127 {
            out.push(n as u8 | 0x80);
            n >>= 7;
        }
        out.push(n as u8);
        out.extend(body);
    }

    fn floats(values: &[f32]) -> Vec<u8> {
        values.iter().enumerate().flat_map(|(i, v)| [&[(i as u8 + 1) << 3 | 5][..], &v.to_le_bytes()].concat()).collect()
    }

    fn sample(count: u32) -> Vec<u8> {
        let mut points = Vec::new();
        for p in [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
            tag(&mut points, 1, &floats(&p));
        }
        let mut faces = Vec::new();
        tag(&mut faces, 1, &[8, 0, 16, 1, 24, 2]);
        let mut colors = Vec::new();
        for _ in 0..3 {
            tag(&mut colors, 1, &[8, 200, 1, 16, 10, 24, 0]);
        }
        let mut geometry = Vec::new();
        tag(&mut geometry, 1, &[]);
        tag(&mut geometry, 2, &points);
        tag(&mut geometry, 5, &faces);
        tag(&mut geometry, 6, &colors);
        let mut placed = Vec::new();
        placed.extend([16, 1]);
        tag(&mut placed, 4, &floats(&[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 5.0, 6.0, 7.0]));
        let mut frame = Vec::new();
        tag(&mut frame, 1, &placed);
        tag(&mut frame, 2, &geometry);
        let mut header = Vec::new();
        tag(&mut header, 1, b"rscan_1_8");
        header.extend([16, 0, 24, 0, 6 << 3 | 5]);
        header.extend(count.to_le_bytes());
        let mut file = 8u64.to_le_bytes().to_vec();
        for record in [&header, &frame, &frame] {
            file.extend((record.len() as u32).to_le_bytes());
            file.extend(record);
        }
        file.extend([0; 64]);
        file
    }

    #[test]
    fn reads_placed_frames_with_colors() {
        let frames = read_container(&sample(2)).unwrap();
        assert_eq!(frames.len(), 2);
        assert!(frames[1].key);
        assert_eq!(frames[0].mesh.positions[1], [6.0, 6.0, 7.0]);
        assert_eq!(frames[0].mesh.faces, [[0, 1, 2]]);
        assert_eq!(frames[0].mesh.colors.as_ref().unwrap()[2], [200, 10, 0]);
        assert!(read_container(&sample(3)).unwrap_err().contains("2 of 3"));
    }

    #[test]
    fn damaged_containers_never_panic() {
        let good = sample(2);
        for cut in 0..good.len() {
            let _ = read_container(&good[..cut]);
        }
        for at in 0..good.len() {
            let mut bad = good.clone();
            bad[at] ^= 0xff;
            let _ = read_container(&bad);
        }
    }

    #[test]
    fn project_index_opens_its_scans_and_rejects_paths() {
        let dir = std::env::temp_dir().join(format!("volpe-scanproj-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("Scans")).unwrap();
        std::fs::write(dir.join("Scans/{ab-12}.rscan"), sample(1)).unwrap();
        let index = dir.join("p.scanproj");
        std::fs::write(&index, r##"<?xml version="1.0"?><RulerProject Name="A &amp; B" Version="1.1"><Scans Count="2">
            <Scan AliasName="part" Uuid="{ab-12}" Color="#0076aa"/><Scan AliasName="evil" Uuid="../../x"/></Scans></RulerProject>"##).unwrap();
        let project = open(&index).unwrap();
        assert_eq!((project.name.as_str(), project.scans.len(), project.warnings.len()), ("A & B", 1, 1));
        assert_eq!((project.scans[0].name.as_str(), project.scans[0].color), ("part", Some([0, 0x76, 0xaa])));
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn announced_coding_does_not_stop_plain_records() {
        let mut file = sample(1);
        // Header: version field (2 + 9 bytes), then the two flags.
        assert_eq!(file[23..27], [16, 0, 24, 0]);
        file[24] = 2;
        file[26] = 1;
        assert_eq!(read_container(&file).unwrap().len(), 1);
        let end = file.len() - 64;
        file[60..end].fill(0xff);
        assert!(read_container(&file).unwrap_err().contains("compressed or protected"));
    }

    #[test]
    fn support_surface_is_removed_up_to_its_height() {
        let base = Base::parse("0 0 5  0 0 1  2.5").unwrap();
        let cloud = Mesh { positions: vec![[1.0, 0.0, 4.0], [2.0, 0.0, 7.0], [3.0, 0.0, 8.0]], ..Mesh::default() };
        assert_eq!(base.remove(cloud).positions, [[3.0, 0.0, 8.0]]);
        assert!(Base::parse("0 0 5 0 0 0 2").is_none() && Base::parse("1 2").is_none());
    }

    /// Two scans of one triangle, the second one moved by the alignment file.
    fn phone_project(dir: &Path) {
        let write = |name: &str, data: &[u8]| {
            let path = dir.join(name);
            std::fs::create_dir_all(path.parent().unwrap()).unwrap();
            std::fs::write(path, data).unwrap();
        };
        write("cup.scanjmis", br#"{"version":"1.0.0.1","Type":2,"ScanCount":2}"#);
        write("mesh/m.rscan", &sample(1));
        write("alignData/x_aligncloud/all.rscan", &sample(1));
        for (scan, shift) in [("s1", 0), ("s2", 100)] {
            write(&format!("{scan}/{scan}.scanjmis"), br#"{"Type":0}"#);
            write(&format!("{scan}/raw_pointcloud/{scan}.rscan"), &sample(2));
            // Only the second frame has a position.
            write(&format!("{scan}/f.pose"), b"1 1 0 0 10 0 1 0 20 0 0 1 30 0 0 0 1\n");
            write(&format!("{scan}/a.ini"), format!("[0]\nMat=\"1,0,0,{shift},0,1,0,0,0,0,1,0,0,0,0,1\"\n").as_bytes());
        }
        write("s1/b.baseplane", b"0 0 0 0 1 0 19");
    }

    #[test]
    fn mobile_projects_place_frames_from_side_files() {
        let dir = std::env::temp_dir().join(format!("volpe-mobile-{}", std::process::id()));
        phone_project(&dir);
        let check = |project: Imported| {
            assert!(project.warnings.is_empty(), "{:?}", project.warnings);
            let names: Vec<_> = project.scans.iter().map(|s| (s.name.as_str(), s.frames.len())).collect();
            assert_eq!(names, [("cup mesh", 1), ("s1", 1), ("s2", 1)]);
            assert_eq!(project.scans[1].frames[0].mesh.positions[0], [10.0, 20.0, 30.0]);
            assert_eq!(project.scans[2].frames[0].mesh.positions[0], [110.0, 20.0, 30.0]);
        };
        check(open(&dir.join("cup.scanjmis")).unwrap());
        for kind in ["-tzip", "-t7z"] {
            let archive = dir.join(format!("phone{kind}.jmis"));
            match std::process::Command::new("7z").args(["a", kind]).arg(&archive).args(["-x!*.jmis", "."]).current_dir(&dir).output() {
                Ok(run) => assert!(run.status.success()),
                Err(_) => break,
            }
            check(open(&archive).unwrap());
        }
        std::fs::write(dir.join("bad.jmis"), b"nothing").unwrap();
        assert!(open(&dir.join("bad.jmis")).unwrap_err().contains("archive"));
        std::fs::remove_dir_all(dir).unwrap();
    }
}

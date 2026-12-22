//! Volpe project container: an own text format persisting a project name, an
//! embedded settings block and a list of objects (meshes or point clouds), each
//! with an id, name, rigid pose and optional texture atlas.

use std::collections::HashSet;

use volpe_core::scene::{ObjectItem, ObjectKind, ObjectTree};
use volpe_geom::cloud::PointCloud;
use volpe_geom::linalg::{Mat3, V3};
use volpe_geom::pose::Pose;
use volpe_io::Mesh;

/// Geometry held by a project object.
#[derive(Debug, Clone)]
pub enum ObjectData {
    Mesh(Mesh),
    Cloud(PointCloud),
}

/// One persisted object: identity, pose and geometry.
#[derive(Debug, Clone)]
pub struct ProjectObject {
    pub id: u64,
    pub name: String,
    pub pose: Pose,
    pub data: ObjectData,
    pub texture: Option<crate::texture::Image>,
    pub visible: bool,
    pub parent: Option<u64>,
}

/// Editor state that belongs to a project rather than to user preferences.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProjectView {
    pub active_object: Option<u64>,
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    pub target: [f32; 3],
    pub fov_y: f32,
    pub orthographic: bool,
    pub four_view: bool,
}

/// A whole project: name, opaque settings text and objects.
#[derive(Debug, Clone, Default)]
pub struct Project {
    pub name: String,
    pub settings_text: String,
    pub objects: Vec<ProjectObject>,
    pub groups: ObjectTree,
    pub view: Option<ProjectView>,
    pub measurements: Vec<crate::measure::Measurement>,
    next_id: u64,
}

fn escape_field(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '%' => out.push_str("%25"),
            '\t' => out.push_str("%09"),
            '\n' => out.push_str("%0A"),
            '\r' => out.push_str("%0D"),
            _ => out.push(c),
        }
    }
    out
}

fn unescape_field(s: &str) -> String {
    let b = s.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'%' && i + 2 < b.len() {
            match &b[i + 1..i + 3] {
                b"25" => { out.push(b'%'); i += 3; continue; }
                b"09" => { out.push(b'\t'); i += 3; continue; }
                b"0A" | b"0a" => { out.push(b'\n'); i += 3; continue; }
                b"0D" | b"0d" => { out.push(b'\r'); i += 3; continue; }
                _ => {}
            }
        }
        out.push(b[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

const MAGIC_V1: &str = "VOLPE-PROJECT\t1";
const MAGIC_V2: &str = "VOLPE-PROJECT\t2";
const MAGIC_V3: &str = "VOLPE-PROJECT\t3";
const MAGIC_V4: &str = "VOLPE-PROJECT\t4";
const MAGIC_V5: &str = "VOLPE-PROJECT\t5";

impl Project {
    /// An empty project with the given name.
    pub fn new(name: impl Into<String>) -> Project {
        Project { name: name.into(), ..Project::default() }
    }

    /// Adds a mesh object and returns its id.
    pub fn add_mesh(&mut self, name: impl Into<String>, mesh: Mesh, pose: Pose) -> u64 {
        self.push(name, ObjectData::Mesh(mesh), pose, None)
    }

    /// Adds a textured mesh and keeps its atlas inside the project file.
    pub fn add_textured_mesh(
        &mut self,
        name: impl Into<String>,
        mesh: Mesh,
        pose: Pose,
        texture: crate::texture::Image,
    ) -> u64 {
        self.push(name, ObjectData::Mesh(mesh), pose, Some(texture))
    }

    /// Adds a point-cloud object and returns its id.
    pub fn add_cloud(&mut self, name: impl Into<String>, cloud: PointCloud, pose: Pose) -> u64 {
        self.push(name, ObjectData::Cloud(cloud), pose, None)
    }

    fn push(&mut self, name: impl Into<String>, data: ObjectData, pose: Pose, texture: Option<crate::texture::Image>) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        self.objects.push(ProjectObject { id, name: name.into(), pose, data, texture, visible: true, parent: None });
        id
    }

    /// Looks up an object by id.
    pub fn find(&self, id: u64) -> Option<&ProjectObject> {
        self.objects.iter().find(|o| o.id == id)
    }

    /// Number of objects.
    pub fn len(&self) -> usize {
        self.objects.len()
    }

    /// Whether the project has no objects.
    pub fn is_empty(&self) -> bool {
        self.objects.is_empty()
    }

    /// Serializes to the container text format.
    pub fn to_text(&self) -> String {
        let mut t = String::new();
        let version = if !self.groups.is_empty() || !self.measurements.is_empty() {
            MAGIC_V5
        } else if self.view.is_some() {
            MAGIC_V4
        } else if self.objects.iter().any(|o| !o.visible) {
            MAGIC_V3
        } else if self.objects.iter().any(|o| o.texture.is_some()) {
            MAGIC_V2
        } else {
            MAGIC_V1
        };
        t.push_str(version);
        t.push('\n');
        t.push_str(&format!("name\t{}\n", escape_field(&self.name)));
        t.push_str("settings-begin\n");
        for line in self.settings_text.lines() {
            if line == "settings-end" || line.starts_with('\\') {
                t.push('\\');
            }
            t.push_str(line);
            t.push('\n');
        }
        t.push_str("settings-end\n");
        if let Some(view) = self.view {
            let active = id_text(view.active_object);
            let [x, y, z] = view.target;
            t.push_str(&format!(
                "view {active} {} {} {} {x} {y} {z} {} {} {}\n",
                view.yaw, view.pitch, view.distance, view.fov_y, view.orthographic, view.four_view,
            ));
        } else if version == MAGIC_V5 {
            t.push_str("view-none\n");
        }
        if version == MAGIC_V5 {
            t.push_str(&format!("groups\t{}\t{}\n", self.groups.len(), id_text(self.groups.active())));
            for group in self.groups.items() {
                t.push_str(&format!(
                    "group\t{}\t{}\t{}\t{}\n",
                    group.id, id_text(group.parent), group.visible, escape_field(&group.name),
                ));
            }
        }
        for o in &self.objects {
            let kind = match o.data {
                ObjectData::Mesh(_) => "mesh",
                ObjectData::Cloud(_) => "cloud",
            };
            t.push_str(&format!("object\t{}\t{}\t{}\n", o.id, kind, escape_field(&o.name)));
            t.push_str("pose");
            for row in &o.pose.rot {
                for v in row {
                    t.push_str(&format!(" {v}"));
                }
            }
            for v in &o.pose.trans {
                t.push_str(&format!(" {v}"));
            }
            t.push('\n');
            match &o.data {
                ObjectData::Mesh(m) => write_mesh(&mut t, m),
                ObjectData::Cloud(c) => write_cloud(&mut t, c),
            }
            if let Some(texture) = &o.texture {
                write_texture(&mut t, texture);
            }
            if !o.visible {
                t.push_str("hidden\n");
            }
            if let Some(parent) = o.parent {
                t.push_str(&format!("parent {parent}\n"));
            }
            t.push_str("end\n");
        }
        if !self.measurements.is_empty() {
            t.push_str(&format!("measurements\t{}\n", self.measurements.len()));
            for m in &self.measurements {
                t.push_str(&format!(
                    "meas\t{}\t{}\t{}\t{}\n",
                    escape_field(&m.kind), m.value_mm, m.dim, escape_field(&m.detail),
                ));
            }
        }
        t
    }

    /// Parses the container text format.
    pub fn parse(text: &str) -> Result<Project, String> {
        let lines: Vec<&str> = text.lines().collect();
        let mut cur = 0usize;
        let take = |cur: &mut usize| -> Result<&str, String> {
            let l = lines.get(*cur).copied().ok_or_else(|| "unexpected end of project".to_string())?;
            *cur += 1;
            Ok(l)
        };
        let version = match take(&mut cur)? {
            MAGIC_V1 => 1,
            MAGIC_V2 => 2,
            MAGIC_V3 => 3,
            MAGIC_V4 => 4,
            MAGIC_V5 => 5,
            _ => return Err("not a Volpe project".to_string()),
        };
        let name = unescape_field(take(&mut cur)?.strip_prefix("name\t").ok_or("missing name")?);
        if take(&mut cur)? != "settings-begin" {
            return Err("missing settings block".to_string());
        }
        let mut settings_text = String::new();
        loop {
            let l = take(&mut cur)?;
            if l == "settings-end" {
                break;
            }
            let unescaped = l.strip_prefix('\\').unwrap_or(l);
            settings_text.push_str(unescaped);
            settings_text.push('\n');
        }
        let view = if version >= 4 {
            let line = take(&mut cur)?;
            if version == 5 && line == "view-none" { None } else { Some(ProjectView::parse(line)?) }
        } else {
            None
        };
        let groups = if version == 5 {
            read_groups(&mut cur, &lines)?
        } else {
            ObjectTree::new()
        };
        let mut p = Project { name, settings_text, view, groups, ..Project::default() };
        let mut object_ids = HashSet::new();
        while cur < lines.len() {
            if version >= 5 && lines[cur].starts_with("measurements\t") {
                p.measurements = read_measurements(&mut cur, &lines)?;
                break;
            }
            let header = take(&mut cur)?;
            let mut h = header.split('\t');
            if h.next() != Some("object") {
                return Err(format!("expected object, got {header}"));
            }
            let id: u64 = h.next().ok_or("object id")?.parse().map_err(|_| "bad object id")?;
            if !object_ids.insert(id) {
                return Err("duplicate object id".into());
            }
            let kind = h.next().ok_or("object kind")?;
            let oname = unescape_field(h.next().ok_or("object name")?);
            let pose = parse_pose(take(&mut cur)?)?;
            let data = match kind {
                "mesh" => ObjectData::Mesh(read_mesh(&mut cur, &lines)?),
                "cloud" => ObjectData::Cloud(read_cloud(&mut cur, &lines)?),
                other => return Err(format!("unknown object kind {other}")),
            };
            let mut end = take(&mut cur)?;
            let texture = if version >= 2 && end.starts_with("texture\t") {
                if !matches!(&data, ObjectData::Mesh(mesh) if mesh.uvs.is_some()) {
                    return Err("atlas requires a mesh with UV coordinates".into());
                }
                let texture = read_texture(end, take(&mut cur)?)?;
                end = take(&mut cur)?;
                Some(texture)
            } else {
                None
            };
            let visible = if version >= 3 && end == "hidden" {
                end = take(&mut cur)?;
                false
            } else {
                true
            };
            let parent = if let Some(value) = end.strip_prefix("parent ").filter(|_| version == 5) {
                let id = value.parse().map_err(|_| "bad object parent")?;
                if p.groups.find(id).is_none() {
                    return Err("missing object parent".into());
                }
                end = take(&mut cur)?;
                Some(id)
            } else {
                None
            };
            if end != "end" {
                return Err("missing object end".to_string());
            }
            p.next_id = p.next_id.max(id.checked_add(1).ok_or("object id out of range")?);
            p.objects.push(ProjectObject { id, name: oname, pose, data, texture, visible, parent });
        }
        Ok(p)
    }

    /// Writes the project to a file, creating the parent directory.
    pub fn save(&self, path: &std::path::Path) -> Result<(), String> {
        use std::{fs, io::Write, sync::atomic::{AtomicU64, Ordering}};
        static SAVE_ID: AtomicU64 = AtomicU64::new(0);
        if self.groups.items().iter().any(|item| item.kind != ObjectKind::Group || item.name.contains(['\n', '\r', '\t'])) {
            return Err("invalid project group".into());
        }
        ObjectTree::from_items(self.groups.items().to_vec())?;
        let mut object_ids = HashSet::new();
        for object in &self.objects {
            if object.id == u64::MAX || !object_ids.insert(object.id) {
                return Err("invalid or duplicate object id".into());
            }
            if object.parent.is_some_and(|parent| self.groups.find(parent).is_none()) {
                return Err("missing object parent".into());
            }
            if let ObjectData::Mesh(mesh) = &object.data {
                mesh.validate().map_err(|e| e.to_string())?;
            }
            if let Some(texture) = &object.texture {
                if !matches!(&object.data, ObjectData::Mesh(mesh) if mesh.uvs.is_some())
                    || texture_byte_count(texture.width, texture.height) != Some(texture.rgb.len())
                {
                    return Err("invalid mesh atlas".into());
                }
            }
        }
        if let Some(dir) = path.parent() {
            fs::create_dir_all(dir).map_err(|e| e.to_string())?;
        }
        let id = SAVE_ID.fetch_add(1, Ordering::Relaxed);
        let temp = path.with_file_name(format!(".volpe-save-{}-{id}", std::process::id()));
        let mut file = fs::File::create_new(&temp).map_err(|e| e.to_string())?;
        let result = file.write_all(self.to_text().as_bytes()).and_then(|_| file.sync_all());
        drop(file);
        let result = result.and_then(|_| fs::rename(&temp, path));
        if result.is_err() {
            let _ = fs::remove_file(temp);
        }
        result.map_err(|e| e.to_string())
    }

    /// Reads a project from a file.
    pub fn load(path: &std::path::Path) -> Result<Project, String> {
        let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        Project::parse(&text)
    }
}

fn id_text(id: Option<u64>) -> String {
    id.map_or_else(|| "-".into(), |id| id.to_string())
}

fn optional_id(field: &str) -> Result<Option<u64>, &'static str> {
    if field == "-" {
        Ok(None)
    } else {
        field.parse().map(Some).map_err(|_| "invalid tree item id")
    }
}

fn read_groups(cur: &mut usize, lines: &[&str]) -> Result<ObjectTree, String> {
    let header = lines.get(*cur).ok_or("missing groups header")?;
    *cur += 1;
    let mut fields = header.split('\t');
    if fields.next() != Some("groups") {
        return Err("missing groups header".into());
    }
    let count: usize = fields.next().ok_or("missing group count")?.parse().map_err(|_| "invalid group count")?;
    let active = optional_id(fields.next().ok_or("missing active group")?)?;
    if fields.next().is_some() || count > lines.len() - *cur {
        return Err("invalid groups header".into());
    }
    let mut items = Vec::with_capacity(count);
    for line in &lines[*cur..*cur + count] {
        let mut fields = line.split('\t');
        if fields.next() != Some("group") {
            return Err("expected group".into());
        }
        let id = fields.next().ok_or("missing group id")?.parse().map_err(|_| "invalid group id")?;
        let parent = optional_id(fields.next().ok_or("missing group parent")?)?;
        let visible = fields.next().ok_or("missing group visibility")?.parse().map_err(|_| "invalid group visibility")?;
        let name = unescape_field(fields.next().ok_or("missing group name")?);
        if fields.next().is_some() {
            return Err("invalid group record".into());
        }
        items.push(ObjectItem { id, name, kind: ObjectKind::Group, visible, parent });
    }
    *cur += count;
    let mut groups = ObjectTree::from_items(items)?;
    if active.is_some_and(|id| groups.find(id).is_none()) {
        return Err("missing active group".into());
    }
    groups.set_active(active);
    Ok(groups)
}

impl ProjectView {
    fn parse(line: &str) -> Result<Self, String> {
        let mut fields = line.split_whitespace();
        if fields.next() != Some("view") {
            return Err("missing project view".into());
        }
        let active_object = optional_id(fields.next().ok_or("missing active object id")?)?;
        let mut number = || {
            fields.next().and_then(|v| v.parse::<f32>().ok()).filter(|v| v.is_finite())
                .ok_or("invalid project camera")
        };
        let yaw = number()?;
        let pitch = number()?;
        let distance = number()?;
        let target = [number()?, number()?, number()?];
        let fov_y = number()?;
        let orthographic = fields.next().and_then(|v| v.parse().ok()).ok_or("invalid projection")?;
        let four_view = fields.next().and_then(|v| v.parse().ok()).ok_or("invalid view layout")?;
        if fields.next().is_some() || distance <= 0.0 || !(0.0 < fov_y && fov_y < std::f32::consts::PI) {
            return Err("invalid project view".into());
        }
        Ok(Self { active_object, yaw, pitch, distance, target, fov_y, orthographic, four_view })
    }
}

fn texture_byte_count(width: usize, height: usize) -> Option<usize> {
    width.checked_mul(height)?.checked_mul(3).filter(|&count| count > 0)
}

fn write_texture(t: &mut String, image: &crate::texture::Image) {
    const HEX: &[u8] = b"0123456789abcdef";
    t.push_str(&format!("texture\t{}\t{}\n", image.width, image.height));
    t.reserve(image.rgb.len() * 2 + 1);
    for &byte in &image.rgb {
        t.push(char::from(HEX[usize::from(byte >> 4)]));
        t.push(char::from(HEX[usize::from(byte & 15)]));
    }
    t.push('\n');
}

fn read_texture(header: &str, data: &str) -> Result<crate::texture::Image, String> {
    let dimensions = header.strip_prefix("texture\t").and_then(|h| h.split_once('\t'));
    let (width, height) = dimensions.ok_or("invalid atlas dimensions")?;
    let width: usize = width.parse().map_err(|_| "invalid atlas width")?;
    let height: usize = height.parse().map_err(|_| "invalid atlas height")?;
    let bytes = texture_byte_count(width, height).ok_or("invalid atlas dimensions")?;
    if bytes.checked_mul(2) != Some(data.len()) {
        return Err("atlas byte count disagrees with dimensions".into());
    }
    let hex = |b: u8| char::from(b).to_digit(16).map(|digit| digit as u8).ok_or("invalid atlas hex data");
    let rgb = data.as_bytes().chunks_exact(2)
        .map(|pair| Ok((hex(pair[0])? << 4) | hex(pair[1])?))
        .collect::<Result<Vec<_>, &str>>()?;
    Ok(crate::texture::Image { width, height, rgb })
}

fn write_mesh(t: &mut String, m: &Mesh) {
    let flags = flag(m.normals.is_some(), 1) | flag(m.colors.is_some(), 2) | flag(m.uvs.is_some(), 4);
    t.push_str(&format!("mesh\t{}\t{}\t{}\n", m.positions.len(), m.faces.len(), flags));
    for i in 0..m.positions.len() {
        let p = m.positions[i];
        t.push_str(&format!("{} {} {}", p[0], p[1], p[2]));
        if let Some(n) = &m.normals {
            let n = n[i];
            t.push_str(&format!(" {} {} {}", n[0], n[1], n[2]));
        }
        if let Some(c) = &m.colors {
            let c = c[i];
            t.push_str(&format!(" {} {} {}", c[0], c[1], c[2]));
        }
        if let Some(uv) = &m.uvs {
            let uv = uv[i];
            t.push_str(&format!(" {} {}", uv[0], uv[1]));
        }
        t.push('\n');
    }
    for f in &m.faces {
        t.push_str(&format!("{} {} {}\n", f[0], f[1], f[2]));
    }
}

fn write_cloud(t: &mut String, c: &PointCloud) {
    let flags = flag(c.has_normals(), 1) | flag(c.has_colors(), 2);
    t.push_str(&format!("cloud\t{}\t{}\n", c.points.len(), flags));
    for i in 0..c.points.len() {
        let p = c.points[i];
        t.push_str(&format!("{} {} {}", p[0], p[1], p[2]));
        if c.has_normals() {
            let n = c.normals[i];
            t.push_str(&format!(" {} {} {}", n[0], n[1], n[2]));
        }
        if c.has_colors() {
            let col = c.colors[i];
            t.push_str(&format!(" {} {} {}", col[0], col[1], col[2]));
        }
        t.push('\n');
    }
}

fn flag(on: bool, bit: u32) -> u32 {
    if on {
        bit
    } else {
        0
    }
}

fn read_measurements(cur: &mut usize, lines: &[&str]) -> Result<Vec<crate::measure::Measurement>, String> {
    let header = lines.get(*cur).ok_or("missing measurements header")?;
    *cur += 1;
    let count: usize = header
        .strip_prefix("measurements\t")
        .ok_or("invalid measurements header")?
        .parse()
        .map_err(|_| "invalid measurements count")?;
    if count > lines.len() - *cur {
        return Err("truncated measurements".into());
    }
    let mut out = Vec::with_capacity(count);
    for line in &lines[*cur..*cur + count] {
        let mut fields = line.split('\t');
        if fields.next() != Some("meas") {
            return Err("expected measurement".into());
        }
        let kind = unescape_field(fields.next().ok_or("missing measurement kind")?);
        let value_mm: f64 = fields
            .next()
            .and_then(|s| s.parse::<f64>().ok())
            .filter(|v| v.is_finite())
            .ok_or("invalid measurement value")?;
        let dim: u32 = fields.next().and_then(|s| s.parse().ok()).ok_or("invalid measurement dim")?;
        let detail = unescape_field(fields.next().ok_or("missing measurement detail")?);
        out.push(crate::measure::Measurement { kind, value_mm, dim, detail });
    }
    *cur += count;
    Ok(out)
}

fn parse_pose(line: &str) -> Result<Pose, String> {
    let toks: Vec<&str> = line.split_whitespace().collect();
    if toks.first() != Some(&"pose") || toks.len() != 13 {
        return Err("bad pose line".to_string());
    }
    let mut vals = [0.0f64; 12];
    for i in 0..12 {
        vals[i] = toks[i + 1].parse::<f64>().map_err(|_| "bad pose value")?;
        if !vals[i].is_finite() {
            return Err("non-finite pose value".to_string());
        }
    }
    let rot: Mat3 = [
        [vals[0], vals[1], vals[2]],
        [vals[3], vals[4], vals[5]],
        [vals[6], vals[7], vals[8]],
    ];
    let trans: V3 = [vals[9], vals[10], vals[11]];
    Ok(Pose::from_rt(rot, trans))
}

fn nums(line: &str) -> Result<Vec<f64>, String> {
    line.split_whitespace()
        .map(|t| {
            let v = t.parse::<f64>().map_err(|_| "bad number".to_string())?;
            if !v.is_finite() {
                return Err("non-finite number".to_string());
            }
            Ok(v)
        })
        .collect()
}

fn read_mesh(cur: &mut usize, lines: &[&str]) -> Result<Mesh, String> {
    let header = lines.get(*cur).copied().ok_or("missing mesh header")?;
    *cur += 1;
    let mut h = header.split('\t');
    if h.next() != Some("mesh") {
        return Err("expected mesh".to_string());
    }
    let nv: usize = h.next().ok_or("mesh nv")?.parse().map_err(|_| "bad nv")?;
    let nf: usize = h.next().ok_or("mesh nf")?.parse().map_err(|_| "bad nf")?;
    let flags: u32 = h.next().ok_or("mesh flags")?.parse().map_err(|_| "bad flags")?;
    let (has_n, has_c, has_uv) = (flags & 1 != 0, flags & 2 != 0, flags & 4 != 0);
    if nv.checked_add(nf).is_none_or(|n| n > lines.len() - *cur) {
        return Err("truncated mesh data".into());
    }
    let columns = 3 + usize::from(has_n) * 3 + usize::from(has_c) * 3 + usize::from(has_uv) * 2;
    let mut m = Mesh {
        positions: Vec::with_capacity(nv),
        normals: has_n.then(|| Vec::with_capacity(nv)),
        colors: has_c.then(|| Vec::with_capacity(nv)),
        uvs: has_uv.then(|| Vec::with_capacity(nv)),
        faces: Vec::with_capacity(nf),
    };
    for _ in 0..nv {
        let line = lines.get(*cur).copied().ok_or("missing vertex")?;
        *cur += 1;
        let v = nums(line)?;
        if v.len() < columns {
            return Err("truncated vertex attributes".into());
        }
        let mut k = 0;
        let take3 = |k: &mut usize| -> Result<[f32; 3], String> {
            let a = [*v.get(*k).ok_or("vertex x")? as f32, *v.get(*k + 1).ok_or("vertex y")? as f32, *v.get(*k + 2).ok_or("vertex z")? as f32];
            *k += 3;
            Ok(a)
        };
        m.positions.push(take3(&mut k)?);
        if let Some(n) = &mut m.normals {
            n.push(take3(&mut k)?);
        }
        if let Some(c) = &mut m.colors {
            let col = [v[k] as u8, v[k + 1] as u8, v[k + 2] as u8];
            k += 3;
            c.push(col);
        }
        if let Some(uv) = &mut m.uvs {
            uv.push([v[k] as f32, v[k + 1] as f32]);
        }
    }
    for _ in 0..nf {
        let line = lines.get(*cur).copied().ok_or("missing face")?;
        *cur += 1;
        let v = nums(line)?;
        if v.len() < 3 {
            return Err("face needs 3 indices".to_string());
        }
        let valid = v[..3].iter().all(|i| *i >= 0.0 && *i < nv as f64 && i.fract() == 0.0);
        if !valid {
            return Err("invalid mesh face index".into());
        }
        m.faces.push([v[0] as u32, v[1] as u32, v[2] as u32]);
    }
    Ok(m)
}

fn read_cloud(cur: &mut usize, lines: &[&str]) -> Result<PointCloud, String> {
    let header = lines.get(*cur).copied().ok_or("missing cloud header")?;
    *cur += 1;
    let mut h = header.split('\t');
    if h.next() != Some("cloud") {
        return Err("expected cloud".to_string());
    }
    let n: usize = h.next().ok_or("cloud n")?.parse().map_err(|_| "bad n")?;
    let flags: u32 = h.next().ok_or("cloud flags")?.parse().map_err(|_| "bad flags")?;
    let (has_n, has_c) = (flags & 1 != 0, flags & 2 != 0);
    if n > lines.len() - *cur {
        return Err("truncated cloud data".into());
    }
    let columns = 3 + usize::from(has_n) * 3 + usize::from(has_c) * 3;
    let mut c = PointCloud::new(Vec::with_capacity(n));
    if has_n {
        c.normals = Vec::with_capacity(n);
    }
    if has_c {
        c.colors = Vec::with_capacity(n);
    }
    for _ in 0..n {
        let line = lines.get(*cur).copied().ok_or("missing point")?;
        *cur += 1;
        let v = nums(line)?;
        if v.len() < columns {
            return Err("truncated point attributes".into());
        }
        c.points.push([v[0] as f32, v[1] as f32, v[2] as f32]);
        let mut k = 3;
        if has_n {
            c.normals.push([v[k] as f32, v[k + 1] as f32, v[k + 2] as f32]);
            k += 3;
        }
        if has_c {
            c.colors.push([v[k] as u8, v[k + 1] as u8, v[k + 2] as u8]);
        }
    }
    Ok(c)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_mesh() -> Mesh {
        Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            normals: Some(vec![[0.0, 0.0, 1.0]; 3]),
            colors: Some(vec![[255, 0, 0], [0, 255, 0], [0, 0, 255]]),
            uvs: Some(vec![[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]]),
            faces: vec![[0, 1, 2]],
        }
    }

    #[test]
    fn mesh_roundtrip_with_all_attributes() {
        let mut p = Project::new("demo");
        p.settings_text = "voxel=0.5\ntheme=dark\n".to_string();
        let pose = Pose::from_rt([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [1.0, 2.0, 3.0]);
        let id = p.add_mesh("tri", sample_mesh(), pose);
        let text = p.to_text();
        assert!(text.starts_with(MAGIC_V1));
        let back = Project::parse(&text).unwrap();
        assert_eq!(back.name, "demo");
        assert_eq!(back.settings_text, "voxel=0.5\ntheme=dark\n");
        let o = back.find(id).unwrap();
        assert_eq!(o.pose.trans, [1.0, 2.0, 3.0]);
        match &o.data {
            ObjectData::Mesh(m) => {
                assert_eq!(m.positions, sample_mesh().positions);
                assert_eq!(m.normals, sample_mesh().normals);
                assert_eq!(m.colors, sample_mesh().colors);
                assert_eq!(m.uvs, sample_mesh().uvs);
                assert_eq!(m.faces, vec![[0, 1, 2]]);
            }
            _ => panic!("expected mesh"),
        }
    }

    #[test]
    fn textured_mesh_reopens_without_sidecars() {
        let mut p = Project::new("textured");
        let atlas = crate::texture::Image { width: 2, height: 1, rgb: vec![0, 9, 127, 128, 200, 255] };
        let id = p.add_textured_mesh("triangle", sample_mesh(), Pose::identity(), atlas.clone());
        let text = p.to_text();
        assert!(text.starts_with(MAGIC_V2));
        let restored = Project::parse(&text).unwrap();
        assert_eq!(restored.find(id).unwrap().texture.as_ref(), Some(&atlas));
        assert!(Project::parse(&text.replace("texture\t2\t1", "texture\t3\t1")).is_err());
    }

    #[test]
    fn layer_visibility_roundtrips_with_legacy_objects_visible() {
        let mut p = Project::new("layers");
        let visible = p.add_mesh("front", sample_mesh(), Pose::identity());
        let hidden = p.add_cloud("back", PointCloud::new(vec![[1.0, 2.0, 3.0]]), Pose::identity());
        assert!(Project::parse(&p.to_text()).unwrap().find(hidden).unwrap().visible);
        p.objects[1].visible = false;
        let text = p.to_text();
        assert!(text.starts_with(MAGIC_V3));
        let restored = Project::parse(&text).unwrap();
        assert!(restored.find(visible).unwrap().visible);
        assert!(!restored.find(hidden).unwrap().visible);
    }

    #[test]
    fn cloud_roundtrip_and_multiple_objects() {
        let mut p = Project::new("multi");
        let mut c = PointCloud::new(vec![[0.5, -1.0, 2.0], [3.0, 4.0, 5.0]]);
        c.normals = vec![[0.0, 0.0, 1.0]; 2];
        c.colors = vec![[10, 20, 30], [40, 50, 60]];
        let cid = p.add_cloud("cloud", c, Pose::identity());
        let mid = p.add_mesh("mesh", sample_mesh(), Pose::identity());
        let back = Project::parse(&p.to_text()).unwrap();
        assert_eq!(back.len(), 2);
        match &back.find(cid).unwrap().data {
            ObjectData::Cloud(c) => {
                assert_eq!(c.points[1], [3.0, 4.0, 5.0]);
                assert_eq!(c.colors[0], [10, 20, 30]);
                assert!(c.has_normals());
            }
            _ => panic!("expected cloud"),
        }
        assert!(matches!(back.find(mid).unwrap().data, ObjectData::Mesh(_)));
    }

    #[test]
    fn minimal_mesh_without_optional_arrays() {
        let mut p = Project::new("min");
        let m = Mesh { positions: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], normals: None, colors: None, uvs: None, faces: vec![[0, 1, 2]] };
        p.add_mesh("bare", m, Pose::identity());
        let back = Project::parse(&p.to_text()).unwrap();
        match &back.objects[0].data {
            ObjectData::Mesh(m) => {
                assert!(m.normals.is_none() && m.colors.is_none() && m.uvs.is_none());
                assert_eq!(m.faces.len(), 1);
            }
            _ => panic!("expected mesh"),
        }
    }

    #[test]
    fn file_roundtrip_and_bad_magic() {
        let dir = std::env::temp_dir().join(format!("volpe-mesh-project-{}", std::process::id()));
        let path = dir.join("demo.vproj");
        let mut p = Project::new("file");
        p.add_mesh("m", sample_mesh(), Pose::identity());
        p.save(&path).unwrap();
        let back = Project::load(&path).unwrap();
        assert_eq!(back.name, "file");
        assert_eq!(back.len(), 1);
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(Project::parse("not a project").is_err());
    }
}

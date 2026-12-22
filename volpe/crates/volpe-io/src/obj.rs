//! Wavefront OBJ with optional MTL, export comments and `Material__N` materials.

use std::io::{BufRead, Write};

use crate::{fmt_err, IoError, Mesh};

/// Writes `mesh` as OBJ. `mtl_name` (for example `scan.mtl`) adds `mtllib` and `usemtl
/// Material__0`; `create_time` is written as `# Create time: <value>`.
pub fn write<W: Write>(mesh: &Mesh, mtl_name: Option<&str>, create_time: &str, mut w: W) -> Result<(), IoError> {
    mesh.validate()?;
    writeln!(w, "# File exported by {}", crate::APP_NAME)?;
    writeln!(w, "# Create time: {create_time}")?;
    writeln!(w, "# vertices: {}", mesh.vertex_count())?;
    if let Some(m) = mtl_name {
        writeln!(w, "mtllib {m}")?;
    }
    for (i, p) in mesh.positions.iter().enumerate() {
        match &mesh.colors {
            Some(c) => {
                let c = c[i];
                writeln!(w, "v {} {} {} {} {} {}", p[0], p[1], p[2], f32::from(c[0]) / 255.0, f32::from(c[1]) / 255.0, f32::from(c[2]) / 255.0)?
            }
            None => writeln!(w, "v {} {} {}", p[0], p[1], p[2])?,
        }
    }
    if let Some(uvs) = &mesh.uvs {
        writeln!(w, "# vertices texture coords: {}", uvs.len())?;
        for t in uvs {
            writeln!(w, "vt {} {}", t[0], t[1])?;
        }
    }
    if let Some(ns) = &mesh.normals {
        writeln!(w, "# vertices normals: {}", ns.len())?;
        for n in ns {
            writeln!(w, "vn {} {} {}", n[0], n[1], n[2])?;
        }
    }
    if mtl_name.is_some() {
        writeln!(w, "usemtl Material__0")?;
    }
    writeln!(w, "# vertices index: {}", mesh.faces.len())?;
    let (t, n) = (mesh.uvs.is_some(), mesh.normals.is_some());
    for f in &mesh.faces {
        let s = |i: u32| {
            let k = i + 1;
            match (t, n) {
                (true, true) => format!("{k}/{k}/{k}"),
                (true, false) => format!("{k}/{k}"),
                (false, true) => format!("{k}//{k}"),
                (false, false) => format!("{k}"),
            }
        };
        writeln!(w, "f {} {} {}", s(f[0]), s(f[1]), s(f[2]))?;
    }
    Ok(())
}

/// Writes the MTL file for material `Material__0` with texture `texture_file`.
pub fn write_mtl<W: Write>(texture_file: Option<&str>, mut w: W) -> Result<(), IoError> {
    writeln!(w, "newmtl Material__0")?;
    writeln!(w, "Ka 1.000000 1.000000 1.000000")?;
    writeln!(w, "Kd 1.000000 1.000000 1.000000")?;
    writeln!(w, "Ks 0.000000 0.000000 0.000000")?;
    writeln!(w, "Ns 0.000000")?;
    writeln!(w, "Tr 0.000000")?;
    writeln!(w, "illum 2")?;
    if let Some(t) = texture_file {
        writeln!(w, "map_Ka {t}")?;
        writeln!(w, "map_Kd {t}")?;
    }
    Ok(())
}

/// One material group for multi-texture export: a name, a diffuse color, an
/// optional texture path, and the indices of the faces it covers.
pub struct ObjMaterial<'a> {
    /// Material name written to `usemtl` / `newmtl`.
    pub name: &'a str,
    /// Flat diffuse RGB color.
    pub diffuse: [u8; 3],
    /// Diffuse texture path, when present.
    pub texture: Option<&'a str>,
    /// Indices into `mesh.faces` belonging to this material.
    pub faces: &'a [usize],
}

/// Writes `mesh` as OBJ with one `usemtl` group per material, sharing a single
/// vertex/UV/normal block. `mtl_name` adds the `mtllib` reference.
pub fn write_multi<W: Write>(
    mesh: &Mesh,
    mats: &[ObjMaterial],
    mtl_name: Option<&str>,
    create_time: &str,
    mut w: W,
) -> Result<(), IoError> {
    mesh.validate()?;
    writeln!(w, "# File exported by {}", crate::APP_NAME)?;
    writeln!(w, "# Create time: {create_time}")?;
    writeln!(w, "# vertices: {}", mesh.vertex_count())?;
    if let Some(m) = mtl_name {
        writeln!(w, "mtllib {m}")?;
    }
    for (i, p) in mesh.positions.iter().enumerate() {
        match &mesh.colors {
            Some(c) => {
                let c = c[i];
                writeln!(w, "v {} {} {} {} {} {}", p[0], p[1], p[2], f32::from(c[0]) / 255.0, f32::from(c[1]) / 255.0, f32::from(c[2]) / 255.0)?
            }
            None => writeln!(w, "v {} {} {}", p[0], p[1], p[2])?,
        }
    }
    if let Some(uvs) = &mesh.uvs {
        for t in uvs {
            writeln!(w, "vt {} {}", t[0], t[1])?;
        }
    }
    if let Some(ns) = &mesh.normals {
        for n in ns {
            writeln!(w, "vn {} {} {}", n[0], n[1], n[2])?;
        }
    }
    let (t, n) = (mesh.uvs.is_some(), mesh.normals.is_some());
    let s = |i: u32| {
        let k = i + 1;
        match (t, n) {
            (true, true) => format!("{k}/{k}/{k}"),
            (true, false) => format!("{k}/{k}"),
            (false, true) => format!("{k}//{k}"),
            (false, false) => format!("{k}"),
        }
    };
    let mut covered = vec![false; mesh.faces.len()];
    for m in mats {
        writeln!(w, "usemtl {}", m.name)?;
        for &fi in m.faces {
            if let Some(f) = mesh.faces.get(fi) {
                covered[fi] = true;
                writeln!(w, "f {} {} {}", s(f[0]), s(f[1]), s(f[2]))?;
            }
        }
    }
    if covered.iter().any(|&c| !c) {
        writeln!(w, "usemtl __default")?;
        for (fi, f) in mesh.faces.iter().enumerate() {
            if !covered[fi] {
                writeln!(w, "f {} {} {}", s(f[0]), s(f[1]), s(f[2]))?;
            }
        }
    }
    Ok(())
}

/// Writes an MTL file with one `newmtl` block per material, each with its
/// diffuse color and optional `map_Kd` texture.
pub fn write_mtl_multi<W: Write>(mats: &[ObjMaterial], mut w: W) -> Result<(), IoError> {
    for m in mats {
        writeln!(w, "newmtl {}", m.name)?;
        writeln!(w, "Ka 1.000000 1.000000 1.000000")?;
        writeln!(
            w,
            "Kd {:.6} {:.6} {:.6}",
            f32::from(m.diffuse[0]) / 255.0,
            f32::from(m.diffuse[1]) / 255.0,
            f32::from(m.diffuse[2]) / 255.0
        )?;
        writeln!(w, "Ks 0.000000 0.000000 0.000000")?;
        writeln!(w, "Ns 0.000000")?;
        writeln!(w, "Tr 0.000000")?;
        writeln!(w, "illum 2")?;
        if let Some(t) = m.texture {
            writeln!(w, "map_Ka {t}")?;
            writeln!(w, "map_Kd {t}")?;
        }
    }
    Ok(())
}

/// Reads an OBJ file. Each distinct `v/vt/vn` triple becomes one vertex; polygons are
/// split into triangles as a fan.
pub fn read<R: BufRead>(r: R) -> Result<Mesh, IoError> {
    read_obj(r, false).map(|document| document.mesh)
}

pub struct Document {
    pub mesh: Mesh,
    pub libraries: Vec<String>,
    pub materials: Vec<String>,
    pub face_materials: Vec<Option<usize>>,
}

/// Reads geometry and records the material assigned to every output triangle.
pub fn read_document<R: BufRead>(r: R) -> Result<Document, IoError> {
    read_obj(r, true)
}

fn read_obj<R: BufRead>(r: R, with_materials: bool) -> Result<Document, IoError> {
    let (mut v, mut vc, mut vt, mut vn) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut mesh = Mesh::default();
    let mut libraries = Vec::new();
    let mut materials = Vec::new();
    let mut slots = std::collections::HashMap::new();
    let mut face_materials = Vec::new();
    let mut current = None;
    let mut map = std::collections::HashMap::<(i64, i64, i64), u32>::new();
    let (mut uvs, mut normals, mut colors) = (Vec::new(), Vec::new(), Vec::new());
    let num = |s: &str| s.parse::<f32>().map_err(|_| IoError::Format(format!("bad number '{s}'")));
    for line in r.lines() {
        let line = line?;
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        if let Some(rest) = trimmed.strip_prefix("mtllib").filter(|s| s.starts_with(char::is_whitespace)) {
            if with_materials {
                let arg = rest.trim();
                if !arg.is_empty() {
                    libraries.push(arg.to_owned());
                }
            }
            continue;
        }
        if let Some(rest) = trimmed.strip_prefix("usemtl").filter(|s| s.starts_with(char::is_whitespace)) {
            if with_materials {
                let name = rest.trim();
                if !name.is_empty() {
                    current = Some(*slots.entry(name.to_owned()).or_insert_with(|| {
                        let slot = materials.len();
                        materials.push(name.to_owned());
                        slot
                    }));
                }
            }
            continue;
        }
        let line = trimmed.split('#').next().unwrap_or("").trim();
        let t: Vec<&str> = line.split_whitespace().collect();
        match t.first().copied() {
            Some("v") if t.len() >= 4 => {
                v.push([num(t[1])?, num(t[2])?, num(t[3])?]);
                if t.len() >= 7 {
                    vc.push(Some([num(t[4])?, num(t[5])?, num(t[6])?]));
                } else {
                    vc.push(None);
                }
            }
            Some("vt") if t.len() >= 3 => vt.push([num(t[1])?, num(t[2])?]),
            Some("vn") if t.len() >= 4 => vn.push([num(t[1])?, num(t[2])?, num(t[3])?]),
            Some("f") if t.len() >= 4 => {
                let mut ids = Vec::with_capacity(t.len() - 1);
                for c in &t[1..] {
                    let mut parts = c.split('/');
                    let idx = |p: Option<&str>, len: usize| -> Result<i64, IoError> {
                        match p {
                            None | Some("") => Ok(-1),
                            Some(s) => {
                                let i: i64 = s.parse().map_err(|_| IoError::Format(format!("bad index '{s}'")))?;
                                let r = if i < 0 { len as i64 + i } else { i - 1 };
                                if r < 0 || r as usize >= len {
                                    return fmt_err("face index out of range");
                                }
                                Ok(r)
                            }
                        }
                    };
                    let key = (idx(parts.next(), v.len())?, idx(parts.next(), vt.len())?, idx(parts.next(), vn.len())?);
                    if key.0 < 0 {
                        return fmt_err("face without vertex index");
                    }
                    let id = *map.entry(key).or_insert_with(|| {
                        mesh.positions.push(v[key.0 as usize]);
                        uvs.push(if key.1 >= 0 { vt[key.1 as usize] } else { [0.0, 0.0] });
                        normals.push(if key.2 >= 0 { vn[key.2 as usize] } else { [0.0, 0.0, 0.0] });
                        colors.push(vc[key.0 as usize]);
                        (mesh.positions.len() - 1) as u32
                    });
                    ids.push(id);
                }
                for k in 1..ids.len() - 1 {
                    mesh.faces.push([ids[0], ids[k], ids[k + 1]]);
                    if with_materials {
                        face_materials.push(current);
                    }
                }
            }
            _ => {}
        }
    }
    if map.is_empty() {
        // point cloud: keep every vertex and matching-count attributes
        let n_verts = v.len();
        mesh.positions = v;
        colors = vc;
        if n_verts > 0 && vt.len() == n_verts {
            mesh.uvs = Some(vt);
        }
        if n_verts > 0 && vn.len() == n_verts {
            mesh.normals = Some(vn);
        }
    } else {
        if !vt.is_empty() {
            mesh.uvs = Some(uvs);
        }
        if !vn.is_empty() {
            mesh.normals = Some(normals);
        }
    }
    if !colors.is_empty() && colors.iter().any(Option::is_some) {
        mesh.colors = Some(
            colors
                .into_iter()
                .map(|c| c.unwrap_or([1.0, 1.0, 1.0]).map(|x| (x * 255.0).round().clamp(0.0, 255.0) as u8))
                .collect(),
        );
    }
    Ok(Document { mesh, libraries, materials, face_materials })
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DiffuseMaterial {
    pub name: String,
    pub diffuse: [u8; 3],
    pub image: Option<String>,
}

/// Reads the names, flat diffuse colors, and diffuse maps used by the viewer.
pub fn read_mtl<R: BufRead>(r: R) -> Result<Vec<DiffuseMaterial>, IoError> {
    let mut materials = Vec::<DiffuseMaterial>::new();
    for line in r.lines() {
        let line = line?;
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let Some((tag, raw_value)) = trimmed.split_once(char::is_whitespace) else { continue };
        let value = raw_value.trim();
        match tag {
            "newmtl" if !value.is_empty() => materials.push(DiffuseMaterial {
                name: value.to_owned(), diffuse: [255; 3], image: None,
            }),
            "Kd" => {
                if let Some(material) = materials.last_mut() {
                    let kd_line = value.split('#').next().unwrap_or("").trim();
                    let parsed: Vec<f32> = kd_line
                        .split_whitespace()
                        .filter_map(|v| v.parse::<f32>().ok().filter(|f| f.is_finite()))
                        .collect();
                    let channels = match parsed.as_slice() {
                        [v] => [*v, *v, *v],
                        [r, g, b, ..] => [*r, *g, *b],
                        _ => return Err(IoError::Format("invalid diffuse material color".into())),
                    };
                    material.diffuse = channels.map(|number| (number.clamp(0.0, 1.0) * 255.0).round() as u8);
                }
            }
            "map_Kd" if !value.is_empty() => {
                if let Some(material) = materials.last_mut() {
                    if let Some(tex) = parse_mtl_texture_path(value) {
                        material.image = Some(tex);
                    }
                }
            }
            _ => {}
        }
    }
    Ok(materials)
}

fn parse_mtl_texture_path(value: &str) -> Option<String> {
    let value = value.trim();
    if value.is_empty() {
        return None;
    }
    if !value.starts_with('-') {
        return Some(value.to_owned());
    }
    let tokens: Vec<&str> = value.split_whitespace().collect();
    let mut i = 0;
    while i < tokens.len() {
        let tok = tokens[i];
        if !tok.starts_with('-') {
            return Some(tokens[i..].join(" "));
        }
        let max_args = match tok {
            "-s" | "-o" | "-t" => 3,
            "-mm" => 2,
            _ => 1,
        };
        i += 1;
        let mut taken = 0;
        while i < tokens.len() && taken < max_args {
            let next = tokens[i];
            let is_num = next.parse::<f32>().is_ok();
            if max_args > 1 && !is_num {
                break;
            }
            i += 1;
            taken += 1;
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sample_mesh;

    #[test]
    fn round_trip() {
        let m = sample_mesh();
        let mut buf = Vec::new();
        write(&m, Some("scan.mtl"), "2026-11-27 23:30:00", &mut buf).unwrap();
        let text = String::from_utf8(buf.clone()).unwrap();
        assert!(text.starts_with("# File exported by Volpe Studio\n# Create time: 2026-11-27 23:30:00\n"));
        assert!(text.contains("mtllib scan.mtl\n"));
        assert!(text.contains("usemtl Material__0\n"));
        assert!(text.contains("f 1/1/1 2/2/2 3/3/3\n"));
        let back = read(&buf[..]).unwrap();
        assert_eq!(back, m);
    }

    #[test]
    fn mtl_and_polygons() {
        let mut buf = Vec::new();
        write_mtl(Some("scan.png"), &mut buf).unwrap();
        let text = String::from_utf8(buf).unwrap();
        assert!(text.starts_with("newmtl Material__0\n"));
        assert!(text.contains("illum 2\nmap_Ka scan.png\nmap_Kd scan.png\n"));
        let src = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n";
        let m = read(src.as_bytes()).unwrap();
        assert_eq!(m.faces, vec![[0, 1, 2], [0, 2, 3]]);
        assert!(m.uvs.is_none() && m.normals.is_none());
        let cloud = read("v 1 2 3\nv 4 5 6\n".as_bytes()).unwrap();
        assert_eq!(cloud.positions.len(), 2);
        assert!(cloud.faces.is_empty());
    }

    #[test]
    fn multi_material_groups() {
        let m = sample_mesh();
        let mats = [
            ObjMaterial { name: "skin", diffuse: [255, 0, 0], texture: Some("skin.png"), faces: &[0] },
            ObjMaterial { name: "base", diffuse: [0, 0, 255], texture: None, faces: &[1] },
        ];
        let mut buf = Vec::new();
        write_multi(&m, &mats, Some("model.mtl"), "2026-11-29 10:00:00", &mut buf).unwrap();
        let text = String::from_utf8(buf).unwrap();
        assert!(text.contains("mtllib model.mtl\n"));
        assert!(text.contains("usemtl skin\nf 1/1/1 2/2/2 3/3/3\n"));
        assert!(text.contains("usemtl base\nf 1/1/1 3/3/3 4/4/4\n"));
        // a single shared vertex block: four positions, not duplicated per group
        assert_eq!(text.matches("\nv ").count(), 4);
    }

    #[test]
    fn multi_mtl_blocks() {
        let mats = [
            ObjMaterial { name: "a", diffuse: [255, 128, 0], texture: Some("a.png"), faces: &[] },
            ObjMaterial { name: "b", diffuse: [0, 0, 0], texture: None, faces: &[] },
        ];
        let mut buf = Vec::new();
        write_mtl_multi(&mats, &mut buf).unwrap();
        let text = String::from_utf8(buf).unwrap();
        assert!(text.contains("newmtl a\n"));
        assert!(text.contains("newmtl b\n"));
        assert!(text.contains("map_Kd a.png\n"));
        assert!(text.contains("Kd 1.000000 0.501961 0.000000\n"));
        assert!(!text.contains("map_Kd b"));
    }
}

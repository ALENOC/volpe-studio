//! Indexed-mesh editing and a material/texture registry: vertex and triangle
//! insertion, per-vertex texcoord access, and a face-to-material list with
//! texture paths. Hand-rolled on volpe-io; no external dependencies.

use std::collections::HashSet;
use std::io::Write;
use std::path::Path;
use volpe_io::obj::{self, ObjMaterial};
use volpe_io::{IoError, Mesh};

/// Appends a vertex position and returns its index. When the mesh carries
/// per-vertex normals, colors or UVs, a default entry is appended to each so the
/// attribute arrays stay aligned with the positions.
pub fn insert_vertex(mesh: &mut Mesh, p: [f32; 3]) -> usize {
    let idx = mesh.positions.len();
    mesh.positions.push(p);
    if let Some(n) = &mut mesh.normals {
        n.push([0.0, 0.0, 0.0]);
    }
    if let Some(c) = &mut mesh.colors {
        c.push([0, 0, 0]);
    }
    if let Some(u) = &mut mesh.uvs {
        u.push([0.0, 0.0]);
    }
    idx
}

/// Appends a triangle referencing existing vertex indices.
pub fn insert_triangle(mesh: &mut Mesh, face: [u32; 3]) {
    mesh.faces.push(face);
}

/// Texcoord of vertex `i`, or `None` when the mesh has no UVs or `i` is out of
/// range.
pub fn vertex_texcoord(mesh: &Mesh, i: usize) -> Option<[f32; 2]> {
    mesh.uvs.as_ref().and_then(|u| u.get(i).copied())
}

/// Sets the texcoord of vertex `i`, allocating the UV array (zero-filled) when
/// absent. Out-of-range indices are ignored.
pub fn set_vertex_texcoord(mesh: &mut Mesh, i: usize, uv: [f32; 2]) {
    if i >= mesh.positions.len() {
        return;
    }
    let u = mesh.uvs.get_or_insert_with(|| vec![[0.0, 0.0]; mesh.positions.len()]);
    if i < u.len() {
        u[i] = uv;
    }
}

/// A surface material: a name, a flat diffuse color and an optional texture path.
#[derive(Debug, Clone, PartialEq)]
pub struct Material {
    /// Material name.
    pub name: String,
    /// Flat diffuse RGB color.
    pub diffuse: [u8; 3],
    /// Path to a diffuse texture, when present.
    pub texture: Option<String>,
}

/// A material list with a per-face material assignment (`face_material[f]` is an
/// index into `list`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Materials {
    /// Registered materials.
    pub list: Vec<Material>,
    /// Material index per face; empty when faces are unassigned.
    pub face_material: Vec<usize>,
}

impl Materials {
    /// Distinct texture paths in first-seen order (the texture load list).
    pub fn texture_paths(&self) -> Vec<String> {
        let mut seen = std::collections::HashSet::new();
        let mut out = Vec::new();
        for m in &self.list {
            if let Some(t) = &m.texture {
                if seen.insert(t.clone()) {
                    out.push(t.clone());
                }
            }
        }
        out
    }

    /// Material assigned to face `f`, or `None` when unassigned or out of range.
    pub fn material_of_face(&self, f: usize) -> Option<&Material> {
        let &mi = self.face_material.get(f)?;
        self.list.get(mi)
    }
}

/// Regenerates UVs per material group ("new UV"): for each material, the
/// vertices used by its faces have their texcoords remapped so the group's UV
/// bounding box fills [0,1] x [0,1]. A vertex shared by several groups is
/// remapped by each in turn (last group wins). No-op when the mesh has no UVs.
pub fn normalize_group_uvs(mesh: &mut Mesh, materials: &Materials) {
    let uvs = match &mut mesh.uvs {
        Some(u) => u,
        None => return,
    };
    for mi in 0..materials.list.len() {
        let mut verts = HashSet::new();
        for (f, &m) in materials.face_material.iter().enumerate() {
            if m == mi {
                if let Some(face) = mesh.faces.get(f) {
                    for &vi in face {
                        verts.insert(vi as usize);
                    }
                }
            }
        }
        if verts.is_empty() {
            continue;
        }
        let (mut minu, mut minv) = (f32::INFINITY, f32::INFINITY);
        let (mut maxu, mut maxv) = (f32::NEG_INFINITY, f32::NEG_INFINITY);
        for &vi in &verts {
            if let Some(uv) = uvs.get(vi) {
                minu = minu.min(uv[0]);
                minv = minv.min(uv[1]);
                maxu = maxu.max(uv[0]);
                maxv = maxv.max(uv[1]);
            }
        }
        let du = (maxu - minu).max(1e-9);
        let dv = (maxv - minv).max(1e-9);
        for &vi in &verts {
            if let Some(uv) = uvs.get_mut(vi) {
                uv[0] = (uv[0] - minu) / du;
                uv[1] = (uv[1] - minv) / dv;
            }
        }
    }
}

/// Groups face indices by material index (`groups[i]` lists the faces assigned
/// to `materials.list[i]`).
fn face_groups(materials: &Materials) -> Vec<Vec<usize>> {
    let mut groups = vec![Vec::new(); materials.list.len()];
    for (f, &mi) in materials.face_material.iter().enumerate() {
        if mi < groups.len() {
            groups[mi].push(f);
        }
    }
    groups
}

/// Writes a per-material UV layout file: one block per material naming it and
/// listing the texcoords of the vertices its faces use.
pub fn write_material_uv<W: Write>(mesh: &Mesh, materials: &Materials, mut w: W) -> Result<(), IoError> {
    let groups = face_groups(materials);
    for (mi, m) in materials.list.iter().enumerate() {
        writeln!(w, "material {}", m.name)?;
        let mut verts: Vec<usize> = Vec::new();
        let mut seen = HashSet::new();
        for &f in &groups[mi] {
            if let Some(face) = mesh.faces.get(f) {
                for &vi in face {
                    if seen.insert(vi as usize) {
                        verts.push(vi as usize);
                    }
                }
            }
        }
        verts.sort_unstable();
        for vi in verts {
            if let Some(uv) = mesh.uvs.as_ref().and_then(|u| u.get(vi)) {
                writeln!(w, "vt {} {}", uv[0], uv[1])?;
            }
        }
    }
    Ok(())
}

/// Exports a multi-textured model into `dir` under `stem`: `stem.obj` with one
/// `usemtl` group per material, `stem.mtl` with the material definitions, and
/// `stem.uv` with the per-material UV layout. Texture images themselves are
/// saved separately through `volpe_io::texture`. Returns the written paths.
pub fn export_multi_textured(
    mesh: &Mesh,
    materials: &Materials,
    dir: &Path,
    stem: &str,
) -> Result<Vec<String>, IoError> {
    let groups = face_groups(materials);
    let owned: Vec<ObjMaterial> = materials
        .list
        .iter()
        .enumerate()
        .map(|(i, m)| ObjMaterial {
            name: &m.name,
            diffuse: m.diffuse,
            texture: m.texture.as_deref(),
            faces: &groups[i],
        })
        .collect();
    let mtl_name = format!("{stem}.mtl");
    let obj_path = dir.join(format!("{stem}.obj"));
    let mtl_path = dir.join(&mtl_name);
    let uv_path = dir.join(format!("{stem}.uv"));
    let mut obj_buf = Vec::new();
    obj::write_multi(mesh, &owned, Some(&mtl_name), "", &mut obj_buf)?;
    std::fs::write(&obj_path, obj_buf)?;
    let mut mtl_buf = Vec::new();
    obj::write_mtl_multi(&owned, &mut mtl_buf)?;
    std::fs::write(&mtl_path, mtl_buf)?;
    let mut uv_buf = Vec::new();
    write_material_uv(mesh, materials, &mut uv_buf)?;
    std::fs::write(&uv_path, uv_buf)?;
    Ok(vec![
        obj_path.to_string_lossy().into_owned(),
        mtl_path.to_string_lossy().into_owned(),
        uv_path.to_string_lossy().into_owned(),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn insert_keeps_attributes_aligned() {
        let mut m = Mesh {
            positions: vec![[0.0, 0.0, 0.0]],
            normals: Some(vec![[0.0, 0.0, 1.0]]),
            colors: Some(vec![[1, 2, 3]]),
            uvs: Some(vec![[0.5, 0.5]]),
            faces: vec![],
        };
        let i = insert_vertex(&mut m, [1.0, 0.0, 0.0]);
        assert_eq!(i, 1);
        assert_eq!(m.normals.as_ref().unwrap().len(), 2);
        assert_eq!(m.colors.as_ref().unwrap().len(), 2);
        assert_eq!(m.uvs.as_ref().unwrap().len(), 2);
        let j = insert_vertex(&mut m, [0.0, 1.0, 0.0]);
        insert_triangle(&mut m, [0, i as u32, j as u32]);
        assert_eq!(m.faces.len(), 1);
        assert_eq!(m.faces[0], [0, 1, 2]);
    }

    #[test]
    fn texcoord_access_and_alloc() {
        let mut m = Mesh { positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], ..Default::default() };
        assert!(vertex_texcoord(&m, 0).is_none());
        set_vertex_texcoord(&mut m, 1, [0.25, 0.75]);
        assert_eq!(vertex_texcoord(&m, 1), Some([0.25, 0.75]));
        assert_eq!(vertex_texcoord(&m, 0), Some([0.0, 0.0]));
        assert!(vertex_texcoord(&m, 9).is_none());
        set_vertex_texcoord(&mut m, 9, [1.0, 1.0]); // ignored
    }

    #[test]
    fn material_registry_paths_and_faces() {
        let mats = Materials {
            list: vec![
                Material { name: "a".into(), diffuse: [255, 0, 0], texture: Some("skin.png".into()) },
                Material { name: "b".into(), diffuse: [0, 255, 0], texture: None },
                Material { name: "c".into(), diffuse: [0, 0, 255], texture: Some("skin.png".into()) },
            ],
            face_material: vec![0, 1, 2, 0],
        };
        assert_eq!(mats.texture_paths(), vec!["skin.png".to_string()]);
        assert_eq!(mats.material_of_face(1).unwrap().name, "b");
        assert_eq!(mats.material_of_face(3).unwrap().name, "a");
        assert!(mats.material_of_face(9).is_none());
    }

    fn two_group_mesh() -> (Mesh, Materials) {
        let mesh = Mesh {
            positions: vec![
                [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0],
                [2.0, 0.0, 0.0], [3.0, 0.0, 0.0], [2.0, 1.0, 0.0],
            ],
            normals: None,
            colors: None,
            uvs: Some(vec![
                [0.0, 0.0], [2.0, 0.0], [0.0, 4.0],
                [10.0, 10.0], [12.0, 10.0], [10.0, 14.0],
            ]),
            faces: vec![[0, 1, 2], [3, 4, 5]],
        };
        let mats = Materials {
            list: vec![
                Material { name: "skin".into(), diffuse: [255, 0, 0], texture: Some("skin.png".into()) },
                Material { name: "base".into(), diffuse: [0, 0, 255], texture: None },
            ],
            face_material: vec![0, 1],
        };
        (mesh, mats)
    }

    #[test]
    fn normalize_group_uvs_fills_unit_square() {
        let (mut mesh, mats) = two_group_mesh();
        normalize_group_uvs(&mut mesh, &mats);
        let u = mesh.uvs.unwrap();
        assert_eq!(u[0], [0.0, 0.0]);
        assert_eq!(u[1], [1.0, 0.0]);
        assert_eq!(u[2], [0.0, 1.0]);
        assert_eq!(u[3], [0.0, 0.0]);
        assert_eq!(u[4], [1.0, 0.0]);
        assert_eq!(u[5], [0.0, 1.0]);
    }

    #[test]
    fn material_uv_file_lists_groups() {
        let (mesh, mats) = two_group_mesh();
        let mut buf = Vec::new();
        write_material_uv(&mesh, &mats, &mut buf).unwrap();
        let text = String::from_utf8(buf).unwrap();
        assert!(text.contains("material skin\n"));
        assert!(text.contains("material base\n"));
        assert!(text.contains("vt 2 0\n"));
        assert!(text.contains("vt 12 10\n"));
    }

    #[test]
    fn export_multi_textured_writes_files() {
        let (mesh, mats) = two_group_mesh();
        let dir = std::env::temp_dir().join("volpe_multi_export_test");
        std::fs::create_dir_all(&dir).unwrap();
        let paths = export_multi_textured(&mesh, &mats, &dir, "model").unwrap();
        assert_eq!(paths.len(), 3);
        let obj = std::fs::read_to_string(dir.join("model.obj")).unwrap();
        assert!(obj.contains("mtllib model.mtl\n"));
        assert!(obj.contains("usemtl skin\n"));
        assert!(obj.contains("usemtl base\n"));
        let mtl = std::fs::read_to_string(dir.join("model.mtl")).unwrap();
        assert!(mtl.contains("newmtl skin\n"));
        assert!(mtl.contains("map_Kd skin.png\n"));
        let uv = std::fs::read_to_string(dir.join("model.uv")).unwrap();
        assert!(uv.contains("material skin\n"));
        let _ = std::fs::remove_dir_all(&dir);
    }
}

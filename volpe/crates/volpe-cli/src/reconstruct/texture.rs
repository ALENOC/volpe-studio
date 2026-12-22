//! Texture baking from registered Fox camera-B observations.

use std::{collections::{HashMap, HashSet}, fs::{self, File}, io::{BufReader, BufWriter, Write}, path::{Component, Path, PathBuf}};

use volpe_io::{obj, Mesh};
use volpe_mesh::{texture, uv, views::Camera};
use volpe_oneshot::undistort;

use super::{color, Args, Session};

/// Number of views and directly observed pixels used to produce an atlas.
pub struct TextureReport {
    pub views: usize,
    pub faces: usize,
    pub observed_texels: usize,
}

/// Bakes a mesh from the same world frame as a reconstructed Fox sequence.
/// Camera-A files are supplied in capture order with paired camera-B PPMs
/// alongside. The new output directory receives OBJ, MTL and a texture image.
pub fn bake(settings: &Args, mesh: &Mesh, frames: &[PathBuf]) -> Result<TextureReport, String> {
    mesh.validate().map_err(crate::err)?;
    if mesh.faces.is_empty() || mesh.positions.iter().flatten().any(|v| !v.is_finite()) {
        return Err("texture baking needs a triangle mesh with finite vertices".into());
    }
    if frames.len() < 2 {
        return Err("texture baking needs at least two camera-A frames".into());
    }
    let mut session = Session::open(settings)?;
    let lens = session.camera_b.as_ref().ok_or("camera B must be enabled for texture baking")?.lens;
    let from_a = session.camera_b.as_ref().unwrap().from_a;
    let map = undistort::build_map(&lens, 1280, 720);

    // Every frame contributes to tracking. Thin out the retained views so
    // reconstruction length cannot make the atlas unbounded in memory.
    let stride = frames.len().div_ceil(24);
    let mut cams = Vec::new();
    let mut camera_frames = Vec::new();
    let mut images = Vec::new();
    for (i, path) in frames.iter().enumerate() {
        let b = color::companion(path)?;
        let sample = session.prepare_file(path, Some(&b))?;
        if let Some(tracked) = sample.tracked() {
            if cams.is_empty() || i % stride == 0 || i + 1 == frames.len() {
                cams.push(Camera {
                    fx: f64::from(lens.fx), fy: f64::from(lens.fy),
                    cx: f64::from(lens.cx), cy: f64::from(lens.cy),
                    width: 1280, height: 720,
                    pose: from_a.compose(&tracked.pose),
                });
                images.push(b.undistort(&map));
                camera_frames.push(session.report.tracked);
            }
        }
        session.integrate(sample)?;
    }
    if cams.is_empty() {
        return Err("no camera-B views could be registered".into());
    }
    if let Some(trajectory) = session.trajectory.corrected().map_err(crate::err)? {
        for (camera, frame) in cams.iter_mut().zip(camera_frames) {
            camera.pose = from_a.compose(&trajectory.poses[frame].inverse());
        }
    }

    let atlas = uv::atlas(mesh, 0.02);
    let (image, observed_texels) =
        texture::texture_views_with_coverage(mesh, &atlas, &cams, &images, 1024, 1024, 0.1, 5);
    if observed_texels == 0 {
        return Err("none of the registered cameras sees the mesh; use the original scan coordinates".into());
    }
    let mut textured = uv::apply(mesh, &atlas);
    // Atlas raster rows run downward. OBJ texture coordinates start at the bottom.
    for uv in textured.uvs.iter_mut().flatten() {
        uv[1] = 1.0 - uv[1];
    }
    textured.colors = None;
    export(&settings.output, &textured, &image)?;
    Ok(TextureReport { views: cams.len(), faces: mesh.faces.len(), observed_texels })
}

pub(super) fn export(path: &Path, mesh: &Mesh, image: &texture::Image) -> Result<(), String> {
    fs::create_dir(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let result = write_bundle(&path.join("model.obj"), &path.join("model.mtl"), &path.join("atlas.ppm"), mesh, image);
    if result.is_err() {
        let _ = fs::remove_dir(path);
    }
    result
}

/// Exports an already textured mesh and its diffuse atlas to OBJ/MTL/PPM.
/// Existing destination files are preserved if any name is occupied.
pub fn write_textured_obj(path: &Path, mesh: &Mesh, image: &texture::Image) -> Result<(), String> {
    if crate::ext(path) != "obj" {
        return Err("select an .obj output file for the textured model".into());
    }
    write_bundle(path, &path.with_extension("mtl"), &path.with_extension("ppm"), mesh, image)
}

fn write_bundle(obj_path: &Path, mtl_path: &Path, atlas_path: &Path, mesh: &Mesh, image: &texture::Image) -> Result<(), String> {
    mesh.validate().map_err(crate::err)?;
    validate_atlas(mesh, image)?;
    let mtl_name = bundle_name(mtl_path)?;
    let atlas_name = bundle_name(atlas_path)?;
    with_new_bundle(|write_file| {
        let mut ppm = write_file(atlas_path)?;
        texture::write_ppm(image, &mut ppm).map_err(crate::err)?;
        ppm.flush().map_err(crate::err)?;
        let mut mtl = write_file(mtl_path)?;
        obj::write_mtl(Some(atlas_name), &mut mtl).map_err(crate::err)?;
        mtl.flush().map_err(crate::err)?;
        let mut obj = write_file(obj_path)?;
        obj::write(mesh, Some(mtl_name), &crate::timestamp(), &mut obj).map_err(crate::err)?;
        obj.flush().map_err(crate::err)
    })
}

fn validate_atlas(mesh: &Mesh, image: &texture::Image) -> Result<(), String> {
    if mesh.uvs.is_none() || image.width.checked_mul(image.height).and_then(|n| n.checked_mul(3))
        .filter(|&n| n > 0) != Some(image.rgb.len())
    {
        return Err("textured export requires UV coordinates and a valid RGB atlas".into());
    }
    Ok(())
}

type OpenBundleFile<'a> = dyn FnMut(&Path) -> Result<BufWriter<File>, String> + 'a;

fn with_new_bundle(write: impl FnOnce(&mut OpenBundleFile<'_>) -> Result<(), String>) -> Result<(), String> {
    let mut created = Vec::new();
    let result = write(&mut |path| {
        let file = File::create_new(path).map_err(|e| format!("{}: {e}", path.display()))?;
        created.push(path.to_path_buf());
        Ok(BufWriter::new(file))
    });
    if result.is_err() {
        for path in created {
            let _ = fs::remove_file(path);
        }
    }
    result
}

pub struct ExportSurface<'a> {
    pub name: &'a str,
    pub mesh: &'a Mesh,
    pub image: Option<&'a texture::Image>,
}

/// Exports distinct surfaces in one OBJ, with separate material images.
pub fn write_group_obj(path: &Path, surfaces: &[ExportSurface<'_>]) -> Result<crate::MeshReport, String> {
    if crate::ext(path) != "obj" || surfaces.is_empty() {
        return Err("group export requires triangle surfaces and an .obj output file".into());
    }
    for surface in surfaces {
        surface.mesh.validate().map_err(crate::err)?;
        if surface.mesh.faces.is_empty() && !surface.mesh.positions.is_empty() {
            return Err("export point-cloud layers individually".into());
        }
        if let Some(image) = surface.image {
            validate_atlas(surface.mesh, image)?;
        }
    }
    let mtl_path = path.with_extension("mtl");
    let mtl_name = bundle_name(&mtl_path)?;
    let stem = path.file_stem().and_then(|name| name.to_str()).ok_or("invalid OBJ filename")?;
    let mut used_names = HashSet::new();
    let mut names = Vec::new();
    let mut texture_paths = Vec::new();
    let mut assignments = Vec::new();
    let mut mesh = Mesh {
        normals: surfaces.iter().any(|s| s.mesh.normals.is_some()).then(Vec::new),
        colors: surfaces.iter().any(|s| s.mesh.colors.is_some()).then(Vec::new),
        uvs: surfaces.iter().any(|s| s.mesh.uvs.is_some()).then(Vec::new),
        ..Mesh::default()
    };
    for (i, surface) in surfaces.iter().enumerate() {
        let clean = surface.name.trim().replace(['\n', '\r', '\t', '#'], "_");
        let mut name = if clean.is_empty() { format!("Surface_{}", i + 1) } else { clean };
        while !used_names.insert(name.clone()) {
            name.push('_');
        }
        names.push(name);
        let atlas = surface.image.map(|_| path.with_file_name(format!("{stem}.texture-{}.ppm", i + 1)));
        texture_paths.push(atlas);
        let first = mesh.faces.len();
        let offset = u32::try_from(mesh.positions.len()).map_err(crate::err)?;
        let count = u32::try_from(surface.mesh.positions.len()).map_err(crate::err)?;
        offset.checked_add(count).ok_or("too many vertices for one OBJ")?;
        append_surface(&mut mesh, surface.mesh, offset);
        assignments.push((first..mesh.faces.len()).collect::<Vec<_>>());
    }
    let mut materials = Vec::new();
    for (i, surface) in surfaces.iter().enumerate() {
        let diffuse = surface.mesh.colors.as_deref().filter(|_| surface.image.is_none())
            .and_then(|colors| colors.first().filter(|color| colors.iter().all(|c| c == *color)))
            .copied().unwrap_or([255; 3]);
        let texture = texture_paths[i].as_deref().map(bundle_name).transpose()?;
        materials.push(obj::ObjMaterial { name: &names[i], diffuse, texture, faces: &assignments[i] });
    }
    with_new_bundle(|write_file| {
        for (surface, path) in surfaces.iter().zip(&texture_paths) {
            if let (Some(image), Some(path)) = (surface.image, path) {
                let mut file = write_file(path)?;
                texture::write_ppm(image, &mut file).map_err(crate::err)?;
                file.flush().map_err(crate::err)?;
            }
        }
        let mut mtl = write_file(&mtl_path)?;
        obj::write_mtl_multi(&materials, &mut mtl).map_err(crate::err)?;
        mtl.flush().map_err(crate::err)?;
        let mut file = write_file(path)?;
        obj::write_multi(&mesh, &materials, Some(mtl_name), &crate::timestamp(), &mut file).map_err(crate::err)?;
        file.flush().map_err(crate::err)
    })?;
    Ok(crate::MeshReport { vertices: mesh.vertex_count(), faces: mesh.faces.len() })
}

fn append_surface(mesh: &mut Mesh, source: &Mesh, offset: u32) {
    fn append<T: Copy>(dest: &mut Option<Vec<T>>, source: &Option<Vec<T>>, count: usize, fallback: T) {
        if let Some(dest) = dest {
            if let Some(source) = source {
                dest.extend_from_slice(source);
            } else {
                dest.resize(dest.len() + count, fallback);
            }
        }
    }
    let count = source.positions.len();
    mesh.positions.extend_from_slice(&source.positions);
    append(&mut mesh.normals, &source.normals, count, [0.0; 3]);
    append(&mut mesh.colors, &source.colors, count, [255; 3]);
    append(&mut mesh.uvs, &source.uvs, count, [0.0; 2]);
    mesh.faces.extend(source.faces.iter().map(|face| face.map(|v| v + offset)));
}

fn bundle_name(path: &Path) -> Result<&str, String> {
    path.file_name().and_then(|s| s.to_str())
        .filter(|name| !name.starts_with('-') && !name.contains(['\n', '\r', '#', '\t']))
        .ok_or_else(|| "invalid material or atlas filename".into())
}

/// Loads the diffuse image of an OBJ with a single referenced material.
/// A model without a diffuse image keeps its geometry-only display.
pub fn load_single_atlas(path: &Path) -> Result<Option<texture::Image>, String> {
    if crate::ext(path) != "obj" {
        return Ok(None);
    }
    let mut asset = load_obj_surfaces(path)?;
    if let Some(error) = asset.warnings.into_iter().next() {
        return Err(error);
    }
    if asset.surfaces.len() > 1 {
        return Err("the OBJ uses multiple surfaces".into());
    }
    Ok(asset.surfaces.pop().and_then(|surface| surface.image))
}

pub struct ObjSurface {
    pub name: String,
    pub mesh: Mesh,
    pub image: Option<texture::Image>,
}

pub struct ObjSurfaces {
    pub surfaces: Vec<ObjSurface>,
    pub warnings: Vec<String>,
}

/// Imports each used material as an editable surface with its own image.
pub fn load_obj_surfaces(path: &Path) -> Result<ObjSurfaces, String> {
    let input = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let obj::Document { mesh, libraries, materials, face_materials } =
        obj::read_document(BufReader::new(input)).map_err(crate::err)?;
    if materials.is_empty() || mesh.faces.is_empty() {
        return Ok(ObjSurfaces {
            surfaces: vec![ObjSurface { name: String::new(), mesh, image: None }],
            warnings: Vec::new(),
        });
    }
    let mut used = vec![Vec::new(); materials.len() + 1];
    for (face, slot) in face_materials.into_iter().enumerate() {
        used[slot.unwrap_or(materials.len())].push(face);
    }
    let split = used.iter().filter(|faces| !faces.is_empty()).count() > 1;
    let mut definitions = HashMap::new();
    let mut warnings = Vec::new();
    for library in libraries {
        let paths = match sidecar(path, &library) {
            Ok(single) if single.is_file() => vec![Ok(single)],
            _ => library.split_whitespace().map(|name| sidecar(path, name)).collect(),
        };
        for resolved in paths {
            let result = resolved.and_then(|library| {
                let file = File::open(&library).map_err(|e| format!("{}: {e}", library.display()))?;
                let materials = obj::read_mtl(BufReader::new(file)).map_err(|e| format!("{}: {e}", library.display()))?;
                Ok((library, materials))
            });
            match result {
                Ok((library, materials)) => {
                    for material in materials {
                        definitions.insert(material.name.clone(), (library.clone(), material));
                    }
                }
                Err(error) => warnings.push(error),
            }
        }
    }
    let mut surfaces = Vec::new();
    let mut whole = Some(mesh);
    for (slot, faces) in used.iter().enumerate().filter(|(_, faces)| !faces.is_empty()) {
        let mut mesh = if split {
            volpe_mesh::connectivity::submesh(whole.as_ref().unwrap(), faces)
        } else {
            whole.take().unwrap()
        };
        let name = materials.get(slot).map_or("Unassigned", String::as_str);
        let mut image = None;
        if let Some((library, material)) = definitions.get(name) {
            if let Some(map) = &material.image {
                if mesh.uvs.is_some() {
                    match sidecar(library, map).and_then(|path| read_atlas(&path, material.diffuse)) {
                        Ok(pixels) => image = Some(pixels),
                        Err(error) => warnings.push(error),
                    }
                } else {
                    warnings.push(format!("material {name} has a texture but no UV coordinates"));
                }
            }
            if image.is_none() && mesh.colors.is_none() {
                mesh.colors = Some(vec![material.diffuse; mesh.positions.len()]);
            }
        }
        surfaces.push(ObjSurface { name: name.into(), mesh, image });
    }
    Ok(ObjSurfaces { surfaces, warnings })
}

fn read_atlas(path: &Path, diffuse: [u8; 3]) -> Result<texture::Image, String> {
    let pixels = volpe_io::texture::load(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let size = pixels.width.checked_mul(pixels.height).filter(|&n| n > 0).ok_or("invalid texture dimensions")?;
    if size.checked_mul(pixels.channels) != Some(pixels.samples.len()) || pixels.maxval == 0 {
        return Err("invalid texture samples".into());
    }
    let max = u32::from(pixels.maxval);
    let mut rgb = Vec::with_capacity(size.checked_mul(3).ok_or("texture is too large")?);
    for values in pixels.samples.chunks_exact(pixels.channels) {
        // The viewport uses opaque diffuse surfaces and samples RGB only.
        for (i, &channel) in diffuse.iter().enumerate() {
            let value = u32::from(values[if pixels.channels == 1 { 0 } else { i }]).min(max);
            rgb.push(((value * u32::from(channel) + max / 2) / max) as u8);
        }
    }
    Ok(texture::Image { width: pixels.width, height: pixels.height, rgb })
}

fn sidecar(model: &Path, name: &str) -> Result<PathBuf, String> {
    let name = Path::new(name);
    if name.as_os_str().is_empty() || name.components().any(|c| !matches!(c, Component::Normal(_) | Component::CurDir)) {
        return Err("expected a material or atlas path relative to the model folder".into());
    }
    Ok(model.with_file_name("").join(name))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exported_material_reopens_its_actual_atlas() {
        let output = std::env::temp_dir().join(format!("volpe-atlas-{}", std::process::id()));
        let args = Args {
            calibration: PathBuf::new(),
            output: output.clone(),
            voxel: 1.0,
            range: volpe_oneshot::fox::DEFAULT_RANGE,
            color: true,
            options: Default::default(),
        };
        let mesh = Mesh {
            positions: vec![[0.0, 0.0, 20.0], [1.0, 0.0, 20.0], [0.0, 1.0, 20.0]],
            faces: vec![[0, 1, 2]],
            uvs: Some(vec![[0.0, 1.0], [1.0, 1.0], [0.0, 0.0]]),
            ..Mesh::default()
        };
        let image = texture::Image { width: 1, height: 2, rgb: vec![248, 4, 17, 7, 152, 49] };
        export(&args.output, &mesh, &image).unwrap();
        let loaded = load_single_atlas(&output.join("model.obj")).unwrap().unwrap();
        assert_eq!(loaded, image);
        assert!(export(&args.output, &mesh, &image).is_err());
        fs::remove_dir_all(output).unwrap();
    }

    #[test]
    fn multi_material_obj_roundtrips_faces_and_independent_maps() {
        let output = std::env::temp_dir().join(format!("volpe-materials-{}", std::process::id()));
        fs::create_dir(&output).unwrap();
        let input = output.join("input.obj");
        fs::write(&input, concat!(
            "mtllib first.mtl second.mtl\n",
            "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 0 0 1\n",
            "vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\n",
            "f 1/1 2/2 5/3\n",
            "usemtl warm\nf 1/1 2/2 3/3 4/4 # a quad\n",
            "usemtl cool\nf 1/1 4/4 5/3\n",
            "usemtl paint\nf 2/2 3/3 5/3\n",
        )).unwrap();
        fs::write(output.join("first.mtl"), "newmtl warm\nKd 1 0.5 0\nmap_Kd heat.png\n").unwrap();
        fs::write(output.join("second.mtl"), "newmtl cool\nmap_Kd cool gray.pgm\nnewmtl paint\nKd 0 0.5 1\n").unwrap();
        volpe_io::texture::save_png(output.join("heat.png"), &volpe_io::image::Image {
            width: 1, height: 1, channels: 3, maxval: 255, samples: vec![181, 100, 243],
        }).unwrap();
        volpe_io::texture::save(output.join("cool gray.pgm"), &volpe_io::image::Image {
            width: 1, height: 1, channels: 1, maxval: 65535, samples: vec![32768],
        }).unwrap();

        let asset = load_obj_surfaces(&input).unwrap();
        assert!(asset.warnings.is_empty(), "{:?}", asset.warnings);
        assert_eq!(asset.surfaces.iter().map(|s| s.mesh.faces.len()).collect::<Vec<_>>(), [2, 1, 1, 1]);
        assert_eq!(asset.surfaces[0].image.as_ref().unwrap().rgb, [181, 50, 0]);
        assert_eq!(asset.surfaces[1].image.as_ref().unwrap().rgb, [128; 3]);
        assert_eq!(asset.surfaces[2].mesh.colors.as_ref().unwrap()[0], [0, 128, 255]);
        assert_eq!(asset.surfaces[3].name, "Unassigned");
        let combined = output.join("combined.obj");
        let surfaces: Vec<_> = asset.surfaces.iter().map(|s| ExportSurface {
            name: &s.name, mesh: &s.mesh, image: s.image.as_ref(),
        }).collect();
        let occupied = output.join("combined.texture-2.ppm");
        fs::write(&occupied, b"preserve").unwrap();
        assert!(write_group_obj(&combined, &surfaces).is_err());
        assert_eq!(fs::read(&occupied).unwrap(), b"preserve");
        assert!(!output.join("combined.texture-1.ppm").exists());
        fs::remove_file(occupied).unwrap();
        assert_eq!(write_group_obj(&combined, &surfaces).unwrap().faces, 5);
        let reopened = load_obj_surfaces(&combined).unwrap();
        assert!(reopened.warnings.is_empty());
        for (original, rebuilt) in asset.surfaces.iter().zip(reopened.surfaces) {
            assert_eq!(original.name, rebuilt.name);
            assert_eq!(original.mesh.faces, rebuilt.mesh.faces);
            assert_eq!(original.mesh.positions, rebuilt.mesh.positions);
            assert_eq!(original.image, rebuilt.image);
        }
        fs::remove_dir_all(output).unwrap();
    }
}

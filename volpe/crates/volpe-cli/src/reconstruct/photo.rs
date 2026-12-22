//! Texture from ordinary photos placed around the model by matching points.

use std::path::{Path, PathBuf};

use volpe_geom::linalg::V3;
use volpe_io::Mesh;
use volpe_mesh::{texture::{self, Image}, uv, views::Camera};
use volpe_recon::photo::{self, PhotoPose};

use super::texture::{export, TextureReport};

/// Longest photo side kept in memory; larger photos are halved.
const MAX_SIDE: usize = 3000;

/// Loads a JPEG, PNG or Netpbm photo as RGB, reduced to a workable size.
pub fn load(path: &Path) -> Result<Image, String> {
    let fail = |e: &dyn std::fmt::Display| format!("{}: {e}", path.display());
    let data = std::fs::read(path).map_err(|e| fail(&e))?;
    let (mut width, mut height, mut rgb) = if data.starts_with(&[0xff, 0xd8]) {
        volpe_device::decode_photo(&data).map_err(|e| fail(&e))?
    } else {
        let image = volpe_io::texture::read_auto(&data).map_err(|e| fail(&e))?;
        let top = u32::from(image.maxval.max(1));
        let level = |v: u16| (u32::from(v) * 255 / top) as u8;
        let rgb = image.samples.chunks_exact(image.channels).flat_map(|p| match p {
            [g] | [g, _] => [level(*g); 3],
            p => [level(p[0]), level(p[1]), level(p[2])],
        }).collect();
        (image.width, image.height, rgb)
    };
    while width.max(height) > MAX_SIDE {
        let (w, h) = (width / 2, height / 2);
        let mut small = Vec::with_capacity(w * h * 3);
        for y in 0..h {
            for x in 0..w {
                for c in 0..3 {
                    let at = |dx: usize, dy: usize| u16::from(rgb[((2 * y + dy) * width + 2 * x + dx) * 3 + c]);
                    small.push(((at(0, 0) + at(1, 0) + at(0, 1) + at(1, 1) + 2) / 4) as u8);
                }
            }
        }
        (width, height, rgb) = (w, h, small);
    }
    if width < 16 || height < 16 {
        return Err(fail(&"the photo is too small"));
    }
    Ok(Image { width, height, rgb })
}

/// Places a photo from points marked on the model and in the picture.
pub fn place(image: &Image, points: &[[f32; 3]], pixels: &[[f64; 2]]) -> Result<PhotoPose, String> {
    if points.len() < photo::MIN_POINTS || points.len() != pixels.len() {
        return Err(format!("mark at least {} matching points", photo::MIN_POINTS));
    }
    let model: Vec<V3> = points.iter().map(|p| p.map(f64::from)).collect();
    photo::locate(&model, pixels, [image.width, image.height])
        .filter(|p| p.rmse < 0.03 * image.width.max(image.height) as f64)
        .ok_or_else(|| "the marked points do not agree: check their order and spread them out".into())
}

/// Projects placed photos onto a mesh and writes a textured OBJ folder.
pub fn bake(mesh: &Mesh, photos: &[(PathBuf, PhotoPose)], output: &Path) -> Result<TextureReport, String> {
    mesh.validate().map_err(crate::err)?;
    if mesh.faces.is_empty() {
        return Err("photo texture needs a triangle mesh".into());
    }
    if photos.is_empty() {
        return Err("place at least one photo first".into());
    }
    let mut images = Vec::new();
    let mut cameras = Vec::new();
    for (path, placed) in photos {
        let image = load(path)?;
        cameras.push(Camera {
            fx: placed.focal, fy: placed.focal,
            cx: image.width as f64 * 0.5, cy: image.height as f64 * 0.5,
            width: image.width, height: image.height,
            pose: placed.pose,
        });
        images.push(image);
    }
    let atlas = uv::atlas(mesh, 0.02);
    let (image, observed_texels) = texture::texture_views_with_coverage(mesh, &atlas, &cameras, &images, 2048, 2048, 0.1, 5);
    if observed_texels == 0 {
        return Err("no photo sees the model from its position".into());
    }
    let mut textured = uv::apply(mesh, &atlas);
    for uv in textured.uvs.iter_mut().flatten() {
        uv[1] = 1.0 - uv[1];
    }
    textured.colors = None;
    export(output, &textured, &image)?;
    Ok(TextureReport { views: cameras.len(), faces: mesh.faces.len(), observed_texels })
}

#[cfg(test)]
mod tests {
    use super::*;
    use volpe_geom::{linalg, pose::Pose};

    #[test]
    fn a_marked_photo_paints_the_side_it_shows() {
        // Cube whose photo is red on the left half and blue on the right.
        let positions = (0..8).map(|i| [(i & 1) as f32 * 40.0, (i >> 1 & 1) as f32 * 40.0, (i >> 2 & 1) as f32 * 40.0]).collect();
        let quads = [[0u32, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        let faces = quads.iter().flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]).collect();
        let mesh = Mesh { positions, faces, ..Mesh::default() };
        let dir = std::env::temp_dir().join(format!("volpe-photo-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let (w, h) = (320usize, 240usize);
        let mut ppm = format!("P6\n{w} {h}\n255\n").into_bytes();
        for i in 0..w * h {
            ppm.extend(if i % w < w / 2 { [250, 10, 10] } else { [10, 10, 250] });
        }
        let path = dir.join("photo.ppm");
        std::fs::write(&path, ppm).unwrap();

        let mut pose = Pose::from_rodrigues_trans([2.2, 0.3, 0.1], [0.0; 3]);
        pose.trans = linalg::sub([0.0, 0.0, 200.0], pose.apply([20.0; 3]));
        let points: Vec<[f32; 3]> = mesh.positions.clone();
        let pixels: Vec<[f64; 2]> = points.iter().map(|p| {
            let c = pose.apply(p.map(f64::from));
            [300.0 * c[0] / c[2] + 160.0, 300.0 * c[1] / c[2] + 120.0]
        }).collect();
        let placed = place(&load(&path).unwrap(), &points, &pixels).unwrap();
        assert!((placed.focal - 300.0).abs() < 5.0, "{placed:?}");
        assert!(place(&load(&path).unwrap(), &points[..4], &pixels[..4]).is_err());
        let report = bake(&mesh, &[(path, placed)], &dir.join("out")).unwrap();
        assert!(report.observed_texels > 1000);
        assert!(dir.join("out/model.obj").is_file());
        std::fs::remove_dir_all(dir).unwrap();
    }
}

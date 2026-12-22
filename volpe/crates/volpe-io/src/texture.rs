//! Texture load/save and mipmapped texture data. Loads PNG, JPEG and netpbm
//! rasters by content, saves by file extension, and builds the half-size
//! mipmap chain a GPU texture would upload. Hand-rolled on the sibling codecs;
//! no external dependencies.

use crate::image::{self, Image};
use crate::{jpeg, png, IoError};
use std::io::Cursor;
use std::path::Path;

const PNG_SIG: [u8; 8] = [137, 80, 78, 71, 13, 10, 26, 10];

/// Decodes a raster by sniffing its magic bytes: PNG signature, JPEG SOI, or a
/// netpbm `P5`/`P6`/`P7` header. Returns an error for unrecognized data.
pub fn read_auto(data: &[u8]) -> Result<Image, IoError> {
    if data.len() >= 8 && data[..8] == PNG_SIG {
        png::read(Cursor::new(data))
    } else if data.len() >= 2 && data[0] == 0xff && data[1] == 0xd8 {
        jpeg::read(Cursor::new(data))
    } else if data.first() == Some(&b'P') {
        image::read(Cursor::new(data))
    } else {
        Err(IoError::Format("texture: unrecognized image format".into()))
    }
}

/// Reads a texture file, decoding by content rather than extension.
pub fn load<P: AsRef<Path>>(path: P) -> Result<Image, IoError> {
    let data = std::fs::read(path)?;
    read_auto(&data)
}

/// Saves an image as PNG (lossless).
pub fn save_png<P: AsRef<Path>>(path: P, img: &Image) -> Result<(), IoError> {
    let file = std::fs::File::create(path)?;
    png::write(img, std::io::BufWriter::new(file))
}

/// Saves an image as baseline JPEG at the given quality (1..100).
pub fn save_jpg<P: AsRef<Path>>(path: P, img: &Image, quality: u32) -> Result<(), IoError> {
    let file = std::fs::File::create(path)?;
    jpeg::write(img, quality, std::io::BufWriter::new(file))
}

/// Saves an image choosing the codec from the file extension: `png`, `jpg` /
/// `jpeg` (quality 90), or netpbm `pgm` / `ppm` / `pam` / `pnm`. Unknown
/// extensions are an error.
pub fn save<P: AsRef<Path>>(path: P, img: &Image) -> Result<(), IoError> {
    let path = path.as_ref();
    let ext = path.extension().and_then(|e| e.to_str()).map(|e| e.to_ascii_lowercase());
    match ext.as_deref() {
        Some("png") => save_png(path, img),
        Some("jpg") | Some("jpeg") => save_jpg(path, img, 90),
        Some("pgm") | Some("ppm") | Some("pam") | Some("pnm") => {
            let file = std::fs::File::create(path)?;
            image::write(img, std::io::BufWriter::new(file))
        }
        _ => Err(IoError::Format("texture: unsupported save extension".into())),
    }
}

/// A texture ready for GPU upload: the base image plus its mipmap levels.
/// `levels[0]` is the full-resolution image; each later level is half the size
/// of the previous, down to 1x1 when mipmaps are enabled.
#[derive(Debug, Clone, PartialEq)]
pub struct Texture {
    /// Base image followed by descending mipmap levels.
    pub levels: Vec<Image>,
}

impl Texture {
    /// Builds a texture from an image, generating the mipmap chain when
    /// `create_mipmaps` is set, otherwise keeping only the base level.
    pub fn from_image(img: &Image, create_mipmaps: bool) -> Texture {
        let levels = if create_mipmaps { image::mipmaps(img) } else { vec![img.clone()] };
        Texture { levels }
    }

    /// The full-resolution base image.
    pub fn base(&self) -> &Image {
        &self.levels[0]
    }

    /// Number of mipmap levels (at least one).
    pub fn level_count(&self) -> usize {
        self.levels.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_rgb(w: usize, h: usize) -> Image {
        let mut img = Image::new(w, h, 3, 255);
        for (i, s) in img.samples.iter_mut().enumerate() {
            *s = ((i * 29 + 7) % 256) as u16;
        }
        img
    }

    #[test]
    fn read_auto_sniffs_png() {
        let img = sample_rgb(8, 8);
        let mut bytes = Vec::new();
        png::write(&img, &mut bytes).unwrap();
        assert_eq!(read_auto(&bytes).unwrap(), img);
    }

    #[test]
    fn read_auto_sniffs_jpeg() {
        let img = Image::new(16, 16, 1, 255);
        let mut bytes = Vec::new();
        jpeg::write(&img, 95, &mut bytes).unwrap();
        let out = read_auto(&bytes).unwrap();
        assert_eq!((out.width, out.height, out.channels), (16, 16, 1));
    }

    #[test]
    fn read_auto_sniffs_netpbm() {
        let img = sample_rgb(4, 4);
        let mut bytes = Vec::new();
        image::write(&img, &mut bytes).unwrap();
        assert_eq!(read_auto(&bytes).unwrap(), img);
    }

    #[test]
    fn read_auto_rejects_unknown() {
        assert!(read_auto(&[0, 1, 2, 3]).is_err());
        assert!(read_auto(&[]).is_err());
    }

    #[test]
    fn texture_mipmap_toggle() {
        let img = sample_rgb(8, 8);
        let with = Texture::from_image(&img, true);
        assert_eq!(with.base(), &img);
        assert!(with.level_count() > 1);
        assert_eq!(with.levels.last().unwrap().width, 1);
        let without = Texture::from_image(&img, false);
        assert_eq!(without.level_count(), 1);
    }

    #[test]
    fn file_save_load_round_trip() {
        let dir = std::env::temp_dir();
        let img = sample_rgb(8, 8);
        let png_path = dir.join("volpe_tex_test.png");
        save(&png_path, &img).unwrap();
        assert_eq!(load(&png_path).unwrap(), img);
        let jpg_path = dir.join("volpe_tex_test.jpg");
        save(&jpg_path, &img).unwrap();
        let got = load(&jpg_path).unwrap();
        assert_eq!((got.width, got.height, got.channels), (8, 8, 3));
        let bad = dir.join("volpe_tex_test.xyz");
        assert!(save(&bad, &img).is_err());
        let _ = std::fs::remove_file(&png_path);
        let _ = std::fs::remove_file(&jpg_path);
    }
}

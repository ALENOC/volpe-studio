//! Raster image IO for Volpe Studio: grayscale (u8/u16), RGB and RGBA.
//!
//! Hand-rolled netpbm codecs: binary PGM (P5) for grayscale, binary PPM (P6)
//! for RGB and PAM (P7) for RGBA. Samples are stored interleaved, row major,
//! as `u16`; `maxval` selects 8-bit (255) or 16-bit (65535) precision. 16-bit
//! samples are written most-significant byte first, per the netpbm convention.
//! No external dependencies.

use std::io::{BufRead, Write};

use crate::IoError;

/// A raster image with 1 (gray), 3 (RGB) or 4 (RGBA) channels.
#[derive(Debug, Clone, PartialEq)]
pub struct Image {
    /// Width in pixels.
    pub width: usize,
    /// Height in pixels.
    pub height: usize,
    /// Channels per pixel: 1, 3 or 4.
    pub channels: usize,
    /// Maximum sample value: 255 for 8-bit, 65535 for 16-bit.
    pub maxval: u16,
    /// Interleaved samples, row major, length `width * height * channels`.
    pub samples: Vec<u16>,
}

impl Image {
    /// A new image filled with zero samples.
    /// Panics if `width * height * channels` overflows `usize`.
    pub fn new(width: usize, height: usize, channels: usize, maxval: u16) -> Image {
        let n = width
            .checked_mul(height)
            .and_then(|p| p.checked_mul(channels))
            .expect("image dimensions overflow");
        Image { width, height, channels, maxval, samples: vec![0; n] }
    }

    /// Checks dimensions, channel count and sample buffer length.
    pub fn validate(&self) -> Result<(), IoError> {
        if !matches!(self.channels, 1 | 3 | 4) {
            return Err(IoError::Format("channels must be 1, 3 or 4".into()));
        }
        if self.maxval == 0 {
            return Err(IoError::Format("maxval must be positive".into()));
        }
        let expected = sample_count(self.width, self.height, self.channels)?;
        if self.samples.len() != expected {
            return Err(IoError::Format("sample count differs from dimensions".into()));
        }
        Ok(())
    }

    fn bytes_per_sample(&self) -> usize {
        if self.maxval < 256 {
            1
        } else {
            2
        }
    }
}

/// Crops the sub-rectangle with top-left corner `(x, y)` and size `w x h`,
/// copying its samples into a new image. Errors when the rectangle is empty or
/// extends past the image bounds.
pub fn crop(img: &Image, x: usize, y: usize, w: usize, h: usize) -> Result<Image, IoError> {
    img.validate()?;
    if w == 0 || h == 0 {
        return Err(IoError::Format("crop size must be positive".into()));
    }
    let outside = |a: usize, b: usize, limit: usize| a.checked_add(b).map_or(true, |e| e > limit);
    if outside(x, w, img.width) || outside(y, h, img.height) {
        return Err(IoError::Format("crop rectangle outside image".into()));
    }
    let c = img.channels;
    let mut samples = Vec::with_capacity(w * h * c);
    for row in y..y + h {
        let start = (row * img.width + x) * c;
        samples.extend_from_slice(&img.samples[start..start + w * c]);
    }
    Ok(Image { width: w, height: h, channels: c, maxval: img.maxval, samples })
}

/// Writes an image as binary PGM (gray), PPM (RGB) or PAM (RGBA).
pub fn write<W: Write>(img: &Image, mut w: W) -> Result<(), IoError> {
    img.validate()?;
    let bps = img.bytes_per_sample();
    match img.channels {
        1 | 3 => {
            let magic = if img.channels == 1 { "P5" } else { "P6" };
            write!(w, "{magic}\n{} {}\n{}\n", img.width, img.height, img.maxval)?;
        }
        4 => {
            write!(
                w,
                "P7\nWIDTH {}\nHEIGHT {}\nDEPTH 4\nMAXVAL {}\nTUPLTYPE RGB_ALPHA\nENDHDR\n",
                img.width, img.height, img.maxval
            )?;
        }
        _ => return Err(IoError::Format("channels must be 1, 3 or 4".into())),
    }
    if bps == 1 {
        let bytes: Vec<u8> = img.samples.iter().map(|&s| s as u8).collect();
        w.write_all(&bytes)?;
    } else {
        let mut bytes = Vec::with_capacity(img.samples.len() * 2);
        for &s in &img.samples {
            bytes.push((s >> 8) as u8);
            bytes.push((s & 0xff) as u8);
        }
        w.write_all(&bytes)?;
    }
    Ok(())
}

/// Reads a binary PGM (P5), PPM (P6) or PAM (P7) image.
pub fn read<R: BufRead>(mut r: R) -> Result<Image, IoError> {
    let mut buf = Vec::new();
    r.read_to_end(&mut buf)?;
    let mut p = 0usize;
    let magic = token(&buf, &mut p)?;
    match magic.as_str() {
        "P5" | "P6" => read_pnm(&buf, &mut p, if magic == "P5" { 1 } else { 3 }),
        "P7" => read_pam(&buf, &mut p),
        _ => Err(IoError::Format(format!("unsupported image magic {magic}"))),
    }
}

/// Skips whitespace and `#` comments, then reads one header token.
fn token(buf: &[u8], p: &mut usize) -> Result<String, IoError> {
    loop {
        while *p < buf.len() && buf[*p].is_ascii_whitespace() {
            *p += 1;
        }
        if *p < buf.len() && buf[*p] == b'#' {
            while *p < buf.len() && buf[*p] != b'\n' {
                *p += 1;
            }
            continue;
        }
        break;
    }
    let start = *p;
    while *p < buf.len() && !buf[*p].is_ascii_whitespace() && buf[*p] != b'#' {
        *p += 1;
    }
    if start == *p {
        return Err(IoError::Format("unexpected end of image header".into()));
    }
    Ok(String::from_utf8_lossy(&buf[start..*p]).into_owned())
}

fn num(buf: &[u8], p: &mut usize) -> Result<usize, IoError> {
    token(buf, p)?
        .parse::<usize>()
        .map_err(|_| IoError::Format("invalid numeric header field".into()))
}

fn samples(buf: &[u8], p: usize, count: usize, bps: usize) -> Result<Vec<u16>, IoError> {
    let end = count.checked_mul(bps).and_then(|len| p.checked_add(len));
    let raster = end.and_then(|end| buf.get(p..end))
        .ok_or_else(|| IoError::Format("truncated image raster".into()))?;
    let mut out = Vec::with_capacity(count);
    if bps == 1 {
        out.extend(raster.iter().copied().map(u16::from));
    } else {
        out.extend(raster.chunks_exact(2).map(|p| u16::from_be_bytes([p[0], p[1]])));
    }
    Ok(out)
}

fn sample_count(width: usize, height: usize, channels: usize) -> Result<usize, IoError> {
    width.checked_mul(height).and_then(|pixels| pixels.checked_mul(channels))
        .ok_or_else(|| IoError::Format("image dimensions exceed addressable size".into()))
}

fn read_pnm(buf: &[u8], p: &mut usize, channels: usize) -> Result<Image, IoError> {
    let width = num(buf, p)?;
    let height = num(buf, p)?;
    let maxval = num(buf, p)?;
    if maxval == 0 || maxval > 65535 {
        return Err(IoError::Format("maxval out of range".into()));
    }
    // One whitespace separator (or a CRLF pair) separates the header from the raster.
    if *p >= buf.len() || !buf[*p].is_ascii_whitespace() {
        return Err(IoError::Format("missing raster separator".into()));
    }
    if buf[*p] == b'\r' && buf.get(*p + 1) == Some(&b'\n') {
        *p += 2;
    } else {
        *p += 1;
    }
    let bps = if maxval < 256 { 1 } else { 2 };
    let samples = samples(buf, *p, sample_count(width, height, channels)?, bps)?;
    Ok(Image { width, height, channels, maxval: maxval as u16, samples })
}

fn read_pam(buf: &[u8], p: &mut usize) -> Result<Image, IoError> {
    let (mut width, mut height, mut depth, mut maxval) = (0usize, 0usize, 0usize, 0usize);
    loop {
        if *p >= buf.len() {
            return Err(IoError::Format("unterminated PAM header".into()));
        }
        let end = buf[*p..].iter().position(|&b| b == b'\n').map(|i| *p + i).unwrap_or(buf.len());
        let line = String::from_utf8_lossy(&buf[*p..end]).trim().to_string();
        *p = (end + 1).min(buf.len());
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let mut it = line.split_whitespace();
        let key = it.next().unwrap_or("");
        let val = it.next().unwrap_or("");
        let parse = |v: &str| v.parse::<usize>().map_err(|_| IoError::Format("invalid PAM field".into()));
        match key {
            "WIDTH" => width = parse(val)?,
            "HEIGHT" => height = parse(val)?,
            "DEPTH" => depth = parse(val)?,
            "MAXVAL" => maxval = parse(val)?,
            "TUPLTYPE" => {}
            "ENDHDR" => break,
            _ => return Err(IoError::Format(format!("unknown PAM key {key}"))),
        }
    }
    if !matches!(depth, 1 | 3 | 4) || maxval == 0 || maxval > 65535 {
        return Err(IoError::Format("unsupported PAM depth or maxval".into()));
    }
    let bps = if maxval < 256 { 1 } else { 2 };
    let samples = samples(buf, *p, sample_count(width, height, depth)?, bps)?;
    Ok(Image { width, height, channels: depth, maxval: maxval as u16, samples })
}

/// Box-filters an image to half size (rounded up). Each output sample averages
/// the 2x2 source block it covers, or the smaller block at an odd right/bottom
/// edge. Channels and bit depth are preserved.
pub fn downsample_half(img: &Image) -> Image {
    let w = (img.width + 1) / 2;
    let h = (img.height + 1) / 2;
    let c = img.channels;
    let mut samples = Vec::with_capacity(w * h * c);
    for oy in 0..h {
        let y0 = oy * 2;
        let y1 = (y0 + 2).min(img.height);
        for ox in 0..w {
            let x0 = ox * 2;
            let x1 = (x0 + 2).min(img.width);
            let n = ((y1 - y0) * (x1 - x0)) as u32;
            for ch in 0..c {
                let mut sum = 0u32;
                for y in y0..y1 {
                    for x in x0..x1 {
                        sum += u32::from(img.samples[(y * img.width + x) * c + ch]);
                    }
                }
                samples.push((sum / n) as u16);
            }
        }
    }
    Image { width: w, height: h, channels: c, maxval: img.maxval, samples }
}

/// Builds a full mipmap chain: the original image followed by successive
/// half-size levels down to 1x1. A 1x1 input yields a single level.
pub fn mipmaps(img: &Image) -> Vec<Image> {
    let mut levels = vec![img.clone()];
    while levels.last().unwrap().width > 1 || levels.last().unwrap().height > 1 {
        let next = downsample_half(levels.last().unwrap());
        levels.push(next);
    }
    levels
}

#[cfg(test)]
mod tests {
    use super::*;

    fn round_trip(img: &Image) -> Image {
        let mut bytes = Vec::new();
        write(img, &mut bytes).unwrap();
        read(&bytes[..]).unwrap()
    }

    #[test]
    fn gray8_round_trip() {
        let mut img = Image::new(4, 3, 1, 255);
        for (i, s) in img.samples.iter_mut().enumerate() {
            *s = (i * 20) as u16;
        }
        assert_eq!(round_trip(&img), img);
    }

    #[test]
    fn gray16_round_trip() {
        let mut img = Image::new(3, 2, 1, 65535);
        for (i, s) in img.samples.iter_mut().enumerate() {
            *s = (i as u16) * 10000 + 3;
        }
        let got = round_trip(&img);
        assert_eq!(got, img);
        assert_eq!(got.maxval, 65535);
    }

    #[test]
    fn rgb8_round_trip() {
        let mut img = Image::new(2, 2, 3, 255);
        for (i, s) in img.samples.iter_mut().enumerate() {
            *s = (i * 15) as u16 % 256;
        }
        assert_eq!(round_trip(&img), img);
    }

    #[test]
    fn rgba8_round_trip() {
        let mut img = Image::new(3, 2, 4, 255);
        for (i, s) in img.samples.iter_mut().enumerate() {
            *s = (i * 9) as u16 % 256;
        }
        let mut bytes = Vec::new();
        write(&img, &mut bytes).unwrap();
        assert!(bytes.starts_with(b"P7\n"));
        assert_eq!(read(&bytes[..]).unwrap(), img);
    }

    #[test]
    fn rgba16_round_trip() {
        let mut img = Image::new(2, 1, 4, 65535);
        img.samples = vec![1, 258, 65535, 40000, 0, 12345, 300, 999];
        assert_eq!(round_trip(&img), img);
    }

    #[test]
    fn comments_in_header_are_skipped() {
        let img = Image::new(2, 2, 1, 255);
        let mut bytes = Vec::new();
        write(&img, &mut bytes).unwrap();
        // splice a comment line after the magic
        let mut with_comment = b"P5\n# a comment\n".to_vec();
        with_comment.extend_from_slice(&bytes[3..]);
        assert_eq!(read(&with_comment[..]).unwrap(), img);
    }

    #[test]
    fn rejects_bad_magic_and_truncation() {
        assert!(read(&b"P9\n1 1\n255\n\x00"[..]).is_err());
        let img = Image::new(4, 4, 1, 255);
        let mut bytes = Vec::new();
        write(&img, &mut bytes).unwrap();
        bytes.truncate(bytes.len() - 3);
        assert!(read(&bytes[..]).is_err());
    }

    #[test]
    fn validate_rejects_bad_shape() {
        let mut img = Image::new(2, 2, 2, 255);
        assert!(img.validate().is_err());
        img.channels = 1;
        img.samples.pop();
        assert!(img.validate().is_err());
    }

    #[test]
    fn crop_sub_rectangle_rgb() {
        let mut img = Image::new(4, 3, 3, 255);
        for (i, s) in img.samples.iter_mut().enumerate() {
            *s = (i % 256) as u16;
        }
        let got = crop(&img, 1, 1, 2, 2).unwrap();
        assert_eq!((got.width, got.height, got.channels, got.maxval), (2, 2, 3, 255));
        for y in 0..2 {
            for x in 0..2 {
                let src = ((y + 1) * 4 + (x + 1)) * 3;
                let dst = (y * 2 + x) * 3;
                assert_eq!(got.samples[dst..dst + 3], img.samples[src..src + 3]);
            }
        }
    }

    #[test]
    fn crop_full_image_is_identity() {
        let mut img = Image::new(3, 2, 1, 65535);
        for (i, s) in img.samples.iter_mut().enumerate() {
            *s = (i as u16) * 7000 + 1;
        }
        assert_eq!(crop(&img, 0, 0, 3, 2).unwrap(), img);
    }

    #[test]
    fn crop_rejects_out_of_bounds_and_empty() {
        let img = Image::new(4, 4, 3, 255);
        assert!(crop(&img, 3, 0, 2, 1).is_err());
        assert!(crop(&img, 0, 3, 1, 2).is_err());
        assert!(crop(&img, 0, 0, 0, 1).is_err());
        assert!(crop(&img, 0, 0, 1, 0).is_err());
        assert!(crop(&img, usize::MAX, 0, 2, 1).is_err());
    }

    #[test]
    fn downsample_half_averages_blocks() {
        let mut img = Image::new(4, 4, 1, 255);
        for (i, s) in img.samples.iter_mut().enumerate() {
            *s = (i * 10) as u16;
        }
        let half = downsample_half(&img);
        assert_eq!((half.width, half.height, half.channels), (2, 2, 1));
        // top-left block averages samples 0,1,4,5 = 0,10,40,50 -> 25
        assert_eq!(half.samples[0], 25);
    }

    #[test]
    fn downsample_half_odd_edge() {
        let img = Image::new(3, 1, 1, 255);
        let half = downsample_half(&img);
        assert_eq!((half.width, half.height), (2, 1));
        assert_eq!(half.samples[1], img.samples[2]);
    }

    #[test]
    fn mipmap_chain_reaches_one_by_one() {
        let img = Image::new(8, 4, 3, 255);
        let levels = mipmaps(&img);
        assert_eq!(levels[0], img);
        let last = levels.last().unwrap();
        assert_eq!((last.width, last.height), (1, 1));
        for w in levels.windows(2) {
            assert_eq!(w[1].width, (w[0].width + 1) / 2);
            assert_eq!(w[1].height, (w[0].height + 1) / 2);
        }
        assert_eq!(mipmaps(&Image::new(1, 1, 1, 255)).len(), 1);
    }
}

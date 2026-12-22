//! PNG texture IO for Volpe Studio (RFC 2083), hand-rolled on `zlib`.
//!
//! Reads and writes 8-bit and 16-bit grayscale, RGB and RGBA images (color
//! types 0, 2, 4, 6) with non-interlaced scanlines. Decoding reverses all five
//! scanline filters; encoding writes filter 0 (None). Palette and interlaced
//! images are rejected. No external dependencies.

use std::io::{BufRead, Write};

use crate::image::Image;
use crate::zlib::{crc32, deflate, inflate};
use crate::IoError;

const SIGNATURE: [u8; 8] = [137, 80, 78, 71, 13, 10, 26, 10];

/// Writes an image as a PNG file.
pub fn write<W: Write>(img: &Image, mut w: W) -> Result<(), IoError> {
    img.validate()?;
    let w32 = u32::try_from(img.width).map_err(|_| IoError::Format("png: width exceeds u32".into()))?;
    let h32 = u32::try_from(img.height).map_err(|_| IoError::Format("png: height exceeds u32".into()))?;
    let depth = if img.maxval < 256 { 8u8 } else { 16 };
    let color = match img.channels {
        1 => 0u8,
        3 => 2,
        4 => 6,
        _ => return Err(IoError::Format("png: channels must be 1, 3 or 4".into())),
    };
    w.write_all(&SIGNATURE)?;

    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&w32.to_be_bytes());
    ihdr.extend_from_slice(&h32.to_be_bytes());
    ihdr.push(depth);
    ihdr.push(color);
    ihdr.extend_from_slice(&[0, 0, 0]);
    chunk(&mut w, b"IHDR", &ihdr)?;

    let bpp = img.channels * if depth == 8 { 1 } else { 2 };
    let stride = img.width.checked_mul(bpp).ok_or_else(|| IoError::Format("png: stride overflow".into()))?;
    let raw_len = stride
        .checked_add(1)
        .and_then(|r| r.checked_mul(img.height))
        .ok_or_else(|| IoError::Format("png: raster size overflow".into()))?;
    let mut raw = Vec::with_capacity(raw_len);
    for y in 0..img.height {
        raw.push(0); // filter None
        for x in 0..img.width {
            for c in 0..img.channels {
                let s = img.samples[(y * img.width + x) * img.channels + c];
                if depth == 8 {
                    raw.push(s as u8);
                } else {
                    raw.push((s >> 8) as u8);
                    raw.push((s & 0xff) as u8);
                }
            }
        }
    }
    chunk(&mut w, b"IDAT", &deflate(&raw))?;
    chunk(&mut w, b"IEND", &[])?;
    Ok(())
}

fn chunk<W: Write>(w: &mut W, kind: &[u8; 4], data: &[u8]) -> Result<(), IoError> {
    let len = u32::try_from(data.len()).map_err(|_| IoError::Format("png: chunk exceeds u32".into()))?;
    w.write_all(&len.to_be_bytes())?;
    w.write_all(kind)?;
    w.write_all(data)?;
    let mut crc_input = Vec::with_capacity(4 + data.len());
    crc_input.extend_from_slice(kind);
    crc_input.extend_from_slice(data);
    w.write_all(&crc32(&crc_input).to_be_bytes())?;
    Ok(())
}

/// Reads a PNG file into an image.
pub fn read<R: BufRead>(mut r: R) -> Result<Image, IoError> {
    let mut buf = Vec::new();
    r.read_to_end(&mut buf)?;
    if buf.len() < 8 || buf[..8] != SIGNATURE {
        return Err(IoError::Format("png: bad signature".into()));
    }
    let mut p = 8usize;
    let mut header: Option<(usize, usize, u8, u8)> = None;
    let mut palette: Vec<[u8; 3]> = Vec::new();
    let mut idat: Vec<u8> = Vec::new();
    let mut saw_iend = false;
    while p + 8 <= buf.len() {
        let len = u32::from_be_bytes([buf[p], buf[p + 1], buf[p + 2], buf[p + 3]]) as usize;
        let kind = [buf[p + 4], buf[p + 5], buf[p + 6], buf[p + 7]];
        let start = p + 8;
        let end = start.checked_add(len).ok_or_else(|| IoError::Format("png: chunk length overflow".into()))?;
        if end.checked_add(4).is_none_or(|e| e > buf.len()) {
            return Err(IoError::Format("png: truncated chunk".into()));
        }
        let data = &buf[start..end];
        let stored = u32::from_be_bytes([buf[end], buf[end + 1], buf[end + 2], buf[end + 3]]);
        let mut crc_input = Vec::with_capacity(4 + len);
        crc_input.extend_from_slice(&kind);
        crc_input.extend_from_slice(data);
        if crc32(&crc_input) != stored {
            return Err(IoError::Format("png: chunk crc mismatch".into()));
        }
        match &kind {
            b"IHDR" => {
                if len != 13 {
                    return Err(IoError::Format("png: bad IHDR length".into()));
                }
                let width = u32::from_be_bytes([data[0], data[1], data[2], data[3]]) as usize;
                let height = u32::from_be_bytes([data[4], data[5], data[6], data[7]]) as usize;
                let depth = data[8];
                let color = data[9];
                if data[10] != 0 || data[11] != 0 || data[12] != 0 {
                    return Err(IoError::Format("png: unsupported compression/filter/interlace".into()));
                }
                header = Some((width, height, depth, color));
            }
            b"PLTE" => {
                if len % 3 != 0 || len == 0 || len > 256 * 3 {
                    return Err(IoError::Format("png: invalid PLTE chunk".into()));
                }
                palette = data.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect();
            }
            b"IDAT" => idat.extend_from_slice(data),
            b"IEND" => {
                saw_iend = true;
                break;
            }
            _ => {}
        }
        p = end + 4;
    }
    if !saw_iend {
        return Err(IoError::Format("png: missing IEND".into()));
    }
    let (width, height, depth, color) = header.ok_or_else(|| IoError::Format("png: missing IHDR".into()))?;
    if width == 0 || height == 0 {
        return Err(IoError::Format("png: empty image".into()));
    }
    let channels = match color {
        0 => 1,
        2 => 3,
        3 => {
            if depth != 8 || palette.is_empty() {
                return Err(IoError::Format("png: unsupported palette configuration".into()));
            }
            1
        }
        4 => 2,
        6 => 4,
        _ => return Err(IoError::Format("png: unsupported color type".into())),
    };
    if !matches!(depth, 8 | 16) {
        return Err(IoError::Format("png: unsupported bit depth".into()));
    }
    let src_channels = channels;
    let bps = if depth == 8 { 1 } else { 2 };
    let bpp = src_channels * bps;
    let stride = width.checked_mul(bpp).ok_or_else(|| IoError::Format("png: stride overflow".into()))?;
    let expected_raw = stride
        .checked_add(1)
        .and_then(|r| r.checked_mul(height))
        .ok_or_else(|| IoError::Format("png: raster size overflow".into()))?;
    let raw = inflate(&idat)?;
    if raw.len() != expected_raw {
        return Err(IoError::Format("png: raster size mismatch".into()));
    }
    let pix_len = stride.checked_mul(height).ok_or_else(|| IoError::Format("png: pixel buffer overflow".into()))?;
    let mut pixels = vec![0u8; pix_len];
    for y in 0..height {
        let filter = raw[y * (stride + 1)];
        let row = &raw[y * (stride + 1) + 1..(y + 1) * (stride + 1)];
        let out_start = y * stride;
        for i in 0..stride {
            let a = if i >= bpp { pixels[out_start + i - bpp] as u16 } else { 0 };
            let b = if y > 0 { pixels[out_start - stride + i] as u16 } else { 0 };
            let c = if i >= bpp && y > 0 { pixels[out_start - stride + i - bpp] as u16 } else { 0 };
            let x = row[i] as u16;
            let v = match filter {
                0 => x,
                1 => x + a,
                2 => x + b,
                3 => x + (a + b) / 2,
                4 => x + paeth(a, b, c),
                _ => return Err(IoError::Format("png: invalid scanline filter".into())),
            };
            pixels[out_start + i] = (v & 0xff) as u8;
        }
    }
    let out_channels = match color {
        3 => 3,
        4 => 4,
        _ => channels,
    };
    let maxval = if depth == 8 { 255u16 } else { 65535 };
    let npix = width.checked_mul(height).ok_or_else(|| IoError::Format("png: pixel count overflow".into()))?;
    let nsamples = npix.checked_mul(out_channels).ok_or_else(|| IoError::Format("png: sample count overflow".into()))?;
    let mut samples = Vec::with_capacity(nsamples);
    for px in 0..npix {
        let base = px * bpp;
        let read_sample = |off: usize| -> u16 {
            if bps == 1 {
                pixels[base + off] as u16
            } else {
                ((pixels[base + 2 * off] as u16) << 8) | pixels[base + 2 * off + 1] as u16
            }
        };
        match color {
            0 => samples.push(read_sample(0)),
            2 => {
                samples.push(read_sample(0));
                samples.push(read_sample(1));
                samples.push(read_sample(2));
            }
            3 => {
                let idx = pixels[base] as usize;
                let rgb = *palette.get(idx).ok_or_else(|| IoError::Format("png: palette index out of range".into()))?;
                samples.extend_from_slice(&[rgb[0] as u16, rgb[1] as u16, rgb[2] as u16]);
            }
            4 => {
                let g = read_sample(0);
                let a = read_sample(1);
                samples.extend_from_slice(&[g, g, g, a]);
            }
            _ => {
                for c in 0..4 {
                    samples.push(read_sample(c));
                }
            }
        }
    }
    Ok(Image { width, height, channels: out_channels, maxval, samples })
}

fn paeth(a: u16, b: u16, c: u16) -> u16 {
    let p = a as i32 + b as i32 - c as i32;
    let pa = (p - a as i32).abs();
    let pb = (p - b as i32).abs();
    let pc = (p - c as i32).abs();
    if pa <= pb && pa <= pc {
        a
    } else if pb <= pc {
        b
    } else {
        c
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn round_trip(img: &Image) -> Image {
        let mut bytes = Vec::new();
        write(img, &mut bytes).unwrap();
        assert!(bytes.starts_with(&SIGNATURE));
        read(&bytes[..]).unwrap()
    }

    fn gradient(w: usize, h: usize, c: usize, maxval: u16) -> Image {
        let mut img = Image::new(w, h, c, maxval);
        for (i, s) in img.samples.iter_mut().enumerate() {
            *s = ((i * 37) % (maxval as usize + 1)) as u16;
        }
        img
    }

    #[test]
    fn gray8_round_trip() {
        assert_eq!(round_trip(&gradient(7, 5, 1, 255)), gradient(7, 5, 1, 255));
    }

    #[test]
    fn rgb8_round_trip() {
        let img = gradient(9, 4, 3, 255);
        assert_eq!(round_trip(&img), img);
    }

    #[test]
    fn rgba8_round_trip() {
        let img = gradient(6, 6, 4, 255);
        assert_eq!(round_trip(&img), img);
    }

    #[test]
    fn rgb16_round_trip() {
        let img = gradient(5, 3, 3, 65535);
        let got = round_trip(&img);
        assert_eq!(got, img);
        assert_eq!(got.maxval, 65535);
    }

    #[test]
    fn gray16_round_trip() {
        let img = gradient(4, 4, 1, 65535);
        assert_eq!(round_trip(&img), img);
    }

    #[test]
    fn rejects_bad_signature_and_crc() {
        assert!(read(&b"not a png"[..]).is_err());
        let img = gradient(4, 4, 3, 255);
        let mut bytes = Vec::new();
        write(&img, &mut bytes).unwrap();
        let n = bytes.len();
        bytes[n - 1] ^= 0xff; // corrupt IEND crc
        assert!(read(&bytes[..]).is_err());
    }

    #[test]
    fn rejects_truncation() {
        let img = gradient(8, 8, 3, 255);
        let mut bytes = Vec::new();
        write(&img, &mut bytes).unwrap();
        bytes.truncate(bytes.len() - 10);
        assert!(read(&bytes[..]).is_err());
    }

    #[test]
    fn unfilter_all_filter_types() {
        // Build a tiny RGB8 image whose scanlines use filters 0..4, encode by
        // hand, and check the decoder reverses them.
        let w = 4usize;
        let h = 5usize;
        let bpp = 3usize;
        let stride = w * bpp;
        let mut img = Image::new(w, h, 3, 255);
        for (i, s) in img.samples.iter_mut().enumerate() {
            *s = ((i * 53 + 11) % 256) as u16;
        }
        let mut raw = Vec::new();
        for y in 0..h {
            let filter = y as u8; // 0,1,2,3,4
            raw.push(filter);
            for i in 0..stride {
                let cur = img.samples[y * stride + i] as u16;
                let a = if i >= bpp { img.samples[y * stride + i - bpp] as u16 } else { 0 };
                let b = if y > 0 { img.samples[(y - 1) * stride + i] as u16 } else { 0 };
                let c = if i >= bpp && y > 0 { img.samples[(y - 1) * stride + i - bpp] as u16 } else { 0 };
                let pred = match filter {
                    0 => 0,
                    1 => a,
                    2 => b,
                    3 => (a + b) / 2,
                    _ => paeth(a, b, c),
                };
                raw.push((cur.wrapping_sub(pred) & 0xff) as u8);
            }
        }
        let mut bytes = Vec::new();
        bytes.extend_from_slice(&SIGNATURE);
        let mut ihdr = Vec::new();
        ihdr.extend_from_slice(&(w as u32).to_be_bytes());
        ihdr.extend_from_slice(&(h as u32).to_be_bytes());
        ihdr.extend_from_slice(&[8, 2, 0, 0, 0]);
        chunk(&mut bytes, b"IHDR", &ihdr).unwrap();
        chunk(&mut bytes, b"IDAT", &deflate(&raw)).unwrap();
        chunk(&mut bytes, b"IEND", &[]).unwrap();
        assert_eq!(read(&bytes[..]).unwrap(), img);
    }
}

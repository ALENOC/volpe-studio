//! Reader for binary PGM (P5) and PPM (P6) files, used for capture thumbnails.

use std::path::Path;

/// An 8-bit image with three channels per pixel.
#[derive(Debug, Clone, PartialEq)]
pub struct Pnm {
    pub width: usize,
    pub height: usize,
    pub rgb: Vec<u8>,
}

impl Pnm {
    /// Gray image replicated to three channels.
    pub fn from_gray(width: usize, height: usize, gray: &[u8]) -> Self {
        let rgb = gray.iter().flat_map(|&g| [g, g, g]).collect();
        Pnm { width, height, rgb }
    }

    /// Nearest-neighbor downscale so the width is at most `max_w`.
    pub fn downsample(&self, max_w: usize) -> Pnm {
        let expected = self.width.saturating_mul(self.height).saturating_mul(3);
        if max_w == 0 || self.width == 0 || self.height == 0 || self.rgb.len() < expected || self.width <= max_w {
            return self.clone();
        }
        let w = max_w;
        let h = (self.height.saturating_mul(w) / self.width).max(1);
        let mut rgb = Vec::with_capacity(w * h * 3);
        for y in 0..h {
            let sy = y * self.height / h;
            for x in 0..w {
                let sx = x * self.width / w;
                let i = (sy * self.width + sx) * 3;
                rgb.extend_from_slice(&self.rgb[i..i + 3]);
            }
        }
        Pnm { width: w, height: h, rgb }
    }
}

struct Tokens<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Tokens<'a> {
    fn next(&mut self) -> Option<&'a [u8]> {
        loop {
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
                self.pos += 1;
            }
            if self.pos < self.bytes.len() && self.bytes[self.pos] == b'#' {
                while self.pos < self.bytes.len() && self.bytes[self.pos] != b'\n' {
                    self.pos += 1;
                }
                continue;
            }
            break;
        }
        let start = self.pos;
        while self.pos < self.bytes.len() && !self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
        if start == self.pos {
            return None;
        }
        Some(&self.bytes[start..self.pos])
    }

    fn num(&mut self) -> Result<usize, String> {
        let t = self.next().ok_or("truncated PNM header")?;
        std::str::from_utf8(t)
            .ok()
            .and_then(|s| s.parse().ok())
            .ok_or_else(|| "invalid PNM header number".to_string())
    }
}

/// Parses a binary P5 or P6 image with maxval 255.
pub fn parse(bytes: &[u8]) -> Result<Pnm, String> {
    let mut t = Tokens { bytes, pos: 0 };
    let magic = t.next().ok_or("empty PNM file")?;
    let channels = match magic {
        b"P5" => 1,
        b"P6" => 3,
        _ => return Err("not a binary PGM/PPM file".into()),
    };
    let width = t.num()?;
    let height = t.num()?;
    if width == 0 || height == 0 {
        return Err("zero-dimension PNM image".into());
    }
    let maxval = t.num()?;
    if maxval != 255 {
        return Err(format!("unsupported PNM maxval {maxval}"));
    }
    if t.pos >= bytes.len() || !bytes[t.pos].is_ascii_whitespace() {
        return Err("truncated PNM header".into());
    }
    t.pos += 1; // single whitespace after maxval
    let needed = width
        .checked_mul(height)
        .and_then(|n| n.checked_mul(channels))
        .ok_or_else(|| "PNM dimensions overflow".to_string())?;
    let data = &bytes[t.pos..];
    if data.len() < needed {
        return Err("truncated PNM data".into());
    }
    let rgb = if channels == 3 {
        data[..needed].to_vec()
    } else {
        data[..needed].iter().flat_map(|&g| [g, g, g]).collect()
    };
    Ok(Pnm { width, height, rgb })
}

/// Reads a PNM file from disk.
pub fn read(path: &Path) -> Result<Pnm, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    parse(&bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_p5_with_comment() {
        let mut bytes = b"P5\n# comment\n2 2\n255\n".to_vec();
        bytes.extend_from_slice(&[10, 20, 30, 40]);
        let img = parse(&bytes).unwrap();
        assert_eq!((img.width, img.height), (2, 2));
        assert_eq!(&img.rgb[..6], &[10, 10, 10, 20, 20, 20]);
    }

    #[test]
    fn parse_p6() {
        let mut bytes = b"P6\n1 1\n255\n".to_vec();
        bytes.extend_from_slice(&[1, 2, 3]);
        let img = parse(&bytes).unwrap();
        assert_eq!(img.rgb, vec![1, 2, 3]);
    }

    #[test]
    fn rejects_ascii_and_truncated() {
        assert!(parse(b"P2\n1 1\n255\n0").is_err());
        assert!(parse(b"P5\n4 4\n255\n0").is_err());
        assert!(parse(b"P5\n2 2\n255").is_err());
        assert!(parse(b"P5\n0 2\n255\n").is_err());
        assert!(parse(b"P5\n9999999999 9999999999\n255\n0").is_err());
    }

    #[test]
    fn downsample_keeps_aspect() {
        let img = Pnm::from_gray(100, 50, &vec![128; 5000]);
        let small = img.downsample(10);
        assert_eq!((small.width, small.height), (10, 5));
        assert_eq!(small.rgb.len(), 150);
    }
}

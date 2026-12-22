//! Fox scanner capture.
//!
//! Two Sonix UVC cameras (0c45:636a = A, 0c45:636b = B) stream MJPEG 1280x720 at 10 fps.
//! Every frame is rotated by 180 degrees; camera A is converted to gray, camera B stays BGR.
//! Frames of A and B are paired into [`ImagePair`]s.

use std::io;
use std::time::{SystemTime, UNIX_EPOCH};

use zune_jpeg::zune_core::colorspace::ColorSpace;
use zune_jpeg::zune_core::options::DecoderOptions;
use zune_jpeg::JpegDecoder;

/// Decodes any baseline or progressive JPEG to width, height and RGB bytes.
pub fn decode_photo(jpeg: &[u8]) -> io::Result<(usize, usize, Vec<u8>)> {
    let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB);
    let mut decoder = JpegDecoder::new_with_options(jpeg, options);
    let rgb = decoder.decode().map_err(|e| io::Error::new(io::ErrorKind::InvalidData, format!("{e:?}")))?;
    let (width, height) = decoder.dimensions().ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "photo without size"))?;
    if rgb.len() != width * height * 3 {
        return Err(io::Error::new(io::ErrorKind::InvalidData, "unsupported photo colors"));
    }
    Ok((width, height, rgb))
}

/// Camera of the Fox.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    /// Camera A (PID 636a): gray, depth pattern.
    A,
    /// Camera B (PID 636b): BGR, texture.
    B,
}

/// Raw frame as delivered by a source.
#[derive(Debug, Clone)]
pub struct RawFrame {
    /// MJPEG bytes.
    pub jpeg: Vec<u8>,
    /// Driver sequence number.
    pub sequence: u32,
    /// Capture time in milliseconds since the Unix epoch.
    pub timestamp_ms: i64,
}

/// Decoded and oriented frame.
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    /// Camera.
    pub side: Side,
    /// Frame counter of this camera.
    pub counter: u32,
    /// Capture time in milliseconds since the Unix epoch.
    pub timestamp_ms: i64,
    /// Width in pixels.
    pub width: usize,
    /// Height in pixels.
    pub height: usize,
    /// Channels: 1 (gray, camera A) or 3 (BGR, camera B).
    pub channels: usize,
    /// Pixels, row major.
    pub data: Vec<u8>,
}

/// One frame of each camera taken close in time.
#[derive(Debug, Clone, PartialEq)]
pub struct ImagePair {
    /// Camera A (gray).
    pub a: Frame,
    /// Camera B (BGR).
    pub b: Frame,
}

/// Anything that yields MJPEG frames (a V4L2 device or a test source).
pub trait FrameSource: Send {
    /// Blocks until the next frame is available.
    fn next_frame(&mut self) -> io::Result<RawFrame>;
}

/// Gray value with the fixed-point BT.601 weights used for BGR to gray conversion.
#[inline]
pub fn gray(r: u8, g: u8, b: u8) -> u8 {
    ((u32::from(r) * 4899 + u32::from(g) * 9617 + u32::from(b) * 1868 + 8192) >> 14) as u8
}

/// Decodes an MJPEG frame and applies the Fox processing (180 degree rotation, gray for A).
pub fn process(side: Side, counter: u32, raw: &RawFrame) -> io::Result<Frame> {
    let mut dec = JpegDecoder::new_with_options(&raw.jpeg, DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB));
    let rgb = dec.decode().map_err(|e| io::Error::new(io::ErrorKind::InvalidData, format!("{e:?}")))?;
    let info = dec.info().ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "missing JPEG info"))?;
    let (w, h) = (usize::from(info.width), usize::from(info.height));
    let n = w * h;
    if rgb.len() < n * 3 {
        return Err(io::Error::new(io::ErrorKind::InvalidData, "short JPEG output"));
    }
    let (channels, data) = match side {
        Side::A => {
            let mut out = vec![0u8; n];
            for (i, o) in out.iter_mut().enumerate() {
                let s = &rgb[(n - 1 - i) * 3..(n - 1 - i) * 3 + 3];
                *o = gray(s[0], s[1], s[2]);
            }
            (1, out)
        }
        Side::B => {
            let mut out = vec![0u8; n * 3];
            for i in 0..n {
                let s = &rgb[(n - 1 - i) * 3..(n - 1 - i) * 3 + 3];
                out[i * 3] = s[2];
                out[i * 3 + 1] = s[1];
                out[i * 3 + 2] = s[0];
            }
            (3, out)
        }
    };
    Ok(Frame { side, counter, timestamp_ms: raw.timestamp_ms, width: w, height: h, channels, data })
}

/// Pairs frames of A and B within a millisecond timestamp window.
#[derive(Debug)]
pub struct Pairer {
    max_dt_ms: i64,
    pending_a: Option<Frame>,
    pending_b: Option<Frame>,
}

impl Pairer {
    /// New pairer accepting frames at most `max_dt_ms` apart.
    pub fn new(max_dt_ms: i64) -> Self {
        Pairer { max_dt_ms, pending_a: None, pending_b: None }
    }

    /// Which camera should be read next so an older queued stream can catch up.
    pub fn next_needed(&self) -> Side {
        if self.pending_a.is_none() {
            Side::A
        } else {
            Side::B
        }
    }

    /// Adds a frame; returns a pair when the latest A and B are close enough.
    pub fn push(&mut self, f: Frame) -> Option<ImagePair> {
        match f.side {
            Side::A => self.pending_a = Some(f),
            Side::B => self.pending_b = Some(f),
        }
        let (a, b) = (self.pending_a.as_ref()?, self.pending_b.as_ref()?);
        if (a.timestamp_ms - b.timestamp_ms).abs() <= self.max_dt_ms {
            let a = self.pending_a.take()?;
            let b = self.pending_b.take()?;
            return Some(ImagePair { a, b });
        }
        // Drop the older one: it cannot pair with anything later.
        if a.timestamp_ms < b.timestamp_ms {
            self.pending_a = None;
        } else {
            self.pending_b = None;
        }
        None
    }
}

/// Milliseconds since the Unix epoch.
pub fn now_ms() -> i64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_millis() as i64)
}

pub mod ble;
mod dbus;
pub mod serial;
pub mod v4l2;

#[cfg(test)]
mod tests {
    use super::*;
    use jpeg_encoder::{ColorType, Encoder};

    fn jpeg(w: u16, h: u16, f: impl Fn(u16, u16) -> [u8; 3]) -> Vec<u8> {
        let mut px = Vec::new();
        for y in 0..h {
            for x in 0..w {
                px.extend_from_slice(&f(x, y));
            }
        }
        let mut out = Vec::new();
        Encoder::new(&mut out, 100).encode(&px, w, h, ColorType::Rgb).unwrap();
        out
    }

    #[test]
    fn gray_weights() {
        assert_eq!(gray(255, 255, 255), 255);
        assert_eq!(gray(0, 0, 0), 0);
        assert_eq!(gray(255, 0, 0), 76);
        assert_eq!(gray(0, 255, 0), 150);
        assert_eq!(gray(0, 0, 255), 29);
    }

    #[test]
    fn rotation_and_channels() {
        // left half dark, right half bright: after a 180 degree turn the left half is bright
        let j = jpeg(32, 16, |x, _| if x < 16 { [10, 10, 10] } else { [240, 240, 240] });
        let raw = RawFrame { jpeg: j, sequence: 0, timestamp_ms: 5 };
        let a = process(Side::A, 1, &raw).unwrap();
        assert_eq!((a.width, a.height, a.channels), (32, 16, 1));
        assert!(a.data[0] > 200 && a.data[31] < 50, "{} {}", a.data[0], a.data[31]);
        let b = process(Side::B, 1, &raw).unwrap();
        assert_eq!(b.channels, 3);
        assert!(b.data[0] > 200 && b.data[31 * 3] < 50);
    }

    #[test]
    fn red_becomes_bgr() {
        let j = jpeg(16, 16, |_, _| [250, 5, 5]);
        let b = process(Side::B, 0, &RawFrame { jpeg: j, sequence: 0, timestamp_ms: 0 }).unwrap();
        let (bb, gg, rr) = (b.data[0], b.data[1], b.data[2]);
        assert!(rr > 200 && gg < 50 && bb < 50, "{bb} {gg} {rr}");
    }

    fn frame(side: Side, t: i64) -> Frame {
        Frame { side, counter: 0, timestamp_ms: t, width: 1, height: 1, channels: 1, data: vec![0] }
    }

    #[test]
    fn pairing_by_time() {
        let mut p = Pairer::new(50);
        assert!(p.push(frame(Side::A, 0)).is_none());
        let pair = p.push(frame(Side::B, 30)).unwrap();
        assert_eq!((pair.a.timestamp_ms, pair.b.timestamp_ms), (0, 30));
        assert!(p.push(frame(Side::A, 100)).is_none());
        assert!(p.push(frame(Side::B, 300)).is_none()); // A at 100 dropped
        assert!(p.push(frame(Side::A, 310)).is_some());
    }

    #[test]
    fn next_needed_catches_up_offset_stream() {
        let mut a_stream = std::collections::VecDeque::from([0, 100, 200, 300, 400]);
        let mut b_stream = std::collections::VecDeque::from([200, 300, 400]);
        let mut p = Pairer::new(60);
        let mut pairs = Vec::new();
        for _ in 0..16 {
            let f = match p.next_needed() {
                Side::A => a_stream.pop_front().map(|t| frame(Side::A, t)),
                Side::B => b_stream.pop_front().map(|t| frame(Side::B, t)),
            };
            let Some(f) = f else { break };
            if let Some(pair) = p.push(f) {
                pairs.push((pair.a.timestamp_ms, pair.b.timestamp_ms));
            }
        }
        assert_eq!(pairs, vec![(200, 200), (300, 300), (400, 400)]);
    }
}

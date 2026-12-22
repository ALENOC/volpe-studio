//! V4L2 frame source and Fox camera setup (MJPEG 1280x720 at 10 fps, controls).

use std::io;
use std::sync::OnceLock;
use std::time::Duration;

use v4l::buffer::{Flags, Metadata, Type};
use v4l::control::{Control, Value};
use v4l::io::traits::CaptureStream;
use v4l::prelude::*;
use v4l::video::capture::Parameters;
use v4l::video::Capture;
use v4l::FourCC;
use volpe_core::brightness::{dshow_exposure_to_v4l2_100us, level, KYT_BACKLIGHT};
use volpe_uvc::VideoDevice;

use crate::{now_ms, FrameSource, RawFrame};

/// Width of the Fox camera stream.
pub const WIDTH: u32 = 1280;
/// Height of the Fox camera stream.
pub const HEIGHT: u32 = 720;
/// Frame rate of the Fox camera stream.
pub const FPS: u32 = 10;

const V4L2_CID_EXPOSURE_AUTO: u32 = 0x009a_0901;
const V4L2_CID_EXPOSURE_ABSOLUTE: u32 = 0x009a_0902;
const V4L2_CID_GAIN: u32 = 0x0098_0913;
const V4L2_CID_BACKLIGHT_COMPENSATION: u32 = 0x0098_091c;

fn ctrl(dev: &Device, std_id: u32, names: &[&str]) -> Option<(u32, i64, i64)> {
    let ctrls = dev.query_controls().ok()?;
    ctrls
        .iter()
        .find(|c| c.id == std_id)
        .or_else(|| {
            ctrls
                .iter()
                .find(|c| names.iter().any(|n| c.name.to_lowercase().contains(n)))
        })
        .map(|c| (c.id, c.minimum, c.maximum))
}

/// Value actually written for a control with range `min..=max`: `v` clamped to the range.
/// A range with `min > max` is left alone.
pub fn clamp_to_range(v: i64, min: i64, max: i64) -> i64 {
    if min <= max {
        v.clamp(min, max)
    } else {
        v
    }
}

fn set(dev: &Device, std_id: u32, names: &[&str], v: i64) -> io::Result<()> {
    if let Some((id, min, max)) = ctrl(dev, std_id, names) {
        dev.set_control(Control { id, value: Value::Integer(clamp_to_range(v, min, max)) })?;
    }
    Ok(())
}

/// Applies one of the brightness levels (1..=9): manual exposure and gain.
pub fn apply_level(dev: &Device, n: u8) -> io::Result<()> {
    let l = level(n).ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "brightness level must be 1..9"))?;
    set(dev, V4L2_CID_EXPOSURE_AUTO, &["auto exposure", "exposure, auto"], 1)?;
    set(dev, V4L2_CID_EXPOSURE_ABSOLUTE, &["exposure time, absolute", "exposure (absolute)"], i64::from(dshow_exposure_to_v4l2_100us(l.exposure_log2)))?;
    set(dev, V4L2_CID_GAIN, &["gain"], i64::from(l.gain))
}

/// Streaming source for one Fox camera.
pub struct V4l2Source {
    dev: Device,
    stream: MmapStream<'static>,
}

impl V4l2Source {
    /// Opens a camera, sets MJPEG 1280x720 at 10 fps, backlight compensation 10 (clamped to
    /// the control range, 0..2 on the Fox) and the given brightness level, and starts
    /// streaming. Verifies the negotiated format matches MJPEG 1280x720.
    pub fn open(cam: &VideoDevice, brightness: u8) -> io::Result<Self> {
        let dev = Device::with_path(&cam.node)?;
        let mut fmt = dev.format()?;
        fmt.width = WIDTH;
        fmt.height = HEIGHT;
        fmt.fourcc = FourCC::new(b"MJPG");
        dev.set_format(&fmt)?;
        let actual = dev.format()?;
        if actual.width != WIDTH || actual.height != HEIGHT || actual.fourcc != FourCC::new(b"MJPG") {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("unexpected negotiated V4L2 format {}x{} ({})", actual.width, actual.height, actual.fourcc),
            ));
        }
        dev.set_params(&Parameters::with_fps(FPS))?;
        set(&dev, V4L2_CID_BACKLIGHT_COMPENSATION, &["backlight"], KYT_BACKLIGHT)?;
        apply_level(&dev, brightness)?;
        let mut stream = MmapStream::with_buffers(&dev, Type::VideoCapture, 4)?;
        stream.set_timeout(Duration::from_secs(3));
        Ok(V4l2Source { dev, stream })
    }

    /// Updates manual exposure and gain live without interrupting streaming.
    pub fn set_brightness(&mut self, brightness: u8) -> io::Result<()> {
        apply_level(&self.dev, brightness)
    }
}

impl FrameSource for V4l2Source {
    fn next_frame(&mut self) -> io::Result<RawFrame> {
        let (buf, meta) = self.stream.next()?;
        let used = (meta.bytesused as usize).min(buf.len());
        Ok(RawFrame { jpeg: buf[..used].to_vec(), sequence: meta.sequence, timestamp_ms: capture_time_ms(meta) })
    }
}

fn capture_time_ms(meta: &Metadata) -> i64 {
    static EPOCH_OFFSET: OnceLock<i64> = OnceLock::new();
    if meta.flags.contains(Flags::TIMESTAMP_MONOTONIC) {
        let captured = meta.timestamp.sec * 1000 + meta.timestamp.usec / 1000;
        if captured > 0 {
            // Both UVC interfaces use the same monotonic clock. A shared
            // offset retains their capture-time difference after buffering.
            return captured + EPOCH_OFFSET.get_or_init(|| now_ms() - captured);
        }
    }
    now_ms()
}

#[cfg(test)]
mod tests {
    use super::{capture_time_ms, clamp_to_range, Flags, Metadata};

    #[test]
    fn control_values_clamped() {
        // The Fox takes backlight compensation from 0 to 2: larger values become 2.
        assert_eq!(clamp_to_range(10, 0, 2), 2);
        assert_eq!(clamp_to_range(-3, 0, 2), 0);
        assert_eq!(clamp_to_range(78, 1, 5000), 78);
        assert_eq!(clamp_to_range(7, 5, 1), 7);
    }

    #[test]
    fn camera_pair_uses_capture_time_difference() {
        let mut frame = Metadata { flags: Flags::TIMESTAMP_MONOTONIC, ..Metadata::default() };
        frame.timestamp.sec = 1200;
        frame.timestamp.usec = 200_000;
        let a = capture_time_ms(&frame);
        frame.timestamp.usec = 231_000;
        assert_eq!(capture_time_ms(&frame) - a, 31);
    }
}

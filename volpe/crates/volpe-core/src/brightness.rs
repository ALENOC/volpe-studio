//! Brightness levels of the KYT camera modules (Moose Lite, Fox).
//!
//! Each level sets an exposure and a gain on both cameras.

/// Exposure and gain applied to both cameras for one brightness level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BrightLevel {
    /// DirectShow exposure value (log2 of the exposure time in seconds).
    pub exposure_log2: i32,
    /// Raw UVC gain value.
    pub gain: u32,
}

/// Default brightness level (6).
pub const DEFAULT_LEVEL: u8 = 6;

/// Initial level applied when streaming starts, before user settings are applied.
pub const INITIAL_LEVEL: u8 = 4;

/// UVC backlight compensation value written once when streaming starts for the KYT
/// modules. The Fox reports a range of 0..2, so the written value is clamped to 2;
/// on the device no setting changes the images.
pub const KYT_BACKLIGHT: i64 = 10;

const TABLE: [(i32, u32); 9] = [
    (-9, 20),
    (-9, 40),
    (-8, 10),
    (-8, 20),
    (-7, 0),
    (-7, 20),
    (-7, 50),
    (-6, 30),
    (-6, 60),
];

/// Exposure and gain for brightness level `n` (1..=9), `None` outside that range.
pub fn level(n: u8) -> Option<BrightLevel> {
    if !(1..=9).contains(&n) {
        return None;
    }
    let (exposure_log2, gain) = TABLE[usize::from(n - 1)];
    Some(BrightLevel { exposure_log2, gain })
}

/// Converts a DirectShow exposure value (log2 seconds) to V4L2 `exposure_time_absolute`
/// units of 100 microseconds, as `round(10000 * 2^log2)` with a minimum of 1.
///
/// Checked on the Fox: `exposure_time_absolute` has range 1..5000 and its power-on default
/// is 78, the value of `2^-7` s used by brightness levels 5 to 7.
pub fn dshow_exposure_to_v4l2_100us(log2: i32) -> u32 {
    let v = (10000.0_f64 * 2.0_f64.powi(log2)).round();
    if v < 1.0 {
        1
    } else if v > f64::from(u32::MAX) {
        u32::MAX
    } else {
        v as u32
    }
}

//! Undistortion of the gray (point) camera image.

use crate::device::RawCameraLine;

/// Pinhole intrinsics and distortion taken from a camera line.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Intrinsics {
    /// Focal length x.
    pub fx: f32,
    /// Focal length y.
    pub fy: f32,
    /// Principal point x.
    pub cx: f32,
    /// Principal point y.
    pub cy: f32,
    /// Radial coefficient k1.
    pub k1: f32,
    /// Radial coefficient k2.
    pub k2: f32,
    /// Tangential coefficient p1.
    pub p1: f32,
    /// Tangential coefficient p2.
    pub p2: f32,
    /// Radial coefficient k3.
    pub k3: f32,
}

impl Intrinsics {
    /// Reads `fx fy cx cy k1 k2 p1 p2 k3` from the first nine values of a camera line.
    pub fn from_line(line: &RawCameraLine) -> Self {
        let v = &line.0;
        Intrinsics { fx: v[0], fy: v[1], cx: v[2], cy: v[3], k1: v[4], k2: v[5], p1: v[6], p2: v[7], k3: v[8] }
    }

    /// Distorted source position of output pixel (u, v).
    #[inline]
    pub fn distort(&self, u: f32, v: f32) -> (f32, f32) {
        let x = (u - self.cx) / self.fx;
        let y = (v - self.cy) / self.fy;
        let x2 = x * x;
        let y2 = y * y;
        let r2 = x2 + y2;
        let r4 = r2 * r2;
        let rad = ((1.0 + self.k1 * r2) + self.k2 * r4) + (self.k3 * r4) * r2;
        let xy = x * y;
        let xd = x * rad + ((2.0 * self.p1) * xy + self.p2 * (r2 + 2.0 * x2));
        let yd = y * rad + (self.p1 * (r2 + 2.0 * y2) + (2.0 * self.p2) * xy);
        (xd * self.fx + self.cx, yd * self.fy + self.cy)
    }
}

/// Undistortion map: for every output pixel, the source position.
#[derive(Debug, Clone, PartialEq)]
pub struct Map {
    /// Width in pixels.
    pub width: usize,
    /// Height in pixels.
    pub height: usize,
    /// Source x, row major.
    pub x: Vec<f32>,
    /// Source y, row major.
    pub y: Vec<f32>,
}

/// Builds the undistortion map for an image of `width` x `height`.
pub fn build_map(k: &Intrinsics, width: usize, height: usize) -> Map {
    let mut x = Vec::with_capacity(width * height);
    let mut y = Vec::with_capacity(width * height);
    for v in 0..height {
        for u in 0..width {
            let (mx, my) = k.distort(u as f32, v as f32);
            x.push(mx);
            y.push(my);
        }
    }
    Map { width, height, x, y }
}

/// Resamples an 8-bit image of the map size through the map (bilinear, edge clamped,
/// zero outside the source).
pub fn remap_gray(src: &[u8], map: &Map) -> Vec<u8> {
    let (w, h) = (map.width, map.height);
    if w == 0 || h == 0 {
        assert!(src.is_empty(), "source size must match the map");
        return Vec::new();
    }
    assert_eq!(src.len(), w * h, "source size must match the map");
    let (wf, hf) = (w as f32, h as f32);
    let px = |r: i64, c: i64| -> f32 {
        let r = r.clamp(0, h as i64 - 1) as usize;
        let c = c.clamp(0, w as i64 - 1) as usize;
        f32::from(src[r * w + c])
    };
    let mut out = vec![0u8; w * h];
    for (i, o) in out.iter_mut().enumerate() {
        let (mx, my) = (map.x[i], map.y[i]);
        if !(mx > -1.0 && my > -1.0 && mx < wf && my < hf) {
            continue;
        }
        let fx = mx.floor();
        let fy = my.floor();
        let (ix, iy) = (fx as i64, fy as i64);
        let a = mx - fx;
        let b = my - fy;
        let top = px(iy, ix) * (1.0 - a) + px(iy, ix + 1) * a;
        let bot = px(iy + 1, ix) * (1.0 - a) + px(iy + 1, ix + 1) * a;
        *o = (top * (1.0 - b) + bot * b) as u8;
    }
    out
}

/// Undistorts a gray image with the given intrinsics (map plus resampling).
pub fn undistort_gray(src: &[u8], width: usize, height: usize, k: &Intrinsics) -> Vec<u8> {
    remap_gray(src, &build_map(k, width, height))
}

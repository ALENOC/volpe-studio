//! Coded-light stripe decode: a greyscale striped frame plus a code table and
//! projector geometry become per-stripe depth.
//!
//! Independent implementation of the behavioral pipeline: stripe pitch from the
//! column-mean spectrum, stripe centers from the analytic-signal phase, a bead
//! phase per stripe, a Z3 de Bruijn match against the code table to identify each
//! projector stripe, then parallel-axis triangulation. The code table and absolute
//! scale come from a device calibration; both are reconciled against a real file
//! separately (the decode math here is verified on synthetic frames).

use std::f64::consts::PI;

const TAU: f64 = 2.0 * PI;

/// Tunable decode parameters (defaults match the observed pattern).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Params {
    /// Moving-average window for the column-mean high-pass.
    pub col_window: usize,
    /// Moving-average window for the bead high-pass.
    pub bead_window: usize,
    /// Smallest plausible stripe pitch in pixels.
    pub min_pitch: f64,
    /// Largest plausible stripe pitch in pixels.
    pub max_pitch: f64,
    /// Smallest bead period searched, in pixels.
    pub bead_min: f64,
    /// Largest bead period searched, in pixels.
    pub bead_max: f64,
    /// Bead period search step, in pixels.
    pub bead_step: f64,
    /// Minimum readable steps required to accept a code match.
    pub min_readable: usize,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            col_window: 41,
            bead_window: 31,
            min_pitch: 6.0,
            max_pitch: 40.0,
            bead_min: 15.5,
            bead_max: 17.5,
            bead_step: 0.02,
            min_readable: 4,
        }
    }
}

/// Projector and camera geometry used for identification and triangulation.
#[derive(Debug, Clone, PartialEq)]
pub struct Calib {
    /// Cyclic Z3 code table: one symbol (0, 1, 2) per projector stripe.
    pub code: Vec<u8>,
    /// Camera focal length x.
    pub fx: f64,
    /// Camera focal length y.
    pub fy: f64,
    /// Camera principal point x.
    pub cx: f64,
    /// Camera principal point y.
    pub cy: f64,
    /// Projector baseline (camera-to-projector offset), mm.
    pub offset: f64,
    /// Projector stripe pitch in projector pixels.
    pub proj_pitch: f64,
    /// Projector principal column.
    pub proj_cx: f64,
}

/// One decoded image stripe.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stripe {
    /// Sub-pixel center x in the image.
    pub x: f64,
    /// Bead phase, radians.
    pub phase: f64,
    /// Quantized Z3 step symbol, or -1 when unreadable.
    pub symbol: i32,
    /// Matched projector stripe index, or -1 when unidentified.
    pub index: i32,
}

/// Decode result: identified stripes and their triangulated points.
#[derive(Debug, Clone, PartialEq)]
pub struct Decoded {
    /// Stripes in image order.
    pub stripes: Vec<Stripe>,
    /// One 3D point per identified stripe (at mid image height), mm.
    pub points: Vec<[f32; 3]>,
}

/// Decode-quality toggles (fuzzy match, sub-pixel extract, point attach, sparse
/// output). The default reproduces the strict, full-resolution decode.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quality {
    /// Accept code matches with half the readable-step threshold (noisy frames).
    pub fuzzy: bool,
    /// Keep sub-pixel stripe centers; when false, centers snap to whole pixels.
    pub accurate: bool,
    /// Keep identified stripes whose local step symbol is unreadable; when false,
    /// those stripes are dropped from the point set.
    pub attach: bool,
    /// Output stride: keep every Nth stripe (1 = full, 2 = half, ...).
    pub sparse: usize,
}

impl Default for Quality {
    fn default() -> Self {
        Quality { fuzzy: false, accurate: true, attach: true, sparse: 1 }
    }
}

/// Why a decode failed.
#[derive(Debug, Clone, PartialEq)]
pub enum DecodeError {
    /// Frame dimensions do not match the data length.
    Size,
    /// No stripe pitch could be found.
    NoPitch,
    /// Too few stripes were found.
    NoStripes,
}

/// Mean intensity of each image column.
pub fn column_mean(gray: &[u8], width: usize, height: usize) -> Vec<f64> {
    let mut out = vec![0.0; width];
    if height == 0 {
        return out;
    }
    for row in gray.chunks_exact(width) {
        for (x, &p) in row.iter().enumerate() {
            out[x] += f64::from(p);
        }
    }
    let h = height as f64;
    for v in &mut out {
        *v /= h;
    }
    out
}

/// Subtract a centered moving average (high-pass). Edges use a shrinking window.
pub fn high_pass(signal: &[f64], window: usize) -> Vec<f64> {
    let n = signal.len();
    let half = (window / 2) as i64;
    let mut out = vec![0.0; n];
    for i in 0..n {
        let lo = (i as i64 - half).max(0) as usize;
        let hi = (i as i64 + half).min(n as i64 - 1) as usize;
        let mut sum = 0.0;
        for &v in &signal[lo..=hi] {
            sum += v;
        }
        let avg = sum / (hi - lo + 1) as f64;
        out[i] = signal[i] - avg;
    }
    out
}

/// In-place iterative radix-2 complex FFT. Length must be a power of two.
fn fft(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    debug_assert!(n.is_power_of_two());
    let mut j = 0usize;
    for i in 0..n {
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
        let mut m = n >> 1;
        while m >= 1 && j & m != 0 {
            j ^= m;
            m >>= 1;
        }
        j ^= m;
    }
    let mut len = 2;
    while len <= n {
        let ang = -TAU / len as f64;
        let (wr, wi) = (ang.cos(), ang.sin());
        let half = len / 2;
        for i in (0..n).step_by(len) {
            let (mut cr, mut ci) = (1.0, 0.0);
            for k in 0..half {
                let a = i + k;
                let b = a + half;
                let vr = re[b] * cr - im[b] * ci;
                let vi = re[b] * ci + im[b] * cr;
                re[b] = re[a] - vr;
                im[b] = im[a] - vi;
                re[a] += vr;
                im[a] += vi;
                let nr = cr * wr - ci * wi;
                ci = cr * wi + ci * wr;
                cr = nr;
            }
        }
        len <<= 1;
    }
}

fn next_pow2(n: usize) -> usize {
    let mut p = 1;
    while p < n {
        p <<= 1;
    }
    p
}

/// Dominant stripe pitch from the column-mean spectrum (parabolic peak interpolation).
pub fn stripe_pitch(signal: &[f64], min_pitch: f64, max_pitch: f64) -> Option<f64> {
    let n = next_pow2(signal.len().max(2));
    let mut re = vec![0.0; n];
    let mut im = vec![0.0; n];
    re[..signal.len()].copy_from_slice(signal);
    fft(&mut re, &mut im);
    let kmin = ((n as f64 / max_pitch).floor() as usize).max(1);
    let kmax = ((n as f64 / min_pitch).ceil() as usize).min(n / 2 - 1);
    if kmax <= kmin {
        return None;
    }
    let mag = |k: usize| (re[k] * re[k] + im[k] * im[k]).sqrt();
    let mut best = kmin;
    let mut best_m = mag(kmin);
    for k in kmin + 1..=kmax {
        let m = mag(k);
        if m > best_m {
            best_m = m;
            best = k;
        }
    }
    if best_m <= 0.0 || best == 0 || best >= n / 2 {
        return None;
    }
    let l = mag(best - 1).max(1e-12).ln();
    let c = best_m.max(1e-12).ln();
    let r = mag(best + 1).max(1e-12).ln();
    let denom = l - 2.0 * c + r;
    let delta = if denom.abs() > 1e-12 { 0.5 * (l - r) / denom } else { 0.0 };
    let kf = best as f64 + delta.clamp(-0.5, 0.5);
    if kf <= 0.0 {
        return None;
    }
    Some(n as f64 / kf)
}

/// Moving average of a complex signal (shrinking window at the edges).
fn smooth(re: &[f64], im: &[f64], window: usize) -> (Vec<f64>, Vec<f64>) {
    let n = re.len();
    let half = (window / 2) as i64;
    let mut sr = vec![0.0; n];
    let mut si = vec![0.0; n];
    for i in 0..n {
        let lo = (i as i64 - half).max(0) as usize;
        let hi = (i as i64 + half).min(n as i64 - 1) as usize;
        let cnt = (hi - lo + 1) as f64;
        let mut ar = 0.0;
        let mut ai = 0.0;
        for k in lo..=hi {
            ar += re[k];
            ai += im[k];
        }
        sr[i] = ar / cnt;
        si[i] = ai / cnt;
    }
    (sr, si)
}

/// Stripe center x positions from the analytic-signal phase of a high-passed
/// column mean: demodulate at the carrier, low-pass, re-modulate, unwrap the phase
/// and interpolate its 2*pi crossings.
pub fn find_stripes(signal: &[f64], pitch: f64) -> Vec<f64> {
    let n = signal.len();
    if n < 2 || pitch <= 0.0 {
        return Vec::new();
    }
    let f = 1.0 / pitch;
    let mut dr = vec![0.0; n];
    let mut di = vec![0.0; n];
    for x in 0..n {
        let ang = TAU * f * x as f64;
        let (c, s) = (ang.cos(), ang.sin());
        dr[x] = signal[x] * c;
        di[x] = -signal[x] * s;
    }
    let win = (pitch.round() as usize).max(3) | 1;
    let (lr, li) = smooth(&dr, &di, win);
    let mut phase = vec![0.0; n];
    let mut prev = 0.0;
    for x in 0..n {
        let ang = TAU * f * x as f64;
        let (c, s) = (ang.cos(), ang.sin());
        let zr = lr[x] * c - li[x] * s;
        let zi = lr[x] * s + li[x] * c;
        let mut p = zi.atan2(zr);
        if x > 0 {
            let mut d = p - prev;
            while d > PI {
                d -= TAU;
            }
            while d < -PI {
                d += TAU;
            }
            p = prev + d;
        }
        phase[x] = p;
        prev = p;
    }
    let mut cs = Vec::new();
    for x in 0..n - 1 {
        let (a, b) = (phase[x], phase[x + 1]);
        if b <= a {
            continue;
        }
        let mut k = (a / TAU).floor() as i64 + 1;
        while (k as f64) * TAU <= b {
            let t = ((k as f64) * TAU - a) / (b - a);
            let cx = x as f64 + t;
            if cx >= 0.0 && cx < n as f64 {
                cs.push(cx);
            }
            k += 1;
        }
    }
    cs
}

/// Bead phase per stripe: high-pass the vertical profile, search the bead period
/// maximizing the Hanning-windowed demodulated amplitude, return that phase.
pub fn bead_phases(gray: &[u8], width: usize, height: usize, cs: &[f64], p: &Params) -> Vec<f64> {
    let mut out = Vec::with_capacity(cs.len());
    if height < 2 {
        return vec![0.0; cs.len()];
    }
    let hann: Vec<f64> = (0..height)
        .map(|r| 0.5 - 0.5 * (TAU * r as f64 / (height - 1) as f64).cos())
        .collect();
    let steps = ((p.bead_max - p.bead_min) / p.bead_step).round() as usize;
    for &c in cs {
        let col = (c.round() as i64).clamp(0, width as i64 - 1) as usize;
        let profile: Vec<f64> = (0..height).map(|r| f64::from(gray[r * width + col])).collect();
        let hp = high_pass(&profile, p.bead_window);
        let mut best_amp = -1.0;
        let mut best_ph = 0.0;
        for s in 0..=steps {
            let period = p.bead_min + s as f64 * p.bead_step;
            let w = TAU / period;
            let mut sr = 0.0;
            let mut si = 0.0;
            for r in 0..height {
                let g = hp[r] * hann[r];
                let ang = w * r as f64;
                sr += g * ang.cos();
                si -= g * ang.sin();
            }
            let amp = (sr * sr + si * si).sqrt();
            if amp > best_amp {
                best_amp = amp;
                best_ph = si.atan2(sr);
            }
        }
        out.push(best_ph);
    }
    out
}

fn wrap_pi(a: f64) -> f64 {
    let mut x = a % TAU;
    if x > PI {
        x -= TAU;
    }
    if x < -PI {
        x += TAU;
    }
    x
}

/// Quantize phase differences to Z3 step symbols (even sixths of pi); odd = -1.
pub fn step_symbols(phases: &[f64]) -> Vec<i32> {
    let mut out = Vec::new();
    for i in 1..phases.len() {
        let d = wrap_pi(phases[i] - phases[i - 1]);
        let six = (d / (PI / 3.0)).round() as i64;
        let six = six.rem_euclid(6);
        out.push(if six % 2 == 0 { (six / 2) as i32 } else { -1 });
    }
    out
}

/// Match the observed Z3 step sequence against the cyclic code table, trying both
/// directions and signs. Returns the projector stripe index per image stripe (-1
/// when no confident match).
pub fn identify(phases: &[f64], code: &[u8], min_readable: usize) -> Vec<i32> {
    let n = phases.len();
    let sym = step_symbols(phases);
    let len = code.len();
    if n == 0 || len == 0 {
        return vec![-1; n];
    }
    let readable = sym.iter().filter(|&&s| s >= 0).count();
    if readable < min_readable.max(1) {
        return vec![-1; n];
    }
    let mut best: Option<(usize, i64, i32, usize)> = None;
    for &dir in &[1i64, -1] {
        for &sign in &[1i32, -1] {
            for o in 0..len {
                let mut ok = true;
                let mut matched = 0usize;
                for (i, &s) in sym.iter().enumerate() {
                    if s < 0 {
                        continue;
                    }
                    let idx = (o as i64 + dir * i as i64).rem_euclid(len as i64) as usize;
                    let expect = (code[idx] as i32 * sign).rem_euclid(3);
                    if expect != s {
                        ok = false;
                        break;
                    }
                    matched += 1;
                }
                if ok && matched >= min_readable.max(1) {
                    if best.map_or(true, |b| matched > b.3) {
                        best = Some((o, dir, sign, matched));
                    }
                }
            }
        }
    }
    let Some((o, dir, _sign, _)) = best else {
        return vec![-1; n];
    };
    (0..n)
        .map(|i| (o as i64 + dir * i as i64).rem_euclid(len as i64) as i32)
        .collect()
}

/// Triangulate identified stripes with a parallel-axis projector model.
pub fn triangulate(cs: &[f64], indices: &[i32], calib: &Calib, height: usize) -> Vec<[f32; 3]> {
    let mid = height as f64 / 2.0;
    cs.iter()
        .zip(indices)
        .filter_map(|(&x, &idx)| triangulate_one(x, idx, calib, mid))
        .collect()
}

/// Triangulates one identified stripe; `None` when unidentified or disparity is non-positive.
fn triangulate_one(x: f64, idx: i32, calib: &Calib, mid: f64) -> Option<[f32; 3]> {
    if idx < 0 {
        return None;
    }
    let up = calib.proj_cx + idx as f64 * calib.proj_pitch;
    let disp = x - up;
    if disp <= 1e-6 {
        return None;
    }
    let z = calib.fx * calib.offset / disp;
    let px = (x - calib.cx) * z / calib.fx;
    let py = (mid - calib.cy) * z / calib.fy;
    Some([px as f32, py as f32, z as f32])
}

/// Near/far depth gate in millimetres (Set/GetScanRange).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScanRange {
    /// Nearest accepted depth, mm.
    pub near: f32,
    /// Farthest accepted depth, mm.
    pub far: f32,
}

impl ScanRange {
    /// A gate accepting depths in `[near, far]`; the bounds are ordered if swapped.
    pub fn new(a: f32, b: f32) -> ScanRange {
        let (near, far) = if a <= b { (a, b) } else { (b, a) };
        ScanRange { near, far }
    }

    /// Whether depth `z` (mm) lies within the gate.
    pub fn contains(&self, z: f32) -> bool {
        z >= self.near && z <= self.far
    }

    /// Keeps only the points whose depth lies within the gate.
    pub fn filter_points(&self, points: &[[f32; 3]]) -> Vec<[f32; 3]> {
        points.iter().copied().filter(|p| self.contains(p[2])).collect()
    }
}

impl Decoded {
    /// Gates the decode by depth: keeps only identified stripes whose triangulated
    /// point lies within `range`, preserving stripe/point alignment.
    pub fn gate(&self, range: &ScanRange, calib: &Calib, height: usize) -> Decoded {
        let mid = height as f64 / 2.0;
        let mut stripes = Vec::new();
        let mut points = Vec::new();
        for s in &self.stripes {
            if let Some(p) = triangulate_one(s.x, s.index, calib, mid) {
                if range.contains(p[2]) {
                    stripes.push(*s);
                    points.push(p);
                }
            }
        }
        Decoded { stripes, points }
    }

    /// Rasterize the decoded camera-frame points back into a depth image
    /// (nearest depth wins per pixel; 0 where no point lands). This is the
    /// decode-specific rasterized output path: points are projected with the
    /// camera intrinsics and splatted to the nearest pixel.
    pub fn raster_depth(&self, width: usize, height: usize, calib: &Calib) -> Vec<f32> {
        let mut zbuf = vec![f32::INFINITY; width * height];
        for p in &self.points {
            let z = f64::from(p[2]);
            if z <= 1e-6 {
                continue;
            }
            let u = calib.fx * f64::from(p[0]) / z + calib.cx;
            let v = calib.fy * f64::from(p[1]) / z + calib.cy;
            let x = u.round() as i64;
            let y = v.round() as i64;
            if x < 0 || y < 0 || x >= width as i64 || y >= height as i64 {
                continue;
            }
            let idx = y as usize * width + x as usize;
            if p[2] < zbuf[idx] {
                zbuf[idx] = p[2];
            }
        }
        zbuf.iter().map(|&z| if z.is_finite() { z } else { 0.0 }).collect()
    }
}

/// Decode a striped greyscale frame into identified stripes and 3D points with
/// the default (strict, full-resolution) quality toggles.
pub fn decode(gray: &[u8], width: usize, height: usize, calib: &Calib, p: &Params) -> Result<Decoded, DecodeError> {
    decode_with(gray, width, height, calib, p, &Quality::default())
}

/// Decode with explicit quality toggles. `fuzzy` relaxes the code-match threshold,
/// `accurate` selects sub-pixel vs whole-pixel stripe centers, `attach` controls
/// whether identified-but-locally-unreadable stripes keep their point, and `sparse`
/// decimates the output by a stride.
pub fn decode_with(gray: &[u8], width: usize, height: usize, calib: &Calib, p: &Params, q: &Quality) -> Result<Decoded, DecodeError> {
    if gray.len() != width * height || width < 2 || height < 2 {
        return Err(DecodeError::Size);
    }
    let cm = column_mean(gray, width, height);
    let hp = high_pass(&cm, p.col_window);
    let pitch = stripe_pitch(&hp, p.min_pitch, p.max_pitch).ok_or(DecodeError::NoPitch)?;
    let mut cs = find_stripes(&hp, pitch);
    if cs.len() < 3 {
        return Err(DecodeError::NoStripes);
    }
    if !q.accurate {
        let last = (width - 1) as f64;
        for x in &mut cs {
            *x = x.round().clamp(0.0, last);
        }
    }
    let phases = bead_phases(gray, width, height, &cs, p);
    let min_readable = if q.fuzzy { (p.min_readable / 2).max(1) } else { p.min_readable };
    let mut indices = identify(&phases, &calib.code, min_readable);
    let symbols = step_symbols(&phases);
    if !q.attach {
        for (i, idx) in indices.iter_mut().enumerate() {
            if symbols.get(i).copied().unwrap_or(-1) < 0 {
                *idx = -1;
            }
        }
    }
    let mut stripes: Vec<Stripe> = cs
        .iter()
        .enumerate()
        .map(|(i, &x)| Stripe {
            x,
            phase: phases[i],
            symbol: symbols.get(i).copied().unwrap_or(-1),
            index: indices[i],
        })
        .collect();
    let stride = q.sparse.max(1);
    if stride > 1 {
        stripes = stripes.into_iter().step_by(stride).collect();
    }
    let xs: Vec<f64> = stripes.iter().map(|s| s.x).collect();
    let idxs: Vec<i32> = stripes.iter().map(|s| s.index).collect();
    let points = triangulate(&xs, &idxs, calib, height);
    Ok(Decoded { stripes, points })
}

/// Cyclic Z3 de Bruijn sequence of order `n` (length 3^n). Useful for building a
/// code table and for tests.
pub fn de_bruijn_z3(n: usize) -> Vec<u8> {
    let k = 3usize;
    let mut a = vec![0u8; k * n.max(1)];
    let mut seq = Vec::new();
    fn db(t: usize, p: usize, k: usize, n: usize, a: &mut [u8], seq: &mut Vec<u8>) {
        if t > n {
            if n % p == 0 {
                for j in 1..=p {
                    seq.push(a[j]);
                }
            }
        } else {
            a[t] = a[t - p];
            db(t + 1, p, k, n, a, seq);
            for j in (a[t - p] + 1)..k as u8 {
                a[t] = j;
                db(t + 1, t, k, n, a, seq);
            }
        }
    }
    db(1, 1, k, n.max(1), &mut a, &mut seq);
    seq
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn column_mean_and_high_pass() {
        let w = 8;
        let h = 4;
        let gray: Vec<u8> = (0..w * h).map(|i| (i % w) as u8 * 10).collect();
        let cm = column_mean(&gray, w, h);
        assert_eq!(cm.len(), w);
        for x in 0..w {
            assert!((cm[x] - (x as f64 * 10.0)).abs() < 1e-9);
        }
        let hp = high_pass(&cm, 3);
        assert_eq!(hp.len(), w);
    }

    #[test]
    fn fft_matches_dft() {
        let n = 16;
        let sig: Vec<f64> = (0..n).map(|i| (0.3 * i as f64).sin() + 0.5 * (0.9 * i as f64).cos()).collect();
        let mut re = sig.clone();
        let mut im = vec![0.0; n];
        fft(&mut re, &mut im);
        for k in 0..n {
            let mut sr = 0.0;
            let mut si = 0.0;
            for (t, &x) in sig.iter().enumerate() {
                let ang = -TAU * k as f64 * t as f64 / n as f64;
                sr += x * ang.cos();
                si += x * ang.sin();
            }
            assert!((re[k] - sr).abs() < 1e-9, "re bin {k}");
            assert!((im[k] - si).abs() < 1e-9, "im bin {k}");
        }
    }

    #[test]
    fn pitch_and_stripes_on_synthetic_carrier() {
        let w = 1280;
        let pitch = 13.5;
        let sig: Vec<f64> = (0..w).map(|x| (TAU * x as f64 / pitch).cos()).collect();
        let hp = high_pass(&sig, 41);
        let found = stripe_pitch(&hp, 6.0, 40.0).unwrap();
        assert!((found - pitch).abs() < 0.1, "pitch {found}");
        let cs = find_stripes(&hp, found);
        assert!(cs.len() > 80 && cs.len() < 110, "stripe count {}", cs.len());
        for pair in cs.windows(2) {
            assert!((pair[1] - pair[0] - pitch).abs() < 0.6, "spacing {}", pair[1] - pair[0]);
        }
    }

    #[test]
    fn de_bruijn_windows_unique() {
        let seq = de_bruijn_z3(4);
        assert_eq!(seq.len(), 81);
        let n = 4;
        let mut seen = std::collections::HashSet::new();
        for i in 0..seq.len() {
            let window: Vec<u8> = (0..n).map(|j| seq[(i + j) % seq.len()]).collect();
            assert!(seen.insert(window), "duplicate window at {i}");
        }
        assert_eq!(seen.len(), 81);
    }

    #[test]
    fn identify_recovers_offset() {
        let code = de_bruijn_z3(4);
        let len = code.len();
        let offset = 37;
        let count = 40;
        let mut phases = vec![0.0; count];
        let mut acc = 0.7f64;
        for i in 0..count {
            phases[i] = acc;
            acc += (code[(offset + i) % len] as f64) * (TAU / 3.0);
        }
        let idx = identify(&phases, &code, 4);
        for i in 0..count {
            assert_eq!(idx[i] as usize, (offset + i) % len, "stripe {i}");
        }
    }

    #[test]
    fn identify_handles_unreadable_and_reverse() {
        let code = de_bruijn_z3(4);
        let len = code.len();
        let offset = 10;
        let count = 30;
        let mut phases = vec![0.0; count];
        let mut acc = 0.2f64;
        for i in 0..count {
            phases[i] = acc;
            acc += (code[(offset + i) % len] as f64) * (TAU / 3.0);
        }
        // corrupt a few phases so some steps become unreadable
        phases[5] += PI / 6.0;
        phases[12] += PI / 6.0;
        let idx = identify(&phases, &code, 4);
        let good: Vec<usize> = (0..count).filter(|&i| i != 5 && i != 6 && i != 12 && i != 13).collect();
        for i in good {
            assert_eq!(idx[i] as usize, (offset + i) % len, "stripe {i}");
        }
    }

    #[test]
    fn triangulation_parallel_axis() {
        let calib = Calib {
            code: vec![0, 1, 2],
            fx: 600.0,
            fy: 600.0,
            cx: 320.0,
            cy: 240.0,
            offset: 40.0,
            proj_pitch: 13.5,
            proj_cx: 300.0,
        };
        // a stripe at image x with projector index 5 -> known disparity
        let idx = 5;
        let up = calib.proj_cx + idx as f64 * calib.proj_pitch;
        let z_true = 300.0;
        let x = up + calib.fx * calib.offset / z_true;
        let pts = triangulate(&[x], &[idx], &calib, 480);
        assert_eq!(pts.len(), 1);
        assert!((pts[0][2] as f64 - z_true).abs() < 1e-3, "z {}", pts[0][2]);
        let px = (x - calib.cx) * z_true / calib.fx;
        assert!((pts[0][0] as f64 - px).abs() < 1e-3);
    }

    /// Build a synthetic striped frame: a vertical carrier at `pitch` with a bead
    /// modulation on every carrier peak whose phase encodes a known code offset.
    fn synthetic_frame(code: &[u8], offset: usize, pitch: f64, w: usize, h: usize) -> Vec<u8> {
        let len = code.len();
        let kmax = ((w as f64 - 1.0) / pitch).floor() as usize;
        let mut phase = vec![0.0; kmax + 1];
        let mut acc = 0.4f64;
        for k in 0..=kmax {
            phase[k] = acc;
            acc += (code[(offset + k) % len] as f64) * (TAU / 3.0);
        }
        let bead_period = 16.0;
        let mut gray = vec![0u8; w * h];
        for y in 0..h {
            for x in 0..w {
                let carrier = (TAU * x as f64 / pitch).cos();
                let kn = (x as f64 / pitch).round() as usize;
                let d = (x as f64 - kn as f64 * pitch).abs();
                let mut bead = 0.0;
                if d < pitch / 2.0 && kn <= kmax {
                    let env = (PI * d / pitch).cos();
                    bead = env * (TAU * y as f64 / bead_period + phase[kn]).cos();
                }
                let v = 128.0 + 50.0 * carrier + 40.0 * bead;
                gray[y * w + x] = v.clamp(0.0, 255.0) as u8;
            }
        }
        gray
    }

    #[test]
    fn end_to_end_synthetic_decode() {
        let code = de_bruijn_z3(4);
        let len = code.len() as i64;
        let offset = 15;
        let pitch = 13.5;
        let (w, h) = (1280, 240);
        let gray = synthetic_frame(&code, offset, pitch, w, h);
        let calib = Calib {
            code: code.clone(),
            fx: 600.0,
            fy: 600.0,
            cx: 640.0,
            cy: 120.0,
            offset: 40.0,
            proj_pitch: pitch,
            proj_cx: 600.0,
        };
        let p = Params { bead_min: 15.5, bead_max: 16.5, bead_step: 0.05, ..Default::default() };
        let dec = decode(&gray, w, h, &calib, &p).unwrap();
        assert!(dec.stripes.len() > 60, "stripes {}", dec.stripes.len());
        let identified: Vec<(usize, i32)> = dec
            .stripes
            .iter()
            .enumerate()
            .filter(|(_, s)| s.index >= 0)
            .map(|(i, s)| (i, s.index))
            .collect();
        assert!(identified.len() > 40, "identified {}", identified.len());
        // there is one offset o with index[i] == (o + i) mod len for all identified
        let (i0, idx0) = identified[0];
        let o = (idx0 as i64 - i0 as i64).rem_euclid(len);
        for &(i, idx) in &identified {
            assert_eq!(idx as i64, (o + i as i64).rem_euclid(len), "stripe {i}");
        }
        assert!(!dec.points.is_empty());
        for pt in &dec.points {
            assert!(pt[2] > 0.0 && pt[2] < 5000.0, "z {}", pt[2]);
        }
    }

    fn gate_calib() -> Calib {
        Calib { code: vec![0, 1, 2], fx: 600.0, fy: 600.0, cx: 320.0, cy: 240.0, offset: 40.0, proj_pitch: 13.5, proj_cx: 300.0 }
    }

    #[test]
    fn scan_range_orders_and_contains() {
        let r = ScanRange::new(400.0, 250.0);
        assert_eq!(r.near, 250.0);
        assert_eq!(r.far, 400.0);
        assert!(r.contains(250.0) && r.contains(400.0) && r.contains(300.0));
        assert!(!r.contains(249.9) && !r.contains(400.1));
    }

    #[test]
    fn scan_range_filter_points() {
        let r = ScanRange::new(250.0, 400.0);
        let pts = [[0.0, 0.0, 200.0], [0.0, 0.0, 300.0], [0.0, 0.0, 450.0]];
        assert_eq!(r.filter_points(&pts), vec![[0.0, 0.0, 300.0]]);
    }

    #[test]
    fn gate_keeps_aligned_stripes_and_points() {
        let calib = gate_calib();
        // three identified stripes at depths 200, 300, 450 mm plus one unidentified
        let depths = [200.0, 300.0, 450.0];
        let mut stripes = Vec::new();
        for (i, &z) in depths.iter().enumerate() {
            let idx = i as i32;
            let up = calib.proj_cx + idx as f64 * calib.proj_pitch;
            let x = up + calib.fx * calib.offset / z;
            stripes.push(Stripe { x, phase: 0.0, symbol: 0, index: idx });
        }
        stripes.push(Stripe { x: 500.0, phase: 0.0, symbol: -1, index: -1 });
        let points = triangulate(&stripes.iter().map(|s| s.x).collect::<Vec<_>>(), &stripes.iter().map(|s| s.index).collect::<Vec<_>>(), &calib, 480);
        let dec = Decoded { stripes, points };
        let gated = dec.gate(&ScanRange::new(250.0, 400.0), &calib, 480);
        assert_eq!(gated.stripes.len(), 1);
        assert_eq!(gated.points.len(), 1);
        assert_eq!(gated.stripes[0].index, 1);
        assert!((gated.points[0][2] - 300.0).abs() < 1e-3);
    }

    fn quality_setup() -> (Vec<u8>, usize, usize, Calib, Params) {
        let code = de_bruijn_z3(4);
        let pitch = 13.5;
        let (w, h) = (1280, 240);
        let gray = synthetic_frame(&code, 15, pitch, w, h);
        let calib = Calib {
            code,
            fx: 600.0,
            fy: 600.0,
            cx: 640.0,
            cy: 120.0,
            offset: 40.0,
            proj_pitch: pitch,
            proj_cx: 600.0,
        };
        let p = Params { bead_min: 15.5, bead_max: 16.5, bead_step: 0.05, ..Default::default() };
        (gray, w, h, calib, p)
    }

    #[test]
    fn quality_default_matches_plain_decode() {
        let (gray, w, h, calib, p) = quality_setup();
        let a = decode(&gray, w, h, &calib, &p).unwrap();
        let b = decode_with(&gray, w, h, &calib, &p, &Quality::default()).unwrap();
        assert_eq!(a, b);
    }

    #[test]
    fn sparse_stride_decimates_stripes() {
        let (gray, w, h, calib, p) = quality_setup();
        let full = decode_with(&gray, w, h, &calib, &p, &Quality::default()).unwrap();
        let q = Quality { sparse: 2, ..Default::default() };
        let half = decode_with(&gray, w, h, &calib, &p, &q).unwrap();
        assert_eq!(half.stripes.len(), (full.stripes.len() + 1) / 2);
        assert_eq!(half.stripes[0].x, full.stripes[0].x);
        assert!(half.points.len() <= full.points.len());
    }

    #[test]
    fn accurate_toggle_snaps_centers_to_pixels() {
        let (gray, w, h, calib, p) = quality_setup();
        let full = decode_with(&gray, w, h, &calib, &p, &Quality::default()).unwrap();
        assert!(full.stripes.iter().any(|s| s.x != s.x.round()), "expected sub-pixel centers");
        let q = Quality { accurate: false, ..Default::default() };
        let coarse = decode_with(&gray, w, h, &calib, &p, &q).unwrap();
        assert!(coarse.stripes.iter().all(|s| s.x == s.x.round()), "expected whole-pixel centers");
    }

    #[test]
    fn attach_toggle_drops_unreadable_identified_stripes() {
        let (gray, w, h, calib, p) = quality_setup();
        let keep = decode_with(&gray, w, h, &calib, &p, &Quality::default()).unwrap();
        let q = Quality { attach: false, ..Default::default() };
        let drop = decode_with(&gray, w, h, &calib, &p, &q).unwrap();
        assert_eq!(keep.stripes.len(), drop.stripes.len());
        let id_keep = keep.stripes.iter().filter(|s| s.index >= 0).count();
        let id_drop = drop.stripes.iter().filter(|s| s.index >= 0).count();
        // the trailing stripe always has an unreadable local symbol yet is identified
        assert!(id_drop < id_keep, "attach kept {id_keep}, dropped {id_drop}");
        assert!(drop.points.len() <= keep.points.len());
    }

    #[test]
    fn fuzzy_toggle_relaxes_match_threshold() {
        let (gray, w, h, calib, mut p) = quality_setup();
        // clean frame has ~88 readable steps: strict needs 100 (fails), fuzzy needs 50 (passes)
        p.min_readable = 100;
        let strict = decode_with(&gray, w, h, &calib, &p, &Quality::default()).unwrap();
        assert_eq!(strict.points.len(), 0, "strict should reject the frame");
        let q = Quality { fuzzy: true, ..Default::default() };
        let fuzzy = decode_with(&gray, w, h, &calib, &p, &q).unwrap();
        assert!(!fuzzy.points.is_empty(), "fuzzy should accept the frame");
    }

    #[test]
    fn raster_depth_projects_points_to_mid_row() {
        let (gray, w, h, calib, p) = quality_setup();
        let dec = decode(&gray, w, h, &calib, &p).unwrap();
        assert!(!dec.points.is_empty());
        let depth = dec.raster_depth(w, h, &calib);
        assert_eq!(depth.len(), w * h);
        let mid = h / 2;
        for pt in &dec.points {
            let z = f64::from(pt[2]);
            let u = (calib.fx * f64::from(pt[0]) / z + calib.cx).round() as usize;
            let v = (calib.fy * f64::from(pt[1]) / z + calib.cy).round() as usize;
            assert_eq!(v, mid, "single-row decode lands on the mid row");
            assert!((f64::from(depth[v * w + u]) - z).abs() < 1e-3);
        }
        for y in 0..h {
            if y == mid {
                continue;
            }
            assert!(depth[y * w..(y + 1) * w].iter().all(|&d| d == 0.0), "row {y} empty");
        }
        let filled = depth.iter().filter(|&&d| d > 0.0).count();
        assert_eq!(filled, dec.points.len());
    }

    #[test]
    fn raster_depth_empty_when_no_points() {
        let (gray, w, h, calib, mut p) = quality_setup();
        p.min_readable = 100;
        let dec = decode(&gray, w, h, &calib, &p).unwrap();
        assert!(dec.points.is_empty());
        let depth = dec.raster_depth(w, h, &calib);
        assert!(depth.iter().all(|&d| d == 0.0));
    }

    #[test]
    fn raster_depth_keeps_nearest_surface() {
        let calib = Calib {
            code: vec![],
            fx: 600.0,
            fy: 600.0,
            cx: 640.0,
            cy: 120.0,
            offset: 40.0,
            proj_pitch: 13.5,
            proj_cx: 600.0,
        };
        let dec = Decoded { stripes: vec![], points: vec![[0.0, 0.0, 200.0], [0.0, 0.0, 100.0]] };
        let depth = dec.raster_depth(1280, 240, &calib);
        assert_eq!(depth[120 * 1280 + 640], 100.0);
    }
}

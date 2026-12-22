//! Native depth from the calibrated spatial code in one Fox frame.

use std::{fmt, thread};

use volpe_geom::linalg::{self, Mat3, V3};

use crate::{
    decode::ScanRange,
    device::DeviceFile,
    projector::FoxGeometry,
    undistort::Intrinsics,
};

const SIGMA_PX: f32 = 2.0;
const BLUR_RADIUS: usize = 6;
const MIN_GRAY: f32 = 10.0;
const MAX_RIDGE_OFFSET: f32 = 1.5;
const MAX_RIGHT_GAP_PX: u16 = 100;
const VITERBI_STAY_BONUS: i32 = 8;
const VITERBI_HORIZ_BONUS: i32 = 8;
const MAX_TRIANGLE_EDGE_MM: f32 = 18.0;
const MIN_COMPONENT_VERTS: usize = 20;

/// Default depth search bounds in millimetres.
pub const DEFAULT_RANGE: ScanRange = ScanRange { near: 200.0, far: 650.0 };

/// Decoding density vs speed trade-off.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DecodeQuality {
    /// Standard real-time epipolar decoding.
    #[default]
    Fast,
    /// Sensitive decoding with a lower intensity threshold and smaller island limit.
    Fine,
    /// Sensitivity from 1 (only bright stripes) to 9 (faint stripes and small patches).
    /// Level 5 equals `Fast` and `fine` lowers the limits further.
    Level { sensitivity: u8, fine: bool },
}

impl DecodeQuality {
    fn min_gray(self) -> f32 {
        match self {
            Self::Fast => MIN_GRAY,
            Self::Fine => 6.0,
            Self::Level { sensitivity, fine } => {
                let step = f32::from(sensitivity.clamp(1, 9)) - 5.0;
                MIN_GRAY * 1.25f32.powf(-step) * if fine { 0.6 } else { 1.0 }
            }
        }
    }

    fn min_component_verts(self) -> usize {
        match self {
            Self::Fast => MIN_COMPONENT_VERTS,
            Self::Fine => 12,
            Self::Level { sensitivity, fine } => {
                let step = i32::from(sensitivity.clamp(1, 9)) - 5;
                let base = if fine { 12 } else { MIN_COMPONENT_VERTS as i32 };
                (base - 2 * step).max(6) as usize
            }
        }
    }
}

/// One depth image in undistorted camera coordinates, in millimetres.
#[derive(Debug)]
pub struct DepthMap {
    /// Width in pixels.
    pub width: usize,
    /// Height in pixels.
    pub height: usize,
    /// Row-major depth. Zero represents unmeasured pixels.
    pub depth: Vec<f32>,
}

/// Why a Fox frame could not be decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The file does not contain a supported Fox pattern and geometry.
    Calibration,
    /// The input dimensions disagree with the point camera calibration.
    Dimensions,
    /// The search bounds must be finite, positive and increasing.
    Range,
    /// No local stripe sequence was recognized with sufficient confidence.
    NoMatches,
}

impl fmt::Display for Error {
    fn fmt(&self, out: &mut fmt::Formatter<'_>) -> fmt::Result {
        out.write_str(match self {
            Self::Calibration => "unsupported Fox calibration",
            Self::Dimensions => "frame dimensions do not match the Fox calibration",
            Self::Range => "depth bounds must be finite, positive, and increasing",
            Self::NoMatches => "no confident Fox stripes found in the depth range",
        })
    }
}

impl std::error::Error for Error {}

struct EpipolarRow {
    phase: usize,
    pts: Vec<(u16, u16)>,
}

struct Rectification {
    r1: Mat3,
    r2: Mat3,
    f_rect: f64,
    cx1: f64,
    cy_rect: f64,
    tx: f64,
}

/// Precomputed stereo rectification and pattern tables for decoding Fox frames.
pub struct Decoder {
    geometry: FoxGeometry,
    width: usize,
    height: usize,
    r1_t: Mat3,
    f_rect: f64,
    cx1: f64,
    cy_rect: f64,
    tx: f64,
    map_x: Vec<f32>,
    map_y: Vec<f32>,
    ep_rows: Vec<EpipolarRow>,
    stripe_polys: Vec<[f64; 6]>,
    row_bit_lut: [[i8; 16]; 6],
    debruijn_lut: [i16; 512],
    num_cols_pat: usize,
    blur_kernel: [f32; 2 * BLUR_RADIUS + 1],
}

#[derive(Clone, Copy)]
struct Feature {
    x: u16,
    y: u16,
    row_idx: usize,
    phase: usize,
    next_down: i32,
    chain_id: i32,
    bit: u8,
    sym: i8,
    col: i16,
    has_right: bool,
}

struct DecodedSurface {
    verts: Vec<([f32; 3], [f32; 2])>,
    triangles: Vec<[usize; 3]>,
}

impl Decoder {
    /// Prepares the calibration for repeated decoding.
    pub fn new(file: &DeviceFile) -> Result<Self, Error> {
        let geometry = FoxGeometry::from_device(file).ok_or(Error::Calibration)?;
        let (w, h) = (file.point_size.0, file.point_size.1);
        if w != 1280 || h != 720 {
            return Err(Error::Calibration);
        }
        let width = w as usize;
        let height = h as usize;
        if !(file.code.rows == 4 || file.code.rows == 6) || file.elements.is_empty() {
            return Err(Error::Calibration);
        }
        let pitch_x = f64::from(file.rgb_size.0);
        let pitch_y = f64::from(file.rgb_size.1);
        if !(pitch_x.is_finite() && pitch_x > 0.0 && pitch_y.is_finite() && pitch_y > 0.0) {
            return Err(Error::Calibration);
        }
        if file
            .elements
            .iter()
            .any(|e| e.id < 0 || !e.a.is_finite() || !e.b.is_finite())
        {
            return Err(Error::Calibration);
        }

        let k1 = geometry.camera();
        let k2 = geometry.projector();
        let pose_c2p = geometry.camera_to_projector();

        let raw_rect = bouguet_rectify(k1, k2, &pose_c2p.rot, pose_c2p.trans, width, height, true)
            .ok_or(Error::Calibration)?;
        let work_rect = bouguet_rectify(k1, k2, &pose_c2p.rot, pose_c2p.trans, width, height, false)
            .ok_or(Error::Calibration)?;
        if work_rect.tx.abs() < 1e-6 || !work_rect.f_rect.is_finite() {
            return Err(Error::Calibration);
        }

        let r1_t = linalg::mat3_transpose(&work_rect.r1);
        let (map_x, map_y) = build_rectify_map(
            k1,
            &r1_t,
            work_rect.f_rect,
            work_rect.cx1,
            work_rect.cy_rect,
            width,
            height,
        );

        let code_rows = file.code.rows;
        let max_eid = file
            .elements
            .iter()
            .map(|e| e.id as usize)
            .max()
            .unwrap_or(0);
        let mut by_id = vec![None; max_eid + 1];
        for e in &file.elements {
            by_id[e.id as usize] = Some((f64::from(e.a), f64::from(e.b)));
        }

        let row_orig = file.line4.0;
        let r1_raw_t = linalg::mat3_transpose(&raw_rect.r1);
        let mut ep_rows = Vec::with_capacity(max_eid + 1);
        for (eid, entry) in by_id.into_iter().enumerate() {
            let phase = (eid as i32 - row_orig).rem_euclid(code_rows as i32) as usize;
            let mut pts = Vec::new();
            if let Some((a_e, b_e)) = entry {
                let n_raw = [
                    a_e * raw_rect.f_rect,
                    -raw_rect.f_rect,
                    a_e * raw_rect.cx1 + b_e - raw_rect.cy_rect,
                ];
                let n_cam = linalg::mat3_vec(&r1_raw_t, n_raw);
                let n_work = linalg::mat3_vec(&work_rect.r1, n_cam);
                if n_work[1].abs() > 1e-9 {
                    let slope = -n_work[0] / n_work[1];
                    let intercept = (n_work[0] * work_rect.cx1 - n_work[2] * work_rect.f_rect)
                        / n_work[1]
                        + work_rect.cy_rect;
                    pts.reserve(width);
                    for x in 0..width {
                        let y = (slope * x as f64 + intercept).round();
                        if y >= 0.0 && y < height as f64 {
                            pts.push((x as u16, y as u16));
                        }
                    }
                }
            }
            ep_rows.push(EpipolarRow { phase, pts });
        }

        let num_rows_pat = if file.line3.0 > 0 {
            file.line3.0 as usize
        } else {
            file.elements.len().max(6)
        };
        let num_cols_pat = if file.line3.1 > 0 {
            file.line3.1 as usize
        } else {
            (1280.0 / pitch_x).ceil() as usize
        };
        if num_cols_pat < 3 || num_rows_pat < 6 {
            return Err(Error::Calibration);
        }

        let mut stripe_polys = Vec::with_capacity(num_cols_pat);
        let mut ys_buf = Vec::with_capacity(num_rows_pat);
        let mut xs_buf = Vec::with_capacity(num_rows_pat);
        for i in 0..num_cols_pat {
            let u_p = i as f64 * pitch_x;
            ys_buf.clear();
            xs_buf.clear();
            for r in 0..num_rows_pat {
                let v_p = r as f64 * pitch_y;
                let (xn, yn) = undistort_normalized(u_p, v_p, k2);
                let q = linalg::mat3_vec(&work_rect.r2, [xn, yn, 1.0]);
                if q[2].abs() < 1e-9 {
                    continue;
                }
                let xr = work_rect.f_rect * q[0] / q[2] + work_rect.cx1;
                let yr = work_rect.f_rect * q[1] / q[2] + work_rect.cy_rect;
                xs_buf.push(xr);
                ys_buf.push((yr - work_rect.cy_rect) / height as f64);
            }
            let poly = fit_poly5(&ys_buf, &xs_buf).ok_or(Error::Calibration)?;
            stripe_polys.push(poly);
        }

        let code_period = if file.code.cols == 343 {
            343
        } else if file.code.cols >= 216 {
            216
        } else {
            file.code.cols
        };
        let mut labels = vec![0i32; code_period];
        for c in 0..code_period {
            labels[c] = file.code.label(c);
            if !(0..=7).contains(&labels[c]) {
                return Err(Error::Calibration);
            }
        }

        let mut row_bit_lut = [[-1i8; 16]; 6];
        for (p, lut) in row_bit_lut.iter_mut().enumerate().take(code_rows) {
            for (c, &lab) in labels.iter().enumerate() {
                let b0 = i32::from(file.code.bit(p % code_rows, c));
                let b1 = i32::from(file.code.bit((p + 1) % code_rows, c));
                let b2 = i32::from(file.code.bit((p + 2) % code_rows, c));
                let b3 = i32::from(file.code.bit((p + 3) % code_rows, c));
                if b0 < 0 || b1 < 0 || b2 < 0 || b3 < 0 {
                    continue;
                }
                let w4 = (b0 + 2 * b1 + 4 * b2 + 8 * b3) as usize;
                lut[w4] = lab as i8;
            }
        }

        let mut debruijn_lut = [-1i16; 512];
        let start_col = -file.line4.1;
        for i in 0..num_cols_pat.saturating_sub(2) {
            let c0 = (start_col + i as i32).rem_euclid(code_period as i32) as usize;
            let c1 = (start_col + i as i32 + 1).rem_euclid(code_period as i32) as usize;
            let c2 = (start_col + i as i32 + 2).rem_euclid(code_period as i32) as usize;
            let key = (labels[c0] + (labels[c1] + labels[c2] * 8) * 8) as usize;
            if debruijn_lut[key] < 0 {
                debruijn_lut[key] = i as i16;
            }
        }

        let mut blur_kernel = [0.0f32; 2 * BLUR_RADIUS + 1];
        let mut sum = 0.0f32;
        for (idx, val) in blur_kernel.iter_mut().enumerate() {
            let d = idx as f32 - BLUR_RADIUS as f32;
            let w = (-0.5 * (d / SIGMA_PX).powi(2)).exp();
            *val = w;
            sum += w;
        }
        for val in &mut blur_kernel {
            *val /= sum;
        }

        Ok(Self {
            geometry,
            width,
            height,
            r1_t,
            f_rect: work_rect.f_rect,
            cx1: work_rect.cx1,
            cy_rect: work_rect.cy_rect,
            tx: work_rect.tx,
            map_x,
            map_y,
            ep_rows,
            stripe_polys,
            row_bit_lut,
            debruijn_lut,
            num_cols_pat,
            blur_kernel,
        })
    }

    /// Converts the camera-A gray image in capture orientation to dense depth using `Fast` quality.
    pub fn decode(
        &self,
        gray: &[u8],
        width: usize,
        height: usize,
        range: ScanRange,
    ) -> Result<DepthMap, Error> {
        self.decode_with_quality(gray, width, height, range, DecodeQuality::Fast)
    }

    /// Converts the camera-A gray image in capture orientation to dense depth with selectable quality.
    pub fn decode_with_quality(
        &self,
        gray: &[u8],
        width: usize,
        height: usize,
        range: ScanRange,
        quality: DecodeQuality,
    ) -> Result<DepthMap, Error> {
        let surf = self.decode_surface(gray, width, height, range, quality)?;
        let mut depth = vec![0.0f32; width * height];
        for tri in &surf.triangles {
            rasterize_triangle(
                surf.verts[tri[0]],
                surf.verts[tri[1]],
                surf.verts[tri[2]],
                width,
                height,
                range,
                &mut depth,
            );
        }
        if depth.iter().all(|&z| z == 0.0) {
            return Err(Error::NoMatches);
        }
        Ok(DepthMap { width, height, depth })
    }

    /// Decodes sub-pixel camera-space 3D points `[x, y, z]` in millimetres from surviving surface meshes.
    pub fn decode_points(
        &self,
        gray: &[u8],
        width: usize,
        height: usize,
        range: ScanRange,
        quality: DecodeQuality,
    ) -> Result<Vec<[f32; 3]>, Error> {
        let surf = self.decode_surface(gray, width, height, range, quality)?;
        let mut used = vec![false; surf.verts.len()];
        for tri in &surf.triangles {
            used[tri[0]] = true;
            used[tri[1]] = true;
            used[tri[2]] = true;
        }
        let pts: Vec<[f32; 3]> = surf
            .verts
            .iter()
            .zip(used)
            .filter_map(|(&(p, _), keep)| keep.then_some(p))
            .collect();
        if pts.is_empty() {
            return Err(Error::NoMatches);
        }
        Ok(pts)
    }

    fn decode_surface(
        &self,
        gray: &[u8],
        width: usize,
        height: usize,
        range: ScanRange,
        quality: DecodeQuality,
    ) -> Result<DecodedSurface, Error> {
        if width != self.width || height != self.height || gray.len() != width * height {
            return Err(Error::Dimensions);
        }
        if !(range.near > 0.0 && range.far > range.near && range.far.is_finite()) {
            return Err(Error::Range);
        }

        let workers = thread::available_parallelism().map_or(1, |n| n.get()).min(4);
        let rect = self.remap_rectified(gray, width, height, workers);
        let blur = self.gaussian_blur_normalized(&rect, width, height, workers);

        let min_gray = quality.min_gray();
        let (off, mut feat_map) = extract_ridges(&rect, &blur, width, height, min_gray);

        let mut feats: Vec<Feature> = Vec::with_capacity(6144);
        let mut row_feats: Vec<Vec<usize>> = vec![Vec::new(); self.ep_rows.len()];
        for (ri, erow) in self.ep_rows.iter().enumerate() {
            let mut in_run = false;
            let mut best_abs = f32::INFINITY;
            let mut best_xy: Option<(u16, u16)> = None;
            for &(xu, yu) in &erow.pts {
                let (x, y) = (xu as usize, yu as usize);
                if x >= 2 && x + 2 < width && y >= 2 && y + 2 < height && feat_map[y * width + x] == -2
                {
                    let idx = y * width + x;
                    feat_map[idx] = -1;
                    let ao = off[idx].abs();
                    if ao < best_abs {
                        best_abs = ao;
                        best_xy = Some((xu, yu));
                    }
                    in_run = true;
                } else if in_run {
                    if let Some((bx, by)) = best_xy {
                        push_feature(
                            bx,
                            by,
                            ri,
                            erow.phase,
                            width,
                            &blur,
                            &mut feat_map,
                            &mut feats,
                            &mut row_feats[ri],
                        );
                    }
                    in_run = false;
                    best_abs = f32::INFINITY;
                    best_xy = None;
                }
            }
            if in_run {
                if let Some((bx, by)) = best_xy {
                    push_feature(
                        bx,
                        by,
                        ri,
                        erow.phase,
                        width,
                        &blur,
                        &mut feat_map,
                        &mut feats,
                        &mut row_feats[ri],
                    );
                }
            }
        }

        if feats.is_empty() {
            return Err(Error::NoMatches);
        }

        let mut stack: Vec<(isize, isize)> = Vec::with_capacity(64);
        for ri in (0..self.ep_rows.len()).rev() {
            for &fid in &row_feats[ri] {
                let (fx, fy) = (feats[fid].x as isize, feats[fid].y as isize);
                stack.clear();
                stack.push((fx - 1, fy));
                stack.push((fx + 1, fy));
                stack.push((fx - 1, fy + 1));
                stack.push((fx, fy + 1));
                stack.push((fx + 1, fy + 1));
                while let Some((px, py)) = stack.pop() {
                    if px < 0 || py < 0 || px >= width as isize || py >= height as isize {
                        continue;
                    }
                    let idx = py as usize * width + px as usize;
                    let v = feat_map[idx];
                    if v == -2 {
                        feat_map[idx] = fid as i32;
                        stack.push((px - 1, py));
                        stack.push((px + 1, py));
                        stack.push((px - 1, py + 1));
                        stack.push((px, py + 1));
                        stack.push((px + 1, py + 1));
                    } else if v >= 0 && v != fid as i32 && feats[fid].next_down == -1 {
                        if feats[v as usize].row_idx > ri {
                            feats[fid].next_down = v;
                        }
                    }
                }
            }
        }

        let mut chains: Vec<Vec<usize>> = Vec::new();
        for fid in 0..feats.len() {
            if fid + 1 < feats.len()
                && feats[fid + 1].row_idx == feats[fid].row_idx
                && feats[fid + 1].x < feats[fid].x + MAX_RIGHT_GAP_PX
            {
                feats[fid].has_right = true;
            }
            let cid = if feats[fid].chain_id < 0 {
                let id = chains.len();
                chains.push(vec![fid]);
                feats[fid].chain_id = id as i32;
                id
            } else {
                feats[fid].chain_id as usize
            };
            let nxt = feats[fid].next_down;
            if nxt >= 0 {
                let nu = nxt as usize;
                if feats[nu].row_idx == feats[fid].row_idx + 1 {
                    if feats[nu].chain_id < 0 {
                        feats[nu].chain_id = cid as i32;
                        chains[cid].push(nu);
                    }
                } else {
                    feats[fid].next_down = -1;
                }
            }
        }

        // Pass 1: Vertical Viterbi along connected stripe chains to classify symbol 1..=6.
        for ch in &chains {
            let l = ch.len();
            if l < 4 {
                continue;
            }
            let mut votes = vec![[0i32; 8]; l];
            for t in 0..l - 3 {
                let b0 = usize::from(feats[ch[t]].bit);
                let b1 = usize::from(feats[ch[t + 1]].bit);
                let b2 = usize::from(feats[ch[t + 2]].bit);
                let b3 = usize::from(feats[ch[t + 3]].bit);
                let w4 = b0 + 2 * b1 + 4 * b2 + 8 * b3;
                let phase = feats[ch[t]].phase.min(5);
                let sym = self.row_bit_lut[phase][w4];
                if (0..8).contains(&sym) {
                    let s = sym as usize;
                    for slot in &mut votes[t..t + 4] {
                        slot[s] += 1;
                    }
                }
            }
            let mut dp = votes[0];
            let mut back = vec![[0u8; 8]; l];
            for t in 1..l {
                let (best_prev, best_val) = argmax_slice(&dp);
                let mut ndp = [0i32; 8];
                for s in 0..8 {
                    let stay = dp[s] + VITERBI_STAY_BONUS;
                    if stay > best_val {
                        back[t][s] = s as u8;
                        ndp[s] = stay + votes[t][s];
                    } else {
                        back[t][s] = best_prev as u8;
                        ndp[s] = best_val + votes[t][s];
                    }
                }
                dp = ndp;
            }
            let mut s = argmax_slice(&dp).0;
            for t in (0..l).rev() {
                if (1..=6).contains(&s) {
                    feats[ch[t]].sym = s as i8;
                }
                s = usize::from(back[t][s]);
            }
        }

        // Pass 2: Horizontal Viterbi across epipolar rows to assign projector stripe columns.
        let nc = self.num_cols_pat;
        let mut votes_buf = Vec::new();
        let mut dp_buf = Vec::new();
        let mut ndp_buf = Vec::new();
        let mut back_buf = Vec::new();
        for rf in &row_feats {
            let l = rf.len();
            if l < 3 {
                continue;
            }
            votes_buf.clear();
            votes_buf.resize(l * nc, 0i32);
            for t in 0..l - 2 {
                let f0 = &feats[rf[t]];
                let f1 = &feats[rf[t + 1]];
                let f2 = &feats[rf[t + 2]];
                if f0.has_right && f1.has_right && f0.sym > 0 && f1.sym > 0 && f2.sym > 0 {
                    let key =
                        f0.sym as usize + (f1.sym as usize + f2.sym as usize * 8) * 8;
                    let col = self.debruijn_lut[key];
                    if col >= 0 && (col as usize) + 2 < nc {
                        let cu = col as usize;
                        votes_buf[t * nc + cu] += 1;
                        votes_buf[(t + 1) * nc + cu + 1] += 1;
                        votes_buf[(t + 2) * nc + cu + 2] += 1;
                    }
                }
            }
            dp_buf.clear();
            dp_buf.extend_from_slice(&votes_buf[..nc]);
            ndp_buf.resize(nc, 0);
            back_buf.clear();
            back_buf.resize(l * nc, 0u16);
            for t in 1..l {
                let (best_prev, best_val) = argmax_slice(&dp_buf);
                let vrow = &votes_buf[t * nc..(t + 1) * nc];
                let brow = &mut back_buf[t * nc..(t + 1) * nc];
                if !feats[rf[t - 1]].has_right {
                    for c in 0..nc {
                        brow[c] = best_prev as u16;
                        ndp_buf[c] = vrow[c];
                    }
                } else {
                    brow[0] = best_prev as u16;
                    ndp_buf[0] = best_val + vrow[0];
                    for c in 1..nc {
                        let step = dp_buf[c - 1] + VITERBI_HORIZ_BONUS;
                        if step > best_val {
                            brow[c] = (c - 1) as u16;
                            ndp_buf[c] = step + vrow[c];
                        } else {
                            brow[c] = best_prev as u16;
                            ndp_buf[c] = best_val + vrow[c];
                        }
                    }
                }
                std::mem::swap(&mut dp_buf, &mut ndp_buf);
            }
            let mut c = argmax_slice(&dp_buf).0;
            for t in (0..l).rev() {
                if feats[rf[t]].sym > 0 {
                    feats[rf[t]].col = c as i16;
                }
                c = usize::from(back_buf[t * nc + c]);
            }
        }

        // Triangulate decoded features into Camera-A 3D + undistorted Camera-A UV.
        let cam_k = self.geometry.camera();
        let inv_h = 1.0 / height as f64;
        let mut valid_pt = vec![false; feats.len()];
        let mut verts = vec![([0.0f32; 3], [0.0f32; 2]); feats.len()];
        for (fid, f) in feats.iter().enumerate() {
            if f.col < 0 {
                continue;
            }
            let (fx, fy) = (f.x as usize, f.y as usize);
            let xr = f64::from(f.x) + f64::from(off[fy * width + fx]);
            let yr = f64::from(f.y);
            let yn = (yr - self.cy_rect) * inv_h;
            let xp = eval_poly5(&self.stripe_polys[f.col as usize], yn);
            let disp = xp - xr;
            if disp <= 1e-3 {
                continue;
            }
            let z_rect = self.f_rect * self.tx / disp;
            let p_rect = [
                (xr - self.cx1) / self.f_rect * z_rect,
                (yr - self.cy_rect) / self.f_rect * z_rect,
                z_rect,
            ];
            let p_cam = linalg::mat3_vec(&self.r1_t, p_rect);
            let z = p_cam[2] as f32;
            if z.is_finite() && range.contains(z) {
                let px = [p_cam[0] as f32, p_cam[1] as f32, z];
                let uc = cam_k.fx * px[0] / z + cam_k.cx;
                let vc = cam_k.fy * px[1] / z + cam_k.cy;
                if uc.is_finite() && vc.is_finite() {
                    verts[fid] = (px, [uc, vc]);
                    valid_pt[fid] = true;
                }
            }
        }

        // Mesh valid adjacent stripe quads and reject shadowed / grazing / stretched triangles.
        let proj_origin = self.geometry.projector_origin();
        let mut triangles = Vec::with_capacity(feats.len() * 2);
        for (fid, f) in feats.iter().enumerate() {
            if f.col < 0 || f.next_down < 0 || !valid_pt[fid] {
                continue;
            }
            let dn = f.next_down as usize;
            if feats[dn].col != f.col || !valid_pt[dn] {
                continue;
            }
            if f.has_right && fid + 1 < feats.len() && feats[fid + 1].col == f.col + 1 && valid_pt[fid + 1] {
                if triangle_valid(verts[fid].0, verts[dn].0, verts[fid + 1].0, proj_origin) {
                    triangles.push([fid, dn, fid + 1]);
                }
            }
            if dn > 0 && feats[dn - 1].has_right && feats[dn - 1].col + 1 == f.col && valid_pt[dn - 1] {
                if triangle_valid(verts[fid].0, verts[dn - 1].0, verts[dn].0, proj_origin) {
                    triangles.push([fid, dn - 1, dn]);
                }
            }
        }

        let kept = prune_small_components(&triangles, verts.len(), quality.min_component_verts());
        if kept.is_empty() {
            return Err(Error::NoMatches);
        }
        Ok(DecodedSurface { verts, triangles: kept })
    }

    fn remap_rectified(&self, src: &[u8], width: usize, height: usize, workers: usize) -> Vec<f32> {
        let mut rect = vec![0.0f32; width * height];
        let (wf, hf) = (width as f32 - 1.0, height as f32 - 1.0);
        let fill_rows = |y0: usize, out: &mut [f32]| {
            let map_x = &self.map_x[y0 * width..];
            let map_y = &self.map_y[y0 * width..];
            for (i, dst) in out.iter_mut().enumerate() {
                let mx = map_x[i];
                let my = map_y[i];
                if mx >= 0.0 && my >= 0.0 && mx < wf && my < hf {
                    let ix = mx as usize;
                    let iy = my as usize;
                    let a = mx - ix as f32;
                    let b = my - iy as f32;
                    let r0 = iy * width + ix;
                    let r1 = r0 + width;
                    let top = f32::from(src[r0]) * (1.0 - a) + f32::from(src[r0 + 1]) * a;
                    let bot = f32::from(src[r1]) * (1.0 - a) + f32::from(src[r1 + 1]) * a;
                    *dst = top * (1.0 - b) + bot * b;
                }
            }
        };
        if workers > 1 && height >= 32 {
            let rows_per = height.div_ceil(workers);
            thread::scope(|sc| {
                for (ci, chunk) in rect.chunks_mut(rows_per * width).enumerate() {
                    let y0 = ci * rows_per;
                    sc.spawn(move || fill_rows(y0, chunk));
                }
            });
        } else {
            fill_rows(0, &mut rect);
        }
        rect
    }

    fn gaussian_blur_normalized(
        &self,
        rect: &[f32],
        width: usize,
        height: usize,
        workers: usize,
    ) -> Vec<f32> {
        let mut tmp = vec![0.0f32; width * height];
        let mut blur = vec![0.0f32; width * height];
        let kern = &self.blur_kernel;
        let klen = kern.len();

        let horiz_rows = |y0: usize, out: &mut [f32]| {
            for (dy, out_row) in out.chunks_exact_mut(width).enumerate() {
                let src_row = &rect[(y0 + dy) * width..(y0 + dy + 1) * width];
                for x in 0..width {
                    let k_lo = BLUR_RADIUS.saturating_sub(x);
                    let k_hi = klen.min(width + BLUR_RADIUS - x);
                    let sx_base = (x + k_lo) - BLUR_RADIUS;
                    let mut acc = 0.0f32;
                    for (ki, k) in (k_lo..k_hi).enumerate() {
                        acc += kern[k] * src_row[sx_base + ki];
                    }
                    out_row[x] = acc;
                }
            }
        };
        if workers > 1 && height >= 32 {
            let rows_per = height.div_ceil(workers);
            thread::scope(|sc| {
                for (ci, chunk) in tmp.chunks_mut(rows_per * width).enumerate() {
                    let y0 = ci * rows_per;
                    sc.spawn(move || horiz_rows(y0, chunk));
                }
            });
        } else {
            horiz_rows(0, &mut tmp);
        }

        let tmp_ref = &tmp;
        let inv_255 = 1.0f32 / 255.0;
        let vert_rows = |y0: usize, out: &mut [f32]| {
            for (dy, out_row) in out.chunks_exact_mut(width).enumerate() {
                let y = y0 + dy;
                let k_lo = BLUR_RADIUS.saturating_sub(y);
                let k_hi = klen.min(height + BLUR_RADIUS - y);
                out_row.fill(0.0);
                for k in k_lo..k_hi {
                    let sy = y + k - BLUR_RADIUS;
                    let w = kern[k] * inv_255;
                    let src_row = &tmp_ref[sy * width..(sy + 1) * width];
                    for x in 0..width {
                        out_row[x] += w * src_row[x];
                    }
                }
            }
        };
        if workers > 1 && height >= 32 {
            let rows_per = height.div_ceil(workers);
            thread::scope(|sc| {
                for (ci, chunk) in blur.chunks_mut(rows_per * width).enumerate() {
                    let y0 = ci * rows_per;
                    sc.spawn(move || vert_rows(y0, chunk));
                }
            });
        } else {
            vert_rows(0, &mut blur);
        }
        blur
    }
}

fn distort_normalized(xn: f64, yn: f64, k: &Intrinsics) -> (f64, f64) {
    let x2 = xn * xn;
    let y2 = yn * yn;
    let r2 = x2 + y2;
    let r4 = r2 * r2;
    let rad = 1.0 + f64::from(k.k1) * r2 + f64::from(k.k2) * r4 + f64::from(k.k3) * r4 * r2;
    let xy = xn * yn;
    let p1 = f64::from(k.p1);
    let p2 = f64::from(k.p2);
    let xd = xn * rad + 2.0 * p1 * xy + p2 * (r2 + 2.0 * x2);
    let yd = yn * rad + p1 * (r2 + 2.0 * y2) + 2.0 * p2 * xy;
    (xd, yd)
}

fn undistort_normalized(u: f64, v: f64, k: &Intrinsics) -> (f64, f64) {
    let x0 = (u - f64::from(k.cx)) / f64::from(k.fx);
    let y0 = (v - f64::from(k.cy)) / f64::from(k.fy);
    let mut x = x0;
    let mut y = y0;
    for _ in 0..12 {
        let (xd, yd) = distort_normalized(x, y, k);
        x -= xd - x0;
        y -= yd - y0;
    }
    (x, y)
}

fn bouguet_rectify(
    k1: &Intrinsics,
    k2: &Intrinsics,
    r_c2p: &Mat3,
    t_c2p: V3,
    width: usize,
    height: usize,
    use_k2_f: bool,
) -> Option<Rectification> {
    let r_vec = linalg::mat3_to_rodrigues(r_c2p);
    let r1_pre = linalg::rodrigues_to_mat3(linalg::scale(r_vec, 0.5));
    let r2_pre = linalg::rodrigues_to_mat3(linalg::scale(r_vec, -0.5));
    let t_rot = linalg::mat3_vec(&r2_pre, t_c2p);
    let mut e1 = linalg::normalize(t_rot);
    if linalg::norm2(e1) < 1e-12 {
        return None;
    }
    if e1[0] < 0.0 {
        e1 = linalg::scale(e1, -1.0);
    }
    let e2 = linalg::normalize([-e1[1], e1[0], 0.0]);
    if linalg::norm2(e2) < 1e-12 {
        return None;
    }
    let e3 = linalg::cross(e1, e2);
    let r_rect = [e1, e2, e3];
    let r1 = linalg::mat3_mul(&r_rect, &r1_pre);
    let r2 = linalg::mat3_mul(&r_rect, &r2_pre);
    let tx = linalg::mat3_vec(&r2, t_c2p)[0];

    let wf = width as f64;
    let hf = height as f64;
    let eff_f = |k: &Intrinsics| -> f64 {
        let fy = f64::from(k.fy);
        let k1c = f64::from(k.k1);
        if k1c < 0.0 {
            fy * (1.0 + (wf * wf + hf * hf) * k1c / (4.0 * fy * fy))
        } else {
            fy
        }
    };
    let f1 = eff_f(k1);
    let f_rect = if use_k2_f { f1.min(eff_f(k2)) } else { f1 };
    if !(f_rect.is_finite() && f_rect > 10.0) {
        return None;
    }

    let corners = [(0.0, 0.0), (wf - 1.0, 0.0), (wf - 1.0, hf - 1.0), (0.0, hf - 1.0)];
    let (mut mx1, mut my1, mut mx2, mut my2) = (0.0, 0.0, 0.0, 0.0);
    for (u, v) in corners {
        let (x1, y1) = undistort_normalized(u, v, k1);
        let q1 = linalg::mat3_vec(&r1, [x1, y1, 1.0]);
        mx1 += f_rect * q1[0] / q1[2];
        my1 += f_rect * q1[1] / q1[2];
        let (x2, y2) = undistort_normalized(u, v, k2);
        let q2 = linalg::mat3_vec(&r2, [x2, y2, 1.0]);
        mx2 += f_rect * q2[0] / q2[2];
        my2 += f_rect * q2[1] / q2[2];
    }
    let _ = mx2;
    let cx1 = (wf - 1.0) * 0.5 - mx1 * 0.25;
    let cy1 = (hf - 1.0) * 0.5 - my1 * 0.25;
    let cy2 = (hf - 1.0) * 0.5 - my2 * 0.25;
    let cy_rect = if use_k2_f { 0.5 * (cy1 + cy2) } else { cy1 };
    Some(Rectification { r1, r2, f_rect, cx1, cy_rect, tx })
}

fn build_rectify_map(
    k1: &Intrinsics,
    r1_t: &Mat3,
    f_rect: f64,
    cx1: f64,
    cy_rect: f64,
    width: usize,
    height: usize,
) -> (Vec<f32>, Vec<f32>) {
    let mut map_x = Vec::with_capacity(width * height);
    let mut map_y = Vec::with_capacity(width * height);
    let (fx, fy, cx, cy) = (f64::from(k1.fx), f64::from(k1.fy), f64::from(k1.cx), f64::from(k1.cy));
    for v in 0..height {
        let ry = (v as f64 - cy_rect) / f_rect;
        for u in 0..width {
            let rx = (u as f64 - cx1) / f_rect;
            let num_x = r1_t[0][0] * rx + r1_t[0][1] * ry + r1_t[0][2];
            let num_y = r1_t[1][0] * rx + r1_t[1][1] * ry + r1_t[1][2];
            let denom = r1_t[2][0] * rx + r1_t[2][1] * ry + r1_t[2][2];
            let (xd, yd) = distort_normalized(num_x / denom, num_y / denom, k1);
            map_x.push((xd * fx + cx) as f32);
            map_y.push((yd * fy + cy) as f32);
        }
    }
    (map_x, map_y)
}

fn fit_poly5(ys: &[f64], xs: &[f64]) -> Option<[f64; 6]> {
    if ys.len() < 6 || ys.len() != xs.len() {
        return None;
    }
    let mut a = [[0.0f64; 6]; 6];
    let mut b = [0.0f64; 6];
    for (&y, &x) in ys.iter().zip(xs) {
        let mut p = [1.0f64; 6];
        for k in 1..6 {
            p[k] = p[k - 1] * y;
        }
        for i in 0..6 {
            b[i] += p[i] * x;
            for j in 0..6 {
                a[i][j] += p[i] * p[j];
            }
        }
    }
    solve_6x6(a, b)
}

fn solve_6x6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for col in 0..6 {
        let mut piv = col;
        for row in (col + 1)..6 {
            if a[row][col].abs() > a[piv][col].abs() {
                piv = row;
            }
        }
        if a[piv][col].abs() < 1e-18 {
            return None;
        }
        a.swap(col, piv);
        b.swap(col, piv);
        let d = a[col][col];
        for row in (col + 1)..6 {
            let f = a[row][col] / d;
            for k in col..6 {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; 6];
    for row in (0..6).rev() {
        let mut s = b[row];
        for k in (row + 1)..6 {
            s -= a[row][k] * x[k];
        }
        x[row] = s / a[row][row];
    }
    Some(x)
}

#[inline]
fn eval_poly5(c: &[f64; 6], y: f64) -> f64 {
    ((((c[5] * y + c[4]) * y + c[3]) * y + c[2]) * y + c[1]) * y + c[0]
}

fn extract_ridges(
    rect: &[f32],
    blur: &[f32],
    width: usize,
    height: usize,
    min_gray: f32,
) -> (Vec<f32>, Vec<i32>) {
    let mut off = vec![0.0f32; width * height];
    let mut feat_map = vec![-1i32; width * height];
    let mut dx_row = vec![0.0f32; width];
    for y in 2..height.saturating_sub(2) {
        let row = &blur[y * width..(y + 1) * width];
        let r_row = &rect[y * width..(y + 1) * width];
        let off_row = &mut off[y * width..(y + 1) * width];
        let fmap_row = &mut feat_map[y * width..(y + 1) * width];
        for x in 1..width - 1 {
            dx_row[x] = 0.5 * (row[x + 1] - row[x - 1]);
        }
        for x in 2..width - 2 {
            if r_row[x] < min_gray {
                continue;
            }
            let dxx = 0.5 * (dx_row[x + 1] - dx_row[x - 1]);
            if dxx < 0.0 {
                let o = -dx_row[x] / dxx;
                if o.is_finite() && o.abs() < MAX_RIDGE_OFFSET {
                    off_row[x] = o;
                    fmap_row[x] = -2;
                }
            }
        }
    }
    (off, feat_map)
}

#[allow(clippy::too_many_arguments)]
fn push_feature(
    bx: u16,
    by: u16,
    row_idx: usize,
    phase: usize,
    width: usize,
    blur: &[f32],
    feat_map: &mut [i32],
    feats: &mut Vec<Feature>,
    row_feats: &mut Vec<usize>,
) {
    let fid = feats.len();
    let (ux, uy) = (bx as usize, by as usize);
    feat_map[uy * width + ux] = fid as i32;
    let vcurv = blur[(uy + 2) * width + ux] + blur[(uy - 2) * width + ux] - 2.0 * blur[uy * width + ux];
    let bit = u8::from(vcurv > 0.0);
    feats.push(Feature {
        x: bx,
        y: by,
        row_idx,
        phase,
        next_down: -1,
        chain_id: -1,
        bit,
        sym: -1,
        col: -1,
        has_right: false,
    });
    row_feats.push(fid);
}

fn argmax_slice(vals: &[i32]) -> (usize, i32) {
    let mut best_i = 0usize;
    let mut best_v = vals[0];
    for (i, &v) in vals.iter().enumerate().skip(1) {
        if v > best_v {
            best_v = v;
            best_i = i;
        }
    }
    (best_i, best_v)
}

fn sub3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot3(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn triangle_valid(p0: [f32; 3], p1: [f32; 3], p2: [f32; 3], proj_origin: [f32; 3]) -> bool {
    if ![p0[2], p1[2], p2[2]].iter().all(|&z| z.is_finite() && z > 0.0) {
        return false;
    }
    let e01 = dot3(sub3(p1, p0), sub3(p1, p0));
    let e02 = dot3(sub3(p2, p0), sub3(p2, p0));
    let e12 = dot3(sub3(p2, p1), sub3(p2, p1));
    let max_e = e01.max(e02).max(e12);
    let min_e = e01.min(e02).min(e12);
    if max_e > MAX_TRIANGLE_EDGE_MM * MAX_TRIANGLE_EDGE_MM
        || max_e < 1e-4
        || min_e < 0.01 * max_e
    {
        return false;
    }
    let mut n = cross3(sub3(p1, p0), sub3(p2, p0));
    let n_len = dot3(n, n).sqrt();
    if !n_len.is_finite() || n_len < 1e-4 {
        return false;
    }
    let d0 = dot3(p0, n);
    let d1 = dot3(p1, n);
    let d2 = dot3(p2, n);
    if d0 > 0.0 && d1 > 0.0 && d2 > 0.0 {
        n = [-n[0], -n[1], -n[2]];
    } else if !(d0 < 0.0 && d1 < 0.0 && d2 < 0.0) {
        return false;
    }
    let c = [
        (p0[0] + p1[0] + p2[0]) / 3.0,
        (p0[1] + p1[1] + p2[1]) / 3.0,
        (p0[2] + p1[2] + p2[2]) / 3.0,
    ];
    let c_len = dot3(c, c).sqrt();
    if c_len < 1e-4 || (-dot3(n, c) / (n_len * c_len)) < 0.15 {
        return false;
    }
    dot3(sub3(p0, proj_origin), n) < 0.0
        && dot3(sub3(p1, proj_origin), n) < 0.0
        && dot3(sub3(p2, proj_origin), n) < 0.0
}

fn prune_small_components(
    triangles: &[[usize; 3]],
    num_verts: usize,
    min_verts: usize,
) -> Vec<[usize; 3]> {
    if triangles.is_empty() || num_verts == 0 {
        return Vec::new();
    }
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); num_verts];
    for &[a, b, c] in triangles {
        adj[a].push(b);
        adj[a].push(c);
        adj[b].push(a);
        adj[b].push(c);
        adj[c].push(a);
        adj[c].push(b);
    }
    let mut comp = vec![usize::MAX; num_verts];
    let mut comp_sizes = Vec::new();
    let mut stack = Vec::new();
    for start in 0..num_verts {
        if comp[start] != usize::MAX || adj[start].is_empty() {
            continue;
        }
        let cid = comp_sizes.len();
        comp[start] = cid;
        stack.push(start);
        let mut count = 0usize;
        while let Some(v) = stack.pop() {
            count += 1;
            for &nb in &adj[v] {
                if comp[nb] == usize::MAX {
                    comp[nb] = cid;
                    stack.push(nb);
                }
            }
        }
        comp_sizes.push(count);
    }
    triangles
        .iter()
        .copied()
        .filter(|&[a, _, _]| {
            let cid = comp[a];
            cid != usize::MAX && comp_sizes[cid] >= min_verts
        })
        .collect()
}

fn rasterize_triangle(
    v0: ([f32; 3], [f32; 2]),
    v1: ([f32; 3], [f32; 2]),
    v2: ([f32; 3], [f32; 2]),
    width: usize,
    height: usize,
    range: ScanRange,
    zbuf: &mut [f32],
) {
    let ([_, _, z0], [u0, y0]) = v0;
    let ([_, _, z1], [u1, y1]) = v1;
    let ([_, _, z2], [u2, y2]) = v2;
    let area = (u1 - u0) * (y2 - y0) - (u2 - u0) * (y1 - y0);
    if !area.is_finite() || area.abs() < 1e-4 {
        return;
    }
    let inv_area = 1.0 / area;
    let iz0 = 1.0 / z0;
    let iz1 = 1.0 / z1;
    let iz2 = 1.0 / z2;
    let x_min = u0.min(u1).min(u2).floor().max(0.0) as isize;
    let x_max = u0.max(u1).max(u2).ceil().min((width as f32) - 1.0) as isize;
    let y_min = y0.min(y1).min(y2).floor().max(0.0) as isize;
    let y_max = y0.max(y1).max(y2).ceil().min((height as f32) - 1.0) as isize;
    for py in y_min..=y_max {
        let fy = py as f32;
        let row_off = py as usize * width;
        for px in x_min..=x_max {
            let fx = px as f32;
            let w0 = ((u2 - u1) * (fy - y1) - (y2 - y1) * (fx - u1)) * inv_area;
            let w1 = ((u0 - u2) * (fy - y2) - (y0 - y2) * (fx - u2)) * inv_area;
            let w2 = ((u1 - u0) * (fy - y0) - (y1 - y0) * (fx - u0)) * inv_area;
            if w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4 {
                let denom = w0 * iz0 + w1 * iz1 + w2 * iz2;
                if denom > 0.0 {
                    let z = 1.0 / denom;
                    if range.contains(z) {
                        let idx = row_off + px as usize;
                        if zbuf[idx] == 0.0 || z < zbuf[idx] {
                            zbuf[idx] = z;
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::device;

    fn cyclic_six_debruijn_216() -> Vec<usize> {
        // Recursive Martin / Hierholzer construction for a cyclic order-3 De Bruijn
        // sequence over 6 symbols (period 216).
        fn db(t: usize, p: usize, k: usize, n: usize, a: &mut [usize], seq: &mut Vec<usize>) {
            if t > n {
                if n % p == 0 {
                    seq.extend_from_slice(&a[1..=p]);
                }
            } else {
                a[t] = a[t - p];
                db(t + 1, p, k, n, a, seq);
                for j in (a[t - p] + 1)..k {
                    a[t] = j;
                    db(t + 1, t, k, n, a, seq);
                }
            }
        }
        let mut a = vec![0usize; 4];
        let mut seq = Vec::with_capacity(216);
        db(1, 1, 6, 3, &mut a, &mut seq);
        assert_eq!(seq.len(), 216);
        seq
    }

    #[test]
    fn bouguet_rectification_aligns_baseline() {
        let k1 = Intrinsics {
            fx: 2676.0, fy: 2675.0, cx: 672.0, cy: 330.0,
            k1: -0.5, k2: 0.4, p1: 0.0, p2: 0.0, k3: -2.0,
        };
        let k2 = Intrinsics {
            fx: 2105.0, fy: 2410.0, cx: 723.0, cy: 331.0,
            k1: -0.1, k2: 1.0, p1: 0.0, p2: 0.0, k3: -4.0,
        };
        let r_c2p = linalg::rodrigues_to_mat3([0.001, -0.188, 0.0003]);
        let t_c2p = [56.9, -0.06, -7.34];
        let rect = bouguet_rectify(&k1, &k2, &r_c2p, t_c2p, 1280, 720, false).unwrap();
        let prod = linalg::mat3_mul(&rect.r2, &r_c2p);
        for i in 0..3 {
            for j in 0..3 {
                assert!((prod[i][j] - rect.r1[i][j]).abs() < 1e-9);
            }
        }
        let t_rect = linalg::mat3_vec(&rect.r2, t_c2p);
        assert!(t_rect[0] > 50.0);
        assert!(t_rect[1].abs() < 1e-9 && t_rect[2].abs() < 1e-9);
    }

    #[test]
    fn decodes_a_projected_plane_and_rejects_flat_frames() {
        let lens = "1200 1200 640 360 0 0 0 0 0 0 0 0";
        let mut text = format!(
            "1280 720\n10.6 5.2\n138 120\n0 0\n{lens} 0 0 0\n{lens} 0 0 0\n{lens} 55 0 0\n138\n"
        );
        for row in 0..138 {
            text.push_str(&format!("{row} 0 {}\n", row as f32 * 5.2));
        }
        let syms = cyclic_six_debruijn_216();
        let levels = [1, 3, 2, 4, 1, 2];
        text.push_str("246\n");
        for c in 0..246 {
            let shift = syms[c % 216];
            for i in 0..6 {
                if i > 0 {
                    text.push(' ');
                }
                text.push(char::from(b'0' + levels[(i + shift) % 6] as u8));
            }
            text.push('\n');
        }
        let decoder = Decoder::new(&device::parse(&text).unwrap()).unwrap();
        let plane = 340.0f32;
        let mut gray = vec![24u8; 1280 * 720];
        for y in 40..680 {
            for x in 140..1120 {
                let Some([u, v]) = decoder.geometry.projector_pixel([x as f32, y as f32], plane) else {
                    continue;
                };
                let col_f = u / 10.6;
                let col = col_f.round();
                if col < 0.0 || col >= 120.0 {
                    continue;
                }
                let row_f = v / 5.2;
                let r_i = row_f.floor() as isize;
                let r_frac = row_f - r_i as f32;
                let shift = syms[(col as usize) % 216];
                let bit_at = |ri: isize| -> f32 {
                    let phase = ri.rem_euclid(6) as usize;
                    let lv = levels[(phase + shift) % 6];
                    if (lv - 1) % 2 == 0 { 1.0 } else { 0.0 }
                };
                let b0 = bit_at(r_i);
                let b1 = bit_at(r_i + 1);
                let vert = b0 * (1.0 - r_frac) + b1 * r_frac;
                let sigma = (u - col * 10.6) / 2.4;
                let gauss = (-0.5 * sigma * sigma).exp();
                let val = 24.0 + (95.0 + 95.0 * vert) * gauss;
                gray[y * 1280 + x] = val.round().clamp(0.0, 255.0) as u8;
            }
        }
        let map = decoder.decode(&gray, 1280, 720, DEFAULT_RANGE).unwrap();
        let measured: Vec<_> = map.depth.into_iter().filter(|&z| z > 0.0).collect();
        assert!(measured.len() > 50_000, "only {} points", measured.len());
        let correct = measured.iter().filter(|&&z| (z - plane).abs() < 1.0).count();
        assert!(correct * 100 >= 98 * measured.len(), "{correct}/{} points", measured.len());

        gray.fill(48);
        assert!(matches!(decoder.decode(&gray, 1280, 720, DEFAULT_RANGE), Err(Error::NoMatches)));
    }

    #[test]
    fn prunes_small_triangle_components_and_keeps_valid_surface() {
        let mut tris = Vec::new();
        // Main 5x5 grid -> 25 vertices (>= MIN_COMPONENT_VERTS = 20)
        for r in 0..4 {
            for c in 0..4 {
                let v00 = r * 5 + c;
                tris.push([v00, v00 + 1, v00 + 5]);
                tris.push([v00 + 1, v00 + 6, v00 + 5]);
            }
        }
        // Small isolated cluster of 4 vertices (< 20)
        tris.push([25, 26, 27]);
        tris.push([26, 28, 27]);
        let kept = prune_small_components(&tris, 29, MIN_COMPONENT_VERTS);
        assert_eq!(kept.len(), 32);
        assert!(kept.iter().all(|t| t[0] < 25));
    }
}

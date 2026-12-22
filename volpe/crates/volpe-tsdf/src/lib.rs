//! Truncated signed distance fusion of depth maps.
//!
//! Sparse volume made of 8x8x8 voxel blocks allocated along the observed rays.
//! Optional Gaussian observation weighting, per-voxel normal accumulation,
//! extracted-point cleanup and cached frame management.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

/// Small multiplicative hasher for integer block keys (much faster than the default SipHash).
#[derive(Default)]
struct KeyHasher(u64);

impl Hasher for KeyHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.write_u8(b);
        }
    }
    fn write_u8(&mut self, b: u8) {
        self.0 = (self.0.rotate_left(5) ^ u64::from(b)).wrapping_mul(0x51_7c_c1_b7_27_22_0a_95);
    }
    fn write_i32(&mut self, v: i32) {
        self.0 = (self.0.rotate_left(5) ^ (v as u32 as u64)).wrapping_mul(0x51_7c_c1_b7_27_22_0a_95);
    }
}

type BlockMap = HashMap<[i32; 3], Box<Block>, BuildHasherDefault<KeyHasher>>;

#[allow(clippy::all)]
pub mod mesh;

const BS: i32 = 8;
const BV: usize = (BS * BS * BS) as usize;

/// Pinhole intrinsics.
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
}

/// Rigid transform world -> camera, row major 4x4 (last row ignored).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose(pub [[f64; 4]; 4]);

impl Pose {
    /// Identity transform.
    pub fn identity() -> Self {
        let mut m = [[0.0; 4]; 4];
        for (i, r) in m.iter_mut().enumerate() {
            r[i] = 1.0;
        }
        Pose(m)
    }

    fn apply_f32(&self, p: [f32; 3]) -> [f32; 3] {
        let m = &self.0;
        let r = |i: usize| m[i][0] as f32 * p[0] + m[i][1] as f32 * p[1] + m[i][2] as f32 * p[2] + m[i][3] as f32;
        [r(0), r(1), r(2)]
    }

    fn apply_vec_f32(&self, v: [f32; 3]) -> [f32; 3] {
        let m = &self.0;
        let r = |i: usize| m[i][0] as f32 * v[0] + m[i][1] as f32 * v[1] + m[i][2] as f32 * v[2];
        [r(0), r(1), r(2)]
    }

    /// Inverse of a rigid transform (rotation transposed).
    pub fn inverse(&self) -> Pose {
        let m = &self.0;
        let mut r = [[0.0; 4]; 4];
        for i in 0..3 {
            for j in 0..3 {
                r[i][j] = m[j][i];
            }
        }
        for i in 0..3 {
            r[i][3] = -(r[i][0] * m[0][3] + r[i][1] * m[1][3] + r[i][2] * m[2][3]);
        }
        r[3][3] = 1.0;
        Pose(r)
    }
}

/// Depth map in millimetres.
#[derive(Debug, Clone, Copy)]
pub struct DepthImage<'a> {
    /// Width in pixels.
    pub width: usize,
    /// Height in pixels.
    pub height: usize,
    /// Depth values, row major.
    pub data: &'a [f32],
}

#[derive(Clone)]
struct Block {
    f: [f32; BV],
    w: [f32; BV],
    n: Option<Box<[[f32; BV]; 3]>>,
    c: Option<Box<[[f32; BV]; 3]>>,
    cw: Option<Box<[f32; BV]>>,
}

impl Block {
    fn new() -> Box<Block> {
        Box::new(Block {
            f: [0.0; BV],
            w: [0.0; BV],
            n: None,
            c: None,
            cw: None,
        })
    }
}

/// Extracted surface cloud with smooth normals and optional averaged RGB colors.
#[derive(Debug, Clone, Default)]
pub struct ExtractedSurface {
    /// Surface vertices in world coordinates.
    pub points: Vec<[f32; 3]>,
    /// Unit surface normals facing the camera.
    pub normals: Vec<[f32; 3]>,
    /// Averaged per-vertex RGB colors when color observations exist.
    pub colors: Vec<[u8; 3]>,
    /// Number of emitted vertices with direct color observations.
    pub colored_count: usize,
}

/// Owned copy of an integrated frame, kept for later removal or pose correction.
struct CachedFrame {
    k: Intrinsics,
    pose: Pose,
    width: usize,
    height: usize,
    depth: Vec<f32>,
    range: (f32, f32),
}

/// Sparse TSDF volume.
pub struct Tsdf {
    voxel: f32,
    trunc: f32,
    blocks: BlockMap,
    gaussian_weight: bool,
    compute_normals: bool,
    optimize_points: bool,
    cache: HashMap<u64, CachedFrame>,
}

fn block_of(i: [i32; 3]) -> ([i32; 3], usize) {
    let b = [i[0].div_euclid(BS), i[1].div_euclid(BS), i[2].div_euclid(BS)];
    let l = [i[0].rem_euclid(BS), i[1].rem_euclid(BS), i[2].rem_euclid(BS)];
    (b, ((l[2] * BS + l[1]) * BS + l[0]) as usize)
}

fn bilinear_depth(
    data: &[f32],
    w: usize,
    h: usize,
    u: f32,
    v: f32,
    range: (f32, f32),
    trunc: f32,
) -> Option<(f32, [(f32, f32); 4], usize, usize)> {
    let valid = |x: f32| x > range.0 && x < range.1;
    let (u0, v0) = (u.floor(), v.floor());
    let (a, b) = (u - u0, v - v0);
    let (iu, iv) = (u0 as usize, v0 as usize);
    let s = [
        (data[iv * w + iu], (1.0 - a) * (1.0 - b)),
        (data[iv * w + iu + 1], a * (1.0 - b)),
        (data[(iv + 1) * w + iu], (1.0 - a) * b),
        (data[(iv + 1) * w + iu + 1], a * b),
    ];
    let mut min_d = f32::INFINITY;
    let mut max_d = f32::NEG_INFINITY;
    let (mut num, mut den) = (0.0f32, 0.0f32);
    for (dv, wt) in s {
        if valid(dv) {
            min_d = min_d.min(dv);
            max_d = max_d.max(dv);
            num += wt * dv;
            den += wt;
        }
    }
    if den <= 0.0 {
        return None;
    }
    if max_d - min_d > trunc {
        let ru = (u.round() as usize).min(w - 1);
        let rv = (v.round() as usize).min(h - 1);
        let d = data[rv * w + ru];
        return valid(d).then_some((d, s, iu, iv));
    }
    let d = num / den;
    valid(d).then_some((d, s, iu, iv))
}

impl Tsdf {
    /// New empty volume with the given voxel size; truncation defaults to 8 voxels.
    pub fn new(voxel: f32) -> Self {
        assert!(voxel.is_finite() && voxel > 0.0, "voxel size must be finite and positive");
        Tsdf {
            voxel,
            trunc: 8.0 * voxel,
            blocks: BlockMap::default(),
            gaussian_weight: false,
            compute_normals: false,
            optimize_points: false,
            cache: HashMap::new(),
        }
    }

    /// Voxel size.
    pub fn voxel(&self) -> f32 {
        self.voxel
    }

    /// Truncation distance.
    pub fn truncation(&self) -> f32 {
        self.trunc
    }

    /// Sets the truncation distance.
    pub fn set_truncation(&mut self, t: f32) {
        assert!(t.is_finite() && t > 0.0, "truncation distance must be finite and positive");
        self.trunc = t;
    }

    /// Weights observations by a Gaussian of the truncated distance instead of the
    /// bilinear depth gradient. Deintegration must use the same mode as integration.
    pub fn set_gaussian_weight(&mut self, on: bool) {
        self.gaussian_weight = on;
    }

    /// Accumulates a per-voxel normal (running average of the direction toward the
    /// camera) while integrating; read it with `normal_at`.
    pub fn set_compute_normals(&mut self, on: bool) {
        self.compute_normals = on;
    }

    /// Merges extracted surface points closer than half a voxel.
    pub fn set_optimize_points(&mut self, on: bool) {
        self.optimize_points = on;
    }

    /// Removes every voxel and cached frame.
    pub fn reset(&mut self) {
        self.blocks.clear();
        self.cache.clear();
    }

    pub(crate) fn centre_of(&self, i: [i32; 3]) -> [f32; 3] {
        self.centre(i)
    }

    pub(crate) fn block_keys(&self) -> Vec<[i32; 3]> {
        self.blocks.keys().copied().collect()
    }

    fn centre(&self, i: [i32; 3]) -> [f32; 3] {
        [(i[0] as f32 + 0.5) * self.voxel, (i[1] as f32 + 0.5) * self.voxel, (i[2] as f32 + 0.5) * self.voxel]
    }

    /// Value and weight of voxel `i`, if allocated.
    pub fn voxel_at(&self, i: [i32; 3]) -> Option<(f32, f32)> {
        let (b, k) = block_of(i);
        self.blocks.get(&b).map(|bl| (bl.f[k], bl.w[k]))
    }

    /// Unit surface normal of voxel `i` (averaged direction toward the camera),
    /// when normal accumulation was enabled and the voxel has weight.
    pub fn normal_at(&self, i: [i32; 3]) -> Option<[f32; 3]> {
        let (b, k) = block_of(i);
        let bl = self.blocks.get(&b)?;
        if bl.w[k] <= 0.0 {
            return None;
        }
        let n = bl.n.as_ref()?;
        let v = [n[0][k], n[1][k], n[2][k]];
        let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        if len < 1e-12 {
            return None;
        }
        Some([v[0] / len, v[1] / len, v[2] / len])
    }

    fn block_in_frustum(
        bkey: [i32; 3],
        voxel: f32,
        k: &Intrinsics,
        pose: &Pose,
        wl: f32,
        hl: f32,
        range: (f32, f32),
        trunc: f32,
    ) -> bool {
        let min_p = [
            bkey[0] as f32 * BS as f32 * voxel,
            bkey[1] as f32 * BS as f32 * voxel,
            bkey[2] as f32 * BS as f32 * voxel,
        ];
        let span = BS as f32 * voxel;
        let mut any_pos_z = false;
        let mut all_pos_z = true;
        let mut z_min = f32::INFINITY;
        let mut z_max = f32::NEG_INFINITY;
        let mut u_min = f32::INFINITY;
        let mut u_max = f32::NEG_INFINITY;
        let mut v_min = f32::INFINITY;
        let mut v_max = f32::NEG_INFINITY;
        for cz in 0..2 {
            for cy in 0..2 {
                for cx in 0..2 {
                    let p = [
                        min_p[0] + cx as f32 * span,
                        min_p[1] + cy as f32 * span,
                        min_p[2] + cz as f32 * span,
                    ];
                    let q = pose.apply_f32(p);
                    z_min = z_min.min(q[2]);
                    z_max = z_max.max(q[2]);
                    if q[2] > 0.0 {
                        any_pos_z = true;
                        let u = k.fx * q[0] / q[2] + k.cx;
                        let v = k.fy * q[1] / q[2] + k.cy;
                        u_min = u_min.min(u);
                        u_max = u_max.max(u);
                        v_min = v_min.min(v);
                        v_max = v_max.max(v);
                    } else {
                        all_pos_z = false;
                    }
                }
            }
        }
        if !any_pos_z {
            return false;
        }
        if z_max < range.0 - trunc || (range.1.is_finite() && z_min > range.1 + trunc) {
            return false;
        }
        if all_pos_z && (u_max < 0.0 || u_min >= wl || v_max < 0.0 || v_min >= hl) {
            return false;
        }
        true
    }

    fn allocate(&mut self, k: &Intrinsics, pose: &Pose, depth: &DepthImage, range: (f32, f32)) {
        let inv = pose.inverse();
        let bsize = self.voxel * BS as f32;
        for v in 0..depth.height {
            for u in 0..depth.width {
                let d = depth.data[v * depth.width + u];
                if !(d > range.0 && d < range.1) {
                    continue;
                }
                let dir = [(u as f32 - k.cx) / k.fx, (v as f32 - k.cy) / k.fy, 1.0];
                let z0 = (d - self.trunc).max(f32::MIN_POSITIVE);
                let z1 = d + self.trunc;
                let a = inv.apply_f32([dir[0] * z0, dir[1] * z0, z0]);
                let b = inv.apply_f32([dir[0] * z1, dir[1] * z1, z1]);
                self.allocate_segment(a, b, bsize);
            }
        }
    }

    /// Allocates every block crossed by the segment a -> b (3D DDA over blocks).
    fn allocate_segment(&mut self, a: [f32; 3], b: [f32; 3], bsize: f32) {
        let mut cell = [0i32; 3];
        let mut step = [0i32; 3];
        let mut t_max = [f32::INFINITY; 3];
        let mut t_delta = [f32::INFINITY; 3];
        let end = [(b[0] / bsize).floor() as i32, (b[1] / bsize).floor() as i32, (b[2] / bsize).floor() as i32];
        for i in 0..3 {
            let pa = a[i] / bsize;
            cell[i] = pa.floor() as i32;
            let dlt = b[i] / bsize - pa;
            if dlt > 0.0 {
                step[i] = 1;
                t_delta[i] = 1.0 / dlt;
                t_max[i] = (cell[i] as f32 + 1.0 - pa) / dlt;
            } else if dlt < 0.0 {
                step[i] = -1;
                t_delta[i] = -1.0 / dlt;
                t_max[i] = (pa - cell[i] as f32) / -dlt;
            }
        }
        // Bounded walk: a segment of length 2 * trunc crosses few blocks.
        for _ in 0..64 {
            self.blocks.entry(cell).or_insert_with(Block::new);
            if cell == end {
                break;
            }
            let ax = if t_max[0] <= t_max[1] && t_max[0] <= t_max[2] {
                0
            } else if t_max[1] <= t_max[2] {
                1
            } else {
                2
            };
            if t_max[ax] > 1.0 {
                break;
            }
            cell[ax] += step[ax];
            t_max[ax] += t_delta[ax];
        }
    }

    /// Integrates one depth map.
    pub fn integrate(&mut self, k: &Intrinsics, pose: &Pose, depth: &DepthImage, range: (f32, f32)) {
        self.integrate_inner(k, pose, depth, None, range);
    }

    /// Integrates one depth map together with optional per-pixel RGB observations.
    pub fn integrate_colored(
        &mut self,
        k: &Intrinsics,
        pose: &Pose,
        depth: &DepthImage,
        colors: &[Option<[u8; 3]>],
        range: (f32, f32),
    ) {
        let valid_colors = (colors.len() == depth.width * depth.height).then_some(colors);
        self.integrate_inner(k, pose, depth, valid_colors, range);
    }

    fn integrate_inner(
        &mut self,
        k: &Intrinsics,
        pose: &Pose,
        depth: &DepthImage,
        colors: Option<&[Option<[u8; 3]>]>,
        range: (f32, f32),
    ) {
        if depth.width < 2 || depth.height < 2 || depth.data.len() < depth.width * depth.height {
            return;
        }
        self.allocate(k, pose, depth, range);
        let (w, h) = (depth.width, depth.height);
        let (wl, hl) = (w as f32 - 1.0, h as f32 - 1.0);
        let trunc = self.trunc;
        let voxel = self.voxel;
        let gaussian = self.gaussian_weight;
        let compute_normals = self.compute_normals;
        let has_colors = colors.is_some();
        let inv = pose.inverse();
        let cam = [inv.0[0][3] as f32, inv.0[1][3] as f32, inv.0[2][3] as f32];
        let mut items: Vec<(&[i32; 3], &mut Box<Block>)> = self
            .blocks
            .iter_mut()
            .filter(|(bkey, _)| Self::block_in_frustum(**bkey, voxel, k, pose, wl, hl, range, trunc))
            .collect();
        if items.is_empty() {
            return;
        }
        let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).max(1);
        let chunk = items.len().div_ceil(threads).max(1);
        std::thread::scope(|sc| {
            for part in items.chunks_mut(chunk) {
                sc.spawn(move || {
        for (bkey, block) in part.iter_mut() {
            let bkey = *bkey;
            if compute_normals && block.n.is_none() {
                block.n = Some(Box::new([[0.0; BV]; 3]));
            }
            if has_colors && block.c.is_none() {
                block.c = Some(Box::new([[0.0; BV]; 3]));
                block.cw = Some(Box::new([0.0; BV]));
            }
            for lz in 0..BS {
                for ly in 0..BS {
                    for lx in 0..BS {
                        let i = [bkey[0] * BS + lx, bkey[1] * BS + ly, bkey[2] * BS + lz];
                        let p = [(i[0] as f32 + 0.5) * voxel, (i[1] as f32 + 0.5) * voxel, (i[2] as f32 + 0.5) * voxel];
                        let q = pose.apply_f32(p);
                        if q[2] <= 0.0 {
                            continue;
                        }
                        let u = k.fx * q[0] / q[2] + k.cx;
                        let v = k.fy * q[1] / q[2] + k.cy;
                        if !(u >= 0.0 && v >= 0.0 && u < wl && v < hl) {
                            continue;
                        }
                        let Some((d, s, iu, iv)) = bilinear_depth(depth.data, w, h, u, v, range, trunc) else {
                            continue;
                        };
                        let rx = (u - k.cx) / k.fx;
                        let ry = (v - k.cy) / k.fy;
                        let sdf = (d - q[2]) * (rx * rx + ry * ry + 1.0).sqrt();
                        if sdf < -trunc || sdf > trunc {
                            continue;
                        }
                        let t = (sdf / trunc).min(1.0);
                        let ow = if gaussian {
                            let x = sdf / trunc;
                            (-2.0 * x * x).exp()
                        } else {
                            let fin = |x: f32| if x.is_finite() { x } else { 0.0 };
                            let (d00, d01, d10, d11) = (fin(s[0].0), fin(s[1].0), fin(s[2].0), fin(s[3].0));
                            let (gx, gy, gxy) = (d01 - d00, d10 - d00, d11 - d00);
                            1.0 / (1.0 + gx * gx + gy * gy + gxy * gxy).sqrt()
                        };
                        let idx = ((lz * BS + ly) * BS + lx) as usize;
                        let wv = block.w[idx];
                        block.f[idx] = (block.f[idx] * wv + t * ow) / (wv + ow);
                        block.w[idx] = wv + ow;
                        if let Some(n) = block.n.as_mut() {
                            let mut dir = [cam[0] - p[0], cam[1] - p[1], cam[2] - p[2]];
                            let len = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
                            if len > 1e-12 {
                                dir = [dir[0] / len, dir[1] / len, dir[2] / len];
                                for axis in 0..3 {
                                    n[axis][idx] = (n[axis][idx] * wv + dir[axis] * ow) / (wv + ow);
                                }
                            }
                        }
                        if let Some(cols) = colors {
                            let ru = (u.round() as usize).min(w - 1);
                            let rv = (v.round() as usize).min(h - 1);
                            if let Some(rgb) = cols[rv * w + ru].or_else(|| cols[iv * w + iu]) {
                                if let (Some(c_arr), Some(cw_arr)) = (block.c.as_mut(), block.cw.as_mut()) {
                                    let cw_prev = cw_arr[idx];
                                    let cw_new = cw_prev + ow;
                                    for axis in 0..3 {
                                        c_arr[axis][idx] =
                                            (c_arr[axis][idx] * cw_prev + f32::from(rgb[axis]) * ow) / cw_new;
                                    }
                                    cw_arr[idx] = cw_new;
                                }
                            }
                        }
                    }
                }
            }
        }
                });
            }
        });
    }

    /// Surface points: zero crossings between neighbouring voxels whose weights are both
    /// greater than `min_weight`.
    pub fn extract_points(&self, min_weight: f32) -> Vec<[f32; 3]> {
        let mut out = Vec::new();
        for (bkey, block) in &self.blocks {
            for lz in 0..BS {
                for ly in 0..BS {
                    for lx in 0..BS {
                        let idx = ((lz * BS + ly) * BS + lx) as usize;
                        let (f0, w0) = (block.f[idx], block.w[idx]);
                        if !(w0 > min_weight) {
                            continue;
                        }
                        let i = [bkey[0] * BS + lx, bkey[1] * BS + ly, bkey[2] * BS + lz];
                        for ax in 0..3 {
                            let mut j = i;
                            j[ax] += 1;
                            let Some((f1, w1)) = self.voxel_at(j) else { continue };
                            if !(w1 > min_weight) {
                                continue;
                            }
                            let crossing = (f0 < 0.0 && f1 >= 0.0) || (f0 >= 0.0 && f1 < 0.0);
                            if !crossing {
                                continue;
                            }
                            let t = f0 / (f0 - f1);
                            let mut p = self.centre(i);
                            p[ax] += t * self.voxel;
                            out.push(p);
                        }
                    }
                }
            }
        }
        if self.optimize_points {
            let cell = self.voxel * 0.5;
            let r2 = cell * cell;
            let mut grid: HashMap<[i32; 3], Vec<[f32; 3]>, BuildHasherDefault<KeyHasher>> = HashMap::default();
            let mut kept: Vec<[f32; 3]> = Vec::new();
            for p in out {
                let key = [(p[0] / cell).floor() as i32, (p[1] / cell).floor() as i32, (p[2] / cell).floor() as i32];
                let mut dup = false;
                'near: for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            if let Some(bucket) = grid.get(&[key[0] + dx, key[1] + dy, key[2] + dz]) {
                                for q in bucket {
                                    let (ex, ey, ez) = (p[0] - q[0], p[1] - q[1], p[2] - q[2]);
                                    if ex * ex + ey * ey + ez * ez < r2 {
                                        dup = true;
                                        break 'near;
                                    }
                                }
                            }
                        }
                    }
                }
                if !dup {
                    grid.entry(key).or_default().push(p);
                    kept.push(p);
                }
            }
            out = kept;
        }
        out
    }

    /// Removes one depth map's contribution, reversing `integrate` for the same frame.
    ///
    /// The running weighted average is undone observation by observation; voxels whose
    /// weight drops to zero are cleared. Used to drop a frame from the model on reset or
    /// when a tracked pose is corrected.
    pub fn deintegrate(&mut self, k: &Intrinsics, pose: &Pose, depth: &DepthImage, range: (f32, f32)) {
        if depth.width < 2 || depth.height < 2 || depth.data.len() < depth.width * depth.height {
            return;
        }
        let (w, h) = (depth.width, depth.height);
        let (wl, hl) = (w as f32 - 1.0, h as f32 - 1.0);
        let trunc = self.trunc;
        let voxel = self.voxel;
        let gaussian = self.gaussian_weight;
        let inv = pose.inverse();
        let cam = [inv.0[0][3] as f32, inv.0[1][3] as f32, inv.0[2][3] as f32];
        for (bkey, block) in self.blocks.iter_mut() {
            let bkey = *bkey;
            if !Self::block_in_frustum(bkey, voxel, k, pose, wl, hl, range, trunc) {
                continue;
            }
            for lz in 0..BS {
                for ly in 0..BS {
                    for lx in 0..BS {
                        let idx = ((lz * BS + ly) * BS + lx) as usize;
                        let wv = block.w[idx];
                        if wv <= 0.0 {
                            continue;
                        }
                        let i = [bkey[0] * BS + lx, bkey[1] * BS + ly, bkey[2] * BS + lz];
                        let p = [(i[0] as f32 + 0.5) * voxel, (i[1] as f32 + 0.5) * voxel, (i[2] as f32 + 0.5) * voxel];
                        let q = pose.apply_f32(p);
                        if q[2] <= 0.0 {
                            continue;
                        }
                        let u = k.fx * q[0] / q[2] + k.cx;
                        let v = k.fy * q[1] / q[2] + k.cy;
                        if !(u >= 0.0 && v >= 0.0 && u < wl && v < hl) {
                            continue;
                        }
                        let Some((d, s, _iu, _iv)) = bilinear_depth(depth.data, w, h, u, v, range, trunc) else {
                            continue;
                        };
                        let rx = (u - k.cx) / k.fx;
                        let ry = (v - k.cy) / k.fy;
                        let sdf = (d - q[2]) * (rx * rx + ry * ry + 1.0).sqrt();
                        if sdf < -trunc || sdf > trunc {
                            continue;
                        }
                        let t = (sdf / trunc).min(1.0);
                        let ow = if gaussian {
                            let x = sdf / trunc;
                            (-2.0 * x * x).exp()
                        } else {
                            let fin = |x: f32| if x.is_finite() { x } else { 0.0 };
                            let (d00, d01, d10, d11) = (fin(s[0].0), fin(s[1].0), fin(s[2].0), fin(s[3].0));
                            let (gx, gy, gxy) = (d01 - d00, d10 - d00, d11 - d00);
                            1.0 / (1.0 + gx * gx + gy * gy + gxy * gxy).sqrt()
                        };
                        let mut dir = [cam[0] - p[0], cam[1] - p[1], cam[2] - p[2]];
                        let len = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
                        if len > 1e-12 {
                            dir = [dir[0] / len, dir[1] / len, dir[2] / len];
                        }
                        let new_w = wv - ow;
                        if new_w <= 1e-6 {
                            block.f[idx] = 0.0;
                            block.w[idx] = 0.0;
                            if let Some(n) = block.n.as_mut() {
                                for a in 0..3 {
                                    n[a][idx] = 0.0;
                                }
                            }
                        } else {
                            block.f[idx] = (block.f[idx] * wv - t * ow) / new_w;
                            block.w[idx] = new_w;
                            if let Some(n) = block.n.as_mut() {
                                for a in 0..3 {
                                    n[a][idx] = (n[a][idx] * wv - dir[a] * ow) / new_w;
                                }
                            }
                        }
                    }
                }
            }
        }
        self.blocks.retain(|_, bl| bl.w.iter().any(|&w| w > 0.0));
    }

    /// Replaces a frame's contribution after its tracked pose is corrected: removes
    /// the observation taken at `old_pose` and integrates the same depth map at the
    /// new `pose`.
    pub fn reintegrate(&mut self, k: &Intrinsics, old_pose: &Pose, pose: &Pose, depth: &DepthImage, range: (f32, f32)) {
        self.deintegrate(k, old_pose, depth, range);
        self.integrate(k, pose, depth, range);
    }

    /// Integrates a frame and keeps an owned copy under `id`. Re-using an id first
    /// removes that id's previous contribution.
    pub fn integrate_cached(&mut self, id: u64, k: &Intrinsics, pose: &Pose, depth: &DepthImage, range: (f32, f32)) {
        self.remove_cached(id);
        self.integrate(k, pose, depth, range);
        self.cache.insert(id, CachedFrame { k: *k, pose: *pose, width: depth.width, height: depth.height, depth: depth.data.to_vec(), range });
    }

    /// Removes a cached frame's contribution and drops its copy; false for unknown ids.
    pub fn remove_cached(&mut self, id: u64) -> bool {
        let Some(f) = self.cache.remove(&id) else { return false };
        let img = DepthImage { width: f.width, height: f.height, data: &f.depth };
        self.deintegrate(&f.k, &f.pose, &img, f.range);
        true
    }

    /// Re-integrates a cached frame at a corrected pose; false for unknown ids.
    pub fn move_cached(&mut self, id: u64, pose: &Pose) -> bool {
        let Some(mut f) = self.cache.remove(&id) else { return false };
        let img = DepthImage { width: f.width, height: f.height, data: &f.depth };
        self.reintegrate(&f.k, &f.pose, pose, &img, f.range);
        f.pose = *pose;
        self.cache.insert(id, f);
        true
    }

    /// Number of cached frames.
    pub fn cached_frames(&self) -> usize {
        self.cache.len()
    }

    /// Trilinear TSDF value at a world point where all 8 corners have weight above
    /// `min_weight`, or `None` outside the reliably fused region.
    fn sample_f_weighted(&self, p: [f32; 3], min_weight: f32) -> Option<f32> {
        let thresh = min_weight.max(0.0);
        let g = [p[0] / self.voxel - 0.5, p[1] / self.voxel - 0.5, p[2] / self.voxel - 0.5];
        let base = [g[0].floor() as i32, g[1].floor() as i32, g[2].floor() as i32];
        let fr = [g[0] - base[0] as f32, g[1] - base[1] as f32, g[2] - base[2] as f32];
        let (b0, k0) = block_of(base);
        let lx = base[0] - b0[0] * BS;
        let ly = base[1] - b0[1] * BS;
        let lz = base[2] - b0[2] * BS;
        let mut v = [0f32; 8];
        if lx >= 0 && lx < BS - 1 && ly >= 0 && ly < BS - 1 && lz >= 0 && lz < BS - 1 {
            let bl = self.blocks.get(&b0)?;
            let sy = BS as usize;
            let sz = (BS * BS) as usize;
            for dz in 0..2 {
                for dy in 0..2 {
                    for dx in 0..2 {
                        let k = k0 + dx + dy * sy + dz * sz;
                        if bl.w[k] <= thresh {
                            return None;
                        }
                        v[(dz * 2 + dy) * 2 + dx] = bl.f[k];
                    }
                }
            }
        } else {
            for dz in 0..2 {
                for dy in 0..2 {
                    for dx in 0..2 {
                        let (f, w) = self.voxel_at([base[0] + dx, base[1] + dy, base[2] + dz])?;
                        if w <= thresh {
                            return None;
                        }
                        v[((dz * 2 + dy) * 2 + dx) as usize] = f;
                    }
                }
            }
        }
        let lerp = |a: f32, b: f32, t: f32| a + (b - a) * t;
        let c00 = lerp(v[0], v[1], fr[0]);
        let c10 = lerp(v[2], v[3], fr[0]);
        let c01 = lerp(v[4], v[5], fr[0]);
        let c11 = lerp(v[6], v[7], fr[0]);
        let c0 = lerp(c00, c10, fr[1]);
        let c1 = lerp(c01, c11, fr[1]);
        Some(lerp(c0, c1, fr[2]))
    }

    /// Trilinear TSDF value at a world point, or `None` outside the allocated region.
    fn sample_f(&self, p: [f32; 3]) -> Option<f32> {
        self.sample_f_weighted(p, 0.0)
    }

    /// Raycasts the zero level set into a depth map (millimetres) seen from `pose`.
    ///
    /// Each pixel marches along its ray and returns the camera-space depth of the first
    /// positive-to-negative crossing; pixels that never hit the surface are 0. This is the
    /// model prediction used for frame-to-model tracking.
    pub fn raster(&self, k: &Intrinsics, pose: &Pose, width: usize, height: usize, range: (f32, f32)) -> Vec<f32> {
        self.raster_weighted(k, pose, width, height, range, 0.0)
    }

    /// Raycasts the zero level set ignoring voxels whose accumulated weight is `<= min_weight`.
    ///
    /// Filtering low-weight voxels prevents transient single-frame outliers from occluding
    /// an already converged multi-view surface during frame-to-model tracking.
    pub fn raster_weighted(
        &self,
        k: &Intrinsics,
        pose: &Pose,
        width: usize,
        height: usize,
        range: (f32, f32),
        min_weight: f32,
    ) -> Vec<f32> {
        let mut out = vec![0f32; width * height];
        if self.blocks.is_empty() || width == 0 || height == 0 {
            return out;
        }
        let bsize = self.voxel * BS as f32;
        let mut bmin = [i32::MAX; 3];
        let mut bmax = [i32::MIN; 3];
        for key in self.blocks.keys() {
            for a in 0..3 {
                bmin[a] = bmin[a].min(key[a]);
                bmax[a] = bmax[a].max(key[a] + 1);
            }
        }
        let mut max_z = 0.0f32;
        for cz in 0..2 {
            for cy in 0..2 {
                for cx in 0..2 {
                    let wp = [
                        (if cx == 0 { bmin[0] } else { bmax[0] }) as f32 * bsize,
                        (if cy == 0 { bmin[1] } else { bmax[1] }) as f32 * bsize,
                        (if cz == 0 { bmin[2] } else { bmax[2] }) as f32 * bsize,
                    ];
                    let q = pose.apply_f32(wp);
                    max_z = max_z.max(q[2]);
                }
            }
        }
        let t_start = range.0.max(0.0);
        let t_end = range.1.min(max_z + self.voxel);
        if !t_start.is_finite() || !t_end.is_finite() || t_start > t_end {
            return out;
        }
        let inv = pose.inverse();
        let cam = [inv.0[0][3] as f32, inv.0[1][3] as f32, inv.0[2][3] as f32];
        let step = self.voxel * 0.5;
        let empty_step = (bsize * 0.5).max(self.voxel);
        let box_min = [
            bmin[0] as f32 * bsize - self.voxel,
            bmin[1] as f32 * bsize - self.voxel,
            bmin[2] as f32 * bsize - self.voxel,
        ];
        let box_max = [
            bmax[0] as f32 * bsize + self.voxel,
            bmax[1] as f32 * bsize + self.voxel,
            bmax[2] as f32 * bsize + self.voxel,
        ];
        let trace_row = |v: usize, row: &mut [f32]| {
            for u in 0..width {
                let cdir = [(u as f32 - k.cx) / k.fx, (v as f32 - k.cy) / k.fy, 1.0];
                let inv_ray = 1.0 / (cdir[0] * cdir[0] + cdir[1] * cdir[1] + 1.0).sqrt();
                let wdir = inv.apply_vec_f32(cdir);
                let Some((t0, t1)) = intersect_aabb(cam, wdir, box_min, box_max, t_start, t_end) else {
                    continue;
                };
                let mut prev_t = t0;
                let mut prev_f: Option<f32> = None;
                let mut t = t0;
                let mut skipping = false;
                let mut fine_until = t0;
                while t <= t1 {
                    let p = [cam[0] + wdir[0] * t, cam[1] + wdir[1] * t, cam[2] + wdir[2] * t];
                    let bkey = [
                        (p[0] / bsize).floor() as i32,
                        (p[1] / bsize).floor() as i32,
                        (p[2] / bsize).floor() as i32,
                    ];
                    if prev_f.is_none() && t >= fine_until && !self.blocks.contains_key(&bkey) {
                        skipping = true;
                        prev_t = t;
                        t += empty_step;
                        continue;
                    }
                    if skipping {
                        // Re-enter at fine step from just past the last missed empty sample
                        // and stay in fine stepping through this block so a thin band at a
                        // block boundary cannot oscillate or be jumped over.
                        fine_until = t + step;
                        t = (t - empty_step + step).max(t0);
                        prev_t = t;
                        skipping = false;
                        continue;
                    }
                    let f = self.sample_f_weighted(p, min_weight);
                    if let (Some(pf), Some(cf)) = (prev_f, f) {
                        if pf > 0.0 && cf <= 0.0 {
                            row[u] = prev_t + (t - prev_t) * pf / (pf - cf);
                            break;
                        }
                    }
                    let adv = match f {
                        Some(cf) if cf > 0.25 => (cf * self.trunc * 0.45 * inv_ray).max(step),
                        _ => step,
                    };
                    prev_f = f;
                    prev_t = t;
                    t += adv;
                }
            }
        };
        if height >= 32 {
            let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).clamp(1, 16);
            let rows_per = height.div_ceil(threads).max(1);
            std::thread::scope(|sc| {
                for (chunk_idx, chunk) in out.chunks_mut(rows_per * width).enumerate() {
                    let y0 = chunk_idx * rows_per;
                    sc.spawn(move || {
                        for (dy, row) in chunk.chunks_exact_mut(width).enumerate() {
                            trace_row(y0 + dy, row);
                        }
                    });
                }
            });
        } else {
            for (v, row) in out.chunks_exact_mut(width).enumerate() {
                trace_row(v, row);
            }
        }
        out
    }

    /// Outward surface normal near a point of the preview, zero where unknown.
    pub fn surface_normal(&self, p: [f32; 3]) -> [f32; 3] {
        self.tsdf_gradient_normal(p, p.map(|c| (c / self.voxel).floor() as i32))
    }

    fn tsdf_gradient_normal(&self, p: [f32; 3], fallback_voxel: [i32; 3]) -> [f32; 3] {
        let h = self.voxel * 0.5;
        let gx = match (self.sample_f([p[0] + h, p[1], p[2]]), self.sample_f([p[0] - h, p[1], p[2]])) {
            (Some(a), Some(b)) => Some(a - b),
            _ => None,
        };
        let gy = match (self.sample_f([p[0], p[1] + h, p[2]]), self.sample_f([p[0], p[1] - h, p[2]])) {
            (Some(a), Some(b)) => Some(a - b),
            _ => None,
        };
        let gz = match (self.sample_f([p[0], p[1], p[2] + h]), self.sample_f([p[0], p[1], p[2] - h])) {
            (Some(a), Some(b)) => Some(a - b),
            _ => None,
        };
        let view = self.normal_at(fallback_voxel);
        if let (Some(dx), Some(dy), Some(dz)) = (gx, gy, gz) {
            let len = (dx * dx + dy * dy + dz * dz).sqrt();
            if len > 1e-6 {
                let mut n = [-dx / len, -dy / len, -dz / len];
                if let Some(v) = view {
                    if n[0] * v[0] + n[1] * v[1] + n[2] * v[2] < 0.0 {
                        n = [-n[0], -n[1], -n[2]];
                    }
                }
                return n;
            }
        }
        view.unwrap_or([0.0, 0.0, -1.0])
    }

    fn color_at(&self, i: [i32; 3]) -> Option<[u8; 3]> {
        let (b, k) = block_of(i);
        let bl = self.blocks.get(&b)?;
        let cw = bl.cw.as_ref()?[k];
        if cw <= 0.0 {
            return None;
        }
        let c = bl.c.as_ref()?;
        Some([
            c[0][k].round().clamp(0.0, 255.0) as u8,
            c[1][k].round().clamp(0.0, 255.0) as u8,
            c[2][k].round().clamp(0.0, 255.0) as u8,
        ])
    }

    /// Extracts zero crossings together with smooth TSDF gradient normals and optional colors.
    pub fn extract_surface(&self, min_weight: f32) -> ExtractedSurface {
        let any_color = self
            .blocks
            .values()
            .any(|bl| bl.cw.as_ref().is_some_and(|cw| cw.iter().any(|&w| w > 0.0)));
        let mut raw_pts = Vec::new();
        let mut raw_nrm = Vec::new();
        let mut raw_col = Vec::new();
        let mut raw_has_col = Vec::new();

        for (bkey, block) in &self.blocks {
            for lz in 0..BS {
                for ly in 0..BS {
                    for lx in 0..BS {
                        let idx = ((lz * BS + ly) * BS + lx) as usize;
                        let (f0, w0) = (block.f[idx], block.w[idx]);
                        if !(w0 > min_weight) {
                            continue;
                        }
                        let i = [bkey[0] * BS + lx, bkey[1] * BS + ly, bkey[2] * BS + lz];
                        for ax in 0..3 {
                            let mut j = i;
                            j[ax] += 1;
                            let Some((f1, w1)) = self.voxel_at(j) else { continue };
                            if !(w1 > min_weight) {
                                continue;
                            }
                            let crossing = (f0 < 0.0 && f1 >= 0.0) || (f0 >= 0.0 && f1 < 0.0);
                            if !crossing {
                                continue;
                            }
                            let t = f0 / (f0 - f1);
                            let mut p = self.centre(i);
                            p[ax] += t * self.voxel;
                            raw_pts.push(p);
                            raw_nrm.push(self.tsdf_gradient_normal(p, i));
                            if any_color {
                                let col = self.color_at(i).or_else(|| self.color_at(j));
                                raw_has_col.push(col.is_some());
                                raw_col.push(col.unwrap_or([180, 180, 180]));
                            }
                        }
                    }
                }
            }
        }

        if self.optimize_points && !raw_pts.is_empty() {
            let cell = self.voxel * 0.5;
            let r2 = cell * cell;
            let mut grid: HashMap<[i32; 3], Vec<[f32; 3]>, BuildHasherDefault<KeyHasher>> = HashMap::default();
            let mut pts = Vec::new();
            let mut nrm = Vec::new();
            let mut col = Vec::new();
            let mut colored_count = 0usize;
            for idx in 0..raw_pts.len() {
                let p = raw_pts[idx];
                let key = [(p[0] / cell).floor() as i32, (p[1] / cell).floor() as i32, (p[2] / cell).floor() as i32];
                let mut dup = false;
                'near: for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            if let Some(bucket) = grid.get(&[key[0] + dx, key[1] + dy, key[2] + dz]) {
                                for q in bucket {
                                    let (ex, ey, ez) = (p[0] - q[0], p[1] - q[1], p[2] - q[2]);
                                    if ex * ex + ey * ey + ez * ez < r2 {
                                        dup = true;
                                        break 'near;
                                    }
                                }
                            }
                        }
                    }
                }
                if !dup {
                    grid.entry(key).or_default().push(p);
                    pts.push(p);
                    nrm.push(raw_nrm[idx]);
                    if any_color {
                        if raw_has_col[idx] {
                            colored_count += 1;
                        }
                        col.push(raw_col[idx]);
                    }
                }
            }
            return ExtractedSurface {
                points: pts,
                normals: nrm,
                colors: col,
                colored_count,
            };
        }

        let colored_count = if any_color {
            raw_has_col.iter().filter(|&&v| v).count()
        } else {
            0
        };
        ExtractedSurface {
            points: raw_pts,
            normals: raw_nrm,
            colors: raw_col,
            colored_count,
        }
    }

    /// Fast strided preview of surface zero crossings for interactive rendering.
    pub fn preview_surface(&self, min_weight: f32, limit: usize) -> (Vec<[f32; 3]>, Vec<[u8; 3]>, usize) {
        if self.blocks.is_empty() || limit == 0 {
            return (Vec::new(), Vec::new(), 0);
        }
        let any_color = self
            .blocks
            .values()
            .any(|bl| bl.cw.as_ref().is_some_and(|cw| cw.iter().any(|&w| w > 0.0)));
        let block_color = |bl: &Block, k: usize| -> Option<[u8; 3]> {
            let cw = bl.cw.as_ref()?[k];
            if cw <= 0.0 {
                return None;
            }
            let c = bl.c.as_ref()?;
            Some([
                c[0][k].round().clamp(0.0, 255.0) as u8,
                c[1][k].round().clamp(0.0, 255.0) as u8,
                c[2][k].round().clamp(0.0, 255.0) as u8,
            ])
        };
        let bs_u = BS as usize;
        let strides = [1usize, bs_u, bs_u * bs_u];
        let est_crossings = self.blocks.len().saturating_mul(120);
        let target_cap = limit.saturating_mul(2);
        let keep_stride = (est_crossings / target_cap.max(1)).max(1);
        let reserve = target_cap.min(est_crossings + 1);
        let mut all_pts = Vec::with_capacity(reserve);
        let mut all_cols = Vec::with_capacity(if any_color { reserve } else { 0 });
        let mut total = 0usize;
        for (bkey, block) in &self.blocks {
            for lz in 0..BS {
                for ly in 0..BS {
                    for lx in 0..BS {
                        let idx = ((lz * BS + ly) * BS + lx) as usize;
                        let (f0, w0) = (block.f[idx], block.w[idx]);
                        if !(w0 > min_weight) {
                            continue;
                        }
                        let l = [lx, ly, lz];
                        let i = [bkey[0] * BS + lx, bkey[1] * BS + ly, bkey[2] * BS + lz];
                        let base_p = self.centre(i);
                        for ax in 0..3 {
                            let in_block = l[ax] + 1 < BS;
                            let (f1, w1) = if in_block {
                                let nidx = idx + strides[ax];
                                (block.f[nidx], block.w[nidx])
                            } else {
                                let mut j = i;
                                j[ax] += 1;
                                let Some(vw) = self.voxel_at(j) else { continue };
                                vw
                            };
                            if !(w1 > min_weight) {
                                continue;
                            }
                            let crossing = (f0 < 0.0 && f1 >= 0.0) || (f0 >= 0.0 && f1 < 0.0);
                            if !crossing {
                                continue;
                            }
                            let keep = total % keep_stride == 0;
                            total += 1;
                            if !keep {
                                continue;
                            }
                            let t = f0 / (f0 - f1);
                            let mut p = base_p;
                            p[ax] += t * self.voxel;
                            all_pts.push(p);
                            if any_color {
                                let col = block_color(block, idx)
                                    .or_else(|| {
                                        if in_block {
                                            block_color(block, idx + strides[ax])
                                        } else {
                                            let mut j = i;
                                            j[ax] += 1;
                                            self.color_at(j)
                                        }
                                    })
                                    .unwrap_or([180, 180, 180]);
                                all_cols.push(col);
                            }
                        }
                    }
                }
            }
        }
        if all_pts.len() <= limit {
            return (all_pts, all_cols, total);
        }
        let step = (all_pts.len() / limit).max(1);
        let pts: Vec<_> = all_pts.into_iter().step_by(step).take(limit).collect();
        let cols = if any_color {
            all_cols.into_iter().step_by(step).take(limit).collect()
        } else {
            Vec::new()
        };
        (pts, cols, total)
    }
}

fn intersect_aabb(
    orig: [f32; 3],
    dir: [f32; 3],
    bmin: [f32; 3],
    bmax: [f32; 3],
    t_min: f32,
    t_max: f32,
) -> Option<(f32, f32)> {
    let mut t0 = t_min;
    let mut t1 = t_max;
    for a in 0..3 {
        if dir[a].abs() < 1e-12 {
            if orig[a] < bmin[a] || orig[a] > bmax[a] {
                return None;
            }
        } else {
            let inv_d = 1.0 / dir[a];
            let mut ta = (bmin[a] - orig[a]) * inv_d;
            let mut tb = (bmax[a] - orig[a]) * inv_d;
            if ta > tb {
                std::mem::swap(&mut ta, &mut tb);
            }
            t0 = t0.max(ta);
            t1 = t1.min(tb);
            if t0 > t1 {
                return None;
            }
        }
    }
    Some((t0, t1))
}

#[cfg(test)]
mod tests {
    use super::*;

    const K: Intrinsics = Intrinsics { fx: 100.0, fy: 100.0, cx: 16.0, cy: 16.0 };
    const W: usize = 32;
    const H: usize = 32;

    fn plane(z: f32) -> Vec<f32> {
        vec![z; W * H]
    }

    fn max_weight(t: &Tsdf) -> f32 {
        let mut m = 0f32;
        for b in t.block_keys() {
            for lz in 0..BS {
                for ly in 0..BS {
                    for lx in 0..BS {
                        if let Some((_, w)) = t.voxel_at([b[0] * BS + lx, b[1] * BS + ly, b[2] * BS + lz]) {
                            m = m.max(w);
                        }
                    }
                }
            }
        }
        m
    }

    #[test]
    fn deintegrate_undoes_integrate() {
        let d = plane(200.0);
        let img = DepthImage { width: W, height: H, data: &d };
        let pose = Pose::identity();
        let mut t = Tsdf::new(2.0);
        t.integrate(&K, &pose, &img, (10.0, 1000.0));
        assert!(max_weight(&t) > 0.0, "integration left no weight");
        t.deintegrate(&K, &pose, &img, (10.0, 1000.0));
        assert!(max_weight(&t) < 1e-3, "weight not removed: {}", max_weight(&t));
    }

    #[test]
    fn deintegrate_one_of_two_frames() {
        let d = plane(200.0);
        let img = DepthImage { width: W, height: H, data: &d };
        let pose = Pose::identity();
        let mut t = Tsdf::new(2.0);
        t.integrate(&K, &pose, &img, (10.0, 1000.0));
        t.integrate(&K, &pose, &img, (10.0, 1000.0));
        let before = max_weight(&t);
        t.deintegrate(&K, &pose, &img, (10.0, 1000.0));
        let after = max_weight(&t);
        assert!(after > 0.0 && after < before, "expected one frame removed: {before} -> {after}");
    }

    fn snapshot(t: &Tsdf) -> Vec<([i32; 3], f32, f32)> {
        let mut out = Vec::new();
        for b in t.block_keys() {
            for lz in 0..BS {
                for ly in 0..BS {
                    for lx in 0..BS {
                        let i = [b[0] * BS + lx, b[1] * BS + ly, b[2] * BS + lz];
                        let (f, w) = t.voxel_at(i).unwrap();
                        out.push((i, f, w));
                    }
                }
            }
        }
        out.sort_by_key(|v| v.0);
        out
    }

    #[test]
    fn reintegrate_same_pose_restores_values() {
        let d = plane(200.0);
        let img = DepthImage { width: W, height: H, data: &d };
        let pose = Pose::identity();
        let mut t = Tsdf::new(2.0);
        t.integrate(&K, &pose, &img, (10.0, 1000.0));
        let before = snapshot(&t);
        t.reintegrate(&K, &pose, &pose, &img, (10.0, 1000.0));
        let after = snapshot(&t);
        assert_eq!(before.len(), after.len());
        for ((i, f0, w0), (j, f1, w1)) in before.iter().zip(&after) {
            assert_eq!(i, j);
            assert!((f0 - f1).abs() < 1e-5, "value changed at {i:?}: {f0} -> {f1}");
            assert!((w0 - w1).abs() < 1e-5, "weight changed at {i:?}: {w0} -> {w1}");
        }
    }

    #[test]
    fn reintegrate_moves_frame() {
        let d = plane(200.0);
        let img = DepthImage { width: W, height: H, data: &d };
        let mut shifted = Pose::identity();
        shifted.0[2][3] = 20.0;
        let mut t = Tsdf::new(2.0);
        t.integrate(&K, &Pose::identity(), &img, (10.0, 1000.0));
        let old = t.extract_points(0.5);
        assert!(!old.is_empty());
        t.reintegrate(&K, &Pose::identity(), &shifted, &img, (10.0, 1000.0));
        let new = t.extract_points(0.5);
        assert!(!new.is_empty());
        let mean = |pts: &[[f32; 3]]| pts.iter().map(|p| p[2] as f64).sum::<f64>() / pts.len() as f64;
        assert!((mean(&old) - 200.0).abs() < 3.0, "old surface at {}", mean(&old));
        assert!((mean(&new) - 180.0).abs() < 3.0, "moved surface at {}", mean(&new));
        let (_, w) = t.voxel_at([0, 0, 100]).unwrap();
        assert!(w < 1e-3, "old band not cleared: {w}");
    }

    #[test]
    fn reintegrate_preserves_other_frame() {
        let d = plane(200.0);
        let img = DepthImage { width: W, height: H, data: &d };
        let mut shifted = Pose::identity();
        shifted.0[2][3] = 20.0;
        let mut t = Tsdf::new(2.0);
        t.integrate(&K, &Pose::identity(), &img, (10.0, 1000.0));
        t.integrate(&K, &Pose::identity(), &img, (10.0, 1000.0));
        t.reintegrate(&K, &Pose::identity(), &shifted, &img, (10.0, 1000.0));
        let (_, w_old) = t.voxel_at([0, 0, 100]).unwrap();
        let (_, w_new) = t.voxel_at([0, 0, 90]).unwrap();
        assert!((w_old - 1.0).abs() < 1e-3, "remaining frame weight {w_old}");
        assert!((w_new - 1.0).abs() < 1e-3, "moved frame weight {w_new}");
    }

    #[test]
    fn raster_reproduces_plane_depth() {
        let d = plane(200.0);
        let img = DepthImage { width: W, height: H, data: &d };
        let pose = Pose::identity();
        let mut t = Tsdf::new(2.0);
        t.integrate(&K, &pose, &img, (10.0, 1000.0));
        let r = t.raster(&K, &pose, W, H, (100.0, 300.0));
        let centre = r[16 * W + 16];
        assert!((centre - 200.0).abs() < 3.0, "centre depth {centre}");
        let hits = r.iter().filter(|&&x| x > 0.0).count();
        assert!(hits > W * H / 2, "too few hits: {hits}");
    }

    #[test]
    fn raster_empty_volume_is_zero() {
        let t = Tsdf::new(2.0);
        let r = t.raster(&K, &Pose::identity(), W, H, (100.0, 300.0));
        assert!(r.iter().all(|&x| x == 0.0));
    }

    #[test]
    fn gaussian_weight_favors_surface() {
        let d = plane(200.0);
        let img = DepthImage { width: W, height: H, data: &d };
        let mut t = Tsdf::new(2.0);
        t.set_gaussian_weight(true);
        t.integrate(&K, &Pose::identity(), &img, (10.0, 1000.0));
        let (_, w_near) = t.voxel_at([0, 0, 100]).unwrap();
        let (_, w_far) = t.voxel_at([0, 0, 92]).unwrap();
        assert!(w_near > 4.0 * w_far, "near {w_near} far {w_far}");
        let mut g = Tsdf::new(2.0);
        g.integrate(&K, &Pose::identity(), &img, (10.0, 1000.0));
        let (_, n0) = g.voxel_at([0, 0, 100]).unwrap();
        let (_, f0) = g.voxel_at([0, 0, 92]).unwrap();
        assert!((n0 - f0).abs() < 1e-3, "flat plane gradient weight must be uniform");
    }

    #[test]
    fn gaussian_deintegrate_undoes() {
        let d = plane(200.0);
        let img = DepthImage { width: W, height: H, data: &d };
        let mut t = Tsdf::new(2.0);
        t.set_gaussian_weight(true);
        t.integrate(&K, &Pose::identity(), &img, (10.0, 1000.0));
        t.deintegrate(&K, &Pose::identity(), &img, (10.0, 1000.0));
        assert!(max_weight(&t) < 1e-3);
    }

    #[test]
    fn normals_face_camera() {
        let d = plane(200.0);
        let img = DepthImage { width: W, height: H, data: &d };
        let mut t = Tsdf::new(2.0);
        t.set_compute_normals(true);
        t.integrate(&K, &Pose::identity(), &img, (10.0, 1000.0));
        let n = t.normal_at([0, 0, 100]).unwrap();
        assert!(n[2] < -0.99, "normal {n:?} must face the camera at the origin");
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        assert!((len - 1.0).abs() < 1e-5);
        let mut plain = Tsdf::new(2.0);
        plain.integrate(&K, &Pose::identity(), &img, (10.0, 1000.0));
        assert!(plain.normal_at([0, 0, 100]).is_none());
    }

    #[test]
    fn normals_cleared_on_deintegrate() {
        let d = plane(200.0);
        let img = DepthImage { width: W, height: H, data: &d };
        let mut t = Tsdf::new(2.0);
        t.set_compute_normals(true);
        t.integrate(&K, &Pose::identity(), &img, (10.0, 1000.0));
        assert!(t.normal_at([0, 0, 100]).is_some());
        t.deintegrate(&K, &Pose::identity(), &img, (10.0, 1000.0));
        assert!(t.normal_at([0, 0, 100]).is_none());
    }

    #[test]
    fn optimize_dedups_tilted_plane() {
        // 45 degree plane z = x + 170: x and z crossings of the same patch land close.
        let d: Vec<f32> = (0..W * H)
            .map(|i| 170.0 / (1.0 - ((i % W) as f32 - 16.0) / 100.0))
            .collect();
        let img = DepthImage { width: W, height: H, data: &d };
        let mut t = Tsdf::new(2.0);
        t.integrate(&K, &Pose::identity(), &img, (10.0, 1000.0));
        let raw = t.extract_points(0.1);
        t.set_optimize_points(true);
        let opt = t.extract_points(0.1);
        assert!(!opt.is_empty());
        assert!(opt.len() < raw.len(), "raw {} optimized {}", raw.len(), opt.len());
    }

    #[test]
    fn cached_frame_lifecycle() {
        let d = plane(200.0);
        let img = DepthImage { width: W, height: H, data: &d };
        let mut t = Tsdf::new(2.0);
        t.integrate_cached(1, &K, &Pose::identity(), &img, (10.0, 1000.0));
        t.integrate_cached(2, &K, &Pose::identity(), &img, (10.0, 1000.0));
        assert_eq!(t.cached_frames(), 2);
        let (_, w2) = t.voxel_at([0, 0, 100]).unwrap();
        assert!((w2 - 2.0).abs() < 1e-3);
        let mut shifted = Pose::identity();
        shifted.0[2][3] = 20.0;
        assert!(t.move_cached(1, &shifted));
        let (_, w_moved) = t.voxel_at([0, 0, 90]).unwrap();
        assert!((w_moved - 1.0).abs() < 1e-3);
        let (_, w_stay) = t.voxel_at([0, 0, 100]).unwrap();
        assert!((w_stay - 1.0).abs() < 1e-3);
        assert!(t.remove_cached(2));
        let (_, w_after) = t.voxel_at([0, 0, 100]).unwrap();
        assert!(w_after < 1e-3);
        assert!(!t.remove_cached(99));
        assert_eq!(t.cached_frames(), 1);
        assert!(t.remove_cached(1));
        assert_eq!(t.cached_frames(), 0);
        assert!(max_weight(&t) < 1e-3);
        t.integrate_cached(3, &K, &Pose::identity(), &img, (10.0, 1000.0));
        t.reset();
        assert_eq!(t.cached_frames(), 0);
        assert!(t.block_keys().is_empty());
    }

    #[test]
    fn cached_replace_removes_old() {
        let d = plane(200.0);
        let img = DepthImage { width: W, height: H, data: &d };
        let mut t = Tsdf::new(2.0);
        t.integrate_cached(7, &K, &Pose::identity(), &img, (10.0, 1000.0));
        let d2 = plane(220.0);
        let img2 = DepthImage { width: W, height: H, data: &d2 };
        t.integrate_cached(7, &K, &Pose::identity(), &img2, (10.0, 1000.0));
        assert_eq!(t.cached_frames(), 1);
        let (_, w_old) = t.voxel_at([0, 0, 100]).unwrap();
        assert!(w_old < 1e-3);
        let (_, w_new) = t.voxel_at([0, 0, 110]).unwrap();
        assert!((w_new - 1.0).abs() < 1e-3);
    }

    #[test]
    fn extract_surface_and_colored_integration() {
        let mut d1 = plane(200.0);
        let mut d2 = plane(200.0);
        // Single-frame outlier patch at 260 mm should be filtered when min_weight >= 1.2
        d2[4 * W + 4] = 260.0;
        d2[4 * W + 5] = 260.0;
        let mut cols = vec![Some([40u8, 120, 200]); W * H];
        cols[0] = None;
        let mut t = Tsdf::new(2.0);
        t.set_truncation(8.0);
        t.set_compute_normals(true);
        t.set_optimize_points(true);
        t.integrate_colored(&K, &Pose::identity(), &DepthImage { width: W, height: H, data: &d1 }, &cols, (10.0, 1000.0));
        d1[16 * W + 16] = 200.0;
        t.integrate_colored(&K, &Pose::identity(), &DepthImage { width: W, height: H, data: &d2 }, &cols, (10.0, 1000.0));
        let surf = t.extract_surface(1.2);
        assert!(!surf.points.is_empty());
        assert_eq!(surf.points.len(), surf.normals.len());
        assert_eq!(surf.points.len(), surf.colors.len());
        assert!(surf.colored_count > 0);
        for (p, n) in surf.points.iter().zip(&surf.normals) {
            assert!((p[2] - 200.0).abs() < 3.0, "unexpected outlier z={}", p[2]);
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            assert!((len - 1.0).abs() < 1e-4 && n[2] < -0.9, "bad normal {n:?}");
        }
        assert_eq!(surf.colors[0], [40, 120, 200]);
        let (ppts, pcols, total) = t.preview_surface(1.2, 32);
        assert!(!ppts.is_empty() && ppts.len() <= 32);
        assert_eq!(ppts.len(), pcols.len());
        assert!(total >= ppts.len());
    }

    #[test]
    fn raster_hits_thin_surface_without_skipping() {
        let mut t = Tsdf::new(1.0);
        t.set_truncation(4.0);
        let d1 = plane(320.0);
        let d2 = plane(200.0);
        t.integrate(&K, &Pose::identity(), &DepthImage { width: W, height: H, data: &d2 }, (10.0, 1000.0));
        t.integrate(&K, &Pose::identity(), &DepthImage { width: W, height: H, data: &d1 }, (10.0, 1000.0));
        let rast = t.raster(&K, &Pose::identity(), W, H, (10.0, 1000.0));
        let hit = rast[16 * W + 16];
        assert!((hit - 200.0).abs() < 0.5, "expected ~200 mm hit, got {hit}");
    }

    #[test]
    fn preview_surface_includes_x_and_y_facing_walls() {
        let mut t = Tsdf::new(2.0);
        t.set_truncation(8.0);
        // Integrate a camera looking along +X (world -> camera rotates +X onto +Z).
        let mut pose = Pose::identity();
        pose.0 = [
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        // Depth z_c = 100 corresponds to world x = -100, creating an X-facing plane.
        let d = plane(100.0);
        t.integrate(&K, &pose, &DepthImage { width: W, height: H, data: &d }, (10.0, 1000.0));
        let (pts, _, total) = t.preview_surface(0.0, 256);
        assert!(total > 0 && !pts.is_empty());
        assert!(pts.iter().any(|p| (p[0] + 100.0).abs() < 3.0), "missing X-facing wall");
    }

    #[test]
    fn integrate_does_not_bridge_large_depth_steps() {
        let mut t = Tsdf::new(1.0);
        t.set_truncation(4.0);
        let mut d = vec![200.0f32; W * H];
        for y in 0..H {
            for x in (W / 2)..W {
                d[y * W + x] = 260.0;
            }
        }
        t.integrate(&K, &Pose::identity(), &DepthImage { width: W, height: H, data: &d }, (10.0, 1000.0));
        let pts = t.extract_points(0.0);
        assert!(!pts.is_empty());
        let mid_flying = pts.iter().filter(|p| p[2] > 210.0 && p[2] < 250.0).count();
        assert_eq!(mid_flying, 0, "unexpected midpoint flying pixels across 60mm depth jump");
    }

    #[test]
    fn raster_reproduces_curved_sphere_depth() {
        let (w, h) = (64usize, 64usize);
        let k = Intrinsics { fx: 160.0, fy: 160.0, cx: 32.0, cy: 32.0 };
        let mut d = vec![0.0f32; w * h];
        for v in 0..h {
            for u in 0..w {
                let rx = (u as f32 - k.cx) / k.fx;
                let ry = (v as f32 - k.cy) / k.fy;
                let a = rx * rx + ry * ry + 1.0;
                let b = -2.0 * 340.0;
                let c = 340.0 * 340.0 - 50.0 * 50.0;
                let disc = b * b - 4.0 * a * c;
                if disc > 0.0 {
                    let z = (-b - disc.sqrt()) / (2.0 * a);
                    if z < 330.0 {
                        d[v * w + u] = z;
                    }
                }
            }
        }
        let mut t = Tsdf::new(1.0);
        t.set_truncation(4.0);
        t.set_gaussian_weight(true);
        t.integrate(&k, &Pose::identity(), &DepthImage { width: w, height: h, data: &d }, (200.0, 500.0));
        let rast = t.raster(&k, &Pose::identity(), w, h, (200.0, 500.0));
        let mut front_total = 0usize;
        let mut front_ok = 0usize;
        for i in 0..d.len() {
            let z = d[i];
            if z > 0.0 && z < 325.0 {
                front_total += 1;
                if rast[i] > 0.0 && (rast[i] - z).abs() < 0.5 {
                    front_ok += 1;
                }
            }
        }
        assert!(front_total > 0, "expected front-facing sphere pixels");
        let frac = front_ok as f64 / front_total as f64;
        assert!(frac > 0.95, "raster matched only {front_ok}/{front_total} ({:.1}%) pixels", frac * 100.0);
    }

    #[test]
    fn raster_weighted_ignores_single_frame_outlier_in_front() {
        let mut t = Tsdf::new(1.0);
        t.set_truncation(4.0);
        t.set_gaussian_weight(true);
        let d_base = plane(260.0);
        t.integrate(&K, &Pose::identity(), &DepthImage { width: W, height: H, data: &d_base }, (10.0, 1000.0));
        t.integrate(&K, &Pose::identity(), &DepthImage { width: W, height: H, data: &d_base }, (10.0, 1000.0));
        let mut d_out = plane(260.0);
        for y in 12..20 {
            for x in 12..20 {
                d_out[y * W + x] = 210.0;
            }
        }
        t.integrate(&K, &Pose::identity(), &DepthImage { width: W, height: H, data: &d_out }, (10.0, 1000.0));
        let idx = 16 * W + 16;
        let raw = t.raster(&K, &Pose::identity(), W, H, (10.0, 1000.0))[idx];
        assert!((raw - 210.0).abs() < 1.0, "expected unweighted raster near outlier 210.0, got {raw}");
        let weighted = t.raster_weighted(&K, &Pose::identity(), W, H, (10.0, 1000.0), 1.2)[idx];
        assert!((weighted - 260.0).abs() < 1.0, "expected weighted raster at converged 260.0, got {weighted}");
    }
}

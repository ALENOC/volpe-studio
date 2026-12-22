//! Registered depth frames kept with a scan, so that single frames can be
//! removed, split off or realigned and the surface fused again.
//!
//! File layout (little endian): `VOLPEFRM`, version, width, height, voxel,
//! near, far, four intrinsics, frame count; then per frame a pose (12 f64,
//! world to camera), flags, sample count, a bit mask of valid pixels, depths in
//! 1/64 mm, and optional RGB per valid pixel.

use std::{
    fs::File,
    io::{self, BufWriter, Read, Write},
    os::unix::fs::{FileExt, OpenOptionsExt},
    path::{Path, PathBuf},
    sync::atomic::{AtomicU64, Ordering},
};

use volpe_geom::{cloud::PointCloud, pose::Pose};
use volpe_io::Mesh;
use volpe_oneshot::decode::ScanRange;
use volpe_recon::{dense::{downsample_depth, refine_pose, scale_intrinsics}, multiview::{refine, View}, vmap::Intrinsics};
use volpe_tsdf::{DepthImage, Intrinsics as TsdfIntrinsics, Pose as TsdfPose, Tsdf};

const MAGIC: &[u8; 8] = b"VOLPEFRM";
const VERSION: u32 = 1;
const HEADER: usize = 8 + 4 * 6 + 8 * 4 + 4;
const FRAME_HEADER: usize = 12 * 8 + 4 + 4;
const DEPTH_STEPS: f32 = 64.0;
const HAS_COLOR: u32 = 1;
const KEY_FRAME: u32 = 2;
/// Largest accepted image side and frame count in a file.
const MAX_SIDE: u32 = 4096;
const MAX_FRAMES: u32 = 100_000;

/// Image and fusion settings shared by all frames of a scan.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Layout {
    pub width: usize,
    pub height: usize,
    pub intrinsics: Intrinsics,
    pub voxel: f32,
    pub range: ScanRange,
}

/// Position of one frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrameInfo {
    /// World-to-camera pose.
    pub pose: Pose,
    pub samples: usize,
    pub colored: bool,
    /// Seen from a clearly new viewpoint.
    pub key: bool,
}

#[derive(Clone)]
struct Entry {
    offset: u64,
    info: FrameInfo,
}

/// Depth and color of one frame on the layout grid.
type Samples = (Vec<f32>, Option<Vec<Option<[u8; 3]>>>);

/// Frames of one scan, stored on disk and read on demand.
pub struct FrameSet {
    layout: Layout,
    file: File,
    end: u64,
    entries: Vec<Entry>,
}

fn bad(text: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, text)
}

impl FrameSet {
    /// Path of the frames kept next to a scan file.
    pub fn companion(scan: &Path) -> PathBuf {
        scan.with_extension("frames")
    }

    /// Empty set backed by an unnamed temporary file.
    pub fn new(layout: Layout) -> io::Result<Self> {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        loop {
            let id = NEXT.fetch_add(1, Ordering::Relaxed);
            let path = std::env::temp_dir().join(format!("volpe-frames-{}-{id}", std::process::id()));
            let file = match std::fs::OpenOptions::new().read(true).write(true).create_new(true).mode(0o600).open(&path) {
                Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
                file => file?,
            };
            std::fs::remove_file(path)?;
            return Ok(Self { layout, file, end: 0, entries: Vec::new() });
        }
    }

    /// The same stored samples with frame positions of their own.
    pub(super) fn share(&self) -> io::Result<Self> {
        Ok(Self { layout: self.layout, file: self.file.try_clone()?, end: self.end, entries: self.entries.clone() })
    }

    pub fn layout(&self) -> &Layout {
        &self.layout
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn info(&self, index: usize) -> Option<FrameInfo> {
        self.entries.get(index).map(|e| e.info)
    }

    /// Adds a frame. `colors` holds one optional color per pixel.
    pub fn push(&mut self, pose: Pose, depth: &[f32], colors: Option<&[Option<[u8; 3]>]>) -> io::Result<()> {
        let pixels = self.layout.width * self.layout.height;
        if depth.len() != pixels || colors.is_some_and(|c| c.len() != pixels) {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "frame does not match the scan layout"));
        }
        let mut mask = vec![0u8; pixels.div_ceil(8)];
        let mut body = Vec::new();
        let mut tints = Vec::new();
        let mut samples = 0u32;
        for (i, &z) in depth.iter().enumerate() {
            let steps = z * DEPTH_STEPS;
            if !(steps >= 1.0 && steps < 65_535.5) {
                continue;
            }
            mask[i / 8] |= 1 << (i % 8);
            body.extend((steps.round() as u16).to_le_bytes());
            if let Some(colors) = colors {
                tints.extend(colors[i].unwrap_or([0; 3]));
            }
            samples += 1;
        }
        let key = self.entries.iter().rev().find(|e| e.info.key).is_none_or(|e| {
            let (turn, shift) = e.info.pose.compose(&pose.inverse()).to_rodrigues_trans();
            volpe_geom::linalg::norm(turn) > 0.10 || volpe_geom::linalg::norm(shift) > 20.0
        });
        let flags = if colors.is_some() { HAS_COLOR } else { 0 } | if key { KEY_FRAME } else { 0 };
        let mut bytes = Vec::with_capacity(FRAME_HEADER + mask.len() + body.len() + tints.len());
        write_pose(&mut bytes, &pose);
        bytes.extend(flags.to_le_bytes());
        bytes.extend(samples.to_le_bytes());
        bytes.extend(mask);
        bytes.extend(body);
        bytes.extend(tints);
        self.file.write_all_at(&bytes, self.end)?;
        let info = FrameInfo { pose, samples: samples as usize, colored: colors.is_some(), key };
        self.entries.push(Entry { offset: self.end, info });
        self.end += bytes.len() as u64;
        Ok(())
    }

    /// Copies frames of another set. `motion` maps points of this set's scan to
    /// the other one. Different image sizes of the same camera are resampled.
    pub fn append(&mut self, from: &FrameSet, frames: &[usize], motion: &Pose) -> Result<(), String> {
        let (to, source) = (self.layout, from.layout);
        for &index in frames {
            let (mut depth, mut colors) = from.read(index).map_err(|e| e.to_string())?;
            if (to.width, to.height, to.intrinsics) != (source.width, source.height, source.intrinsics) {
                let (a, b) = (to.intrinsics, source.intrinsics);
                let near = |i: usize, c: f64, f: f64, c2: f64, f2: f64, side: usize| {
                    let at = ((i as f64 - c) / f * f2 + c2).round();
                    (at >= 0.0 && at < side as f64).then_some(at as usize)
                };
                let columns: Vec<_> = (0..to.width).map(|x| near(x, a.cx, a.fx, b.cx, b.fx, source.width)).collect();
                let picks: Vec<Option<usize>> = (0..to.height).flat_map(|y| {
                    let row = near(y, a.cy, a.fy, b.cy, b.fy, source.height);
                    columns.iter().map(move |x| Some(row? * source.width + (*x)?))
                }).collect();
                depth = picks.iter().map(|p| p.map_or(0.0, |i| depth[i])).collect();
                colors = colors.map(|c| picks.iter().map(|p| p.and_then(|i| c[i])).collect());
            }
            let pose = from.entries[index].info.pose.compose(motion);
            self.push(pose, &depth, colors.as_deref()).map_err(|e| e.to_string())?;
        }
        self.layout.range.near = to.range.near.min(source.range.near);
        self.layout.range.far = to.range.far.max(source.range.far);
        Ok(())
    }

    /// Gives a frame another place.
    pub(super) fn set_pose(&mut self, index: usize, pose: Pose) {
        self.entries[index].info.pose = pose;
    }

    /// Stores the surface with another point spacing.
    pub(super) fn set_voxel(&mut self, voxel: f32) {
        self.layout.voxel = voxel;
    }

    /// Camera points of one frame, thinned to about `limit`.
    pub(super) fn view(&self, index: usize, limit: usize) -> io::Result<Vec<[f64; 3]>> {
        let (depth, _) = self.read(index)?;
        let (k, w) = (self.layout.intrinsics, self.layout.width);
        let step = self.entries[index].info.samples.div_ceil(limit.max(1)).max(1);
        Ok(depth.iter().enumerate().filter(|(_, z)| **z > 0.0).step_by(step).map(|(i, &z)| {
            let z = f64::from(z);
            [((i % w) as f64 - k.cx) / k.fx * z, ((i / w) as f64 - k.cy) / k.fy * z, z]
        }).collect())
    }

    fn size(&self, info: &FrameInfo) -> usize {
        let pixels = self.layout.width * self.layout.height;
        FRAME_HEADER + pixels.div_ceil(8) + info.samples * if info.colored { 5 } else { 2 }
    }

    pub(super) fn read(&self, index: usize) -> io::Result<Samples> {
        let entry = self.entries.get(index).ok_or_else(|| bad("no such frame"))?;
        let mut bytes = vec![0u8; self.size(&entry.info) - FRAME_HEADER];
        self.file.read_exact_at(&mut bytes, entry.offset + FRAME_HEADER as u64)?;
        let pixels = self.layout.width * self.layout.height;
        let (mask, rest) = bytes.split_at(pixels.div_ceil(8));
        let (steps, tints) = rest.split_at(entry.info.samples * 2);
        let mut depth = vec![0.0f32; pixels];
        let mut colors = entry.info.colored.then(|| vec![None; pixels]);
        let mut next = 0;
        for i in 0..pixels {
            if mask[i / 8] >> (i % 8) & 1 == 0 {
                continue;
            }
            let raw = steps.get(next * 2..next * 2 + 2).ok_or_else(|| bad("frame mask and samples disagree"))?;
            depth[i] = f32::from(u16::from_le_bytes([raw[0], raw[1]])) / DEPTH_STEPS;
            if let Some(colors) = &mut colors {
                let c = &tints[next * 3..next * 3 + 3];
                colors[i] = (c != [0; 3]).then(|| [c[0], c[1], c[2]]);
            }
            next += 1;
        }
        if next != entry.info.samples {
            return Err(bad("frame mask and samples disagree"));
        }
        Ok((depth, colors))
    }

    /// Writes the chosen frames, in order, to a new file.
    pub fn save(&self, frames: &[usize], path: &Path) -> Result<(), String> {
        let run = || -> io::Result<()> {
            let mut out = BufWriter::new(File::create(path)?);
            let l = &self.layout;
            out.write_all(MAGIC)?;
            for v in [VERSION, l.width as u32, l.height as u32] {
                out.write_all(&v.to_le_bytes())?;
            }
            for v in [l.voxel, l.range.near, l.range.far] {
                out.write_all(&v.to_le_bytes())?;
            }
            for v in [l.intrinsics.fx, l.intrinsics.fy, l.intrinsics.cx, l.intrinsics.cy] {
                out.write_all(&v.to_le_bytes())?;
            }
            out.write_all(&(frames.len() as u32).to_le_bytes())?;
            for &index in frames {
                let entry = self.entries.get(index).ok_or_else(|| bad("no such frame"))?;
                let mut bytes = vec![0u8; self.size(&entry.info)];
                self.file.read_exact_at(&mut bytes, entry.offset)?;
                // The pose in memory may have been refined since it was stored.
                let mut pose = Vec::with_capacity(96);
                write_pose(&mut pose, &entry.info.pose);
                bytes[..96].copy_from_slice(&pose);
                out.write_all(&bytes)?;
            }
            out.flush()
        };
        run().map_err(|e| format!("{}: {e}", path.display()))
    }

    /// Opens a frame file and indexes it without loading the samples.
    pub fn open(path: &Path) -> Result<Self, String> {
        let run = || -> io::Result<Self> {
            let mut file = File::open(path)?;
            let size = file.metadata()?.len();
            let mut head = [0u8; HEADER];
            file.read_exact(&mut head)?;
            let u = |at: usize| u32::from_le_bytes(head[at..at + 4].try_into().unwrap());
            let f = |at: usize| f32::from_le_bytes(head[at..at + 4].try_into().unwrap());
            let d = |at: usize| f64::from_le_bytes(head[at..at + 8].try_into().unwrap());
            if &head[..8] != MAGIC || u(8) != VERSION {
                return Err(bad("not a Volpe frame file"));
            }
            let (width, height, count) = (u(12), u(16), u(64));
            let layout = Layout {
                width: width as usize,
                height: height as usize,
                voxel: f(20),
                range: ScanRange { near: f(24), far: f(28) },
                intrinsics: Intrinsics { fx: d(32), fy: d(40), cx: d(48), cy: d(56) },
            };
            let k = layout.intrinsics;
            if width == 0 || height == 0 || width > MAX_SIDE || height > MAX_SIDE || count > MAX_FRAMES
                || !(layout.voxel >= 0.01 && layout.voxel <= 100.0) || !(layout.range.near > 0.0 && layout.range.far > layout.range.near)
                || !(k.fx > 0.0 && k.fy > 0.0) || [k.fx, k.fy, k.cx, k.cy].iter().any(|v| !v.is_finite())
            {
                return Err(bad("invalid frame file header"));
            }
            let pixels = layout.width * layout.height;
            let mut set = Self { layout, file, end: HEADER as u64, entries: Vec::with_capacity(count as usize) };
            for _ in 0..count {
                let mut head = [0u8; FRAME_HEADER];
                set.file.read_exact_at(&mut head, set.end)?;
                let v: [f64; 12] = std::array::from_fn(|i| f64::from_le_bytes(head[i * 8..i * 8 + 8].try_into().unwrap()));
                let flags = u32::from_le_bytes(head[96..100].try_into().unwrap());
                let samples = u32::from_le_bytes(head[100..104].try_into().unwrap()) as usize;
                if samples > pixels || v.iter().any(|c| !c.is_finite()) {
                    return Err(bad("invalid frame record"));
                }
                let pose = Pose::from_rt([[v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]]], [v[9], v[10], v[11]]);
                let info = FrameInfo { pose, samples, colored: flags & HAS_COLOR != 0, key: flags & KEY_FRAME != 0 };
                let offset = set.end;
                set.end += set.size(&info) as u64;
                if set.end > size {
                    return Err(bad("the frame file is truncated"));
                }
                set.entries.push(Entry { offset, info });
            }
            Ok(set)
        };
        run().map_err(|e| format!("{}: {e}", path.display()))
    }

    /// World-space points of one frame, thinned to at most `limit`.
    pub fn cloud(&self, index: usize, limit: usize) -> Result<PointCloud, String> {
        let (depth, colors) = self.read(index).map_err(|e| e.to_string())?;
        let info = self.entries[index].info;
        let (k, world) = (self.layout.intrinsics, info.pose.inverse());
        let step = info.samples.div_ceil(limit.max(1)).max(1);
        let mut cloud = PointCloud::default();
        for (i, &z) in depth.iter().enumerate().filter(|(_, z)| **z > 0.0).step_by(step) {
            let z = f64::from(z);
            let p = [((i % self.layout.width) as f64 - k.cx) / k.fx * z, ((i / self.layout.width) as f64 - k.cy) / k.fy * z, z];
            cloud.points.push(world.apply(p).map(|c| c as f32));
            if let Some(colors) = &colors {
                cloud.colors.push(colors[i].unwrap_or([128; 3]));
            }
        }
        Ok(cloud)
    }

    pub(super) fn volume(&self, frames: &[usize], colored: bool) -> Result<Tsdf, String> {
        let mut tsdf = new_volume(self.layout.voxel);
        let k = tsdf_intrinsics(self.layout.intrinsics);
        let range = (self.layout.range.near, self.layout.range.far);
        for &index in frames {
            let (depth, colors) = self.read(index).map_err(|e| e.to_string())?;
            let pose = TsdfPose(self.entries[index].info.pose.to_mat4());
            let image = DepthImage { width: self.layout.width, height: self.layout.height, data: &depth };
            match &colors {
                Some(colors) if colored => tsdf.integrate_colored(&k, &pose, &image, colors, range),
                _ => tsdf.integrate(&k, &pose, &image, range),
            }
        }
        Ok(tsdf)
    }

    /// Fuses the chosen frames into one surface sampled as oriented points.
    pub fn fuse(&self, frames: &[usize]) -> Result<Mesh, String> {
        if frames.is_empty() {
            return Err("choose at least one frame".into());
        }
        let (mesh, _) = surface(&self.volume(frames, true)?, frames.len());
        if mesh.positions.is_empty() {
            return Err("the chosen frames hold no surface".into());
        }
        Ok(mesh)
    }

    /// Adjusts all frames together so that surfaces seen at different moments
    /// coincide. Returns their mean distance before and after.
    pub fn settle(&mut self) -> Result<Option<(f64, f64)>, String> {
        let l = self.layout;
        let mut keys: Vec<usize> = (0..self.len()).filter(|&i| self.entries[i].info.key).collect();
        let thin = keys.len().div_ceil(110).max(1);
        keys = keys.into_iter().step_by(thin).collect();
        if self.len() > 1 && keys.last() != Some(&(self.len() - 1)) {
            keys.push(self.len() - 1);
        }
        if keys.len() < 4 {
            return Ok(None);
        }
        let k = scale_intrinsics(l.intrinsics, 2);
        let views = keys.iter().map(|&i| {
            let (depth, _) = self.read(i).map_err(|e| e.to_string())?;
            let (small, w, h) = downsample_depth(&depth, l.width, l.height, 2, (l.range.near, l.range.far));
            Ok(View::new(&small, w, h, k))
        }).collect::<Result<Vec<_>, String>>()?;
        let old: Vec<Pose> = keys.iter().map(|&i| self.entries[i].info.pose).collect();
        let mut new = old.clone();
        let Some(result) = refine(&views, &mut new) else { return Ok(None) };
        // World motion of each main view, blended over the frames between.
        let fixes: Vec<Pose> = new.iter().zip(&old).map(|(new, old)| new.inverse().compose(old)).collect();
        let mut segment = 0;
        for index in 0..self.len() {
            while segment + 2 < keys.len() && index > keys[segment + 1] {
                segment += 1;
            }
            let (from, to) = (keys[segment], keys[segment + 1]);
            let share = (index.saturating_sub(from) as f64 / (to - from) as f64).clamp(0.0, 1.0);
            let (turn, shift) = fixes[segment].inverse().compose(&fixes[segment + 1]).to_rodrigues_trans();
            let part = Pose::from_rodrigues_trans(turn.map(|c| c * share), shift.map(|c| c * share));
            let world = fixes[segment].compose(&part).compose(&self.entries[index].info.pose.inverse());
            self.entries[index].info.pose = world.inverse();
        }
        Ok(Some(result))
    }

    /// Volume with every frame, as built while scanning.
    pub(super) fn fused(&self) -> Result<Tsdf, String> {
        self.volume(&(0..self.len()).collect::<Vec<_>>(), true)
    }

    /// Realigns the chosen frames against the surface they form together.
    /// Returns how many moved and their mean correction in millimetres.
    pub fn realign(&mut self, frames: &[usize], passes: usize) -> Result<(usize, f64), String> {
        let l = self.layout;
        let (w, h, k) = (l.width, l.height, l.intrinsics);
        let range = (l.range.near, l.range.far);
        let (mut moved, mut total) = (0, 0.0);
        let mut volume = self.volume(frames, false)?;
        let full = tsdf_intrinsics(l.intrinsics);
        for _ in 0..passes.max(1) {
            (moved, total) = (0, 0.0);
            // The first frame holds the scan in place.
            for &index in frames.iter().skip(1) {
                let (depth, _) = self.read(index).map_err(|e| e.to_string())?;
                let pose = self.entries[index].info.pose;
                let image = DepthImage { width: l.width, height: l.height, data: &depth };
                // Compare with the surface made by the other frames only.
                volume.deintegrate(&full, &TsdfPose(pose.to_mat4()), &image, range);
                let model = volume.raster_weighted(&tsdf_intrinsics(k), &TsdfPose(pose.to_mat4()), w, h, range, 0.05);
                let mut placed = pose;
                if let Some((refined, overlap)) = refine_pose(&depth, &model, w, h, k, pose) {
                    if overlap >= 0.4 {
                        let (_, shift) = refined.compose(&pose.inverse()).to_rodrigues_trans();
                        total += volpe_geom::linalg::norm(shift);
                        moved += 1;
                        placed = refined;
                    }
                }
                self.entries[index].info.pose = placed;
                volume.integrate(&full, &TsdfPose(placed.to_mat4()), &image, range);
            }
        }
        Ok((moved, if moved > 0 { total / moved as f64 } else { 0.0 }))
    }
}

fn write_pose(out: &mut Vec<u8>, pose: &Pose) {
    for v in pose.rot.iter().flatten().chain(&pose.trans) {
        out.extend(v.to_le_bytes());
    }
}

pub(super) fn tsdf_intrinsics(k: Intrinsics) -> TsdfIntrinsics {
    TsdfIntrinsics { fx: k.fx as f32, fy: k.fy as f32, cx: k.cx as f32, cy: k.cy as f32 }
}

/// Fusion volume with the settings every scan uses.
pub(super) fn new_volume(voxel: f32) -> Tsdf {
    let mut tsdf = Tsdf::new(voxel);
    tsdf.set_truncation((4.0 * voxel).max(4.0));
    tsdf.set_gaussian_weight(true);
    tsdf.set_compute_normals(true);
    tsdf.set_optimize_points(true);
    tsdf
}

/// Oriented surface points of a volume and how many carry an observed color.
/// The longer the scan, the more views must agree on a surface.
pub(super) fn surface(tsdf: &Tsdf, frames: usize) -> (Mesh, usize) {
    let trusted = if frames < 4 { 0.0 } else { (frames as f32 * 0.027).clamp(1.5, 7.0) };
    let mut found = tsdf.extract_surface(trusted);
    if found.points.is_empty() && trusted > 0.0 {
        found = tsdf.extract_surface(0.0);
    }
    let mut mesh = Mesh {
        positions: found.points,
        normals: Some(found.normals),
        colors: (!found.colors.is_empty()).then_some(found.colors),
        ..Mesh::default()
    };
    let mut colored = found.colored_count;
    if frames >= 30 {
        let keep = sizable_parts(&mesh.positions, 3.0 * tsdf.voxel());
        let kept = keep.iter().filter(|k| **k).count();
        if kept < keep.len() {
            colored = (colored as f64 * kept as f64 / keep.len().max(1) as f64).round() as usize;
            mesh = volpe_mesh::select::extract(&mesh, &keep);
        }
    }
    (mesh, colored)
}

/// Marks the points of every connected part except specks.
fn sizable_parts(points: &[[f32; 3]], cell: f32) -> Vec<bool> {
    let smallest = (points.len() / 300).clamp(20, 200);
    let mut keep = vec![false; points.len()];
    for part in crate::quality::parts(points, cell).into_iter().filter(|part| part.len() >= smallest) {
        part.into_iter().for_each(|i| keep[i] = true);
    }
    keep
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use volpe_geom::linalg;

    pub(in crate::reconstruct) fn layout() -> Layout {
        Layout {
            width: 320,
            height: 180,
            intrinsics: Intrinsics { fx: 260.0, fy: 260.0, cx: 160.0, cy: 90.0 },
            voxel: 1.0,
            range: ScanRange { near: 100.0, far: 600.0 },
        }
    }

    /// Bumpy ball of radius 50 mm at z = 300 seen by a camera at `pose`.
    pub(in crate::reconstruct) fn view(pose: &Pose) -> Vec<f32> {
        let l = layout();
        let world = pose.inverse();
        let radius = |p: [f64; 3]| 50.0 + 3.0 * (p[0] * 0.11).sin() + 3.0 * (p[1] * 0.13 + 1.0).sin() + 2.0 * (p[2] * 0.12).cos();
        (0..l.width * l.height).map(|i| {
            let ray = [((i % l.width) as f64 - l.intrinsics.cx) / l.intrinsics.fx, ((i / l.width) as f64 - l.intrinsics.cy) / l.intrinsics.fy, 1.0];
            let mut z = 200.0;
            for _ in 0..80 {
                let p = linalg::sub(world.apply(linalg::scale(ray, z)), [0.0, 0.0, 300.0]);
                let gap = linalg::norm(p) - radius(p);
                if gap < 0.01 {
                    return z as f32;
                }
                z += gap * 0.7;
                if z > 400.0 {
                    break;
                }
            }
            0.0
        }).collect()
    }

    pub(in crate::reconstruct) fn pose(i: usize) -> Pose {
        // Orbit around the ball center, which sits 300 mm in front of the first view.
        let turn = Pose::from_rodrigues_trans([0.0, 0.06 * i as f64, 0.0], [0.0; 3]);
        let c = [0.0, 0.0, 300.0];
        Pose { rot: turn.rot, trans: linalg::sub(c, turn.apply(c)) }
    }

    #[test]
    fn frames_survive_the_file_and_can_be_left_out() {
        let mut set = FrameSet::new(layout()).unwrap();
        let colors = vec![Some([200, 40, 10]); 320 * 180];
        for i in 0..6 {
            set.push(pose(i), &view(&pose(i)), (i % 2 == 0).then_some(&colors[..])).unwrap();
        }
        assert!(set.info(0).unwrap().key && !set.info(1).unwrap().key);
        let path = std::env::temp_dir().join(format!("volpe-frames-test-{}.frames", std::process::id()));
        set.save(&[0, 2, 3], &path).unwrap();
        let back = FrameSet::open(&path).unwrap();
        assert_eq!(back.len(), 3);
        assert_eq!(back.layout(), set.layout());
        assert_eq!(back.info(1), set.info(2));
        let (depth, tint) = back.read(1).unwrap();
        assert!(depth.iter().zip(&view(&pose(2))).all(|(a, b)| (a - b).abs() <= 0.5 / DEPTH_STEPS));
        assert!(tint.unwrap().iter().flatten().all(|c| *c == [200, 40, 10]));
        assert!(back.read(2).unwrap().1.is_none());

        let mesh = back.fuse(&[0, 1, 2]).unwrap();
        for p in &mesh.positions {
            let d = linalg::norm(linalg::sub(p.map(f64::from), [0.0, 0.0, 300.0]));
            assert!((40.0..60.0).contains(&d), "stray point at {d}");
        }
        let mut bytes = std::fs::read(&path).unwrap();
        bytes.truncate(bytes.len() - 10);
        std::fs::write(&path, bytes).unwrap();
        assert!(FrameSet::open(&path).is_err());
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn frames_join_another_scan_at_the_right_place() {
        let mut target = FrameSet::new(layout()).unwrap();
        for i in 0..3 {
            target.push(pose(i), &view(&pose(i)), None).unwrap();
        }
        // The second scan has its own origin and half the image size.
        let motion = Pose::from_rodrigues_trans([0.2, -0.1, 0.4], [30.0, -20.0, 10.0]);
        let full = view(&pose(5));
        let mut half = layout();
        (half.width, half.height) = (160, 90);
        half.intrinsics = Intrinsics { fx: 130.0, fy: 130.0, cx: 80.0, cy: 45.0 };
        let depth: Vec<f32> = (0..160 * 90).map(|i| full[(i / 160) * 2 * 320 + (i % 160) * 2]).collect();
        let mut other = FrameSet::new(half).unwrap();
        other.push(pose(5).compose(&motion.inverse()), &depth, None).unwrap();
        let mut both = FrameSet::new(*target.layout()).unwrap();
        both.append(&target, &[0, 1, 2], &Pose::identity()).unwrap();
        both.append(&other, &[0], &motion).unwrap();
        assert_eq!((both.len(), both.layout()), (4, target.layout()));
        let cloud = both.cloud(3, 5000).unwrap();
        assert!(cloud.points.len() > 1000);
        for p in cloud.points {
            let d = linalg::norm(linalg::sub(p.map(f64::from), [0.0, 0.0, 300.0]));
            assert!((40.0..60.0).contains(&d), "stray point at {d}");
        }
    }

    #[test]
    fn specks_are_dropped_and_parts_kept() {
        let mut points: Vec<[f32; 3]> = (0..900).map(|i| [(i % 30) as f32, (i / 30) as f32, 0.0]).collect();
        points.extend((0..100).map(|i| [100.0 + (i % 10) as f32, (i / 10) as f32, 0.0]));
        points.extend((0..5).map(|i| [50.0 + i as f32, 50.0, 0.0]));
        let keep = sizable_parts(&points, 3.0);
        assert!(keep[..1000].iter().all(|k| *k) && keep[1000..].iter().all(|k| !*k));
    }

    #[test]
    fn settling_undoes_the_drift_of_a_full_turn() {
        let mut set = FrameSet::new(layout()).unwrap();
        let round = |i: usize| {
            let turn = Pose::from_rodrigues_trans([0.0, std::f64::consts::TAU * i as f64 / 30.0, 0.0], [0.0; 3]);
            let c = [0.0, 0.0, 300.0];
            Pose { rot: turn.rot, trans: linalg::sub(c, turn.apply(c)) }
        };
        for i in 0..=32 {
            // Each view inherits a bit more error than the one before.
            let drift = Pose::from_rodrigues_trans([0.0, 0.0, 0.0008 * i as f64], [0.10 * i as f64, -0.08 * i as f64, 0.06 * i as f64]);
            set.push(round(i).compose(&drift), &view(&round(i)), None).unwrap();
        }
        // The last views look at the same side as the first ones.
        let gap = |set: &FrameSet| {
            let world = |i: usize| set.info(i).unwrap().pose.inverse().compose(&round(i));
            [[0.0, 0.0, 250.0], [25.0, 10.0, 260.0]].iter().map(|&p| linalg::dist(world(31).apply(p), world(1).apply(p))).fold(0.0, f64::max)
        };
        let before = gap(&set);
        let (rough, fine) = set.settle().unwrap().unwrap();
        assert!(before > 3.0 && gap(&set) < 0.5, "{before} became {}", gap(&set));
        assert!(fine < rough);
    }

    #[test]
    fn realigning_pulls_a_shifted_frame_back() {
        let mut set = FrameSet::new(layout()).unwrap();
        for i in 0..7 {
            let mut stored = pose(i);
            if i == 3 {
                stored.trans = linalg::add(stored.trans, [1.6, -1.2, 0.9]);
            }
            set.push(stored, &view(&pose(i)), None).unwrap();
        }
        // Largest misplacement over points of the ball, which is what the surface shows.
        let miss = |set: &FrameSet| {
            let (got, want) = (set.info(3).unwrap().pose.inverse(), pose(3).inverse());
            [[-30.0, 0.0, 260.0], [30.0, 0.0, 260.0], [0.0, 30.0, 260.0], [0.0, -30.0, 260.0]].iter()
                .map(|&p| linalg::dist(got.apply(p), want.apply(p))).fold(0.0, f64::max)
        };
        let before = miss(&set);
        let (moved, _) = set.realign(&[0, 1, 2, 3, 4, 5, 6], 3).unwrap();
        assert!(moved >= 5, "moved {moved}");
        assert!(miss(&set) < before * 0.15, "{} -> {}", before, miss(&set));
    }
}

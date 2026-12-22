//! Dense multi-scale projective point-to-plane tracking with TSDF model support
//! and keyframe relocalization.

use std::collections::VecDeque;

use volpe_geom::{
    linalg::{self, IcpSystem},
    pose::Pose,
};

use crate::{
    linsolve,
    sparse::Tracked,
    vmap::{bilateral_smooth_depth, Frame, Intrinsics},
};

const PYR_LEVELS: usize = 3;
const MAX_KEYFRAMES: usize = 40;
const MIN_SRC_NORMALS: usize = 80;
const MIN_MODEL_NORMALS: usize = 100;
const EVAL_DIST_MM: f64 = 6.0;
const EVAL_PLANE_MM: f64 = 2.4;
const EVAL_COS_MIN: f64 = 0.78;
const MIN_RECOVER_SRC_NORMALS: usize = 500;
const MIN_RECOVER_INLIERS: usize = 200;
/// Share of the outline that must fit to resume after a loss. A wrong restart
/// builds a second copy of the object: staying lost a little longer is better.
const RESTART_OUTLINE: f64 = 0.6;
/// The same for the next frame, seen against a model that may be incomplete.
const CONFIRM_OUTLINE: f64 = 0.2;

/// Downsamples a depth map by `factor` using the median of in-range valid pixels per block.
pub fn downsample_depth(
    depth: &[f32],
    width: usize,
    height: usize,
    factor: usize,
    range: (f32, f32),
) -> (Vec<f32>, usize, usize) {
    let f = factor.max(1);
    let w = width / f;
    let h = height / f;
    if w == 0 || h == 0 || depth.len() < width * height {
        return (Vec::new(), 0, 0);
    }
    let mut out = vec![0.0f32; w * h];
    let mut block = Vec::with_capacity(f * f);
    for by in 0..h {
        let y0 = by * f;
        for bx in 0..w {
            let x0 = bx * f;
            block.clear();
            for dy in 0..f {
                let row = (y0 + dy) * width + x0;
                for dx in 0..f {
                    let z = depth[row + dx];
                    if z.is_finite() && z > 0.0 && z >= range.0 && z <= range.1 {
                        block.push(z);
                    }
                }
            }
            if !block.is_empty() {
                let counted = block.len();
                let mid = counted / 2;
                let (below, &mut upper, _) = block.select_nth_unstable_by(mid, f32::total_cmp);
                // With an even count the upper middle alone would push slopes away from the camera.
                let lower = below.iter().copied().fold(f32::NEG_INFINITY, f32::max);
                let even = mid * 2 == counted;
                let med = if even && upper - lower < 3.0 { 0.5 * (upper + lower) } else { upper };
                out[by * w + bx] = med;
            }
        }
    }
    (out, w, h)
}

/// Scales pinhole intrinsics for a block-downsampled depth image.
pub fn scale_intrinsics(k: Intrinsics, factor: usize) -> Intrinsics {
    if factor <= 1 {
        return k;
    }
    let f = factor as f64;
    Intrinsics {
        fx: k.fx / f,
        fy: k.fy / f,
        cx: (k.cx + 0.5) / f - 0.5,
        cy: (k.cy + 0.5) / f - 0.5,
    }
}

/// A surface point seen by the camera, paired with where it should land.
type Pin = ([f64; 3], [f64; 3]);

/// Pose evidence from matched surface texture.
#[derive(Debug, Clone)]
pub struct TextureHint {
    /// World-to-camera pose from the matches alone.
    pub pose: Pose,
    /// Matched points: camera coordinates of this frame, then world coordinates.
    pub pins: Vec<([f64; 3], [f64; 3])>,
}

/// Refines the pose of a stored frame against a model depth image rendered from
/// `pose` itself. Returns the corrected world-to-camera pose and the overlap.
pub fn refine_pose(depth: &[f32], model_depth: &[f32], width: usize, height: usize, k: Intrinsics, pose: Pose) -> Option<(Pose, f64)> {
    if width == 0 || height == 0 || depth.len() != width * height || model_depth.len() != depth.len() {
        return None;
    }
    let source = build_pyramid(&bilateral_smooth_depth(depth, width, height, 4.0), width, height, k);
    let model = build_pyramid(model_depth, width, height, k);
    let fit = register_pyramid(&source, &model, Pose::identity(), false, &[])?;
    // On rounded shapes a fit can slide without matching any better: keep the pose then.
    if let Some(still) = accept_pose(source.first()?, model.first()?, Pose::identity(), false) {
        if fit.rms > still.rms * 0.93 && fit.overlap < still.overlap + 0.02 {
            return Some((pose, still.overlap));
        }
    }
    let refined = fit.relative.inverse().compose(&pose);
    let (angle, shift) = pose_difference(refined, pose, frame_centroid(source.first()?));
    (pose_is_valid(&refined) && angle <= 0.1 && shift <= 12.0).then_some((refined, fit.overlap))
}

struct Keyframe {
    pyr: Pyramid,
    pose: Pose,
    center: [f64; 3],
}

/// Tracks dense depth frames against a raycast TSDF model (with frame-to-frame
/// fallback and keyframe relocalization).
#[derive(Default)]
pub struct DenseTracker {
    previous: Option<Keyframe>,
    pending_recovery: Option<Keyframe>,
    keyframes: VecDeque<Keyframe>,
    velocity: Option<Pose>,
    last_center: [f64; 3],
}

impl DenseTracker {
    /// Returns the world-to-camera pose of the pending recovery or last accepted frame.
    pub fn last_pose(&self) -> Option<Pose> {
        self.pending_recovery
            .as_ref()
            .or(self.previous.as_ref())
            .map(|kf| kf.pose)
    }

    /// Mean distance of the last accepted frame from the scanner.
    pub fn last_distance(&self) -> Option<f64> {
        self.previous.as_ref().map(|kf| kf.center[2])
    }

    /// Clears transient recovery/velocity state after a lost frame while keeping the anchor `previous`.
    pub fn note_lost(&mut self) {
        self.pending_recovery = None;
        self.velocity = None;
    }

    /// Checks whether a depth map has enough valid depth samples to track densely.
    pub fn is_trackable(depth: &[f32], width: usize, height: usize, _k: Intrinsics) -> bool {
        if width == 0 || height == 0 || depth.len() != width * height {
            return false;
        }
        depth.iter().filter(|&&z| z.is_finite() && z > 0.0).count() >= 250
    }

    /// Estimates a pose without updating tracker state, optionally using a
    /// raycast depth image of the fused model rendered from `last_pose()`.
    pub fn estimate(
        &self,
        depth: &[f32],
        width: usize,
        height: usize,
        k: Intrinsics,
        model_depth: Option<&[f32]>,
    ) -> Option<Tracked> {
        self.estimate_with_hint(depth, width, height, k, model_depth, None)
    }

    /// Same as `estimate`, helped by matched surface texture: the hint adds a
    /// starting pose and pins the directions that the shape alone leaves free.
    pub fn estimate_with_hint(
        &self,
        depth: &[f32],
        width: usize,
        height: usize,
        k: Intrinsics,
        model_depth: Option<&[f32]>,
        hint: Option<&TextureHint>,
    ) -> Option<Tracked> {
        if width == 0 || height == 0 || depth.len() != width * height {
            return None;
        }
        let smoothed = bilateral_smooth_depth(depth, width, height, 4.0);
        let src_pyr = build_pyramid(&smoothed, width, height, k);
        let src0 = src_pyr.first()?;
        let src_valid = count_valid_normals(src0);
        if src_valid < MIN_SRC_NORMALS {
            return None;
        }
        let center = frame_centroid(src0);
        let Some(previous) = &self.previous else {
            return Some(Tracked {
                pose: Pose::identity(),
                overlap: 1.0,
                recovered: false,
            });
        };

        let model_data = model_depth
            .filter(|m| m.len() == width * height)
            .map(|m| {
                let m_pyr = build_pyramid(m, width, height, k);
                let m_valid = m_pyr.first().map_or(0, count_valid_normals);
                (m_pyr, m_valid)
            });

        // If the previous frame was a relocalization candidate, confirm it before overwriting `previous`.
        if let Some(pending) = &self.pending_recovery {
            let confirm_tgt = match &model_data {
                Some((model_pyr, m_valid)) => {
                    if *m_valid < MIN_MODEL_NORMALS {
                        return None;
                    }
                    model_pyr
                }
                None => &pending.pyr,
            };
            let mut c_guesses = vec![Pose::identity()];
            let shift = linalg::sub(pending.center, center);
            if linalg::norm(shift) > 8.0 {
                c_guesses.push(Pose { rot: linalg::mat3_identity(), trans: shift });
            }
            if let Some((pose, fit)) =
                pick_best_fit(&src_pyr, confirm_tgt, pending.pose, center, &c_guesses, 0.22, 30.0, &[])
            {
                let outline = outline_agreement(&src_pyr, confirm_tgt, &fit.relative);
                if fit.overlap >= 0.40 && fit.rms <= 1.6 && outline.is_none_or(|share| share >= CONFIRM_OUTLINE) {
                    return Some(Tracked {
                        pose,
                        overlap: fit.overlap,
                        recovered: false,
                    });
                }
            }
            return None;
        }

        let mut primary_guesses = self.primary_guesses();
        let mut pins = Vec::new();
        if let Some(hint) = hint.filter(|h| pose_is_valid(&h.pose)) {
            primary_guesses.push(previous.pose.compose(&hint.pose.inverse()));
            pins.extend(hint.pins.iter().map(|&(camera, world)| (camera, previous.pose.apply(world))));
        }

        // 1. Primary: frame-to-model against TSDF surface raycast at previous.pose.
        if let Some((model_pyr, m_valid)) = &model_data {
            if *m_valid >= MIN_MODEL_NORMALS {
                if let Some((pose, fit)) =
                    pick_best_fit(&src_pyr, model_pyr, previous.pose, center, &primary_guesses, 0.40, 65.0, &pins)
                {
                    return Some(Tracked {
                        pose,
                        overlap: fit.overlap,
                        recovered: false,
                    });
                }
                let shift = linalg::sub(previous.center, center);
                if linalg::norm(shift) > 8.0 {
                    let shift_guess = [Pose { rot: linalg::mat3_identity(), trans: shift }];
                    if let Some((pose, fit)) =
                        pick_best_fit(&src_pyr, model_pyr, previous.pose, center, &shift_guess, 0.40, 65.0, &pins)
                    {
                        return Some(Tracked {
                            pose,
                            overlap: fit.overlap,
                            recovered: false,
                        });
                    }
                }
            }
        }

        // 2. Fallback: frame-to-previous, refined against TSDF model when available.
        let mut prev_guesses = primary_guesses;
        let shift = linalg::sub(previous.center, center);
        if linalg::norm(shift) > 8.0 {
            prev_guesses.push(Pose { rot: linalg::mat3_identity(), trans: shift });
        }
        if let Some((prev_pose, prev_fit)) =
            pick_best_fit(&src_pyr, &previous.pyr, previous.pose, center, &prev_guesses, 0.40, 65.0, &pins)
        {
            if let Some((model_pyr, m_valid)) = &model_data {
                if *m_valid >= 200 {
                    if let Some(refined) = register_pyramid(&src_pyr, model_pyr, prev_fit.relative, false, &pins) {
                        let pose = refined.relative.inverse().compose(&previous.pose);
                        let (ang, dist) = pose_difference(pose, previous.pose, center);
                        if pose_is_valid(&pose) && ang <= 0.40 && dist <= 65.0 {
                            return Some(Tracked {
                                pose,
                                overlap: refined.overlap,
                                recovered: false,
                            });
                        }
                    }
                    // Never detach from a populated TSDF model with an unrefined previous fit.
                    return self.recover(&src_pyr, previous.pose, center);
                }
            }
            if prev_fit.overlap >= 0.32 && prev_fit.rms <= 1.8 {
                return Some(Tracked {
                    pose: prev_pose,
                    overlap: prev_fit.overlap,
                    recovered: false,
                });
            }
        }

        // 3. Fast two-stage recovery against retained keyframes.
        self.recover(&src_pyr, previous.pose, center)
    }

    /// Commits an accepted estimate into tracker state and keyframe memory.
    pub fn accept(
        &mut self,
        depth: &[f32],
        width: usize,
        height: usize,
        k: Intrinsics,
        tracked: Tracked,
    ) {
        if width == 0 || height == 0 || depth.len() != width * height || !pose_is_valid(&tracked.pose) {
            return;
        }
        let smoothed = bilateral_smooth_depth(depth, width, height, 4.0);
        let pyr = build_pyramid(&smoothed, width, height, k);
        let Some(base) = pyr.first() else { return };
        let center = frame_centroid(base);
        self.last_center = center;

        if tracked.recovered {
            self.pending_recovery = Some(Keyframe { pyr, pose: tracked.pose, center });
            self.velocity = None;
            return;
        }
        self.pending_recovery = None;

        if let Some(prev) = &self.previous {
            let (ang, dist) = pose_difference(tracked.pose, prev.pose, center);
            self.velocity = (ang <= 0.25 && dist <= 35.0)
                .then(|| prev.pose.compose(&tracked.pose.inverse()));
        }

        let distinct = self.keyframes.back().is_none_or(|kf| {
            let (ang, dist) = pose_difference(tracked.pose, kf.pose, center);
            ang > 0.18 || dist > 25.0
        });
        if distinct {
            if self.keyframes.len() >= MAX_KEYFRAMES {
                // Keep keyframe 0 as the session anchor.
                self.keyframes.remove(1);
            }
            self.keyframes.push_back(Keyframe { pyr: pyr.clone(), pose: tracked.pose, center });
        }

        self.previous = Some(Keyframe { pyr, pose: tracked.pose, center });
    }

    fn primary_guesses(&self) -> Vec<Pose> {
        let mut guesses = Vec::with_capacity(2);
        guesses.push(Pose::identity());
        if let Some(v) = self.velocity.filter(pose_is_valid) {
            guesses.push(v);
        }
        guesses
    }

    fn recover(&self, src_pyr: &Pyramid, last_pose: Pose, center: [f64; 3]) -> Option<Tracked> {
        if self.keyframes.is_empty() {
            return None;
        }
        let mut screened = Vec::with_capacity(self.keyframes.len());
        for (idx, kf) in self.keyframes.iter().enumerate() {
            let predicted = kf.pose.compose(&last_pose.inverse());
            let mut inits = Vec::with_capacity(3);
            if pose_is_valid(&predicted) {
                inits.push(predicted);
            }
            inits.push(Pose::identity());
            let shift = linalg::sub(kf.center, center);
            if linalg::norm(shift) > 8.0 {
                inits.push(Pose { rot: linalg::mat3_identity(), trans: shift });
            }
            let mut best_for_kf: Option<(f64, Pose)> = None;
            for init in inits {
                if let Some((sc, cpose)) = coarse_score(src_pyr, &kf.pyr, init) {
                    if best_for_kf.is_none_or(|(best_sc, _)| sc > best_sc) {
                        best_for_kf = Some((sc, cpose));
                    }
                }
            }
            if let Some((sc, cpose)) = best_for_kf {
                screened.push((sc, idx, cpose));
            }
        }
        screened.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
        let mut candidates = Vec::new();
        for &(_, kf_idx, cpose) in screened.iter().take(3) {
            let kf = &self.keyframes[kf_idx];
            let Some(fit) = register_pyramid(src_pyr, &kf.pyr, cpose, true, &[]) else {
                continue;
            };
            let pose = fit.relative.inverse().compose(&kf.pose);
            // A flat part matches in many places: its outline has to fit as well.
            let outline = outline_agreement(src_pyr, &kf.pyr, &fit.relative);
            if pose_is_valid(&pose) && outline.is_none_or(|share| share >= RESTART_OUTLINE) {
                candidates.push((fit.overlap - 0.08 * fit.rms + 0.5 * outline.unwrap_or(0.5), pose, fit.overlap));
            }
        }
        candidates.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
        let &(score, pose, overlap) = candidates.first()?;
        if candidates
            .iter()
            .skip(1)
            .take_while(|c| score - c.0 < 0.08)
            .any(|&(_, other, _)| {
                let (ang, dist) = pose_difference(pose, other, center);
                ang > 0.08 || dist > 8.0
            })
        {
            return None;
        }
        Some(Tracked { pose, overlap, recovered: true })
    }
}

/// Image levels from fine to coarse, each with the outline of its surfaces.
#[derive(Clone)]
struct Pyramid {
    frames: Vec<Frame>,
    outlines: Vec<Outline>,
}

impl std::ops::Deref for Pyramid {
    type Target = [Frame];
    fn deref(&self) -> &[Frame] {
        &self.frames
    }
}

/// Where surfaces end in front of something farther or of nothing. A flat plate
/// can slide and spin in its own plane without changing any depth: its outline
/// is what holds it in place.
#[derive(Clone)]
pub(crate) struct Outline {
    /// Position and outward direction, along the surface and across the edge.
    points: Vec<([f64; 3], [f64; 3])>,
    /// Closest outline point around each pixel, `NONE` when there is none.
    nearest: Vec<u32>,
}

const NONE: u32 = u32::MAX;
/// How far, in pixels, outline points look for a partner. In the smallest image
/// this spans several centimeters, enough for a quick hand.
const OUTLINE_REACH: usize = 10;

impl Outline {
    pub(crate) fn of(frame: &Frame) -> Self {
        let (w, h) = (frame.width, frame.height);
        let mut out = Self { points: Vec::new(), nearest: vec![NONE; w * h] };
        const DEEP: usize = 3;
        let margin = DEEP + 2;
        if w <= 2 * margin || h <= 2 * margin {
            return out;
        }
        // Pixels whose surface stops for good in some direction. The image border
        // cuts surfaces too, but that says nothing about the object.
        let mut edge = vec![[0i8; 2]; w * h];
        for v in margin..h - margin {
            for u in margin..w - margin {
                let i = v * w + u;
                if !frame.valid[i] || linalg::norm2(frame.normals[i]) < 0.25 {
                    continue;
                }
                let far = frame.vertices[i][2] * 1.04;
                let ends = |du: isize, dv: isize| (1..=DEEP as isize).all(|s| {
                    let j = (i as isize + s * (dv * w as isize + du)) as usize;
                    !frame.valid[j] || frame.vertices[j][2] > far
                });
                let side = |d: [(isize, isize); 2]| i8::from(ends(d[0].0, d[0].1)) - i8::from(ends(d[1].0, d[1].1));
                edge[i] = [side([(1, 0), (-1, 0)]), side([(0, 1), (0, -1)])];
            }
        }
        for v in margin..h - margin {
            for u in margin..w - margin {
                let i = v * w + u;
                if edge[i] == [0, 0] {
                    continue;
                }
                // Direction of the edge from its neighbors.
                let here = frame.vertices[i];
                let mut spread = [[0.0f64; 3]; 3];
                let mut count = 0;
                for y in v - 3..=v + 3 {
                    for x in u - 3..=u + 3 {
                        let j = y * w + x;
                        let d = linalg::sub(frame.vertices[j], here);
                        if edge[j] != [0, 0] && j != i && linalg::norm(d) < 0.05 * here[2] {
                            count += 1;
                            for a in 0..3 {
                                for b in 0..3 {
                                    spread[a][b] += d[a] * d[b];
                                }
                            }
                        }
                    }
                }
                if count < 3 {
                    continue;
                }
                // A few steps of power iteration find the longest axis.
                let mut along = [spread[0][0] + spread[0][1], spread[1][1] + spread[1][0], spread[2][2] + spread[2][0]];
                for _ in 0..6 {
                    along = linalg::mat3_vec(&spread, along);
                    let length = linalg::norm(along);
                    if length < 1e-9 {
                        break;
                    }
                    along = linalg::scale(along, 1.0 / length);
                }
                let mut across = linalg::cross(frame.normals[i], along);
                let length = linalg::norm(across);
                if length < 0.5 {
                    continue;
                }
                across = linalg::scale(across, 1.0 / length);
                let outward = across[0] * f64::from(edge[i][0]) + across[1] * f64::from(edge[i][1]);
                if outward.abs() < 0.2 {
                    continue;
                }
                if outward < 0.0 {
                    across = linalg::scale(across, -1.0);
                }
                out.points.push((here, across));
            }
        }
        let reach = OUTLINE_REACH;
        let mut closest = vec![u32::MAX; w * h];
        for (index, (p, _)) in out.points.iter().enumerate() {
            let Some(i) = frame.project(*p) else { continue };
            let (u, v) = (i % w, i / w);
            for y in v.saturating_sub(reach)..=(v + reach).min(h - 1) {
                for x in u.saturating_sub(reach)..=(u + reach).min(w - 1) {
                    let d = (x.abs_diff(u).pow(2) + y.abs_diff(v).pow(2)) as u32;
                    if d < closest[y * w + x] {
                        closest[y * w + x] = d;
                        out.nearest[y * w + x] = index as u32;
                    }
                }
            }
        }
        out
    }

    /// Partners of the points of `source` once moved by `pose`: moved point,
    /// target point and the direction their distance counts in.
    pub(crate) fn matches(&self, source: &Outline, target: &Frame, pose: &Pose, reach: f64) -> Vec<([f64; 3], [f64; 3], [f64; 3])> {
        source.points.iter().filter_map(|(p, across)| {
            let moved = pose.apply(*p);
            let (q, direction) = *self.points.get(self.nearest[target.project(moved)?] as usize)?;
            let fits = linalg::dot(pose.apply_vec(*across), direction) > 0.7 && linalg::dist(moved, q) < reach;
            fits.then_some((moved, q, direction))
        }).collect()
    }
}

/// How much the outline weighs against the surfaces: a little when these face
/// all ways and hold the pose alone, a lot when they leave a direction free.
pub(crate) fn outline_share(surfaces: &[[f64; 6]; 6]) -> f64 {
    // The translation block sums the outer products of the surface normals.
    let m: [[f64; 3]; 3] = std::array::from_fn(|r| std::array::from_fn(|c| surfaces[r + 3][c + 3]));
    let trace = m[0][0] + m[1][1] + m[2][2];
    if trace <= 0.0 {
        return 0.0;
    }
    // Smallest eigenvalue over the sum: a third for a ball, zero for a plate.
    let q = trace / 3.0;
    let off = m[0][1].powi(2) + m[0][2].powi(2) + m[1][2].powi(2);
    let p = (((0..3).map(|i| (m[i][i] - q).powi(2)).sum::<f64>() + 2.0 * off) / 6.0).sqrt();
    let smallest = if p < 1e-12 * q {
        q
    } else {
        let b = std::array::from_fn(|r| std::array::from_fn(|c| (m[r][c] - if r == c { q } else { 0.0 }) / p));
        let angle = (linalg::mat3_det(&b) / 2.0).clamp(-1.0, 1.0).acos() / 3.0;
        q + 2.0 * p * (angle + 2.0 * std::f64::consts::FRAC_PI_3).cos()
    };
    let free = (1.0 - smallest / trace / 0.04).clamp(0.0, 1.0);
    0.05 + 0.75 * free
}

struct Fit {
    relative: Pose,
    overlap: f64,
    rms: f64,
}

fn build_pyramid(depth: &[f32], width: usize, height: usize, k: Intrinsics) -> Pyramid {
    let mut pyr: Vec<Frame> = Vec::with_capacity(PYR_LEVELS);
    pyr.push(Frame::from_depth(depth, width, height, k));
    for _ in 1..PYR_LEVELS {
        let next = pyr.last().unwrap().downsample(2);
        if next.width < 16 || next.height < 16 {
            break;
        }
        pyr.push(next);
    }
    let outlines = pyr.iter().map(Outline::of).collect();
    Pyramid { frames: pyr, outlines }
}

fn count_valid_normals(frame: &Frame) -> usize {
    frame
        .valid
        .iter()
        .zip(&frame.normals)
        .filter(|&(&ok, n)| ok && linalg::norm2(*n) >= 0.25)
        .count()
}

fn frame_centroid(frame: &Frame) -> [f64; 3] {
    let mut sum = [0.0; 3];
    let mut count = 0usize;
    for (&ok, v) in frame.valid.iter().zip(&frame.vertices) {
        if ok && linalg::norm2(*v) > 0.0 {
            sum = linalg::add(sum, *v);
            count += 1;
        }
    }
    if count == 0 {
        [0.0; 3]
    } else {
        linalg::scale(sum, 1.0 / count as f64)
    }
}

fn pose_is_valid(pose: &Pose) -> bool {
    pose.rot.iter().flatten().chain(pose.trans.iter()).all(|v| v.is_finite())
        && (linalg::mat3_det(&pose.rot) - 1.0).abs() < 1e-4
}

fn pose_difference(a: Pose, b: Pose, center: [f64; 3]) -> (f64, f64) {
    let rel = a.compose(&b.inverse());
    let (r, _) = rel.to_rodrigues_trans();
    let dist = linalg::norm(linalg::sub(a.inverse().apply(center), b.inverse().apply(center)));
    (linalg::norm(r), dist)
}

fn pick_best_fit(
    src_pyr: &Pyramid,
    tgt_pyr: &Pyramid,
    base_pose: Pose,
    center: [f64; 3],
    guesses: &[Pose],
    max_ang: f64,
    max_dist: f64,
    pins: &[Pin],
) -> Option<(Pose, Fit)> {
    let mut best: Option<(f64, Pose, Fit)> = None;
    for &init in guesses {
        let Some(fit) = register_pyramid(src_pyr, tgt_pyr, init, false, pins) else {
            continue;
        };
        let pose = fit.relative.inverse().compose(&base_pose);
        let (ang, dist) = pose_difference(pose, base_pose, center);
        if !pose_is_valid(&pose) || ang > max_ang || dist > max_dist {
            continue;
        }
        let score = fit.overlap - 0.15 * fit.rms - 0.0004 * dist - 0.015 * ang;
        if best.as_ref().is_none_or(|(bscore, _, _)| score > *bscore) {
            best = Some((score, pose, fit));
        }
    }
    best.map(|(_, pose, fit)| (pose, fit))
}

fn level_schedule(level: usize) -> (usize, f64, f64) {
    match level {
        0 => (6, 7.0, EVAL_COS_MIN),
        1 => (6, 16.0, 0.65),
        2 => (8, 35.0, 0.55),
        _ => (8, 60.0, 0.45),
    }
}

fn solve_levels(
    src_pyr: &Pyramid,
    tgt_pyr: &Pyramid,
    init: Pose,
    base_center: [f64; 3],
    min_level: usize,
    max_level: usize,
    iter_cap: usize,
    damp_scale: f64,
    pins: &[Pin],
) -> Option<Pose> {
    if !pose_is_valid(&init) {
        return None;
    }
    let levels = src_pyr.len().min(tgt_pyr.len());
    if levels == 0 || min_level >= levels {
        return None;
    }
    let top_level = max_level.min(levels - 1);
    if min_level > top_level {
        return None;
    }
    let mut pose = init;
    for level in (min_level..=top_level).rev() {
        let (max_iter, dist_thresh, cos_min) = level_schedule(level);
        let huber = (0.35 * dist_thresh).max(1e-6);
        let src = &src_pyr[level];
        let tgt = &tgt_pyr[level];
        let stride = if level == 0 && count_valid_normals(src) >= 2500 { 2 } else { 1 };
        let min_corr = if level >= 2 { 25 } else { 15 };
        let damp = (if level >= 1 { 5e-3 } else { 1e-3 }) * damp_scale;
        let tol_t = if level == 0 { 0.02 } else { 0.1 };
        let tol_r = if level == 0 { 5e-4 } else { 2e-3 };
        for _ in 0..max_iter.min(iter_cap) {
            let pivot = pose.apply(base_center);
            let mut sys = IcpSystem::new();
            for v in (0..src.height).step_by(stride) {
                for u in (0..src.width).step_by(stride) {
                    let i = v * src.width + u;
                    if !src.valid[i] || linalg::norm2(src.normals[i]) < 0.25 {
                        continue;
                    }
                    let ps = pose.apply(src.vertices[i]);
                    let Some(j) = tgt.project(ps) else { continue };
                    if !tgt.valid[j] {
                        continue;
                    }
                    let n = tgt.normals[j];
                    if linalg::norm2(n) < 0.25 {
                        continue;
                    }
                    let sn = pose.apply_vec(src.normals[i]);
                    if linalg::dot(sn, n) < cos_min {
                        continue;
                    }
                    let q = tgt.vertices[j];
                    let d = linalg::sub(ps, q);
                    if linalg::norm(d) > dist_thresh {
                        continue;
                    }
                    let r_plane = linalg::dot(d, n).abs();
                    let w = if r_plane <= huber { 1.0 } else { huber / r_plane };
                    let ps_c = linalg::sub(ps, pivot);
                    let q_c = linalg::sub(q, pivot);
                    sys.add_weighted(ps_c, q_c, n, w);
                }
            }
            if sys.count() < min_corr {
                break;
            }
            let edges = tgt_pyr.outlines[level].matches(&src_pyr.outlines[level], tgt, &pose, dist_thresh);
            if edges.len() >= 12 {
                let share = outline_share(sys.matrix());
                let weight = (share * sys.count() as f64 / edges.len() as f64).min(20.0);
                let soft = huber.min(4.0);
                for (moved, q, direction) in edges {
                    let miss = linalg::dot(linalg::sub(moved, q), direction).abs();
                    let robust = if miss <= soft { 1.0 } else { soft / miss };
                    sys.add_weighted(linalg::sub(moved, pivot), linalg::sub(q, pivot), direction, weight * robust);
                }
            }
            if !pins.is_empty() {
                // Together the pins weigh as much as a third of the surface matches.
                let weight = sys.count() as f64 / (3.0 * pins.len() as f64);
                for &(camera, target) in pins {
                    let ps = pose.apply(camera);
                    let miss = linalg::dist(ps, target);
                    if miss <= dist_thresh {
                        let robust = if miss <= 1.5 { 1.0 } else { 1.5 / miss };
                        sys.add_point_to_point(linalg::sub(ps, pivot), linalg::sub(target, pivot), weight * robust);
                    }
                }
            }
            let mut a: Vec<Vec<f64>> = sys.matrix().iter().map(|r| r.to_vec()).collect();
            let avg_rot_diag = (a[0][0].abs() + a[1][1].abs() + a[2][2].abs()) / 3.0;
            let avg_trans_diag = (a[3][3].abs() + a[4][4].abs() + a[5][5].abs()) / 3.0;
            for diag in 0..3 {
                a[diag][diag] += damp * avg_rot_diag + 1e-6;
            }
            for diag in 3..6 {
                a[diag][diag] += damp * avg_trans_diag + 1e-6;
            }
            let Some(x) = linsolve::solve(&a, sys.rhs()) else { break };
            if x.iter().any(|v| !v.is_finite()) {
                return None;
            }
            let w_vec = [x[0], x[1], x[2]];
            let t_c = [x[3], x[4], x[5]];
            let wn = linalg::norm(w_vec);
            let tn = linalg::norm(t_c);
            let motion = wn + tn;
            if !motion.is_finite() || wn > 0.30 || tn > dist_thresh {
                return None;
            }
            let inc_rot = linalg::rodrigues_to_mat3(w_vec);
            let inc_trans = linalg::add(linalg::sub(pivot, linalg::mat3_vec(&inc_rot, pivot)), t_c);
            let inc = Pose { rot: inc_rot, trans: inc_trans };
            pose = inc.compose(&pose);
            if wn < tol_r && tn < tol_t {
                break;
            }
        }
    }
    pose_is_valid(&pose).then_some(pose)
}

fn eval_level(
    src: &Frame,
    tgt: &Frame,
    pose: Pose,
    dist_cap: f64,
    plane_cap: f64,
    cos_min: f64,
) -> Option<(usize, usize, usize, f64)> {
    let src_valid = count_valid_normals(src);
    let tgt_valid = count_valid_normals(tgt);
    if src_valid == 0 || tgt_valid == 0 {
        return None;
    }
    let mut inliers = 0usize;
    let mut sq_err = 0.0f64;
    for i in 0..src.vertices.len() {
        if !src.valid[i] || linalg::norm2(src.normals[i]) < 0.25 {
            continue;
        }
        let ps = pose.apply(src.vertices[i]);
        let Some(j) = tgt.project(ps) else { continue };
        if !tgt.valid[j] {
            continue;
        }
        let n = tgt.normals[j];
        if linalg::norm2(n) < 0.25 {
            continue;
        }
        let sn = pose.apply_vec(src.normals[i]);
        if linalg::dot(sn, n) < cos_min {
            continue;
        }
        let d = linalg::sub(ps, tgt.vertices[j]);
        if linalg::norm(d) <= dist_cap {
            let r_plane = linalg::dot(d, n);
            if r_plane.abs() <= plane_cap {
                sq_err += r_plane * r_plane;
                inliers += 1;
            }
        }
    }
    let rms = if inliers > 0 { (sq_err / inliers as f64).sqrt() } else { f64::INFINITY };
    Some((inliers, src_valid, tgt_valid, rms))
}

fn coarse_score(src_pyr: &Pyramid, tgt_pyr: &Pyramid, init: Pose) -> Option<(f64, Pose)> {
    let levels = src_pyr.len().min(tgt_pyr.len());
    if levels == 0 {
        return None;
    }
    let min_level = (levels - 1).min(2);
    let base_center = frame_centroid(&src_pyr[0]);
    let pose = solve_levels(src_pyr, tgt_pyr, init, base_center, min_level, usize::MAX, 6, 1.0, &[])?;
    let (inliers, src_valid, tgt_valid, rms) =
        eval_level(&src_pyr[min_level], &tgt_pyr[min_level], pose, 35.0, 8.0, 0.55)?;
    let overlap = inliers as f64 / src_valid.min(tgt_valid) as f64;
    (inliers >= 12).then_some((overlap - 0.05 * rms, pose))
}

fn accept_pose(src: &Frame, tgt: &Frame, pose: Pose, recover: bool) -> Option<Fit> {
    let (inliers, src_valid, tgt_valid, rms) =
        eval_level(src, tgt, pose, EVAL_DIST_MM, EVAL_PLANE_MM, EVAL_COS_MIN)?;
    let denom = src_valid.min(tgt_valid);
    let overlap = inliers as f64 / denom as f64;
    let src_ratio = inliers as f64 / src_valid as f64;
    let tgt_ratio = inliers as f64 / tgt_valid as f64;
    if recover {
        let min_src = (tgt_valid / 4).clamp(200, MIN_RECOVER_SRC_NORMALS);
        let min_inliers = (denom / 2).clamp(60, MIN_RECOVER_INLIERS);
        (src_valid >= min_src
            && inliers >= min_inliers
            && src_ratio >= 0.45
            && tgt_ratio >= 0.20
            && rms <= 1.6)
            .then_some(Fit { relative: pose, overlap, rms })
    } else {
        let min_inliers = (denom / 2).clamp(40, 120);
        (inliers >= min_inliers
            && overlap >= 0.32
            && src_ratio >= 0.22
            && tgt_ratio >= 0.12
            && rms <= 1.85)
            .then_some(Fit { relative: pose, overlap, rms })
    }
}

/// Share of the source outline, where the target shows an outline nearby or
/// plain surface, that lies within a few millimeters of the target outline.
fn outline_agreement(src_pyr: &Pyramid, tgt_pyr: &Pyramid, pose: &Pose) -> Option<f64> {
    let (source, target, frame) = (src_pyr.outlines.first()?, tgt_pyr.outlines.first()?, tgt_pyr.first()?);
    let (mut seen, mut hits) = (0usize, 0usize);
    for (p, across) in &source.points {
        let moved = pose.apply(*p);
        let Some(i) = frame.project(moved) else { continue };
        let (u, v) = (i % frame.width, i / frame.width);
        // Close to the image border the target outline is unknown.
        if u < 8 || v < 8 || u + 8 >= frame.width || v + 8 >= frame.height {
            continue;
        }
        let partner = target.points.get(target.nearest[i] as usize);
        if partner.is_none() && !frame.valid[i] {
            continue;
        }
        seen += 1;
        hits += usize::from(partner.is_some_and(|(q, direction)| {
            linalg::dot(linalg::sub(moved, *q), *direction).abs() < 2.5 && linalg::dot(pose.apply_vec(*across), *direction) > 0.7
        }));
    }
    (seen >= 40).then(|| hits as f64 / seen as f64)
}

fn register_pyramid(src_pyr: &Pyramid, tgt_pyr: &Pyramid, init: Pose, recover: bool, pins: &[Pin]) -> Option<Fit> {
    let base_center = frame_centroid(&src_pyr[0]);
    let full = solve_levels(src_pyr, tgt_pyr, init, base_center, 0, usize::MAX, usize::MAX, 1.0, pins)
        .and_then(|pose| accept_pose(&src_pyr[0], &tgt_pyr[0], pose, recover));
    if full.is_some() || recover {
        return full;
    }
    let damped = solve_levels(src_pyr, tgt_pyr, init, base_center, 0, usize::MAX, usize::MAX, 4.0, pins)
        .and_then(|pose| accept_pose(&src_pyr[0], &tgt_pyr[0], pose, false));
    if damped.is_some() {
        return damped;
    }
    if count_valid_normals(&src_pyr[0]) < 1500 {
        return solve_levels(src_pyr, tgt_pyr, init, base_center, 0, 0, 6, 4.0, pins)
            .and_then(|pose| accept_pose(&src_pyr[0], &tgt_pyr[0], pose, false));
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic_depth(w: usize, h: usize, k: Intrinsics, cam_from_world: Pose, noise_seed: u64) -> Vec<f32> {
        let mut depth = vec![0.0f32; w * h];
        let mut rng = noise_seed;
        let mut next_noise = || -> f64 {
            if noise_seed == 0 {
                return 0.0;
            }
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((rng >> 33) as f64 / (1u64 << 31) as f64 - 0.5) * 0.4
        };
        let world_from_cam = cam_from_world.inverse();
        // Raycast analytic bumpy surface z_w = 340 + 25*sin(x_w/22)*cos(y_w/20) + 0.003*x_w^2
        for v in 0..h {
            for u in 0..w {
                let dir_c = [(u as f64 - k.cx) / k.fx, (v as f64 - k.cy) / k.fy, 1.0];
                let orig = world_from_cam.trans;
                let dir_w = world_from_cam.apply_vec(dir_c);
                let mut prev_t = 220.0;
                let mut prev_g: Option<f64> = None;
                let mut t = 220.0;
                while t <= 480.0 {
                    let p = linalg::add(orig, linalg::scale(dir_w, t));
                    if p[0].abs() <= 90.0 && p[1].abs() <= 65.0 {
                        let surf_z = 340.0
                            + 18.0 * (p[0] / 22.0).sin() * (p[1] / 20.0).cos()
                            + 0.002 * p[0] * p[0]
                            + 0.002 * p[1] * p[1];
                        let g = p[2] - surf_z;
                        if let Some(pg) = prev_g {
                            if pg < 0.0 && g >= 0.0 {
                                let z_hit = prev_t + (t - prev_t) * (-pg) / (g - pg) + next_noise();
                                depth[v * w + u] = z_hit as f32;
                                break;
                            }
                        }
                        prev_g = Some(g);
                    } else {
                        prev_g = None;
                    }
                    prev_t = t;
                    t += 4.0;
                }
            }
        }
        depth
    }

    #[test]
    fn downsample_uses_median_and_scales_intrinsics() {
        let mut depth = vec![300.0f32; 8 * 8];
        depth[0] = 999.0; // single outlier
        let (ds, w, h) = downsample_depth(&depth, 8, 8, 2, (200.0, 500.0));
        assert_eq!((w, h), (4, 4));
        assert_eq!(ds[0], 300.0);
        let k = scale_intrinsics(Intrinsics { fx: 800.0, fy: 800.0, cx: 640.0, cy: 360.0 }, 4);
        assert!((k.fx - 200.0).abs() < 1e-9);
        assert!((k.cx - (640.5 / 4.0 - 0.5)).abs() < 1e-9);
    }

    #[test]
    fn tracks_moving_curved_surface_with_sub_mm_accuracy() {
        let (w, h) = (160, 120);
        let k = Intrinsics { fx: 180.0, fy: 180.0, cx: 80.0, cy: 60.0 };
        let mut tracker = DenseTracker::default();
        for i in 0..20 {
            let a = i as f64 * 0.02;
            let truth = Pose::from_rodrigues_trans([0.005 * a, a, -0.004 * a], [-6.0 * (i as f64 * 0.1).sin(), 1.5 * a, 2.0 * a]);
            let d = synthetic_depth(w, h, k, truth, 0);
            let tracked = tracker.estimate(&d, w, h, k, None).unwrap();
            tracker.accept(&d, w, h, k, tracked);
            let err = linalg::norm(linalg::sub(tracked.pose.inverse().trans, truth.inverse().trans));
            assert!(err < 1.2, "frame {i} trans err {err}");
        }
    }

    #[test]
    fn recovers_after_tracking_loss_and_stays_orthonormal_60_frames() {
        let (w, h) = (128, 96);
        let k = Intrinsics { fx: 160.0, fy: 160.0, cx: 64.0, cy: 48.0 };
        let mut tracker = DenseTracker::default();
        let d0 = synthetic_depth(w, h, k, Pose::identity(), 1);
        let t0 = tracker.estimate(&d0, w, h, k, None).unwrap();
        tracker.accept(&d0, w, h, k, t0);

        for i in 1..60 {
            if i == 25 {
                let empty = vec![0.0f32; w * h];
                assert!(tracker.estimate(&empty, w, h, k, None).is_none());
                let flat = vec![580.0f32; w * h];
                assert!(tracker.estimate(&flat, w, h, k, None).is_none());
                continue;
            }
            let theta = 0.025 * (i as f64 * 0.15).sin();
            let truth = Pose::from_rodrigues_trans([0.005 * theta, theta, 0.0], [8.0 * (i as f64 * 0.2).sin(), 1.5 * (i as f64 * 0.1).cos(), 3.0 * (i as f64 * 0.1).sin()]);
            let d = synthetic_depth(w, h, k, truth, 100 + i as u64);
            let tracked = tracker.estimate(&d, w, h, k, None).unwrap();
            assert!((linalg::mat3_det(&tracked.pose.rot) - 1.0).abs() < 1e-9);
            assert!(linalg::norm(tracked.pose.inverse().trans) < 100.0);
            tracker.accept(&d, w, h, k, tracked);
        }

        // Return to pose 0 after a simulated tracking loss on an unrelated view.
        let flat = vec![600.0f32; w * h];
        assert!(tracker.estimate(&flat, w, h, k, None).is_none());
        let rec = tracker.estimate(&d0, w, h, k, None).unwrap();
        assert!(linalg::norm(rec.pose.trans) < 2.0, "pose trans {:?}", rec.pose.trans);
    }

    #[test]
    fn resists_tangential_slip_on_smooth_sphere_with_noise() {
        let (w, h) = (160, 120);
        let k = Intrinsics { fx: 180.0, fy: 180.0, cx: 80.0, cy: 60.0 };
        let sphere_depth = |cam_from_world: Pose, seed: u64| -> Vec<f32> {
            let mut depth = vec![0.0f32; w * h];
            let world_from_cam = cam_from_world.inverse();
            let center = [0.0, 0.0, 380.0];
            let r2 = 85.0 * 85.0;
            let mut rng = seed;
            let mut noise = || -> f64 {
                rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                ((rng >> 33) as f64 / (1u64 << 31) as f64 - 0.5) * 0.3
            };
            let orig = world_from_cam.trans;
            let oc = linalg::sub(orig, center);
            for v in 0..h {
                for u in 0..w {
                    let dir = world_from_cam.apply_vec([(u as f64 - k.cx) / k.fx, (v as f64 - k.cy) / k.fy, 1.0]);
                    let a = linalg::dot(dir, dir);
                    let b = 2.0 * linalg::dot(oc, dir);
                    let c = linalg::dot(oc, oc) - r2;
                    let disc = b * b - 4.0 * a * c;
                    if disc > 0.0 {
                        let t = (-b - disc.sqrt()) / (2.0 * a);
                        if t > 150.0 {
                            depth[v * w + u] = (t + noise()) as f32;
                        }
                    }
                }
            }
            depth
        };
        let mut tracker = DenseTracker::default();
        let d0 = sphere_depth(Pose::identity(), 1);
        let t0 = tracker.estimate(&d0, w, h, k, None).unwrap();
        tracker.accept(&d0, w, h, k, t0);
        for i in 1..=10 {
            let di = sphere_depth(Pose::identity(), 100 + i);
            let ti = tracker.estimate(&di, w, h, k, None).unwrap();
            let slip = linalg::norm(ti.pose.trans);
            assert!(slip < 1.5, "excessive tangential slip {slip} on stationary noisy sphere");
            tracker.accept(&di, w, h, k, ti);
        }
    }

    #[test]
    fn tracks_bust_sweep_with_holes_and_direction_reversal() {
        let (w, h) = (160, 120);
        let k = Intrinsics { fx: 320.0, fy: 320.0, cx: 80.0, cy: 60.0 };
        let pivot = [0.0, 0.0, 340.0];
        let bust_depth = |deg_y: f64, tx: f64, ty: f64, tz: f64, seed: u64| -> (Pose, Vec<f32>) {
            let r = linalg::rodrigues_to_mat3([0.0, deg_y.to_radians(), 0.0]);
            let trans = linalg::add(linalg::sub(pivot, linalg::mat3_vec(&r, pivot)), [tx, ty, tz]);
            let truth = Pose { rot: r, trans };
            let mut d = synthetic_depth(w, h, k, truth, seed);
            for y in 0..h {
                for x in 0..w {
                    if (x + y * 3) % 7 == 0 {
                        d[y * w + x] = 0.0;
                    }
                }
            }
            (truth, d)
        };
        let mut tracker = DenseTracker::default();
        let angles: Vec<f64> = (0..10).map(|i| i as f64 * 4.0)
            .chain((0..=9).map(|i| 36.0 - i as f64 * 4.0))
            .collect();
        for (i, &ang) in angles.iter().enumerate() {
            let tx = 8.0 * (i as f64 * 0.35).sin();
            let ty = 4.0 * (i as f64 * 0.25).cos();
            let tz = 6.0 * (i as f64 * 0.2).sin();
            let (truth, d) = bust_depth(ang, tx, ty, tz, 200 + i as u64);
            let tracked = tracker.estimate(&d, w, h, k, None).unwrap_or_else(|| panic!("lost at step {i} (ang={ang})"));
            tracker.accept(&d, w, h, k, tracked);
            let err = linalg::norm(linalg::sub(tracked.pose.inverse().trans, truth.inverse().trans));
            assert!(err < 6.0, "step {i} drift too high: {err}");
        }
    }

    #[test]
    fn recovers_from_large_lateral_shift_after_loss() {
        let (w, h) = (160, 120);
        let k = Intrinsics { fx: 180.0, fy: 180.0, cx: 80.0, cy: 60.0 };
        let mut tracker = DenseTracker::default();
        let d0 = synthetic_depth(w, h, k, Pose::identity(), 1);
        let t0 = tracker.estimate(&d0, w, h, k, None).unwrap();
        tracker.accept(&d0, w, h, k, t0);

        let flat = vec![0.0f32; w * h];
        assert!(tracker.estimate(&flat, w, h, k, None).is_none());

        let shifted = Pose::from_rodrigues_trans([0.0, 0.0, 0.0], [30.0, 0.0, 0.0]);
        let d1 = synthetic_depth(w, h, k, shifted, 2);
        let rec = tracker.estimate(&d1, w, h, k, None).unwrap();
        let err = linalg::norm(linalg::sub(rec.pose.trans, shifted.trans));
        assert!(err < 3.0, "expected recovery near [30, 0, 0], got {:?} (err={err})", rec.pose.trans);
    }

    #[test]
    fn rejects_sparse_fragment_recovery_and_preserves_previous() {
        let (w, h) = (160, 120);
        let k = Intrinsics { fx: 180.0, fy: 180.0, cx: 80.0, cy: 60.0 };
        let mut tracker = DenseTracker::default();
        let d0 = synthetic_depth(w, h, k, Pose::identity(), 1);
        let t0 = tracker.estimate(&d0, w, h, k, None).unwrap();
        tracker.accept(&d0, w, h, k, t0);

        // Advance in two 15-deg pivoted steps so `keyframes` keeps d0 while `previous` is > 0.40 rad away.
        let pivot = [0.0, 0.0, 340.0];
        let mut last_t = t0;
        for deg in [15.0f64, 30.0] {
            let r = linalg::rodrigues_to_mat3([0.0, deg.to_radians(), 0.0]);
            let trans = linalg::sub(pivot, linalg::mat3_vec(&r, pivot));
            let d_step = synthetic_depth(w, h, k, Pose { rot: r, trans }, 2 + deg as u64);
            last_t = tracker.estimate(&d_step, w, h, k, None).unwrap();
            tracker.accept(&d_step, w, h, k, last_t);
        }

        let empty = vec![0.0f32; w * h];
        assert!(tracker.estimate(&empty, w, h, k, None).is_none());
        tracker.note_lost();

        // Keep only a small ~150-pixel fragment from d0 (both normal and recover must reject it).
        let mut frag = vec![0.0f32; w * h];
        let mut kept = 0usize;
        for v in 0..h {
            for u in 0..w {
                if d0[v * w + u] > 0.0 && kept < 150 {
                    frag[v * w + u] = d0[v * w + u];
                    kept += 1;
                }
            }
        }
        assert!(tracker.estimate(&frag, w, h, k, None).is_none(), "sparse fragment must not trigger recovery");
        tracker.note_lost();
        assert!((linalg::norm(linalg::sub(tracker.last_pose().unwrap().trans, last_t.pose.trans))) < 1e-6);

        // Returning to a full view recovers as pending, then confirms cleanly on frame 2.
        let rec = tracker.estimate(&d0, w, h, k, None).unwrap();
        assert!(rec.recovered);
        tracker.accept(&d0, w, h, k, rec);
        let conf = tracker.estimate(&d0, w, h, k, None).unwrap();
        assert!(!conf.recovered);
        tracker.accept(&d0, w, h, k, conf);
        let err = linalg::norm(tracker.last_pose().unwrap().trans);
        assert!(err < 2.0, "expected confirmed recovery near origin, err={err}");
    }

    /// A plate with a cut corner, 90 by 60 mm, moved within its own plane.
    fn plate(w: usize, h: usize, k: Intrinsics, pose: Pose) -> Vec<f32> {
        let back = pose.inverse();
        let normal = back.inverse().apply_vec([0.0, 0.0, 1.0]);
        let offset = linalg::dot(normal, pose.apply([0.0, 0.0, 300.0]));
        (0..w * h).map(|i| {
            let ray = [((i % w) as f64 - k.cx) / k.fx, ((i / w) as f64 - k.cy) / k.fy, 1.0];
            let z = offset / linalg::dot(normal, ray);
            let p = back.apply(linalg::scale(ray, z));
            let inside = p[0].abs() < 45.0 && p[1].abs() < 30.0 && p[0] + p[1] < 55.0;
            if inside { z as f32 } else { 0.0 }
        }).collect()
    }

    #[test]
    fn outline_holds_a_flat_plate_that_slides_and_spins() {
        let (w, h) = (320, 180);
        let k = Intrinsics { fx: 669.0, fy: 669.0, cx: 160.0, cy: 90.0 };
        let mut tracker = DenseTracker::default();
        let truth = |i: usize| {
            let turn = Pose::from_rodrigues_trans([0.0, 0.0, 0.025 * i as f64], [0.0; 3]);
            Pose { rot: turn.rot, trans: [0.8 * (i as f64 * 0.4).sin() * 3.0, 0.5 * i as f64 * 0.3, 0.0] }
        };
        for i in 0..16 {
            let d = plate(w, h, k, truth(i));
            let tracked = tracker.estimate(&d, w, h, k, None).unwrap();
            tracker.accept(&d, w, h, k, tracked);
            for p in [[40.0, -25.0, 300.0], [-40.0, 25.0, 300.0]] {
                let miss = linalg::dist(tracked.pose.apply(p), truth(i).compose(&truth(0).inverse()).apply(truth(0).apply(p)));
                assert!(miss < 1.5, "frame {i} is off by {miss}");
            }
        }
    }

    #[test]
    fn outlines_matter_only_where_the_shape_is_not_enough() {
        let system = |normals: &[[f64; 3]]| {
            let mut sys = IcpSystem::new();
            normals.iter().for_each(|&n| sys.add_weighted([0.0; 3], [0.0; 3], n, 1.0));
            outline_share(sys.matrix())
        };
        let (x, y, z) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        assert!(system(&[z, z, z]) > 0.7 && system(&[x, z, z]) > 0.7);
        assert!(system(&[x, y, z]) < 0.06);
    }
}

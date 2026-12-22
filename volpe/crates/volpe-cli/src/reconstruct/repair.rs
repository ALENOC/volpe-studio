//! Puts the stored frames of one or more scans of an object back in place.
//!
//! When tracking resumes in the wrong spot, the object is recorded twice. The
//! longest stretch without a jump shows part of the object correctly. Frames
//! that fit it are added, the surface grows, and more frames fit, until all
//! have a place or prove useless. Frames of further scans join the same way.

use std::path::{Path, PathBuf};

use volpe_geom::{linalg, pose::Pose};
use volpe_io::Mesh;
use volpe_mesh::tools;
use volpe_recon::{align, place::{Model, Placed}};

use super::frames::{surface, FrameSet};
use crate::quality;

/// Points of a frame used to find its place.
const VIEW_POINTS: usize = 4000;
/// Frames that make up the surface others are compared with.
const MODEL_FRAMES: usize = 140;
/// Point spacing of that surface, in millimetres.
const MODEL_VOXEL: f32 = 1.0;
const ROUNDS: usize = 8;

/// One scan to repair or to combine.
#[derive(Debug, Clone)]
pub struct Source {
    pub frames: PathBuf,
    /// Its place relative to the first scan, when known.
    pub place: Option<Pose>,
}

/// Outcome of [`repair`].
pub struct Repaired {
    pub mesh: Mesh,
    /// Used frames of all scans in their new places.
    pub set: FrameSet,
    /// The scan whose position the result keeps.
    pub base: usize,
    /// Used and stored frames of every scan.
    pub used: Vec<(usize, usize)>,
    /// Share of doubled surface of the worst scan before, and of the result.
    pub before: f64,
    pub after: f64,
}

/// Frames that begin somewhere else than the frame before ended.
pub fn jumps(poses: &[Pose]) -> Vec<usize> {
    // The object is in front of the first camera, at a usual scanning distance.
    let center = poses.first().map_or([0.0; 3], |p| p.inverse().apply([0.0, 0.0, 320.0]));
    (1..poses.len()).filter(|&i| {
        let (turn, _) = poses[i].compose(&poses[i - 1].inverse()).to_rodrigues_trans();
        linalg::norm(turn) > 0.21 || linalg::dist(poses[i].apply(center), poses[i - 1].apply(center)) > 45.0
    }).collect()
}

fn poses(set: &FrameSet) -> Vec<Pose> {
    (0..set.len()).filter_map(|i| set.info(i)).map(|i| i.pose).collect()
}

/// Reads the positions stored with a scan.
pub fn stored_poses(path: &Path) -> Result<Vec<Pose>, String> {
    Ok(poses(&FrameSet::open(path)?))
}

/// Coarse surface of some frames.
fn model(set: &FrameSet, frames: &[usize]) -> Result<Mesh, String> {
    let thin: Vec<usize> = frames.iter().copied().step_by(frames.len().div_ceil(MODEL_FRAMES).max(1)).collect();
    let mut coarse = set.share().map_err(|e| e.to_string())?;
    coarse.set_voxel(MODEL_VOXEL.max(set.layout().voxel));
    let (mut mesh, _) = surface(&coarse.volume(&thin, false)?, thin.len());
    if thin.len() >= 12 {
        quality::keep_main(&mut mesh, 0.05);
    }
    Ok(mesh)
}

/// Frames of one scan inside the common set.
struct Group {
    from: usize,
    to: usize,
}

struct Work {
    set: FrameSet,
    /// Positions as recorded: neighbors are usually right relative to each other.
    recorded: Vec<Pose>,
    placed: Vec<bool>,
    groups: Vec<Group>,
}

impl Work {
    fn chosen(&self) -> Vec<usize> {
        (0..self.placed.len()).filter(|&i| self.placed[i]).collect()
    }

    /// Finds the place of the given frames on a surface.
    fn find(&self, mesh: &Mesh, frames: &[usize]) -> Result<Vec<(usize, Placed)>, String> {
        let Some(normals) = mesh.normals.as_ref().filter(|_| mesh.positions.len() > 500) else {
            return Ok(Vec::new());
        };
        let model = Model::new(&mesh.positions, normals);
        let current = poses(&self.set);
        let chosen = self.chosen();
        let known: Vec<Pose> = chosen.iter().step_by(chosen.len().div_ceil(30).max(1)).map(|&i| current[i]).collect();
        let threads = std::thread::available_parallelism().map_or(2, |n| n.get().saturating_sub(2)).clamp(1, 8);
        let size = frames.len().div_ceil(threads).max(1);
        std::thread::scope(|scope| {
            let jobs: Vec<_> = frames.chunks(size).map(|chunk| {
                let (model, current, known) = (&model, &current, &known);
                scope.spawn(move || -> Result<Vec<(usize, Placed)>, String> {
                    let mut last: Option<(usize, Pose)> = None;
                    let mut out = Vec::new();
                    for &i in chunk {
                        let view = self.set.view(i, VIEW_POINTS).map_err(|e| e.to_string())?;
                        if view.len() < 400 {
                            continue;
                        }
                        let group = self.groups.iter().find(|g| (g.from..g.to).contains(&i));
                        let near = group.and_then(|g| {
                            (1..40).flat_map(|d| [i.checked_sub(d), i.checked_add(d)]).flatten()
                                .find(|j| (g.from..g.to).contains(j) && self.placed[*j]).map(|j| (j, current[j]))
                        });
                        let mut guesses = vec![current[i]];
                        for (j, pose) in last.into_iter().chain(near) {
                            guesses.push(self.recorded[i].compose(&self.recorded[j].inverse()).compose(&pose));
                            guesses.push(pose);
                        }
                        if let Some(found) = model.place(&view, &guesses, known).filter(Placed::good) {
                            last = Some((i, found.pose));
                            out.push((i, found));
                        }
                    }
                    Ok(out)
                })
            }).collect();
            let mut all = Vec::new();
            for job in jobs {
                all.extend(job.join().map_err(|_| "placing the frames failed".to_string())??);
            }
            Ok(all)
        })
    }

    /// Adds frames round by round until no more fit.
    fn grow(&mut self) -> Result<(), String> {
        for _ in 0..ROUNDS {
            let open: Vec<usize> = (0..self.placed.len()).filter(|&i| !self.placed[i]).collect();
            if open.is_empty() {
                break;
            }
            let found = self.find(&model(&self.set, &self.chosen())?, &open)?;
            let count = found.len();
            for (i, place) in found {
                self.set.set_pose(i, place.pose);
                self.placed[i] = true;
            }
            if count * 100 < self.placed.len() {
                break;
            }
        }
        Ok(())
    }

    /// Places every frame again on the finished surface and drops misfits.
    fn verify(&mut self) -> Result<(), String> {
        let chosen = self.chosen();
        let found = self.find(&model(&self.set, &chosen)?, &chosen)?;
        if found.len() * 2 < chosen.len() {
            return Ok(());
        }
        self.placed.iter_mut().for_each(|p| *p = false);
        for (i, place) in found {
            self.set.set_pose(i, place.pose);
            self.placed[i] = true;
        }
        Ok(())
    }
}

/// Longest run of frames without a jump.
fn longest(poses: &[Pose]) -> (usize, usize) {
    let mut cuts = jumps(poses);
    cuts.insert(0, 0);
    cuts.push(poses.len());
    cuts.windows(2).map(|w| (w[0], w[1])).max_by_key(|(a, b)| b - a).unwrap_or((0, poses.len()))
}

/// Repairs a scan, or combines several of the same object, from their stored
/// frames. `voxel` sets the point spacing of the result. `progress` receives
/// the share of work done.
pub fn repair(sources: &[Source], voxel: Option<f32>, progress: &dyn Fn(f32)) -> Result<Repaired, String> {
    if voxel.is_some_and(|v| !(0.1..=10.0).contains(&v)) {
        return Err("the point spacing must be between 0.1 and 10 mm".into());
    }
    let sets = sources.iter().map(|s| FrameSet::open(&s.frames)).collect::<Result<Vec<_>, _>>()?;
    if sets.is_empty() || sets.iter().any(|s| s.len() < 12) {
        return Err("a scan needs at least 12 stored frames".into());
    }
    let mut looks = Vec::new();
    for (n, set) in sets.iter().enumerate() {
        let mesh = model(set, &(0..set.len()).collect::<Vec<_>>())?;
        let doubled = quality::doubled(&mesh).unwrap_or(1.0);
        looks.push((mesh, doubled));
        progress(0.1 * (n + 1) as f32 / sets.len() as f32);
    }
    let before = looks.iter().map(|l| l.1).fold(0.0, f64::max);
    // The soundest scan comes first; its position decides that of the result.
    let mut order: Vec<usize> = (0..sets.len()).collect();
    order.sort_by(|&a, &b| looks[a].1.total_cmp(&looks[b].1));
    let base = order[0];
    let mut work = Work {
        set: FrameSet::new(*sets[base].layout()).map_err(|e| e.to_string())?,
        recorded: Vec::new(), placed: Vec::new(), groups: Vec::new(),
    };
    let mut used = vec![(0, 0); sets.len()];
    // Some shapes look a little doubled even when all is right.
    let mut usual = 0.0;
    for (step, &n) in order.iter().enumerate() {
        let set = &sets[n];
        let all: Vec<usize> = (0..set.len()).collect();
        let own = poses(set);
        // A stretch that is right in itself.
        let sound = if looks[n].1 < 0.02 { (0, set.len()) } else { longest(&own) };
        let motion = if n == base {
            Pose::identity()
        } else {
            let known = sources[n].place.zip(sources[base].place).map(|(own, base)| base.inverse().compose(&own));
            let part = model(set, &(sound.0..sound.1).collect::<Vec<_>>())?;
            let target = model(&work.set, &work.chosen())?;
            match known.or_else(|| align::search(&tools::to_cloud(&part), &tools::to_cloud(&target)).map(|r| r.pose)) {
                Some(motion) => motion,
                None => return Err(format!("{}: no overlap found with the other scan", sources[n].frames.display())),
            }
        };
        let from = work.set.len();
        work.set.append(set, &all, &motion.inverse())?;
        let now = poses(&work.set);
        work.recorded.extend(&now[from..]);
        work.placed.extend(all.iter().map(|&i| n == base && (sound.0..sound.1).contains(&i)));
        work.groups.push(Group { from, to: work.set.len() });
        if n == base {
            usual = quality::doubled(&model(&work.set, &work.chosen())?).unwrap_or(0.0);
        }
        work.grow()?;
        used[n].1 = set.len();
        progress(0.1 + 0.6 * (step + 1) as f32 / sets.len() as f32);
    }
    work.verify()?;
    for (group, &n) in work.groups.iter().zip(&order) {
        used[n].0 = (group.from..group.to).filter(|&i| work.placed[i]).count();
        if used[n].0 * 5 < used[n].1 * 2 {
            return Err(format!("{}: too few frames fit the object", sources[n].frames.display()));
        }
    }
    progress(0.8);
    let mut layout = *work.set.layout();
    layout.voxel = voxel.unwrap_or(sets.iter().map(|s| s.layout().voxel).fold(f32::INFINITY, f32::min));
    let mut set = FrameSet::new(layout).map_err(|e| e.to_string())?;
    set.append(&work.set, &work.chosen(), &Pose::identity())?;
    let mut settled = set.share().map_err(|e| e.to_string())?;
    if settled.settle()?.is_some_and(|(before, after)| after < before) {
        // Round shapes let the views slide: the surface has the last word.
        let all: Vec<usize> = (0..set.len()).collect();
        let twice = |set: &FrameSet| model(set, &all).map(|m| quality::doubled(&m).unwrap_or(1.0));
        if twice(&settled)? < twice(&set)? {
            set = settled;
        }
    }
    progress(0.9);
    let (mut mesh, _) = surface(&set.fused()?, set.len());
    quality::keep_main(&mut mesh, 0.2);
    if mesh.positions.is_empty() {
        return Err("the frames hold no surface".into());
    }
    let after = quality::doubled(&mesh).unwrap_or(0.0);
    if after > 0.03 && after > 0.85 * before && after > usual + 0.02 {
        return Err("the frames do not fit together, so nothing was changed: scan the object again, slowly and with a matte surface".into());
    }
    progress(1.0);
    Ok(Repaired { mesh, set, base, used, before, after })
}

impl Repaired {
    /// Writes the surface points to `output` and the frames beside it.
    pub fn save(&self, output: &Path) -> Result<(), String> {
        crate::write_mesh(output, &self.mesh)?;
        let all: Vec<usize> = (0..self.set.len()).collect();
        self.set.save(&all, &FrameSet::companion(output))
    }
}

#[cfg(test)]
mod tests {
    use super::super::frames::tests::{layout, pose, view};
    use super::*;

    /// Scan of the test shape. From frame `slip` on, tracking goes on in the wrong place.
    fn scan(name: &str, range: std::ops::Range<usize>, slip: usize) -> PathBuf {
        let wrong = Pose::from_rodrigues_trans([0.0, 0.0, 0.0], [26.0, 7.0, 9.0]);
        let mut set = FrameSet::new(layout()).unwrap();
        for i in range {
            let truth = pose(i);
            let stored = if i >= slip { truth.compose(&wrong) } else { truth };
            set.push(stored, &view(&truth), None).unwrap();
        }
        let path = std::env::temp_dir().join(format!("volpe-repair-{}-{name}.frames", std::process::id()));
        set.save(&(0..set.len()).collect::<Vec<_>>(), &path).unwrap();
        path
    }

    /// Largest error in degrees of the views relative to the first one.
    fn worst(done: &Repaired, frames: &[usize]) -> f64 {
        let now = poses(&done.set);
        let to_truth = now[0].inverse().compose(&pose(frames[0]));
        now.iter().zip(frames).map(|(a, &i)| {
            let (turn, _) = a.compose(&to_truth).compose(&pose(i).inverse()).to_rodrigues_trans();
            linalg::norm(turn).to_degrees()
        }).fold(0.0, f64::max)
    }

    #[test]
    fn a_slip_of_the_tracking_is_undone() {
        let path = scan("slip", 0..70, 42);
        let done = repair(&[Source { frames: path.clone(), place: None }], None, &|_| ()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(done.used, [(70, 70)]);
        let error = worst(&done, &(0..70).collect::<Vec<_>>());
        assert!(error < 1.5, "{error}");
    }

    #[test]
    fn two_scans_become_one() {
        let (a, b) = (scan("a", 0..45, 99), scan("b", 25..70, 0));
        let place = Pose::from_rodrigues_trans([0.0; 3], [26.0, 7.0, 9.0]);
        let sources = [Source { frames: a.clone(), place: Some(Pose::identity()) }, Source { frames: b.clone(), place: Some(place) }];
        let done = repair(&sources, Some(1.0), &|_| ()).unwrap();
        let few = repair(&[Source { frames: a.clone(), place: None }], Some(0.01), &|_| ());
        [a, b].iter().for_each(|p| std::fs::remove_file(p).unwrap());
        assert_eq!(done.used, [(45, 45), (45, 45)]);
        // The result holds the frames of the base scan first.
        let (first, second): (Vec<_>, Vec<_>) = ((0..45).collect(), (25..70).collect());
        let frames = if done.base == 0 { [first, second] } else { [second, first] }.concat();
        let error = worst(&done, &frames);
        assert!(error < 1.5, "{error}");
        assert!(few.is_err());
    }
}

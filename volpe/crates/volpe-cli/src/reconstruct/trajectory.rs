//! Sparse frame storage and save-time trajectory correction.

use std::{
    fs::{self, File, OpenOptions},
    io::{self, Write},
    os::unix::fs::{FileExt, OpenOptionsExt},
    sync::atomic::{AtomicU64, Ordering},
};

use volpe_geom::{cloud::PointCloud, gridfuse::GridFuse, linalg, pose::Pose};
use volpe_recon::{posegraph::{self, Edge}, sparse::{fit_revisit, Tracked}};

const SAMPLE_BYTES: usize = 28;
const MAX_ANCHORS: usize = 32;

struct Frame {
    offset: u64,
    count: usize,
    world_from_camera: Pose,
    recovered: bool,
}

pub(super) struct Trajectory {
    spool: File,
    frames: Vec<Frame>,
    output_offset: u64,
}

pub(super) struct Corrected {
    pub poses: Vec<Pose>,
    pub closures: usize,
}

impl Trajectory {
    pub fn new() -> io::Result<Self> {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        loop {
            let id = NEXT.fetch_add(1, Ordering::Relaxed);
            let path = std::env::temp_dir().join(format!("volpe-scan-{}-{id}", std::process::id()));
            let spool = match OpenOptions::new().read(true).write(true).create_new(true).mode(0o600).open(&path) {
                Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
                result => result?,
            };
            // The open handle keeps the file alive and releases it on exit.
            fs::remove_file(path)?;
            return Ok(Self { spool, frames: Vec::new(), output_offset: 0 });
        }
    }

    pub fn append(&mut self, cloud: &PointCloud, tracked: Tracked, colors: Option<&[Option<[u8; 3]>]>) -> io::Result<()> {
        if cloud.normals.len() != cloud.points.len() || colors.is_some_and(|colors| colors.len() != cloud.points.len()) {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "incomplete frame samples"));
        }
        let mut bytes = Vec::with_capacity(cloud.points.len() * SAMPLE_BYTES);
        for (i, (point, normal)) in cloud.points.iter().zip(&cloud.normals).enumerate() {
            for value in point.iter().chain(normal) {
                bytes.extend(value.to_le_bytes());
            }
            if let Some([r, g, b]) = colors.and_then(|colors| colors[i]) {
                bytes.extend([1, r, g, b]);
            } else {
                bytes.extend([0; 4]);
            }
        }
        self.spool.write_all(&bytes)?;
        self.frames.push(Frame {
            offset: self.output_offset,
            count: cloud.points.len(),
            world_from_camera: tracked.pose.inverse(),
            recovered: tracked.recovered,
        });
        self.output_offset += bytes.len() as u64;
        Ok(())
    }

    pub fn corrected(&self) -> io::Result<Option<Corrected>> {
        let anchors = anchors(&self.frames);
        if anchors.len() < 3 {
            return Ok(None);
        }
        let poses: Vec<_> = anchors.iter().map(|&index| self.frames[index].world_from_camera).collect();
        let mut edges = Vec::new();
        for (i, pair) in anchors.windows(2).enumerate() {
            let weak = self.frames[pair[0] + 1..=pair[1]].iter().any(|frame| frame.recovered);
            edges.push(Edge {
                i, j: i + 1,
                measure: poses[i].inverse().compose(&poses[i + 1]),
                weight: if weak { 0.4 } else { 1.0 },
            });
        }
        let mut views = vec![None; poses.len()];
        let mut scratch = Vec::new();
        let mut closures = 0;
        for j in 2..poses.len() {
            let mut candidates = Vec::new();
            for i in 0..j - 1 {
                if anchors[j] - anchors[i] < 5 {
                    continue;
                }
                let (distance, angle) = viewpoint_distance(poses[i], poses[j]);
                let excursion = poses[i + 1..j].iter().any(|&p| {
                    let (mm, radians) = viewpoint_distance(poses[i], p);
                    mm > 25.0 || radians > 0.15
                });
                if distance <= 32.0 && angle <= 0.20 && excursion {
                    candidates.push((distance + 100.0 * angle, i));
                }
            }
            candidates.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
            let mut matches = Vec::new();
            for (_, i) in candidates.into_iter().take(5) {
                for k in [i, j] {
                    if views[k].is_none() {
                        self.read(anchors[k], &mut scratch)?;
                        views[k] = Some(scratch.chunks_exact(SAMPLE_BYTES).map(|p| triple(&p[..12])).collect::<Vec<_>>());
                    }
                }
                let predicted = poses[i].inverse().compose(&poses[j]);
                let source = views[j].as_deref().unwrap();
                let target = views[i].as_deref().unwrap();
                if let Some((measure, score)) = fit_revisit(source, target, predicted) {
                    matches.push((score, i, measure, poses[i].compose(&measure)));
                }
            }
            matches.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
            let Some(&(score, i, measure, returned)) = matches.first() else { continue };
            let ambiguous = matches.iter().skip(1).take_while(|m| score - m.0 < 0.06).any(|m| {
                let (mm, radians) = viewpoint_distance(returned, m.3);
                mm > 6.0 || radians > 0.05
            });
            let (drift, angle) = viewpoint_distance(returned, poses[j]);
            if !ambiguous && (drift > 0.35 || angle > 0.005) {
                edges.push(Edge { i, j, measure, weight: 5.0 });
                closures += 1;
            }
        }
        if closures == 0 {
            return Ok(None);
        }
        // Compare rotation in radians with translation over an 80 mm patch.
        // This keeps a small change in angle from absorbing large linear drift.
        let patch_scale = 80.0;
        let mut adjusted: Vec<_> = poses.iter().map(|&pose| scale_translation(pose, 1.0 / patch_scale)).collect();
        for edge in &mut edges {
            edge.measure = scale_translation(edge.measure, 1.0 / patch_scale);
        }
        let before = posegraph::error(&adjusted, &edges);
        let after = posegraph::optimize(&mut adjusted, &edges, 12);
        if !after.is_finite() || after >= before {
            return Ok(None);
        }
        let mut corrections = Vec::with_capacity(poses.len());
        for (new, old) in adjusted.into_iter().zip(poses) {
            let new_world = scale_translation(new, patch_scale);
            let finite = new_world.rot.iter().flatten().chain(new_world.trans.iter()).all(|v| v.is_finite());
            let det_ok = (linalg::mat3_det(&new_world.rot) - 1.0).abs() < 1e-4;
            let (mm, radians) = viewpoint_distance(old, new_world);
            if !finite || !det_ok || mm > 200.0 || radians > 0.5 {
                return Ok(None);
            }
            corrections.push(new_world.compose(&old.inverse()));
        }
        let mut segment = 0;
        let poses = self.frames.iter().enumerate().map(|(i, frame)| {
            if i > anchors[segment + 1] {
                segment += 1;
            }
            let amount = (i - anchors[segment]) as f64 / (anchors[segment + 1] - anchors[segment]) as f64;
            interpolate(corrections[segment], corrections[segment + 1], amount).compose(&frame.world_from_camera)
        }).collect();
        Ok(Some(Corrected { poses, closures }))
    }

    pub fn fuse(&self, corrected: &Corrected, voxel: f32) -> io::Result<GridFuse> {
        let mut grid = GridFuse::new(voxel, [f32::NEG_INFINITY; 3], [f32::INFINITY; 3]);
        let mut bytes = Vec::new();
        for (i, pose) in corrected.poses.iter().enumerate() {
            self.read(i, &mut bytes)?;
            for sample in bytes.chunks_exact(SAMPLE_BYTES) {
                let color = (sample[24] != 0).then(|| [sample[25], sample[26], sample[27]]);
                fuse_sample(&mut grid, *pose, triple(&sample[..12]), triple(&sample[12..24]), color);
            }
        }
        Ok(grid)
    }

    fn read(&self, index: usize, bytes: &mut Vec<u8>) -> io::Result<()> {
        let frame = &self.frames[index];
        bytes.resize(frame.count * SAMPLE_BYTES, 0);
        self.spool.read_exact_at(bytes, frame.offset)
    }
}

pub(super) fn fuse_sample(grid: &mut GridFuse, pose: Pose, point: [f32; 3], normal: [f32; 3], color: Option<[u8; 3]>) {
    let point = pose.apply(point.map(f64::from)).map(|v| v as f32);
    let normal = pose.apply_vec(normal.map(f64::from)).map(|v| v as f32);
    grid.append_sample(point, Some(normal), color);
}

fn triple(bytes: &[u8]) -> [f32; 3] {
    std::array::from_fn(|i| f32::from_le_bytes(bytes[i * 4..i * 4 + 4].try_into().unwrap()))
}

fn anchors(frames: &[Frame]) -> Vec<usize> {
    let Some(last) = frames.len().checked_sub(1) else { return Vec::new() };
    let mut ids = vec![0];
    for (i, frame) in frames.iter().enumerate().skip(1) {
        let (distance, angle) = viewpoint_distance(frames[*ids.last().unwrap()].world_from_camera, frame.world_from_camera);
        if i == last || distance >= 7.0 || angle >= 0.045 {
            ids.push(i);
        }
    }
    if ids.len() <= MAX_ANCHORS {
        ids
    } else {
        (0..MAX_ANCHORS).map(|i| ids[i * (ids.len() - 1) / (MAX_ANCHORS - 1)]).collect()
    }
}

fn viewpoint_distance(a: Pose, b: Pose) -> (f64, f64) {
    let (angle, distance) = a.inverse().compose(&b).to_rodrigues_trans();
    (linalg::norm(distance), linalg::norm(angle))
}

fn scale_translation(pose: Pose, scale: f64) -> Pose {
    Pose::from_rt(pose.rot, linalg::scale(pose.trans, scale))
}

fn interpolate(a: Pose, b: Pose, fraction: f64) -> Pose {
    let (angle, _) = a.inverse().compose(&b).to_rodrigues_trans();
    let inc = Pose::from_rodrigues_trans(linalg::scale(angle, fraction), [0.0; 3]);
    let trans = linalg::add(a.trans, linalg::scale(linalg::sub(b.trans, a.trans), fraction));
    Pose::from_rt(a.compose(&inc).rot, trans)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scan(measured: &[f64], known: &[f32]) -> Trajectory {
        let points: Vec<_> = (0..60).map(|i| {
            let x = (i % 10) as f32 * 15.0;
            let y = (i / 10) as f32 * 13.0;
            [x, y + ((i * 13) % 17) as f32 * 0.13, 420.0 + ((i * 17) % 11) as f32]
        }).collect();
        let mut trajectory = Trajectory::new().unwrap();
        for (&estimated, &real) in measured.iter().zip(known) {
            let mut cloud = PointCloud::new(points.iter().map(|p| [p[0] - real, p[1], p[2]]).collect());
            cloud.normals = vec![[0.0, 0.0, -1.0]; points.len()];
            let colors = vec![Some([12, 34, 56]); points.len()];
            let tracked = Tracked {
                pose: Pose::from_rodrigues_trans([0.0; 3], [-estimated, 0.0, 0.0]),
                overlap: 1.0,
                recovered: false,
            };
            trajectory.append(&cloud, tracked, Some(&colors)).unwrap();
        }
        trajectory
    }

    #[test]
    fn closes_an_excursion_and_refuses_a_stationary_sequence() {
        let static_scan = scan(&[0.0; 8], &[0.0; 8]);
        assert!(static_scan.corrected().unwrap().is_none());
        let moving = scan(
            &[0.0, 9.0, 20.0, 36.0, 26.0, 15.0, 9.0, 5.0],
            &[0.0, 8.0, 19.0, 34.0, 23.0, 12.0, 5.0, 0.0],
        );
        let corrected = moving.corrected().unwrap().expect("geometrically verified revisit");
        assert_eq!(corrected.poses[0], Pose::identity());
        assert_eq!(corrected.poses.len(), 8);
        assert!(corrected.poses[7].trans[0].abs() < 2.0, "{:?}", corrected.poses);
        assert!(corrected.poses[3].trans[0] < 36.0);
        let voxels = moving.fuse(&corrected, 0.5).unwrap();
        let cloud = voxels.finish();
        assert!(!cloud.points.is_empty());
        assert!(cloud.colors.iter().all(|color| *color == [12, 34, 56]));
        assert!(cloud.normals.iter().all(|normal| normal[2] < -0.999));
    }
}

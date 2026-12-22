//! Incremental voxel-grid fusion of several point clouds.
//!
//! Points are accumulated into cubic cells as they arrive; each occupied cell
//! keeps running sums of position, normal and color, so appending many clouds
//! costs one pass per cloud and the fused result is read out once.

use std::collections::HashMap;

use crate::cloud::PointCloud;
use crate::linalg;

struct Cell {
    n: usize,
    nn: usize,
    nc: usize,
    sp: [f64; 3],
    sn: [f64; 3],
    sc: [f64; 3],
}

impl Cell {
    fn new() -> Self {
        Cell { n: 0, nn: 0, nc: 0, sp: [0.0; 3], sn: [0.0; 3], sc: [0.0; 3] }
    }

    fn position(&self) -> [f32; 3] {
        self.sp.map(|v| (v / self.n as f64) as f32)
    }

    fn color(&self) -> [u8; 3] {
        if self.nc == 0 {
            [0; 3]
        } else {
            self.sc.map(|v| (v / self.nc as f64) as u8)
        }
    }
}

/// Running voxel-grid fusion bounded by an explicit box.
pub struct GridFuse {
    voxel: f32,
    min: [f32; 3],
    max: [f32; 3],
    cells: HashMap<[i32; 3], Cell>,
}

impl GridFuse {
    /// Empty fusion grid with cubic cells of side `voxel`, keeping only points
    /// inside the inclusive box `min..=max`.
    pub fn new(voxel: f32, min: [f32; 3], max: [f32; 3]) -> Self {
        GridFuse { voxel: voxel.max(1e-6), min, max, cells: HashMap::new() }
    }

    /// Grid cell coordinate of a world point.
    pub fn grid_coord(&self, p: [f32; 3]) -> [i32; 3] {
        [
            (p[0] / self.voxel).floor() as i32,
            (p[1] / self.voxel).floor() as i32,
            (p[2] / self.voxel).floor() as i32,
        ]
    }

    /// Accumulates one cloud, returning the number of points inside the box.
    /// Normals and colors are summed per cell when the cloud carries them.
    pub fn append(&mut self, cloud: &PointCloud) -> usize {
        let has_n = cloud.has_normals();
        let has_c = cloud.has_colors();
        let mut added = 0;
        for (i, p) in cloud.points.iter().enumerate() {
            if self.append_sample(
                *p,
                has_n.then(|| cloud.normals[i]),
                has_c.then(|| cloud.colors[i]),
            ) {
                added += 1;
            }
        }
        added
    }

    /// Accumulates one sample with independent normal and color validity.
    pub fn append_sample(&mut self, p: [f32; 3], normal: Option<[f32; 3]>, color: Option<[u8; 3]>) -> bool {
        if !(0..3).all(|a| p[a] >= self.min[a] && p[a] <= self.max[a]) {
            return false;
        }
        let key = self.grid_coord(p);
        let e = self.cells.entry(key).or_insert_with(Cell::new);
        e.n += 1;
        for (sum, p) in e.sp.iter_mut().zip(p) {
            *sum += f64::from(p);
        }
        if let Some(normal) = normal {
            e.nn += 1;
            for (sum, n) in e.sn.iter_mut().zip(normal) {
                *sum += f64::from(n);
            }
        }
        if let Some(color) = color {
            e.nc += 1;
            for (sum, c) in e.sc.iter_mut().zip(color) {
                *sum += f64::from(c);
            }
        }
        true
    }

    /// Number of cells with at least one valid color observation.
    pub fn colored_count(&self) -> usize {
        self.cells.values().filter(|cell| cell.nc > 0).count()
    }

    /// Number of occupied cells.
    pub fn len(&self) -> usize {
        self.cells.len()
    }

    /// Whether no point has been accumulated.
    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    /// Returns up to `limit` evenly sampled cell centres for an interactive preview.
    pub fn preview(&self, limit: usize) -> PointCloud {
        let total = self.cells.len();
        if total == 0 || limit == 0 {
            return PointCloud::default();
        }
        let step = (total / limit).max(1);
        let sample: Vec<_> = self.cells.values().step_by(step).take(limit).collect();
        let mut cloud = PointCloud::new(sample.iter().map(|cell| cell.position()).collect());
        if sample.iter().any(|cell| cell.nc > 0) {
            cloud.colors = sample.iter().map(|cell| cell.color()).collect();
        }
        cloud
    }

    /// Reads out the fused cloud: per-cell average position, averaged and
    /// renormalized normal, averaged color. Cells are emitted in sorted key
    /// order. Attributes appear when at least one appended cloud carried them.
    pub fn finish(&self) -> PointCloud {
        let any_n = self.cells.values().any(|c| c.nn > 0);
        let any_c = self.cells.values().any(|c| c.nc > 0);
        let mut keys: Vec<[i32; 3]> = self.cells.keys().copied().collect();
        keys.sort_unstable();
        let mut out = PointCloud::default();
        for key in keys {
            let c = &self.cells[&key];
            out.points.push(c.position());
            if any_n {
                if c.nn > 0 {
                    let nv = linalg::normalize([c.sn[0], c.sn[1], c.sn[2]]);
                    out.normals.push([nv[0] as f32, nv[1] as f32, nv[2] as f32]);
                } else {
                    out.normals.push([0.0; 3]);
                }
            }
            if any_c {
                out.colors.push(c.color());
            }
        }
        out
    }
}

/// Fuses several clouds after stride-sampling each to at most `max_per_cloud`
/// points, bounding the grid by the joint bounding box. Useful when the inputs
/// have very different densities and each should contribute equally.
pub fn sample_fuse(clouds: &[PointCloud], voxel: f32, max_per_cloud: usize) -> PointCloud {
    let mut min = [f32::INFINITY; 3];
    let mut max = [f32::NEG_INFINITY; 3];
    for c in clouds {
        for p in &c.points {
            for a in 0..3 {
                min[a] = min[a].min(p[a]);
                max[a] = max[a].max(p[a]);
            }
        }
    }
    if clouds.is_empty() || min[0] > max[0] {
        return PointCloud::default();
    }
    let mut fuse = GridFuse::new(voxel, min, max);
    let cap = max_per_cloud.max(1);
    for c in clouds {
        if c.len() <= cap {
            fuse.append(c);
        } else {
            let step = c.len().div_ceil(cap);
            let idx: Vec<usize> = (0..c.len()).filter(|i| i % step == 0).collect();
            let mut sampled = PointCloud {
                points: idx.iter().map(|&i| c.points[i]).collect(),
                normals: Vec::new(),
                colors: Vec::new(),
            };
            if c.has_normals() {
                sampled.normals = idx.iter().map(|&i| c.normals[i]).collect();
            }
            if c.has_colors() {
                sampled.colors = idx.iter().map(|&i| c.colors[i]).collect();
            }
            fuse.append(&sampled);
        }
    }
    fuse.finish()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::filters::voxel_grid_filter;

    fn cloud(points: Vec<[f32; 3]>) -> PointCloud {
        PointCloud::new(points)
    }

    #[test]
    fn fuse_averages_overlapping_clouds() {
        let mut a = cloud(vec![[0.2, 0.0, 0.0], [0.8, 0.0, 0.0]]);
        a.normals = vec![[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        a.colors = vec![[200, 0, 0], [0, 200, 0]];
        let b = cloud(vec![[0.4, 0.0, 0.0]]);
        let mut f = GridFuse::new(1.0, [-1.0; 3], [1.0; 3]);
        assert_eq!(f.append(&a), 2);
        assert_eq!(f.append(&b), 1);
        assert_eq!(f.len(), 1);
        let out = f.finish();
        assert_eq!(out.len(), 1);
        assert!((out.points[0][0] - 0.4666667).abs() < 1e-5, "mean x {}", out.points[0][0]);
        let n = out.normals[0];
        let expect = linalg::normalize([0.5, 0.5, 0.0]);
        for a in 0..3 {
            assert!((f64::from(n[a]) - expect[a]).abs() < 1e-5);
        }
        assert_eq!(out.colors[0], [100, 100, 0]);
    }

    #[test]
    fn fuse_drops_out_of_bounds() {
        let c = cloud(vec![[0.5, 0.5, 0.5], [5.0, 0.0, 0.0], [-2.0, 0.0, 0.0]]);
        let mut f = GridFuse::new(1.0, [0.0; 3], [1.0; 3]);
        assert_eq!(f.append(&c), 1);
        assert_eq!(f.finish().points, vec![[0.5, 0.5, 0.5]]);
    }

    #[test]
    fn single_cloud_matches_voxel_filter() {
        let mut pts = Vec::new();
        for i in 0..200 {
            let t = i as f32;
            pts.push([(t * 0.37).sin() * 3.0, (t * 0.91).cos() * 3.0, t * 0.02]);
        }
        let mut c = cloud(pts);
        c.normals = c.points.iter().map(|p| linalg::normalize([p[0] as f64, p[1] as f64, 1.0]).map(|v| v as f32)).collect();
        c.colors = c.points.iter().map(|p| [(p[0].abs() * 40.0) as u8, 10, 20]).collect();
        let mut f = GridFuse::new(0.5, [-10.0; 3], [10.0; 3]);
        f.append(&c);
        let fused = f.finish();
        let filtered = voxel_grid_filter(&c, 0.5);
        assert_eq!(fused.points, filtered.points);
        assert_eq!(fused.normals, filtered.normals);
        assert_eq!(fused.colors, filtered.colors);
    }

    #[test]
    fn sample_fuse_limits_per_cloud() {
        let dense = cloud((0..1000).map(|i| [i as f32 * 0.01, 0.0, 0.0]).collect());
        let sparse = cloud(vec![[0.0, 1.0, 0.0], [1.0, 1.0, 0.0]]);
        let out = sample_fuse(&[dense, sparse], 0.001, 50);
        assert!(out.len() <= 52, "too many cells: {}", out.len());
        assert!(out.len() >= 50);
        assert!(out.points.iter().any(|p| p[1] == 1.0), "sparse cloud lost");
    }

    #[test]
    fn empty_and_coord() {
        let f = GridFuse::new(2.0, [0.0; 3], [10.0; 3]);
        assert!(f.is_empty());
        assert!(f.finish().is_empty());
        assert_eq!(f.grid_coord([5.9, -0.1, 3.0]), [2, -1, 1]);
        assert!(sample_fuse(&[], 1.0, 10).is_empty());
    }
}

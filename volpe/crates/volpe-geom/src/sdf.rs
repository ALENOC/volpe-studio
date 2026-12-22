//! Signed distance field on a regular voxel grid.
//!
//! Oriented points are imprinted into a truncated band around the surface: each
//! voxel stores a running average of the signed distance measured along the
//! point normal (positive outside, negative inside) and an accumulation weight.
//! The zero level set can be sampled as an oriented surface point cloud, ready
//! for a downstream Poisson reconstruction. Hand-rolled; no dependencies.

use crate::cloud::PointCloud;
use crate::linalg::{self, V3};

/// A truncated signed distance field sampled on a uniform grid.
#[derive(Debug, Clone)]
pub struct Sdf {
    min: V3,
    voxel: f64,
    dims: [usize; 3],
    dist: Vec<f64>,
    weight: Vec<f64>,
}

impl Sdf {
    /// Allocates a field covering `[min, max]` with cubic voxels of edge `voxel`.
    /// Each axis gets at least two cells; `voxel` is scaled up if the dense grid
    /// would exceed 64M voxels to prevent OOM.
    pub fn new(min: V3, max: V3, voxel: f64) -> Self {
        const MAX_VOXELS: usize = 64_000_000;
        let mut voxel = if voxel.is_finite() { voxel.max(1e-6) } else { 1.0 };
        let spans = [
            (max[0] - min[0]).abs().max(voxel),
            (max[1] - min[1]).abs().max(voxel),
            (max[2] - min[2]).abs().max(voxel),
        ];
        let mut dims = [2usize; 3];
        loop {
            for i in 0..3 {
                let c = (spans[i] / voxel).ceil();
                dims[i] = if c.is_finite() && c <= (usize::MAX / 4) as f64 {
                    (c as usize).max(2)
                } else {
                    2
                };
            }
            if let Some(n) = dims[0].checked_mul(dims[1]).and_then(|v| v.checked_mul(dims[2])) {
                if n <= MAX_VOXELS {
                    return Sdf { min, voxel, dims, dist: vec![0.0; n], weight: vec![0.0; n] };
                }
            }
            voxel *= 2.0;
        }
    }

    /// Grid cell counts per axis.
    pub fn dims(&self) -> [usize; 3] {
        self.dims
    }

    /// Voxel edge length.
    pub fn voxel(&self) -> f64 {
        self.voxel
    }

    fn index(&self, x: usize, y: usize, z: usize) -> usize {
        (z * self.dims[1] + y) * self.dims[0] + x
    }

    fn center(&self, x: usize, y: usize, z: usize) -> V3 {
        [
            self.min[0] + (x as f64 + 0.5) * self.voxel,
            self.min[1] + (y as f64 + 0.5) * self.voxel,
            self.min[2] + (z as f64 + 0.5) * self.voxel,
        ]
    }

    /// Imprints an oriented point cloud into the field, updating the truncated
    /// band of half-width `trunc` around every point. Points without a usable
    /// normal are skipped. Repeated calls accumulate a weighted running average.
    pub fn imprint(&mut self, cloud: &PointCloud, trunc: f64) {
        if !cloud.has_normals() || trunc <= 0.0 {
            return;
        }
        for (i, &pt) in cloud.points.iter().enumerate() {
            let p = to_f64(pt);
            let n = linalg::normalize(to_f64(cloud.normals[i]));
            if linalg::norm(n) < 0.5 {
                continue;
            }
            let lo = self.cell_floor(linalg::sub(p, [trunc; 3]));
            let hi = self.cell_ceil(linalg::add(p, [trunc; 3]));
            for z in lo[2]..=hi[2] {
                for y in lo[1]..=hi[1] {
                    for x in lo[0]..=hi[0] {
                        let c = self.center(x, y, z);
                        let diff = linalg::sub(c, p);
                        let d = linalg::dot(diff, n);
                        if d < -trunc || d > trunc {
                            continue;
                        }
                        let perp = linalg::norm(linalg::sub(diff, linalg::scale(n, d)));
                        if perp > trunc {
                            continue;
                        }
                        let idx = self.index(x, y, z);
                        let w0 = self.weight[idx];
                        let w1 = w0 + 1.0;
                        self.dist[idx] = (self.dist[idx] * w0 + d) / w1;
                        self.weight[idx] = w1;
                    }
                }
            }
        }
    }

    fn cell_floor(&self, p: V3) -> [usize; 3] {
        let mut c = [0usize; 3];
        for i in 0..3 {
            let g = ((p[i] - self.min[i]) / self.voxel).floor();
            c[i] = (g as isize).clamp(0, self.dims[i] as isize - 1) as usize;
        }
        c
    }

    fn cell_ceil(&self, p: V3) -> [usize; 3] {
        let mut c = [0usize; 3];
        for i in 0..3 {
            let g = ((p[i] - self.min[i]) / self.voxel).ceil();
            c[i] = (g as isize).clamp(0, self.dims[i] as isize - 1) as usize;
        }
        c
    }

    /// Trilinearly interpolated signed distance at `p`, weighting only imprinted
    /// voxels so empty boundary voxels do not pull the field toward zero.
    pub fn distance_at(&self, p: V3) -> f64 {
        let mut base = [0usize; 3];
        let mut f = [0.0f64; 3];
        for i in 0..3 {
            let t = (p[i] - self.min[i]) / self.voxel - 0.5;
            let b = t.floor();
            base[i] = (b as isize).clamp(0, self.dims[i] as isize - 2) as usize;
            f[i] = (t - base[i] as f64).clamp(0.0, 1.0);
        }
        let mut acc = 0.0;
        let mut wsum = 0.0;
        for dz in 0..2 {
            for dy in 0..2 {
                for dx in 0..2 {
                    let w = (if dx == 0 { 1.0 - f[0] } else { f[0] })
                        * (if dy == 0 { 1.0 - f[1] } else { f[1] })
                        * (if dz == 0 { 1.0 - f[2] } else { f[2] });
                    let idx = self.index(base[0] + dx, base[1] + dy, base[2] + dz);
                    if self.weight[idx] > 0.0 {
                        acc += w * self.dist[idx];
                        wsum += w;
                    }
                }
            }
        }
        if wsum > 1e-12 { acc / wsum } else { 0.0 }
    }

    /// Samples the zero level set as an oriented point cloud: a point is emitted
    /// on every weighted voxel edge whose endpoints straddle zero, with a normal
    /// taken from the field gradient (pointing outward). Edges below `min_weight`
    /// are ignored.
    pub fn extract_surface(&self, min_weight: f64) -> PointCloud {
        let mut points = Vec::new();
        let mut normals = Vec::new();
        let eps = self.voxel * 0.5;
        for z in 0..self.dims[2] {
            for y in 0..self.dims[1] {
                for x in 0..self.dims[0] {
                    let idx = self.index(x, y, z);
                    if self.weight[idx] < min_weight {
                        continue;
                    }
                    let d1 = self.dist[idx];
                    let c1 = self.center(x, y, z);
                    for axis in 0..3 {
                        let mut nb = [x, y, z];
                        nb[axis] += 1;
                        if nb[axis] >= self.dims[axis] {
                            continue;
                        }
                        let jdx = self.index(nb[0], nb[1], nb[2]);
                        if self.weight[jdx] < min_weight {
                            continue;
                        }
                        let d2 = self.dist[jdx];
                        if (d1 <= 0.0) == (d2 <= 0.0) {
                            continue;
                        }
                        let denom = d1 - d2;
                        let t = if denom.abs() > 1e-12 { (d1 / denom).clamp(0.0, 1.0) } else { 0.5 };
                        let c2 = self.center(nb[0], nb[1], nb[2]);
                        let p = linalg::add(c1, linalg::scale(linalg::sub(c2, c1), t));
                        let g = [
                            self.distance_at(linalg::add(p, [eps, 0.0, 0.0]))
                                - self.distance_at(linalg::sub(p, [eps, 0.0, 0.0])),
                            self.distance_at(linalg::add(p, [0.0, eps, 0.0]))
                                - self.distance_at(linalg::sub(p, [0.0, eps, 0.0])),
                            self.distance_at(linalg::add(p, [0.0, 0.0, eps]))
                                - self.distance_at(linalg::sub(p, [0.0, 0.0, eps])),
                        ];
                        let n = linalg::normalize(g);
                        points.push([p[0] as f32, p[1] as f32, p[2] as f32]);
                        normals.push([n[0] as f32, n[1] as f32, n[2] as f32]);
                    }
                }
            }
        }
        PointCloud { points, normals, colors: Vec::new() }
    }
}

fn to_f64(p: [f32; 3]) -> V3 {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plane_cloud() -> PointCloud {
        let mut points = Vec::new();
        let mut normals = Vec::new();
        let mut x = -2.0f32;
        while x <= 2.0 {
            let mut y = -2.0f32;
            while y <= 2.0 {
                points.push([x, y, 0.0]);
                normals.push([0.0, 0.0, 1.0]);
                y += 0.5;
            }
            x += 0.5;
        }
        PointCloud { points, normals, colors: Vec::new() }
    }

    #[test]
    fn empty_and_no_normals() {
        let mut s = Sdf::new([-1.0; 3], [1.0; 3], 0.5);
        s.imprint(&PointCloud::default(), 1.0);
        s.imprint(&PointCloud::new(vec![[0.0, 0.0, 0.0]]), 1.0);
        assert!(s.extract_surface(0.5).is_empty());
        assert!(s.dims()[0] >= 2);
    }

    #[test]
    fn plane_sign_and_zero_level() {
        let mut s = Sdf::new([-3.0; 3], [3.0; 3], 0.4);
        s.imprint(&plane_cloud(), 1.0);
        assert!(s.distance_at([0.0, 0.0, 0.8]) > 0.2, "above plane positive");
        assert!(s.distance_at([0.0, 0.0, -0.8]) < -0.2, "below plane negative");
        assert!(s.distance_at([0.0, 0.0, 0.0]).abs() < 0.2, "on plane near zero");
        let surf = s.extract_surface(0.5);
        assert!(surf.len() > 20, "too few surface samples: {}", surf.len());
        assert!(surf.has_normals());
        for (i, &p) in surf.points.iter().enumerate() {
            assert!(p[2].abs() < 0.5, "surface point off plane: {p:?}");
            assert!(surf.normals[i][2] > 0.7, "normal not outward: {:?}", surf.normals[i]);
        }
    }

    #[test]
    fn sphere_inside_outside() {
        let mut points = Vec::new();
        let mut normals = Vec::new();
        let r = 2.0f64;
        let steps = 24;
        for i in 0..steps {
            let theta = std::f64::consts::PI * (i as f64 + 0.5) / steps as f64;
            for j in 0..steps {
                let phi = 2.0 * std::f64::consts::PI * j as f64 / steps as f64;
                let n = [theta.sin() * phi.cos(), theta.sin() * phi.sin(), theta.cos()];
                let p = linalg::scale(n, r);
                points.push([p[0] as f32, p[1] as f32, p[2] as f32]);
                normals.push([n[0] as f32, n[1] as f32, n[2] as f32]);
            }
        }
        let cloud = PointCloud { points, normals, colors: Vec::new() };
        let mut s = Sdf::new([-3.5; 3], [3.5; 3], 0.3);
        s.imprint(&cloud, 1.5);
        assert!(s.distance_at([1.4, 0.0, 0.0]) < -0.2, "just inside negative");
        assert!(s.distance_at([2.6, 0.0, 0.0]) > 0.2, "just outside positive");
        let surf = s.extract_surface(0.5);
        assert!(surf.len() > 50, "too few surface samples: {}", surf.len());
        for &p in &surf.points {
            let rad = linalg::norm(to_f64(p));
            assert!((rad - r).abs() < 0.5, "surface radius off: {rad}");
        }
    }

    #[test]
    fn repeated_imprint_averages() {
        let mut s = Sdf::new([-3.0; 3], [3.0; 3], 0.4);
        let c = plane_cloud();
        s.imprint(&c, 1.0);
        let d1 = s.distance_at([0.0, 0.0, 0.8]);
        s.imprint(&c, 1.0);
        let d2 = s.distance_at([0.0, 0.0, 0.8]);
        assert!((d1 - d2).abs() < 1e-9, "identical re-imprint must not drift");
    }
}

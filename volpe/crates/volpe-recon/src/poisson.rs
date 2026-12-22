//! Screened Poisson surface reconstruction from an oriented point cloud.
//!
//! The oriented normals define a vector field on a regular grid; the indicator
//! function whose gradient best matches that field is found by solving a
//! screened Poisson equation (Gauss-Seidel), then its level set is extracted with
//! marching cubes. Hand-rolled on `volpe-geom` and `volpe-tsdf`; no external deps.

use volpe_geom::linalg::{self, V3};
use volpe_tsdf::mesh::{marching_cubes, TriMesh};

/// Tuning for the reconstruction.
#[derive(Debug, Clone, Copy)]
pub struct PoissonParams {
    /// Grid cells along the longest bounding-box axis (>= 8).
    pub resolution: usize,
    /// Scale-independent screening weight: pulls the indicator toward zero at samples.
    pub screening: f64,
    /// Red-Black Gauss-Seidel sweeps.
    pub iterations: usize,
    /// Bounding-box padding as a fraction of the longest axis.
    pub pad: f64,
    /// Normalized density trim threshold (`0.0` trims only empty cells; higher removes wispy skirts).
    pub trim_value: f64,
    /// Kernel splat smoothing factor (`1.0` standard trilinear; >1.0 softens sparse clouds).
    pub samples_per_node: f64,
}

impl Default for PoissonParams {
    fn default() -> Self {
        Self {
            resolution: 48,
            screening: 4.0,
            iterations: 200,
            pad: 0.1,
            trim_value: 0.0,
            samples_per_node: 1.0,
        }
    }
}

const MAX_POISSON_VOXELS: usize = 32_000_000;

/// Reconstructs a surface from oriented points. `normals` must align with
/// `points` and point outward. Returns an empty mesh for fewer than 4 points.
pub fn reconstruct(points: &[V3], normals: &[V3], params: &PoissonParams) -> TriMesh {
    if points.len() < 4 || points.len() != normals.len() {
        return TriMesh::default();
    }
    if points.iter().chain(normals.iter()).flatten().any(|v| !v.is_finite()) {
        return TriMesh::default();
    }
    let res = params.resolution.max(8);
    let mut lo = points[0];
    let mut hi = points[0];
    for p in points {
        for a in 0..3 {
            lo[a] = lo[a].min(p[a]);
            hi[a] = hi[a].max(p[a]);
        }
    }
    let extent = linalg::sub(hi, lo);
    let longest = extent[0].max(extent[1]).max(extent[2]).max(1e-9);
    let pad = longest * params.pad;
    let origin = linalg::sub(lo, [pad; 3]);
    let voxel = longest / res as f64;
    let dx = ((extent[0] + 2.0 * pad) / voxel).ceil() as usize + 1;
    let dy = ((extent[1] + 2.0 * pad) / voxel).ceil() as usize + 1;
    let dz = ((extent[2] + 2.0 * pad) / voxel).ceil() as usize + 1;
    let dims = [dx, dy, dz];
    let Some(nn) = dx.checked_mul(dy).and_then(|v| v.checked_mul(dz)) else {
        return TriMesh::default();
    };
    if nn > MAX_POISSON_VOXELS || dx < 3 || dy < 3 || dz < 3 {
        return TriMesh::default();
    }
    let idx = |x: usize, y: usize, z: usize| x + dx * (y + dy * z);

    // Splat oriented normals into a node vector field with unitless trilinear weights
    let mut field = vec![[0.0f64; 3]; nn];
    let mut density = vec![0.0f64; nn];
    let spn = params.samples_per_node.max(1.0);
    for (p, n) in points.iter().zip(normals) {
        let unit_n = linalg::normalize(*n);
        let g = linalg::scale(linalg::sub(*p, origin), 1.0 / voxel);
        let x0 = (g[0].floor() as isize).clamp(0, dx as isize - 2) as usize;
        let y0 = (g[1].floor() as isize).clamp(0, dy as isize - 2) as usize;
        let z0 = (g[2].floor() as isize).clamp(0, dz as isize - 2) as usize;
        let fx = g[0] - x0 as f64;
        let fy = g[1] - y0 as f64;
        let fz = g[2] - z0 as f64;
        for cz in 0..2 {
            for cy in 0..2 {
                for cx in 0..2 {
                    let w = (if cx == 1 { fx } else { 1.0 - fx })
                        * (if cy == 1 { fy } else { 1.0 - fy })
                        * (if cz == 1 { fz } else { 1.0 - fz })
                        / spn;
                    if w <= 0.0 {
                        continue;
                    }
                    let id = idx(x0 + cx, y0 + cy, z0 + cz);
                    for a in 0..3 {
                        field[id][a] += w * unit_n[a];
                    }
                    density[id] += w;
                }
            }
        }
    }

    let mut d_sum = 0.0f64;
    let mut d_cnt = 0usize;
    for &d in &density {
        if d > 1e-12 {
            d_sum += d;
            d_cnt += 1;
        }
    }
    let mean_dens = if d_cnt > 0 { (d_sum / d_cnt as f64).max(1e-12) } else { 1.0 };

    // Unitless grid divergence (grid spacing = 1.0 so the PDE is scale-invariant)
    let mut div = vec![0.0f64; nn];
    for z in 1..dz - 1 {
        for y in 1..dy - 1 {
            for x in 1..dx - 1 {
                let mut d = 0.0;
                d += 0.5 * (field[idx(x + 1, y, z)][0] - field[idx(x - 1, y, z)][0]);
                d += 0.5 * (field[idx(x, y + 1, z)][1] - field[idx(x, y - 1, z)][1]);
                d += 0.5 * (field[idx(x, y, z + 1)][2] - field[idx(x, y, z - 1)][2]);
                div[idx(x, y, z)] = d;
            }
        }
    }

    // Red-Black Gauss-Seidel on scale-invariant (6 + lam * (density / mean_dens)) chi - sum = -div
    let mut chi = vec![0.0f64; nn];
    let lam = params.screening * 0.02;
    let omega = 1.3;
    for _ in 0..params.iterations {
        for parity in 0..2 {
            for z in 1..dz - 1 {
                for y in 1..dy - 1 {
                    let x_start = 1 + ((z + y + parity + 1) & 1);
                    let mut x = x_start;
                    while x < dx - 1 {
                        let id = idx(x, y, z);
                        let sum = chi[idx(x + 1, y, z)]
                            + chi[idx(x - 1, y, z)]
                            + chi[idx(x, y + 1, z)]
                            + chi[idx(x, y - 1, z)]
                            + chi[idx(x, y, z + 1)]
                            + chi[idx(x, y, z - 1)];
                        let denom = 6.0 + lam * (density[id] / mean_dens);
                        let gs = (sum - div[id]) / denom;
                        chi[id] = chi[id] + omega * (gs - chi[id]);
                        x += 2;
                    }
                }
            }
        }
    }

    // iso level: mean indicator value at the sample positions
    let sample_chi = |p: V3| -> f64 {
        let g = linalg::scale(linalg::sub(p, origin), 1.0 / voxel);
        let x0 = (g[0].floor() as isize).clamp(0, dx as isize - 2) as usize;
        let y0 = (g[1].floor() as isize).clamp(0, dy as isize - 2) as usize;
        let z0 = (g[2].floor() as isize).clamp(0, dz as isize - 2) as usize;
        let fx = g[0] - x0 as f64;
        let fy = g[1] - y0 as f64;
        let fz = g[2] - z0 as f64;
        let mut v = 0.0;
        for cz in 0..2 {
            for cy in 0..2 {
                for cx in 0..2 {
                    let w = (if cx == 1 { fx } else { 1.0 - fx })
                        * (if cy == 1 { fy } else { 1.0 - fy })
                        * (if cz == 1 { fz } else { 1.0 - fz });
                    v += w * chi[idx(x0 + cx, y0 + cy, z0 + cz)];
                }
            }
        }
        v
    };
    let iso: f64 = points.iter().map(|&p| sample_chi(p)).sum::<f64>() / points.len() as f64;

    let field32: Vec<f32> = chi.iter().map(|&v| v as f32).collect();
    let mut mesh = marching_cubes(&field32, dims, [origin[0] as f32, origin[1] as f32, origin[2] as f32], voxel as f32, iso as f32);
    let min_support = if params.trim_value > 0.0 {
        params.trim_value * mean_dens
    } else {
        1e-6 * mean_dens
    };
    trim_low_density(&mut mesh, &density, dims, origin, voxel, min_support);
    mesh
}

/// Drops triangles whose vertices sit in cells with insufficient support and compacts vertices.
fn trim_low_density(mesh: &mut TriMesh, density: &[f64], dims: [usize; 3], origin: V3, voxel: f64, min_support: f64) {
    let (dx, dy, dz) = (dims[0], dims[1], dims[2]);
    let support = |p: [f32; 3]| -> f64 {
        let gx = ((f64::from(p[0]) - origin[0]) / voxel).round() as isize;
        let gy = ((f64::from(p[1]) - origin[1]) / voxel).round() as isize;
        let gz = ((f64::from(p[2]) - origin[2]) / voxel).round() as isize;
        if gx < 0 || gy < 0 || gz < 0 || gx >= dx as isize || gy >= dy as isize || gz >= dz as isize {
            return 0.0;
        }
        density[gx as usize + dx * (gy as usize + dy * gz as usize)]
    };
    mesh.triangles.retain(|t| {
        let s = support(mesh.vertices[t[0] as usize]) + support(mesh.vertices[t[1] as usize]) + support(mesh.vertices[t[2] as usize]);
        s > min_support
    });
    let mut remap = vec![u32::MAX; mesh.vertices.len()];
    let mut compact_verts = Vec::new();
    for t in &mut mesh.triangles {
        for vi in t.iter_mut() {
            let old = *vi as usize;
            if remap[old] == u32::MAX {
                remap[old] = compact_verts.len() as u32;
                compact_verts.push(mesh.vertices[old]);
            }
            *vi = remap[old];
        }
    }
    mesh.vertices = compact_verts;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sphere_points(r: f64, n: usize) -> (Vec<V3>, Vec<V3>) {
        let mut pts = Vec::new();
        let mut nrm = Vec::new();
        // fibonacci sphere
        let ga = std::f64::consts::PI * (3.0 - 5.0f64.sqrt());
        for i in 0..n {
            let y = 1.0 - (i as f64 / (n - 1) as f64) * 2.0;
            let rad = (1.0 - y * y).max(0.0).sqrt();
            let th = ga * i as f64;
            let dir = [th.cos() * rad, y, th.sin() * rad];
            nrm.push(dir);
            pts.push(linalg::scale(dir, r));
        }
        (pts, nrm)
    }

    #[test]
    fn reconstructs_sphere() {
        let r = 0.8;
        let (pts, nrm) = sphere_points(r, 2000);
        let params = PoissonParams { resolution: 40, iterations: 250, ..Default::default() };
        let mesh = reconstruct(&pts, &nrm, &params);
        assert!(mesh.triangles.len() > 100, "tris {}", mesh.triangles.len());
        let mut err = 0.0;
        for v in &mesh.vertices {
            let rad = (f64::from(v[0]).powi(2) + f64::from(v[1]).powi(2) + f64::from(v[2]).powi(2)).sqrt();
            err += (rad - r).abs();
        }
        let mean = err / mesh.vertices.len() as f64;
        assert!(mean < 0.06, "mean radial error {mean}");
    }

    #[test]
    fn too_few_points_is_empty() {
        let m = reconstruct(&[[0.0; 3]], &[[0.0, 0.0, 1.0]], &PoissonParams::default());
        assert!(m.triangles.is_empty());
    }

    #[test]
    fn mismatched_lengths_is_empty() {
        let (pts, _) = sphere_points(1.0, 20);
        let m = reconstruct(&pts, &[], &PoissonParams::default());
        assert!(m.triangles.is_empty());
    }
}

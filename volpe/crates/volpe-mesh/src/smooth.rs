//! Laplacian smoothing with the Taubin shrinkage correction.

use crate::adjacency;
use volpe_io::Mesh;

fn boundary_flags(mesh: &Mesh) -> Vec<bool> {
    let mut bnd = vec![false; mesh.positions.len()];
    for (a, b) in crate::boundary_edges(mesh) {
        if (a as usize) < bnd.len() {
            bnd[a as usize] = true;
        }
        if (b as usize) < bnd.len() {
            bnd[b as usize] = true;
        }
    }
    bnd
}

fn refresh_normals(mesh: &mut Mesh) {
    if mesh.normals.is_some() {
        mesh.normals = Some(crate::normals::angle_weighted(mesh));
    }
}

/// Smooths vertex positions in place with Taubin shrinkage correction.
/// Typical values are `lambda = 0.5`, `mu = -0.53`. Isolated vertices are left untouched.
pub fn taubin(mesh: &mut Mesh, iterations: usize, lambda: f64, mu: f64) {
    taubin_pinned(mesh, iterations, lambda, mu, false);
}

/// Taubin smoothing with optional boundary vertex pinning.
pub fn taubin_pinned(mesh: &mut Mesh, iterations: usize, lambda: f64, mu: f64, pin_boundary: bool) {
    let adj = adjacency(mesh);
    let pinned = if pin_boundary { boundary_flags(mesh) } else { vec![false; mesh.positions.len()] };
    for _ in 0..iterations {
        for step in [lambda, mu] {
            let pos = mesh.positions.clone();
            for i in 0..pos.len() {
                if adj[i].is_empty() || pinned[i] {
                    continue;
                }
                let mut avg = [0.0f64; 3];
                for &j in &adj[i] {
                    for a in 0..3 {
                        avg[a] += f64::from(pos[j][a]);
                    }
                }
                let n = adj[i].len() as f64;
                for a in 0..3 {
                    let d = avg[a] / n - f64::from(pos[i][a]);
                    mesh.positions[i][a] = (f64::from(pos[i][a]) + step * d) as f32;
                }
            }
        }
    }
    refresh_normals(mesh);
}

/// Plain Laplacian smoothing: each vertex moves toward the centroid of its
/// neighbours by factor `lambda` per iteration. Shrinks the surface over many
/// iterations; use [`taubin`] to limit shrinkage.
pub fn laplacian(mesh: &mut Mesh, iterations: usize, lambda: f64) {
    laplacian_pinned(mesh, iterations, lambda, false);
}

/// Laplacian smoothing with optional boundary vertex pinning.
pub fn laplacian_pinned(mesh: &mut Mesh, iterations: usize, lambda: f64, pin_boundary: bool) {
    let adj = adjacency(mesh);
    let pinned = if pin_boundary { boundary_flags(mesh) } else { vec![false; mesh.positions.len()] };
    for _ in 0..iterations {
        let pos = mesh.positions.clone();
        for i in 0..pos.len() {
            if adj[i].is_empty() || pinned[i] {
                continue;
            }
            let mut avg = [0.0f64; 3];
            for &j in &adj[i] {
                for a in 0..3 {
                    avg[a] += f64::from(pos[j][a]);
                }
            }
            let n = adj[i].len() as f64;
            for a in 0..3 {
                let d = avg[a] / n - f64::from(pos[i][a]);
                mesh.positions[i][a] = (f64::from(pos[i][a]) + lambda * d) as f32;
            }
        }
    }
    refresh_normals(mesh);
}

/// Robust noise removal: replaces each vertex coordinate with the median of its
/// own and its neighbours' values, repeated `iterations` times. Rejects isolated
/// spikes without the blurring of averaging.
pub fn remove_noise(mesh: &mut Mesh, iterations: usize) {
    let adj = adjacency(mesh);
    for _ in 0..iterations {
        let pos = mesh.positions.clone();
        for i in 0..pos.len() {
            if adj[i].is_empty() {
                continue;
            }
            for a in 0..3 {
                let mut vals: Vec<f32> = Vec::with_capacity(adj[i].len() + 1);
                vals.push(pos[i][a]);
                for &j in &adj[i] {
                    vals.push(pos[j][a]);
                }
                vals.sort_by(|x, y| x.total_cmp(y));
                mesh.positions[i][a] = vals[vals.len() / 2];
            }
        }
    }
    refresh_normals(mesh);
}

/// Detail enhancement (unsharp mask): pushes each vertex away from the local
/// average by `amount`, sharpening features. `amount = 0` is the identity.
pub fn enhance_detail(mesh: &mut Mesh, amount: f64) {
    if amount == 0.0 {
        return;
    }
    let adj = adjacency(mesh);
    let pos = mesh.positions.clone();
    for i in 0..pos.len() {
        if adj[i].is_empty() {
            continue;
        }
        let mut avg = [0.0f64; 3];
        for &j in &adj[i] {
            for a in 0..3 {
                avg[a] += f64::from(pos[j][a]);
            }
        }
        let n = adj[i].len() as f64;
        for a in 0..3 {
            let p = f64::from(pos[i][a]);
            mesh.positions[i][a] = (p + amount * (p - avg[a] / n)) as f32;
        }
    }
    refresh_normals(mesh);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn noisy_grid(n: usize) -> Mesh {
        let mut positions = Vec::new();
        for y in 0..n {
            for x in 0..n {
                // deterministic pseudo-noise in z
                let h = ((x * 73 + y * 151) % 17) as f32 / 17.0 - 0.5;
                positions.push([x as f32, y as f32, h * 2.0]);
            }
        }
        let mut faces = Vec::new();
        for y in 0..n - 1 {
            for x in 0..n - 1 {
                let i = (y * n + x) as u32;
                faces.push([i, i + 1, i + n as u32]);
                faces.push([i + 1, i + n as u32 + 1, i + n as u32]);
            }
        }
        Mesh { positions, normals: None, colors: None, uvs: None, faces }
    }

    fn interior_z_std(mesh: &Mesh, n: usize) -> f64 {
        let mut vals = Vec::new();
        for y in 1..n - 1 {
            for x in 1..n - 1 {
                vals.push(f64::from(mesh.positions[y * n + x][2]));
            }
        }
        let mean = vals.iter().sum::<f64>() / vals.len() as f64;
        let var = vals.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / vals.len() as f64;
        var.sqrt()
    }

    #[test]
    fn reduces_noise() {
        let n = 12;
        let mut m = noisy_grid(n);
        let before = interior_z_std(&m, n);
        taubin(&mut m, 10, 0.5, -0.53);
        let after = interior_z_std(&m, n);
        assert!(after < before * 0.5, "before {before} after {after}");
        assert!(m.positions.iter().all(|p| p.iter().all(|c| c.is_finite())));
    }

    #[test]
    fn zero_iterations_is_identity() {
        let mut m = noisy_grid(6);
        let before = m.positions.clone();
        taubin(&mut m, 0, 0.5, -0.53);
        assert_eq!(m.positions, before);
    }

    #[test]
    fn laplacian_reduces_noise() {
        let n = 12;
        let mut m = noisy_grid(n);
        let before = interior_z_std(&m, n);
        laplacian(&mut m, 8, 0.5);
        assert!(interior_z_std(&m, n) < before * 0.5);
    }

    #[test]
    fn median_removes_spike() {
        let n = 7;
        let mut m = noisy_grid(n);
        for p in &mut m.positions {
            p[2] = 0.0;
        }
        m.positions[3 * n + 3][2] = 10.0; // isolated spike
        remove_noise(&mut m, 2);
        assert!(m.positions[3 * n + 3][2].abs() < 1e-3);
    }

    #[test]
    fn enhance_zero_is_identity() {
        let mut m = noisy_grid(6);
        let before = m.positions.clone();
        enhance_detail(&mut m, 0.0);
        assert_eq!(m.positions, before);
    }

    #[test]
    fn enhance_amplifies_deviation() {
        let n = 7;
        let mut m = noisy_grid(n);
        for p in &mut m.positions {
            p[2] = 0.0;
        }
        m.positions[3 * n + 3][2] = 1.0;
        let before = m.positions[3 * n + 3][2];
        enhance_detail(&mut m, 0.5);
        assert!(m.positions[3 * n + 3][2] > before);
    }
}

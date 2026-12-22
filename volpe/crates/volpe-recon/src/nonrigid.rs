//! Non-rigid point-cloud registration by embedded deformation.
//!
//! A coarse graph of deformation nodes is sampled from the source cloud; every
//! source point is warped by a distance-weighted blend of the translations of
//! its nearest nodes. The node translations are fitted to nearest-point
//! correspondences on the target with a smoothness regularizer that keeps
//! neighbouring nodes moving together, solved per axis by conjugate gradient on
//! the sparse normal equations. Hand-rolled on `volpe-geom`; no external deps.

use std::collections::HashMap;
use volpe_geom::cloud::PointCloud;
use volpe_geom::kdtree::KdTree;
use volpe_geom::linalg::{self, V3};

/// Tuning for the non-rigid registration.
#[derive(Debug, Clone, Copy)]
pub struct NonRigidParams {
    /// Spacing of the deformation nodes (voxel size used to sample the source).
    pub node_radius: f32,
    /// Number of nodes influencing each source point.
    pub influences: usize,
    /// Weight of the smoothness term penalizing differing node translations.
    pub smoothness: f64,
    /// Correspondence / solve outer iterations.
    pub iterations: usize,
    /// Conjugate-gradient sweeps per linear solve.
    pub cg_iterations: usize,
}

impl Default for NonRigidParams {
    fn default() -> Self {
        Self { node_radius: 1.0, influences: 4, smoothness: 1.0, iterations: 6, cg_iterations: 80 }
    }
}

/// One source point's blend: (node index, weight) pairs, weights summing to one.
type Influence = Vec<(usize, f64)>;

/// Warps `source` onto `target` with a smooth non-rigid deformation field and
/// returns the warped source points. Returns the source unchanged when either
/// cloud is empty or no deformation nodes can be sampled.
pub fn register(source: &PointCloud, target: &PointCloud, params: &NonRigidParams) -> Vec<V3> {
    let src: Vec<V3> = source.points.iter().map(|&p| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]).collect();
    if src.is_empty() || target.points.is_empty() {
        return src;
    }
    let nodes = sample_nodes(&source.points, params.node_radius.max(1e-6));
    if nodes.is_empty() {
        return src;
    }
    let m = nodes.len();
    let nodes_f32: Vec<[f32; 3]> = nodes.iter().map(|&n| [n[0] as f32, n[1] as f32, n[2] as f32]).collect();
    let node_tree = KdTree::new(&nodes_f32);
    let target_tree = KdTree::new(&target.points);

    let sigma2 = 2.0 * f64::from(params.node_radius) * f64::from(params.node_radius);
    let influences: Vec<Influence> = src
        .iter()
        .map(|&p| {
            let q = [p[0] as f32, p[1] as f32, p[2] as f32];
            let near = node_tree.k_nearest(q, params.influences.max(1));
            let mut inf: Influence = Vec::with_capacity(near.len());
            let mut total = 0.0;
            for k in near {
                let d2 = linalg::dot(linalg::sub(p, nodes[k]), linalg::sub(p, nodes[k]));
                let w = (-d2 / sigma2).exp();
                inf.push((k, w));
                total += w;
            }
            if total > 0.0 {
                for entry in &mut inf {
                    entry.1 /= total;
                }
            }
            inf
        })
        .collect();

    let edges = node_edges(&node_tree, &nodes_f32, params.node_radius * 2.0);
    let lam = params.smoothness.max(0.0);

    // A*x = W^T (W x) + lam * L x, with L the graph Laplacian of the node edges.
    let matvec = |x: &[f64]| -> Vec<f64> {
        let mut wx = vec![0.0f64; src.len()];
        for (i, inf) in influences.iter().enumerate() {
            let mut s = 0.0;
            for &(k, w) in inf {
                s += w * x[k];
            }
            wx[i] = s;
        }
        let mut out = vec![0.0f64; m];
        for (i, inf) in influences.iter().enumerate() {
            for &(k, w) in inf {
                out[k] += w * wx[i];
            }
        }
        for &(k, l) in &edges {
            let d = x[k] - x[l];
            out[k] += lam * d;
            out[l] -= lam * d;
        }
        out
    };

    let mut t = vec![[0.0f64; 3]; m];
    for _ in 0..params.iterations.max(1) {
        let warped = warp(&src, &influences, &t);
        let corr: Vec<V3> = warped
            .iter()
            .map(|&p| {
                let q = [p[0] as f32, p[1] as f32, p[2] as f32];
                match target_tree.nearest(q) {
                    Some(j) => {
                        let tp = target.points[j];
                        [f64::from(tp[0]), f64::from(tp[1]), f64::from(tp[2])]
                    }
                    None => p,
                }
            })
            .collect();
        for a in 0..3 {
            let mut b = vec![0.0f64; m];
            for (i, inf) in influences.iter().enumerate() {
                let r = corr[i][a] - src[i][a];
                for &(k, w) in inf {
                    b[k] += w * r;
                }
            }
            let x = conjugate_gradient(&matvec, &b, params.cg_iterations);
            for k in 0..m {
                t[k][a] = x[k];
            }
        }
    }
    warp(&src, &influences, &t)
}

/// Applies the current node translations to every source point.
fn warp(src: &[V3], influences: &[Influence], t: &[V3]) -> Vec<V3> {
    src.iter()
        .zip(influences)
        .map(|(&p, inf)| {
            let mut d = [0.0f64; 3];
            for &(k, w) in inf {
                for a in 0..3 {
                    d[a] += w * t[k][a];
                }
            }
            linalg::add(p, d)
        })
        .collect()
}

/// Samples deformation nodes as voxel-cell centroids of the source cloud.
fn sample_nodes(points: &[[f32; 3]], radius: f32) -> Vec<V3> {
    let mut cells: HashMap<(i64, i64, i64), (V3, usize)> = HashMap::new();
    for &p in points {
        let key = (
            (f64::from(p[0]) / f64::from(radius)).floor() as i64,
            (f64::from(p[1]) / f64::from(radius)).floor() as i64,
            (f64::from(p[2]) / f64::from(radius)).floor() as i64,
        );
        let entry = cells.entry(key).or_insert(([0.0; 3], 0));
        for a in 0..3 {
            entry.0[a] += f64::from(p[a]);
        }
        entry.1 += 1;
    }
    let mut keys: Vec<(i64, i64, i64)> = cells.keys().copied().collect();
    keys.sort_unstable();
    keys.iter()
        .map(|k| {
            let (sum, n) = cells[k];
            linalg::scale(sum, 1.0 / n as f64)
        })
        .collect()
}

/// Undirected node edges between nodes closer than `radius`.
fn node_edges(tree: &KdTree, nodes: &[[f32; 3]], radius: f32) -> Vec<(usize, usize)> {
    let mut edges = Vec::new();
    for (k, &q) in nodes.iter().enumerate() {
        for l in tree.radius(q, radius) {
            if l > k {
                edges.push((k, l));
            }
        }
    }
    edges
}

/// Conjugate gradient on a symmetric positive-definite operator given by
/// `matvec`, starting from zero.
fn conjugate_gradient<F: Fn(&[f64]) -> Vec<f64>>(matvec: F, b: &[f64], iters: usize) -> Vec<f64> {
    let n = b.len();
    let mut x = vec![0.0f64; n];
    let mut r = b.to_vec();
    let mut p = r.clone();
    let mut rs: f64 = r.iter().map(|v| v * v).sum();
    for _ in 0..iters {
        if rs < 1e-24 {
            break;
        }
        let ap = matvec(&p);
        let pap: f64 = p.iter().zip(&ap).map(|(a, b)| a * b).sum();
        if pap.abs() < 1e-24 {
            break;
        }
        let alpha = rs / pap;
        for i in 0..n {
            x[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
        }
        let rs_new: f64 = r.iter().map(|v| v * v).sum();
        let beta = rs_new / rs;
        for i in 0..n {
            p[i] = r[i] + beta * p[i];
        }
        rs = rs_new;
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid() -> PointCloud {
        let mut pts = Vec::new();
        for ix in 0..12 {
            for iy in 0..12 {
                let x = ix as f32;
                let y = iy as f32;
                let z = 0.3 * (x * 0.4).sin() * (y * 0.4).cos();
                pts.push([x, y, z]);
            }
        }
        PointCloud::new(pts)
    }

    fn rms(a: &[V3], b: &PointCloud) -> f64 {
        let tree = KdTree::new(&b.points);
        let mut s = 0.0;
        for &p in a {
            let q = [p[0] as f32, p[1] as f32, p[2] as f32];
            let j = tree.nearest(q).unwrap();
            let tp = b.points[j];
            let d = linalg::sub(p, [f64::from(tp[0]), f64::from(tp[1]), f64::from(tp[2])]);
            s += linalg::dot(d, d);
        }
        (s / a.len() as f64).sqrt()
    }

    #[test]
    fn identity_registration_stays_put() {
        let c = grid();
        let params = NonRigidParams { node_radius: 2.0, ..Default::default() };
        let warped = register(&c, &c, &params);
        assert!(rms(&warped, &c) < 0.05);
    }

    #[test]
    fn recovers_smooth_bend() {
        let source = grid();
        let mut tp = source.points.clone();
        for p in &mut tp {
            p[2] += 0.6 * (f64::from(p[0]) * 0.5).sin() as f32;
        }
        let target = PointCloud::new(tp);
        let before = rms(&source.points.iter().map(|&p| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]).collect::<Vec<_>>(), &target);
        let params = NonRigidParams { node_radius: 2.0, smoothness: 0.05, iterations: 12, ..Default::default() };
        let warped = register(&source, &target, &params);
        let after = rms(&warped, &target);
        assert!(after < before * 0.3, "before {before} after {after}");
        assert!(after < 0.15, "after {after}");
    }

    #[test]
    fn empty_clouds_return_source() {
        let c = grid();
        let empty = PointCloud::default();
        assert_eq!(register(&c, &empty, &NonRigidParams::default()).len(), c.len());
        assert!(register(&empty, &c, &NonRigidParams::default()).is_empty());
    }
}

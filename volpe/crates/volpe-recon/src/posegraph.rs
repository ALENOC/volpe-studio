//! Pose-graph optimization by Gauss-Newton on rigid poses with backtracking.
//!
//! Each edge constrains the relative transform between two nodes. Jacobians are
//! formed by central differences of the edge residual under a right SE(3)
//! perturbation; node 0 is gauge-fixed and each step is backtracked to guarantee
//! descent. Dense solve, suited to the tens-of-nodes graphs a turntable or
//! hand-held scan produces.

use crate::linsolve;
use volpe_geom::linalg;
use volpe_geom::pose::Pose;

/// A relative-transform measurement between node `i` and node `j`: the pose of
/// `j` expressed in `i`'s frame, with a scalar information weight.
#[derive(Debug, Clone, Copy)]
pub struct Edge {
    /// First node index.
    pub i: usize,
    /// Second node index.
    pub j: usize,
    /// Measured relative transform `T_i^{-1} * T_j`.
    pub measure: Pose,
    /// Information weight (larger trusts the edge more).
    pub weight: f64,
}

/// Six-vector residual of an edge: translation then rotation (Rodrigues) of the
/// error transform `measure^{-1} * (ti^{-1} * tj)`.
fn residual(ti: &Pose, tj: &Pose, measure: &Pose) -> [f64; 6] {
    let a = ti.inverse().compose(tj);
    let e = measure.inverse().compose(&a);
    let r = linalg::mat3_to_rodrigues(&e.rot);
    [e.trans[0], e.trans[1], e.trans[2], r[0], r[1], r[2]]
}

/// Right perturbation `pose * Exp(delta)` with `delta = [rotation; translation]`.
fn perturb(pose: &Pose, delta: &[f64; 6]) -> Pose {
    let inc = Pose::from_rodrigues_trans([delta[0], delta[1], delta[2]], [delta[3], delta[4], delta[5]]);
    pose.compose(&inc)
}

/// Sum of weighted squared edge residuals.
pub fn error(poses: &[Pose], edges: &[Edge]) -> f64 {
    let mut e = 0.0;
    for ed in edges {
        if ed.i >= poses.len() || ed.j >= poses.len() || ed.i == ed.j {
            continue;
        }
        let r = residual(&poses[ed.i], &poses[ed.j], &ed.measure);
        e += ed.weight * r.iter().map(|x| x * x).sum::<f64>();
    }
    e
}

/// Optimizes `poses` in place to satisfy `edges`, gauge-fixing one anchor per
/// connected component. Returns the final weighted error.
pub fn optimize(poses: &mut [Pose], edges: &[Edge], iterations: usize) -> f64 {
    optimize_weighted(poses, edges, iterations, None)
}

fn optimize_weighted(poses: &mut [Pose], edges: &[Edge], iterations: usize, huber_delta: Option<f64>) -> f64 {
    let n = poses.len();
    if n == 0 || edges.is_empty() {
        return error(poses, edges);
    }
    let anchors: Vec<usize> = connected_groups(n, edges)
        .into_iter()
        .filter_map(|g| g.first().copied())
        .collect();
    let dim = 6 * n;
    let eps = 1e-6;
    let eval_err = |ps: &[Pose]| -> f64 {
        match huber_delta {
            None => error(ps, edges),
            Some(delta) => {
                let mut total = 0.0;
                for ed in edges {
                    if ed.i >= ps.len() || ed.j >= ps.len() || ed.i == ed.j {
                        continue;
                    }
                    let r = residual(&ps[ed.i], &ps[ed.j], &ed.measure);
                    let d2: f64 = r.iter().map(|x| x * x).sum();
                    let d = d2.sqrt();
                    let loss = if d <= delta { d2 } else { delta * (2.0 * d - delta) };
                    total += ed.weight * loss;
                }
                total
            }
        }
    };
    let mut prev = eval_err(poses);
    for _ in 0..iterations {
        let mut h = vec![vec![0.0; dim]; dim];
        let mut b = vec![0.0; dim];
        for ed in edges {
            if ed.i >= n || ed.j >= n || ed.i == ed.j {
                continue;
            }
            let (oi, oj) = (6 * ed.i, 6 * ed.j);
            let r = residual(&poses[ed.i], &poses[ed.j], &ed.measure);
            let mut ji = [[0.0; 6]; 6];
            let mut jj = [[0.0; 6]; 6];
            for k in 0..6 {
                let mut d = [0.0; 6];
                d[k] = eps;
                let ri_p = residual(&perturb(&poses[ed.i], &d), &poses[ed.j], &ed.measure);
                let ri_m = residual(&perturb(&poses[ed.i], &neg(&d)), &poses[ed.j], &ed.measure);
                let rj_p = residual(&poses[ed.i], &perturb(&poses[ed.j], &d), &ed.measure);
                let rj_m = residual(&poses[ed.i], &perturb(&poses[ed.j], &neg(&d)), &ed.measure);
                for row in 0..6 {
                    ji[row][k] = (ri_p[row] - ri_m[row]) / (2.0 * eps);
                    jj[row][k] = (rj_p[row] - rj_m[row]) / (2.0 * eps);
                }
            }
            let rob = match huber_delta {
                Some(delta) => {
                    let norm_r = r.iter().map(|x| x * x).sum::<f64>().sqrt();
                    if norm_r <= delta { 1.0 } else { delta / norm_r }
                }
                None => 1.0,
            };
            let w = ed.weight * rob;
            accum(&mut h, oi, oi, &ji, &ji, w);
            accum(&mut h, oi, oj, &ji, &jj, w);
            accum(&mut h, oj, oi, &jj, &ji, w);
            accum(&mut h, oj, oj, &jj, &jj, w);
            for col in 0..6 {
                for row in 0..6 {
                    b[oi + col] += w * ji[row][col] * r[row];
                    b[oj + col] += w * jj[row][col] * r[row];
                }
            }
        }
        // Gauge: pin one root node per connected component
        for &anc in &anchors {
            for k in 0..6 {
                let idx = 6 * anc + k;
                for j in 0..dim {
                    h[idx][j] = 0.0;
                    h[j][idx] = 0.0;
                }
                h[idx][idx] = 1.0;
                b[idx] = 0.0;
            }
        }
        for i in 0..dim {
            if anchors.iter().any(|&a| (6 * a..6 * a + 6).contains(&i)) {
                continue;
            }
            h[i][i] += 1e-6 * (h[i][i].abs() + 1.0);
        }
        let neg_b: Vec<f64> = b.iter().map(|x| -x).collect();
        let Some(delta) = linsolve::solve(&h, &neg_b) else { break };
        let base = poses.to_vec();
        let mut alpha = 1.0;
        let mut cur = prev;
        let mut improved = false;
        for _ in 0..24 {
            let mut trial = base.clone();
            for node in 0..n {
                let o = 6 * node;
                let d = [
                    alpha * delta[o],
                    alpha * delta[o + 1],
                    alpha * delta[o + 2],
                    alpha * delta[o + 3],
                    alpha * delta[o + 4],
                    alpha * delta[o + 5],
                ];
                trial[node] = perturb(&base[node], &d);
            }
            let te = eval_err(&trial);
            if te < prev {
                poses.copy_from_slice(&trial);
                cur = te;
                improved = true;
                break;
            }
            alpha *= 0.5;
        }
        if !improved {
            break;
        }
        if (prev - cur).abs() < 1e-12 * (prev.abs() + 1.0) {
            prev = cur;
            break;
        }
        prev = cur;
    }
    if huber_delta.is_some() {
        error(poses, edges)
    } else {
        prev
    }
}

fn neg(d: &[f64; 6]) -> [f64; 6] {
    [-d[0], -d[1], -d[2], -d[3], -d[4], -d[5]]
}

/// Adds `w * ja^T * jb` to the Hessian block at `(oa, ob)`.
fn accum(h: &mut [Vec<f64>], oa: usize, ob: usize, ja: &[[f64; 6]; 6], jb: &[[f64; 6]; 6], w: f64) {
    for a in 0..6 {
        for bb in 0..6 {
            let mut s = 0.0;
            for row in 0..6 {
                s += ja[row][a] * jb[row][bb];
            }
            h[oa + a][ob + bb] += w * s;
        }
    }
}

/// Convenience: a relative measurement from two absolute poses.
pub fn relative(ti: &Pose, tj: &Pose) -> Pose {
    ti.inverse().compose(tj)
}

/// Prunes edges whose residual norm at the current poses exceeds `max_residual`
/// (a gross-outlier gate), then optimizes the survivors. Returns the final error.
pub fn optimize_pruned(poses: &mut [Pose], edges: &[Edge], iterations: usize, max_residual: f64) -> f64 {
    let warm_iters = iterations.clamp(1, 8);
    let huber = max_residual.max(1.0);
    optimize_weighted(poses, edges, warm_iters, Some(huber));
    let kept: Vec<Edge> = edges
        .iter()
        .filter(|e| {
            if e.i >= poses.len() || e.j >= poses.len() || e.i == e.j {
                return false;
            }
            let r = residual(&poses[e.i], &poses[e.j], &e.measure);
            r.iter().map(|x| x * x).sum::<f64>().sqrt() <= max_residual
        })
        .copied()
        .collect();
    optimize(poses, &kept, iterations)
}

/// Reweights edges by group membership before optimizing: an edge whose two
/// nodes share a group label gets `intra_weight`, otherwise `inter_weight`.
/// `groups` labels each node; nodes beyond its length are treated as one group.
pub fn optimize_groups(poses: &mut [Pose], edges: &[Edge], groups: &[usize], iterations: usize, intra_weight: f64, inter_weight: f64) -> f64 {
    let reweighted: Vec<Edge> = edges
        .iter()
        .map(|e| {
            let same = groups.get(e.i).copied().unwrap_or(usize::MAX) == groups.get(e.j).copied().unwrap_or(usize::MAX);
            let w = if same { intra_weight } else { inter_weight };
            Edge { weight: e.weight * w, ..*e }
        })
        .collect();
    optimize(poses, &reweighted, iterations)
}

/// Connected components of the graph induced by `edges` over `n` nodes
/// (union-find with path compression). Each component lists its node indices in
/// ascending order; isolated nodes form singleton components.
pub fn connected_groups(n: usize, edges: &[Edge]) -> Vec<Vec<usize>> {
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], i: usize) -> usize {
        let mut r = i;
        while p[r] != r {
            r = p[r];
        }
        let mut c = i;
        while p[c] != c {
            let nx = p[c];
            p[c] = r;
            c = nx;
        }
        r
    }
    for e in edges {
        if e.i >= n || e.j >= n {
            continue;
        }
        let a = find(&mut parent, e.i);
        let b = find(&mut parent, e.j);
        if a != b {
            parent[a] = b;
        }
    }
    let mut groups: Vec<Vec<usize>> = Vec::new();
    let mut root_group = vec![usize::MAX; n];
    for i in 0..n {
        let r = find(&mut parent, i);
        if root_group[r] == usize::MAX {
            root_group[r] = groups.len();
            groups.push(Vec::new());
        }
        groups[root_group[r]].push(i);
    }
    groups
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ring(n: usize) -> Vec<Pose> {
        (0..n)
            .map(|i| {
                let a = i as f64 * 0.4;
                Pose::from_rodrigues_trans([0.0, 0.0, a], [a.cos() * 100.0, a.sin() * 100.0, 200.0 + i as f64])
            })
            .collect()
    }

    #[test]
    fn exact_loop_converges_to_zero() {
        let truth = ring(6);
        let mut edges = Vec::new();
        for i in 0..6 {
            let j = (i + 1) % 6;
            edges.push(Edge { i, j, measure: relative(&truth[i], &truth[j]), weight: 1.0 });
        }
        // perturb every node except the gauge node 0
        let mut poses = truth.clone();
        for i in 1..6 {
            poses[i] = poses[i].compose(&Pose::from_rodrigues_trans([0.05, -0.04, 0.06], [3.0, -2.0, 4.0]));
        }
        let e0 = error(&poses, &edges);
        let e = optimize(&mut poses, &edges, 50);
        assert!(e < 1e-8, "final error {e} (start {e0})");
        for i in 0..6 {
            let p = [1.0, 2.0, 3.0];
            let got = poses[i].apply(p);
            let want = truth[i].apply(p);
            for k in 0..3 {
                assert!((got[k] - want[k]).abs() < 1e-3, "node {i} got {got:?} want {want:?}");
            }
        }
    }

    #[test]
    fn noisy_graph_reduces_error() {
        let truth = ring(8);
        let mut edges = Vec::new();
        for i in 0..8 {
            let j = (i + 1) % 8;
            let mut m = relative(&truth[i], &truth[j]);
            // small measurement noise on the odometry edges, exact loop closure
            if j != 0 {
                m = m.compose(&Pose::from_rodrigues_trans([0.002, 0.0, 0.0], [0.3, 0.0, 0.0]));
            }
            edges.push(Edge { i, j, measure: m, weight: 1.0 });
        }
        let mut poses = truth.clone();
        for i in 1..8 {
            poses[i] = poses[i].compose(&Pose::from_rodrigues_trans([0.03, 0.02, -0.05], [2.0, 1.0, -3.0]));
        }
        let e0 = error(&poses, &edges);
        let e = optimize(&mut poses, &edges, 60);
        assert!(e < e0 * 0.05, "error {e} not reduced from {e0}");
    }

    #[test]
    fn empty_is_safe() {
        let mut poses = vec![Pose::identity()];
        assert_eq!(optimize(&mut poses, &[], 10), 0.0);
        let mut empty: Vec<Pose> = Vec::new();
        assert_eq!(optimize(&mut empty, &[], 10), 0.0);
    }

    #[test]
    fn pruned_drops_outlier_edge() {
        let truth = ring(6);
        let mut edges = Vec::new();
        for i in 0..6 {
            let j = (i + 1) % 6;
            edges.push(Edge { i, j, measure: relative(&truth[i], &truth[j]), weight: 1.0 });
        }
        // a grossly wrong loop closure that pruning must discard
        edges.push(Edge { i: 0, j: 3, measure: Pose::from_rodrigues_trans([1.0, 0.5, -0.7], [50.0, -40.0, 30.0]), weight: 1.0 });
        let mut poses = truth.clone();
        for i in 1..6 {
            poses[i] = poses[i].compose(&Pose::from_rodrigues_trans([0.05, -0.04, 0.06], [3.0, -2.0, 4.0]));
        }
        let e = optimize_pruned(&mut poses, &edges, 50, 20.0);
        assert!(e < 1e-6, "pruned error {e}");
    }

    #[test]
    fn group_reweight_converges() {
        let truth = ring(6);
        let mut edges = Vec::new();
        for i in 0..6 {
            let j = (i + 1) % 6;
            edges.push(Edge { i, j, measure: relative(&truth[i], &truth[j]), weight: 1.0 });
        }
        let groups = vec![0, 0, 0, 1, 1, 1];
        let mut poses = truth.clone();
        for i in 1..6 {
            poses[i] = poses[i].compose(&Pose::from_rodrigues_trans([0.03, 0.02, -0.05], [2.0, 1.0, -3.0]));
        }
        let e = optimize_groups(&mut poses, &edges, &groups, 60, 2.0, 1.0);
        assert!(e < 1e-6, "group error {e}");
    }

    #[test]
    fn connected_components() {
        let e = |i, j| Edge { i, j, measure: Pose::identity(), weight: 1.0 };
        let edges = vec![e(0, 1), e(1, 2), e(3, 4)];
        let g = connected_groups(6, &edges);
        assert_eq!(g.len(), 3, "groups {g:?}");
        assert_eq!(g.iter().find(|v| v.contains(&0)).unwrap(), &vec![0, 1, 2]);
        assert_eq!(g.iter().find(|v| v.contains(&3)).unwrap(), &vec![3, 4]);
        assert_eq!(g.iter().find(|v| v.contains(&5)).unwrap(), &vec![5]);
        assert!(connected_groups(0, &[]).is_empty());
    }
}

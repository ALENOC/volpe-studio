//! Multi-group (multi-scan) batch registration and pose-graph optimization.
//!
//! Each scan group is a point cloud in its own local frame. Pairwise global
//! registration produces relative-transform edges; a pose graph over the groups
//! is then optimized so every group lands in one consistent world frame, gauge-
//! fixed on group 0. This is the batch counterpart of single-pair registration.

use crate::global::{self, GlobalParams};
use crate::posegraph::{self, Edge};
use volpe_geom::cloud::PointCloud;
use volpe_geom::linalg::V3;
use volpe_geom::pose::Pose;

/// Parameters of multi-group batch optimization.
#[derive(Debug, Clone, Copy)]
pub struct MultiGroupParams {
    /// Pairwise global registration parameters.
    pub global: GlobalParams,
    /// Gauss-Newton iterations for the pose graph.
    pub iterations: usize,
    /// Accept a pairwise edge only when its registration RMSE is below this.
    pub max_rmse: f64,
}

impl Default for MultiGroupParams {
    fn default() -> Self {
        MultiGroupParams { global: GlobalParams::default(), iterations: 60, max_rmse: f64::INFINITY }
    }
}

/// Outcome of multi-group optimization.
#[derive(Debug, Clone)]
pub struct MultiGroupResult {
    /// Optimized world pose of each group (group 0 gauge-fixed to identity).
    pub poses: Vec<Pose>,
    /// Accepted pairwise edges.
    pub edges: Vec<Edge>,
    /// Final weighted pose-graph error.
    pub error: f64,
}

fn to_v3(p: [f32; 3]) -> V3 {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

/// Registers every group pair, builds a pose graph and optimizes it. Group 0 is
/// the gauge. Each group is seeded from its registration onto group 0 so the
/// graph starts near a consistent solution. Returns identity poses when fewer
/// than two groups are given.
pub fn optimize(groups: &[PointCloud], params: &MultiGroupParams) -> MultiGroupResult {
    let n = groups.len();
    let mut poses = vec![Pose::identity(); n];
    let mut edges = Vec::new();
    if n < 2 {
        return MultiGroupResult { poses, edges, error: 0.0 };
    }
    let mut pair_scores: Vec<(f64, Edge)> = Vec::new();
    for i in 0..n {
        for j in (i + 1)..n {
            let Some(r) = global::register(&groups[i], &groups[j], &params.global) else { continue };
            if r.rmse > params.max_rmse {
                continue;
            }
            // r maps group i onto group j: measure = T_i^{-1} * T_j = r^{-1}.
            pair_scores.push((r.rmse, Edge { i, j, measure: r.pose.inverse(), weight: 1.0 }));
        }
    }
    edges = pair_scores.iter().map(|(_, e)| *e).collect();
    // Propagate initial poses over the lowest-RMSE spanning tree rooted at group 0
    let mut adj: Vec<Vec<(usize, f64, Pose)>> = vec![Vec::new(); n];
    for &(rmse, ref e) in &pair_scores {
        adj[e.i].push((e.j, rmse, e.measure));
        adj[e.j].push((e.i, rmse, e.measure.inverse()));
    }
    for nbrs in &mut adj {
        nbrs.sort_by(|a, b| a.1.total_cmp(&b.1));
    }
    let mut seeded = vec![false; n];
    seeded[0] = true;
    let mut queue = std::collections::VecDeque::new();
    queue.push_back(0usize);
    while let Some(u) = queue.pop_front() {
        for &(v, _, rel) in &adj[u] {
            if !seeded[v] {
                seeded[v] = true;
                poses[v] = poses[u].compose(&rel);
                queue.push_back(v);
            }
        }
    }
    let error = posegraph::optimize(&mut poses, &edges, params.iterations);
    MultiGroupResult { poses, edges, error }
}

/// Merges groups into one cloud by applying each optimized pose to its points
/// and normals. Colors are carried over only for groups that have them.
pub fn merge(groups: &[PointCloud], poses: &[Pose]) -> PointCloud {
    let mut out = PointCloud::default();
    for (g, p) in groups.iter().zip(poses) {
        for &q in &g.points {
            let w = p.apply(to_v3(q));
            out.points.push([w[0] as f32, w[1] as f32, w[2] as f32]);
        }
        for &n in &g.normals {
            let w = p.apply_vec(to_v3(n));
            out.normals.push([w[0] as f32, w[1] as f32, w[2] as f32]);
        }
        if g.has_colors() {
            out.colors.extend_from_slice(&g.colors);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use volpe_geom::normals;

    fn shape() -> PointCloud {
        let mut pts = Vec::new();
        for i in 0..12 {
            pts.push([i as f32, 0.0, 0.0]);
        }
        for j in 1..12 {
            pts.push([0.0, j as f32, 0.0]);
        }
        for i in 1..8 {
            for j in 1..8 {
                pts.push([i as f32, j as f32, 0.3 * ((i * j) % 5) as f32]);
            }
        }
        let mut c = PointCloud::new(pts);
        c.normals = normals::estimate_normals(&c, 10);
        normals::orient_normals(&mut c, 10);
        c
    }

    fn moved(c: &PointCloud, pose: &Pose) -> PointCloud {
        let mut out = PointCloud::default();
        out.points = c.points.iter().map(|&p| {
            let q = pose.apply(to_v3(p));
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        out.normals = c.normals.iter().map(|&n| {
            let q = pose.apply_vec(to_v3(n));
            [q[0] as f32, q[1] as f32, q[2] as f32]
        }).collect();
        out
    }

    fn params() -> MultiGroupParams {
        MultiGroupParams {
            global: GlobalParams { feature_radius: 2.0, match_thresh: 0.05, ..Default::default() },
            ..Default::default()
        }
    }

    #[test]
    fn recovers_consistent_group_poses() {
        let base = shape();
        let truth = [
            Pose::identity(),
            Pose::from_rodrigues_trans([0.0, 0.0, 0.15], [2.0, -1.0, 0.5]),
            Pose::from_rodrigues_trans([0.1, 0.0, -0.1], [-1.5, 1.0, 1.0]),
        ];
        let groups: Vec<PointCloud> = truth.iter().map(|t| moved(&base, t)).collect();
        let r = optimize(&groups, &params());
        assert_eq!(r.poses.len(), 3);
        assert!(r.edges.len() >= 2, "edges {}", r.edges.len());
        assert!(r.error < 1e-3, "error {}", r.error);
        // World frame is group 0: P_i = T_0 * T_i^{-1}.
        for i in 0..3 {
            let want = truth[0].compose(&truth[i].inverse());
            for probe in [[1.0, 2.0, 0.3], [5.0, 3.0, 0.6], [0.0, 7.0, 0.0]] {
                let a = r.poses[i].apply(probe);
                let b = want.apply(probe);
                for k in 0..3 {
                    assert!((a[k] - b[k]).abs() < 0.3, "group {i} probe {probe:?} got {a:?} want {b:?}");
                }
            }
        }
    }

    #[test]
    fn merge_lands_in_one_frame() {
        let base = shape();
        let truth = [
            Pose::identity(),
            Pose::from_rodrigues_trans([0.0, 0.0, 0.15], [2.0, -1.0, 0.5]),
        ];
        let groups: Vec<PointCloud> = truth.iter().map(|t| moved(&base, t)).collect();
        let r = optimize(&groups, &params());
        let merged = merge(&groups, &r.poses);
        assert_eq!(merged.points.len(), groups.iter().map(|g| g.points.len()).sum::<usize>());
        assert!(merged.has_normals());
        // Both groups collapse onto the base shape (group 0 frame).
        let centroid = merged.centroid().unwrap();
        let base_c = base.centroid().unwrap();
        for k in 0..3 {
            assert!((centroid[k] - base_c[k]).abs() < 0.3, "centroid {centroid:?} base {base_c:?}");
        }
    }

    #[test]
    fn single_and_empty_are_safe() {
        let base = shape();
        let r = optimize(&[base.clone()], &params());
        assert_eq!(r.poses.len(), 1);
        assert!(r.edges.is_empty());
        assert_eq!(r.error, 0.0);
        let empty = optimize(&[], &params());
        assert!(empty.poses.is_empty());
    }

    #[test]
    fn max_rmse_rejects_bad_edges() {
        let base = shape();
        let groups = vec![base.clone(), moved(&base, &Pose::from_rodrigues_trans([0.0, 0.0, 0.15], [2.0, -1.0, 0.5]))];
        let p = MultiGroupParams { max_rmse: 0.0, ..params() };
        let r = optimize(&groups, &p);
        assert!(r.edges.is_empty(), "no edge should pass a zero RMSE gate");
    }
}

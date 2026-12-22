//! Point correspondence finding: nearest-neighbour matching with distance and
//! normal-consistency rejection, plus an optional mutual (cross-check) filter.

use crate::kdtree::KdTree;

/// Rejection parameters for correspondence finding.
#[derive(Debug, Clone, Copy)]
pub struct MatchParams {
    /// Reject pairs farther apart than this (millimetres).
    pub max_dist: f32,
    /// Minimum dot product of the two unit normals; `-1` disables the check.
    pub min_normal_dot: f32,
    /// Keep a pair only when each point is the other's nearest neighbour.
    pub mutual: bool,
}

impl Default for MatchParams {
    fn default() -> Self {
        MatchParams { max_dist: 5.0, min_normal_dot: -1.0, mutual: false }
    }
}

fn dist(a: [f32; 3], b: [f32; 3]) -> f32 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Finds `(source_index, target_index)` correspondences by nearest neighbour.
///
/// A pair is kept when its distance is within `max_dist`, the normals (when both
/// lists are given) agree to `min_normal_dot`, and, with `mutual`, the target
/// point's nearest source point is the same source point. Normals are expected
/// to be unit length.
pub fn find_point_correspondences(
    source: &[[f32; 3]],
    target: &[[f32; 3]],
    source_normals: Option<&[[f32; 3]]>,
    target_normals: Option<&[[f32; 3]]>,
    p: &MatchParams,
) -> Vec<(usize, usize)> {
    if source.is_empty() || target.is_empty() {
        return Vec::new();
    }
    let tree = KdTree::new(target);
    let back = if p.mutual { Some(KdTree::new(source)) } else { None };
    let check_normals = match (source_normals, target_normals) {
        (Some(s), Some(t)) if s.len() == source.len() && t.len() == target.len() => Some((s, t)),
        _ => None,
    };
    let mut out = Vec::new();
    for (i, &s) in source.iter().enumerate() {
        let Some(j) = tree.nearest(s) else { continue };
        if dist(s, target[j]) > p.max_dist {
            continue;
        }
        if let Some((sn, tn)) = check_normals {
            if dot(sn[i], tn[j]) < p.min_normal_dot {
                continue;
            }
        }
        if let Some(back) = &back {
            if back.nearest(target[j]) != Some(i) {
                continue;
            }
        }
        out.push((i, j));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid(w: usize, h: usize) -> Vec<[f32; 3]> {
        let mut pts = Vec::new();
        for v in 0..h {
            for u in 0..w {
                pts.push([u as f32, v as f32, 0.0]);
            }
        }
        pts
    }

    #[test]
    fn identity_matches_all() {
        let pts = grid(5, 4);
        let pairs = find_point_correspondences(&pts, &pts, None, None, &MatchParams::default());
        assert_eq!(pairs.len(), pts.len());
        for (i, j) in pairs {
            assert_eq!(i, j);
        }
    }

    #[test]
    fn small_shift_matches_nearest() {
        let target = grid(5, 4);
        let source: Vec<[f32; 3]> = target.iter().map(|&q| [q[0] + 0.2, q[1] - 0.1, q[2]]).collect();
        let p = MatchParams { max_dist: 0.5, ..Default::default() };
        let pairs = find_point_correspondences(&source, &target, None, None, &p);
        assert_eq!(pairs.len(), target.len());
        for (i, j) in pairs {
            assert_eq!(i, j);
        }
    }

    #[test]
    fn distance_rejects_far_points() {
        let target = [[0.0, 0.0, 0.0]];
        let source = [[0.1, 0.0, 0.0], [100.0, 0.0, 0.0]];
        let p = MatchParams { max_dist: 1.0, ..Default::default() };
        let pairs = find_point_correspondences(&source, &target, None, None, &p);
        assert_eq!(pairs, vec![(0, 0)]);
    }

    #[test]
    fn normal_consistency_rejects_opposing() {
        let target = [[0.0, 0.0, 0.0]];
        let source = [[0.0, 0.0, 0.0]];
        let tn = [[0.0, 0.0, 1.0]];
        let sn_same = [[0.0, 0.0, 1.0]];
        let sn_opp = [[0.0, 0.0, -1.0]];
        let p = MatchParams { max_dist: 1.0, min_normal_dot: 0.5, mutual: false };
        assert_eq!(find_point_correspondences(&source, &target, Some(&sn_same), Some(&tn), &p), vec![(0, 0)]);
        assert!(find_point_correspondences(&source, &target, Some(&sn_opp), Some(&tn), &p).is_empty());
    }

    #[test]
    fn mutual_filter_drops_asymmetric() {
        // two source points map to the same target; only the closer one is mutual
        let target = [[0.0, 0.0, 0.0]];
        let source = [[0.1, 0.0, 0.0], [0.4, 0.0, 0.0]];
        let p = MatchParams { max_dist: 1.0, min_normal_dot: -1.0, mutual: true };
        let pairs = find_point_correspondences(&source, &target, None, None, &p);
        assert_eq!(pairs, vec![(0, 0)]);
    }

    #[test]
    fn empty_inputs_yield_nothing() {
        let pts = grid(2, 2);
        let empty: Vec<[f32; 3]> = Vec::new();
        assert!(find_point_correspondences(&empty, &pts, None, None, &MatchParams::default()).is_empty());
        assert!(find_point_correspondences(&pts, &empty, None, None, &MatchParams::default()).is_empty());
    }
}

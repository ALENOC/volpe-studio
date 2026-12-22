//! Normal estimation from local neighborhoods and consistent orientation.

use crate::cloud::PointCloud;
use crate::kdtree::KdTree;
use crate::linalg;

/// Estimates a unit normal per point by PCA of its `k` nearest neighbors
/// (the eigenvector of the smallest eigenvalue of the local covariance).
/// Points with fewer than 3 neighbors get a zero normal.
pub fn estimate_normals(cloud: &PointCloud, k: usize) -> Vec<[f32; 3]> {
    let n = cloud.points.len();
    let mut out = vec![[0.0f32; 3]; n];
    if n == 0 {
        return out;
    }
    let tree = KdTree::new(&cloud.points);
    let k = k.max(3).min(n);
    for i in 0..n {
        let nbrs = tree.k_nearest(cloud.points[i], k);
        if nbrs.len() < 3 {
            continue;
        }
        let mut c = [0.0f64; 3];
        for &j in &nbrs {
            for a in 0..3 {
                c[a] += f64::from(cloud.points[j][a]);
            }
        }
        let m = nbrs.len() as f64;
        for a in 0..3 {
            c[a] /= m;
        }
        let mut cov = [[0.0f64; 3]; 3];
        for &j in &nbrs {
            let d = [
                f64::from(cloud.points[j][0]) - c[0],
                f64::from(cloud.points[j][1]) - c[1],
                f64::from(cloud.points[j][2]) - c[2],
            ];
            for a in 0..3 {
                for b in 0..3 {
                    cov[a][b] += d[a] * d[b];
                }
            }
        }
        let (_, vecs) = linalg::sym3_eigen(&cov);
        // smallest eigenvalue is column 0
        let nv = [vecs[0][0], vecs[1][0], vecs[2][0]];
        let nv = linalg::normalize(nv);
        out[i] = [nv[0] as f32, nv[1] as f32, nv[2] as f32];
    }
    out
}

/// Orients normals consistently across the cloud by propagating a sign along a
/// minimum spanning tree of the symmetric k-nearest-neighbor graph (Hoppe's method).
/// Each connected component is seeded from its point with the largest z. Modifies
/// `normals` in place.
pub fn orient_normals(cloud: &mut PointCloud, k: usize) {
    let n = cloud.points.len();
    if n == 0 || !cloud.has_normals() {
        return;
    }
    let tree = KdTree::new(&cloud.points);
    let k = k.max(2).min(n);
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    for i in 0..n {
        for j in tree.k_nearest(cloud.points[i], k) {
            if j != i {
                adj[i].push(j);
                adj[j].push(i);
            }
        }
    }
    for nbrs in &mut adj {
        nbrs.sort_unstable();
        nbrs.dedup();
    }

    let dot = |a: [f32; 3], b: [f32; 3]| -> f32 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] };

    #[derive(Clone, Copy)]
    struct Edge {
        cost: f32,
        node: usize,
        parent: usize,
    }
    impl PartialEq for Edge {
        fn eq(&self, other: &Self) -> bool {
            self.cost == other.cost && self.node == other.node
        }
    }
    impl Eq for Edge {}
    impl Ord for Edge {
        fn cmp(&self, other: &Self) -> std::cmp::Ordering {
            other.cost.total_cmp(&self.cost).then_with(|| other.node.cmp(&self.node))
        }
    }
    impl PartialOrd for Edge {
        fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
            Some(self.cmp(other))
        }
    }

    let mut in_tree = vec![false; n];
    let mut heap = std::collections::BinaryHeap::new();
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| cloud.points[b][2].total_cmp(&cloud.points[a][2]));

    for seed in order {
        if in_tree[seed] {
            continue;
        }
        if cloud.normals[seed][2] < 0.0 {
            for a in 0..3 {
                cloud.normals[seed][a] = -cloud.normals[seed][a];
            }
        }
        heap.push(Edge { cost: 0.0, node: seed, parent: usize::MAX });
        while let Some(e) = heap.pop() {
            if in_tree[e.node] {
                continue;
            }
            in_tree[e.node] = true;
            if e.parent != usize::MAX && dot(cloud.normals[e.node], cloud.normals[e.parent]) < 0.0 {
                for a in 0..3 {
                    cloud.normals[e.node][a] = -cloud.normals[e.node][a];
                }
            }
            for &v in &adj[e.node] {
                if !in_tree[v] {
                    let cost = (1.0 - dot(cloud.normals[e.node], cloud.normals[v]).abs()).max(0.0);
                    heap.push(Edge { cost, node: v, parent: e.node });
                }
            }
        }
    }
}

/// Negates every normal.
pub fn flip_normals(normals: &mut [[f32; 3]]) {
    for nrm in normals.iter_mut() {
        for a in 0..3 {
            nrm[a] = -nrm[a];
        }
    }
}

/// Flips each normal so it points towards `viewpoint`.
pub fn orient_towards_viewpoint(cloud: &mut PointCloud, viewpoint: [f32; 3]) {
    if !cloud.has_normals() {
        return;
    }
    for i in 0..cloud.points.len() {
        let d = [
            viewpoint[0] - cloud.points[i][0],
            viewpoint[1] - cloud.points[i][1],
            viewpoint[2] - cloud.points[i][2],
        ];
        let nrm = cloud.normals[i];
        if nrm[0] * d[0] + nrm[1] * d[1] + nrm[2] * d[2] < 0.0 {
            for a in 0..3 {
                cloud.normals[i][a] = -cloud.normals[i][a];
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plane_normals_are_vertical() {
        let mut pts = Vec::new();
        for x in 0..10 {
            for y in 0..10 {
                pts.push([x as f32, y as f32, 0.0]);
            }
        }
        let cloud = PointCloud::new(pts);
        let nrm = estimate_normals(&cloud, 8);
        for n in &nrm {
            // normal of the z=0 plane is +/- z
            assert!(n[2].abs() > 0.99, "normal {n:?}");
            assert!(n[0].abs() < 0.05 && n[1].abs() < 0.05);
        }
    }

    #[test]
    fn orientation_is_consistent_on_plane() {
        let mut pts = Vec::new();
        for x in 0..8 {
            for y in 0..8 {
                pts.push([x as f32, y as f32, 0.0]);
            }
        }
        let mut cloud = PointCloud::new(pts);
        cloud.normals = estimate_normals(&cloud, 6);
        orient_normals(&mut cloud, 6);
        // after orientation every normal points the same way (up, seed highest z ties -> +z)
        let sign = cloud.normals[0][2].signum();
        for n in &cloud.normals {
            assert!(n[2].signum() == sign || n[2].abs() < 1e-6);
        }
    }

    #[test]
    fn sphere_normals_point_outward() {
        let mut pts = Vec::new();
        let steps = 24;
        for i in 0..steps {
            for j in 0..steps {
                let theta = std::f64::consts::PI * i as f64 / (steps - 1) as f64;
                let phi = 2.0 * std::f64::consts::PI * j as f64 / steps as f64;
                pts.push([
                    (theta.sin() * phi.cos()) as f32,
                    (theta.sin() * phi.sin()) as f32,
                    theta.cos() as f32,
                ]);
            }
        }
        let mut cloud = PointCloud::new(pts);
        cloud.normals = estimate_normals(&cloud, 12);
        orient_towards_viewpoint(&mut cloud, [0.0, 0.0, 0.0]);
        // towards center means inward: dot(n, p) < 0
        let mut inward = 0;
        for i in 0..cloud.len() {
            let p = cloud.points[i];
            let nrm = cloud.normals[i];
            if nrm[0] * p[0] + nrm[1] * p[1] + nrm[2] * p[2] < 0.0 {
                inward += 1;
            }
        }
        assert!(inward as f32 / cloud.len() as f32 > 0.95);
        flip_normals(&mut cloud.normals);
        let mut outward = 0;
        for i in 0..cloud.len() {
            let p = cloud.points[i];
            let nrm = cloud.normals[i];
            if nrm[0] * p[0] + nrm[1] * p[1] + nrm[2] * p[2] > 0.0 {
                outward += 1;
            }
        }
        assert!(outward as f32 / cloud.len() as f32 > 0.95);
    }
}

//! Balanced 3D kd-tree over a borrowed point slice, with nearest, k-nearest and
//! radius queries. Distances are computed in f64.

/// One tree node: a point index, the splitting axis and child node indices
/// (`-1` when absent).
#[derive(Debug, Clone, Copy)]
struct Node {
    idx: usize,
    axis: u8,
    left: i32,
    right: i32,
}

/// kd-tree built over `pts`. The points are borrowed, not copied.
pub struct KdTree<'a> {
    pts: &'a [[f32; 3]],
    nodes: Vec<Node>,
    root: i32,
}

fn dist2(a: [f32; 3], b: [f32; 3]) -> f64 {
    let dx = f64::from(a[0]) - f64::from(b[0]);
    let dy = f64::from(a[1]) - f64::from(b[1]);
    let dz = f64::from(a[2]) - f64::from(b[2]);
    dx * dx + dy * dy + dz * dz
}

/// In-place quickselect: reorders `idx[lo..=hi]` so the element at `k` is the
/// k-th smallest along `axis`.
fn select(pts: &[[f32; 3]], idx: &mut [usize], lo: usize, hi: usize, k: usize, axis: usize) {
    let mut lo = lo;
    let mut hi = hi;
    while lo < hi {
        let pivot = pts[idx[(lo + hi) / 2]][axis];
        let (mut i, mut j) = (lo, hi);
        while i <= j {
            while pts[idx[i]][axis] < pivot {
                i += 1;
            }
            while pts[idx[j]][axis] > pivot {
                j -= 1;
            }
            if i <= j {
                idx.swap(i, j);
                i += 1;
                if j == 0 {
                    break;
                }
                j -= 1;
            }
        }
        if k <= j {
            hi = j;
        } else if k >= i {
            lo = i;
        } else {
            break;
        }
    }
}

impl<'a> KdTree<'a> {
    /// Builds a balanced tree over `pts`. An empty slice yields an empty tree.
    pub fn new(pts: &'a [[f32; 3]]) -> Self {
        let mut tree = KdTree { pts, nodes: Vec::with_capacity(pts.len()), root: -1 };
        if pts.is_empty() {
            return tree;
        }
        let mut idx: Vec<usize> = (0..pts.len()).collect();
        tree.root = tree.build(&mut idx, 0, pts.len() - 1);
        tree
    }

    fn build(&mut self, idx: &mut [usize], lo: usize, hi: usize) -> i32 {
        if lo > hi {
            return -1;
        }
        // axis of largest spread
        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        for &i in &idx[lo..=hi] {
            for a in 0..3 {
                min[a] = min[a].min(self.pts[i][a]);
                max[a] = max[a].max(self.pts[i][a]);
            }
        }
        let mut axis = 0;
        let mut spread = max[0] - min[0];
        for a in 1..3 {
            let s = max[a] - min[a];
            if s > spread {
                spread = s;
                axis = a;
            }
        }
        let mid = (lo + hi) / 2;
        select(self.pts, idx, lo, hi, mid, axis);
        let node = self.nodes.len() as i32;
        self.nodes.push(Node { idx: idx[mid], axis: axis as u8, left: -1, right: -1 });
        let left = if mid > lo { self.build(idx, lo, mid - 1) } else { -1 };
        let right = if mid < hi { self.build(idx, mid + 1, hi) } else { -1 };
        self.nodes[node as usize].left = left;
        self.nodes[node as usize].right = right;
        node
    }

    /// Index of the nearest point to `q`, or `None` for an empty tree or non-finite query.
    pub fn nearest(&self, q: [f32; 3]) -> Option<usize> {
        if self.root < 0 || !q.iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut best = usize::MAX;
        let mut best_d = f64::INFINITY;
        self.search(self.root, q, &mut best, &mut best_d);
        (best != usize::MAX).then_some(best)
    }

    /// Nearest point to `q` no farther than `reach`. Much quicker than
    /// [`Self::nearest`] for points far from everything.
    pub fn nearest_within(&self, q: [f32; 3], reach: f64) -> Option<usize> {
        if self.root < 0 || !(reach > 0.0) || !q.iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut best = usize::MAX;
        let mut best_d = reach * reach;
        self.search(self.root, q, &mut best, &mut best_d);
        (best != usize::MAX).then_some(best)
    }

    fn search(&self, node: i32, q: [f32; 3], best: &mut usize, best_d: &mut f64) {
        if node < 0 {
            return;
        }
        let n = self.nodes[node as usize];
        let d = dist2(self.pts[n.idx], q);
        if d < *best_d {
            *best_d = d;
            *best = n.idx;
        }
        let axis = n.axis as usize;
        let diff = f64::from(q[axis]) - f64::from(self.pts[n.idx][axis]);
        let (near, far) = if diff < 0.0 { (n.left, n.right) } else { (n.right, n.left) };
        self.search(near, q, best, best_d);
        if diff * diff < *best_d {
            self.search(far, q, best, best_d);
        }
    }

    /// Indices of the `k` nearest points to `q`, ordered nearest first.
    pub fn k_nearest(&self, q: [f32; 3], k: usize) -> Vec<usize> {
        let mut heap: Vec<(f64, usize)> = Vec::new();
        if self.root >= 0 && k > 0 {
            self.knn(self.root, q, k, &mut heap);
        }
        heap.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        heap.into_iter().map(|(_, i)| i).collect()
    }

    fn knn(&self, node: i32, q: [f32; 3], k: usize, heap: &mut Vec<(f64, usize)>) {
        if node < 0 {
            return;
        }
        let n = self.nodes[node as usize];
        let d = dist2(self.pts[n.idx], q);
        if heap.len() < k {
            heap.push((d, n.idx));
            // keep a max-heap by distance: bubble the largest to index 0
            let mut i = heap.len() - 1;
            while i > 0 {
                let parent = (i - 1) / 2;
                if heap[i].0 > heap[parent].0 {
                    heap.swap(i, parent);
                    i = parent;
                } else {
                    break;
                }
            }
        } else if d < heap[0].0 {
            heap[0] = (d, n.idx);
            let mut i = 0;
            loop {
                let (l, r) = (2 * i + 1, 2 * i + 2);
                let mut largest = i;
                if l < heap.len() && heap[l].0 > heap[largest].0 {
                    largest = l;
                }
                if r < heap.len() && heap[r].0 > heap[largest].0 {
                    largest = r;
                }
                if largest == i {
                    break;
                }
                heap.swap(i, largest);
                i = largest;
            }
        }
        let axis = n.axis as usize;
        let diff = f64::from(q[axis]) - f64::from(self.pts[n.idx][axis]);
        let (near, far) = if diff < 0.0 { (n.left, n.right) } else { (n.right, n.left) };
        self.knn(near, q, k, heap);
        let worst = if heap.len() < k { f64::INFINITY } else { heap[0].0 };
        if diff * diff < worst {
            self.knn(far, q, k, heap);
        }
    }

    /// Indices of all points within `radius` of `q` (inclusive).
    pub fn radius(&self, q: [f32; 3], radius: f32) -> Vec<usize> {
        let mut out = Vec::new();
        if self.root >= 0 && radius >= 0.0 && radius.is_finite() && q.iter().all(|v| v.is_finite()) {
            let r2 = f64::from(radius) * f64::from(radius);
            self.range(self.root, q, r2, &mut out);
        }
        out
    }

    fn range(&self, node: i32, q: [f32; 3], r2: f64, out: &mut Vec<usize>) {
        if node < 0 {
            return;
        }
        let n = self.nodes[node as usize];
        if dist2(self.pts[n.idx], q) <= r2 {
            out.push(n.idx);
        }
        let axis = n.axis as usize;
        let diff = f64::from(q[axis]) - f64::from(self.pts[n.idx][axis]);
        let (near, far) = if diff < 0.0 { (n.left, n.right) } else { (n.right, n.left) };
        self.range(near, q, r2, out);
        if diff * diff <= r2 {
            self.range(far, q, r2, out);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lcg(state: &mut u64) -> f32 {
        *state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((*state >> 33) as f32 / (1u64 << 31) as f32) * 200.0 - 100.0
    }

    fn brute_nearest(pts: &[[f32; 3]], q: [f32; 3]) -> usize {
        let mut best = 0;
        let mut bd = f64::INFINITY;
        for (i, &p) in pts.iter().enumerate() {
            let d = dist2(p, q);
            if d < bd {
                bd = d;
                best = i;
            }
        }
        best
    }

    #[test]
    fn nearest_matches_brute() {
        let mut s = 12345u64;
        let pts: Vec<[f32; 3]> = (0..500).map(|_| [lcg(&mut s), lcg(&mut s), lcg(&mut s)]).collect();
        let tree = KdTree::new(&pts);
        for _ in 0..200 {
            let q = [lcg(&mut s), lcg(&mut s), lcg(&mut s)];
            let got = tree.nearest(q).unwrap();
            let want = brute_nearest(&pts, q);
            assert!(dist2(pts[got], q) <= dist2(pts[want], q) + 1e-9);
        }
    }

    #[test]
    fn k_nearest_matches_brute() {
        let mut s = 999u64;
        let pts: Vec<[f32; 3]> = (0..300).map(|_| [lcg(&mut s), lcg(&mut s), lcg(&mut s)]).collect();
        let tree = KdTree::new(&pts);
        let q = [lcg(&mut s), lcg(&mut s), lcg(&mut s)];
        let k = 10;
        let got = tree.k_nearest(q, k);
        let mut all: Vec<usize> = (0..pts.len()).collect();
        all.sort_by(|&a, &b| dist2(pts[a], q).partial_cmp(&dist2(pts[b], q)).unwrap());
        let want: Vec<usize> = all[..k].to_vec();
        assert_eq!(got.len(), k);
        for i in 0..k {
            assert!(dist2(pts[got[i]], q) <= dist2(pts[want[i]], q) + 1e-9);
        }
        // ordered nearest first
        for i in 1..got.len() {
            assert!(dist2(pts[got[i - 1]], q) <= dist2(pts[got[i]], q) + 1e-9);
        }
    }

    #[test]
    fn radius_matches_brute() {
        let mut s = 7u64;
        let pts: Vec<[f32; 3]> = (0..400).map(|_| [lcg(&mut s), lcg(&mut s), lcg(&mut s)]).collect();
        let tree = KdTree::new(&pts);
        let q = [0.0, 0.0, 0.0];
        let r = 30.0f32;
        let mut got = tree.radius(q, r);
        got.sort_unstable();
        let mut want: Vec<usize> = (0..pts.len()).filter(|&i| dist2(pts[i], q) <= f64::from(r) * f64::from(r)).collect();
        want.sort_unstable();
        assert_eq!(got, want);
    }

    #[test]
    fn empty_and_small() {
        let empty: Vec<[f32; 3]> = Vec::new();
        let t = KdTree::new(&empty);
        assert!(t.nearest([0.0; 3]).is_none());
        assert!(t.k_nearest([0.0; 3], 5).is_empty());
        let one = [[1.0, 2.0, 3.0]];
        let t = KdTree::new(&one);
        assert_eq!(t.nearest([0.0; 3]), Some(0));
        assert_eq!(t.k_nearest([0.0; 3], 5), vec![0]);
    }
}

//! Binary graph-cut segmentation by s-t max-flow / min-cut.
//!
//! A flow network is built with one node per element plus a source and a sink.
//! Unary data terms become terminal links; pairwise smoothness terms become
//! undirected neighbor links. The minimum cut (Dinic max-flow) gives the labeling
//! that minimizes unary cost plus the penalty for differing neighbor labels.
//! Hand-rolled; no dependencies.

const EPS: f64 = 1e-12;

struct Edge {
    to: usize,
    cap: f64,
    rev: usize,
}

/// A residual flow network with Dinic max-flow.
pub struct FlowGraph {
    adj: Vec<Vec<Edge>>,
}

impl FlowGraph {
    /// A network with `n` nodes and no edges.
    pub fn new(n: usize) -> Self {
        FlowGraph { adj: (0..n).map(|_| Vec::new()).collect() }
    }

    /// Adds a directed edge `u -> v` with the given capacity (reverse capacity 0).
    pub fn add_edge(&mut self, u: usize, v: usize, cap: f64) {
        let ri = self.adj[v].len();
        let fi = self.adj[u].len();
        self.adj[u].push(Edge { to: v, cap, rev: ri });
        self.adj[v].push(Edge { to: u, cap: 0.0, rev: fi });
    }

    /// Adds an undirected edge (both directions carry `cap`).
    pub fn add_undirected(&mut self, u: usize, v: usize, cap: f64) {
        let ri = self.adj[v].len();
        let fi = self.adj[u].len();
        self.adj[u].push(Edge { to: v, cap, rev: ri });
        self.adj[v].push(Edge { to: u, cap, rev: fi });
    }

    fn bfs(&self, s: usize, t: usize, level: &mut [i64]) -> bool {
        for l in level.iter_mut() {
            *l = -1;
        }
        level[s] = 0;
        let mut queue = std::collections::VecDeque::new();
        queue.push_back(s);
        while let Some(v) = queue.pop_front() {
            for e in &self.adj[v] {
                if e.cap > EPS && level[e.to] < 0 {
                    level[e.to] = level[v] + 1;
                    queue.push_back(e.to);
                }
            }
        }
        level[t] >= 0
    }

    fn dfs(&mut self, s: usize, t: usize, _pushed: f64, level: &[i64], it: &mut [usize]) -> f64 {
        let mut stack: Vec<(usize, f64)> = vec![(s, f64::INFINITY)];
        let mut via: Vec<(usize, usize)> = vec![(0, 0); self.adj.len()];
        while let Some(&(v, cap_in)) = stack.last() {
            if v == t {
                let d = cap_in;
                let mut cur = t;
                while cur != s {
                    let (u, ei) = via[cur];
                    let rev = self.adj[u][ei].rev;
                    self.adj[u][ei].cap -= d;
                    self.adj[cur][rev].cap += d;
                    cur = u;
                }
                return d;
            }
            let i = it[v];
            if i < self.adj[v].len() {
                let (to, cap) = (self.adj[v][i].to, self.adj[v][i].cap);
                if cap > EPS && level[to] == level[v] + 1 {
                    via[to] = (v, i);
                    stack.push((to, cap_in.min(cap)));
                } else {
                    it[v] += 1;
                }
            } else {
                stack.pop();
                if let Some(&(u, _)) = stack.last() {
                    it[u] += 1;
                }
            }
        }
        0.0
    }

    /// Computes the maximum flow from `s` to `t`, saturating the residual network.
    pub fn max_flow(&mut self, s: usize, t: usize) -> f64 {
        let n = self.adj.len();
        let mut level = vec![0i64; n];
        let mut flow = 0.0;
        while self.bfs(s, t, &mut level) {
            let mut it = vec![0usize; n];
            loop {
                let f = self.dfs(s, t, f64::INFINITY, &level, &mut it);
                if f <= EPS {
                    break;
                }
                flow += f;
            }
        }
        flow
    }

    /// After `max_flow`, the source side of the minimum cut: nodes still reachable
    /// from `s` through residual capacity.
    pub fn min_cut_side(&self, s: usize) -> Vec<bool> {
        let mut side = vec![false; self.adj.len()];
        side[s] = true;
        let mut queue = std::collections::VecDeque::new();
        queue.push_back(s);
        while let Some(v) = queue.pop_front() {
            for e in &self.adj[v] {
                if e.cap > EPS && !side[e.to] {
                    side[e.to] = true;
                    queue.push_back(e.to);
                }
            }
        }
        side
    }
}

/// Binary labeling minimizing unary data cost plus pairwise smoothness.
/// `edges` lists undirected neighbor pairs with a penalty weight charged when the
/// two labels differ. `foreground_cost[i]` / `background_cost[i]` are the unary
/// costs of each label. Returns `true` for foreground, `false` for background.
pub fn binary_segmentation(
    edges: &[(usize, usize, f32)],
    foreground_cost: &[f32],
    background_cost: &[f32],
) -> Vec<bool> {
    let n = foreground_cost.len();
    if n == 0 || background_cost.len() != n {
        return Vec::new();
    }
    let s = n;
    let t = n + 1;
    let mut g = FlowGraph::new(n + 2);
    for i in 0..n {
        // i on the sink side pays foreground_cost; i on the source side pays background_cost
        g.add_edge(s, i, f64::from(foreground_cost[i]));
        g.add_edge(i, t, f64::from(background_cost[i]));
    }
    for &(a, b, w) in edges {
        if a < n && b < n && a != b {
            g.add_undirected(a, b, f64::from(w));
        }
    }
    g.max_flow(s, t);
    let side = g.min_cut_side(s);
    (0..n).map(|i| !side[i]).collect()
}

/// Graph-cut segmentation of a mesh: vertices are nodes, mesh edges carry a
/// uniform `smoothness` penalty. Returns a foreground flag per vertex.
pub fn segment_mesh(
    mesh: &volpe_io::Mesh,
    foreground_cost: &[f32],
    background_cost: &[f32],
    smoothness: f32,
) -> Vec<bool> {
    let adj = crate::adjacency(mesh);
    let mut edges = Vec::new();
    for (a, list) in adj.iter().enumerate() {
        for &b in list {
            if a < b {
                edges.push((a, b, smoothness));
            }
        }
    }
    binary_segmentation(&edges, foreground_cost, background_cost)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn max_flow_value_and_cut() {
        // s=0, a=1, b=2, t=3
        let mut g = FlowGraph::new(4);
        g.add_edge(0, 1, 10.0);
        g.add_edge(1, 3, 5.0);
        g.add_edge(0, 2, 10.0);
        g.add_edge(2, 3, 10.0);
        let f = g.max_flow(0, 3);
        assert!((f - 15.0).abs() < 1e-9, "flow {f}");
        let side = g.min_cut_side(0);
        assert!(side[0]);
        assert!(!side[3]);
    }

    #[test]
    fn unary_only_labels() {
        let fg = [0.0, 10.0];
        let bg = [10.0, 0.0];
        let lab = binary_segmentation(&[], &fg, &bg);
        assert_eq!(lab, vec![true, false]);
    }

    #[test]
    fn smoothness_keeps_clusters() {
        // two strong clusters joined by a weak link
        let fg = [0.0, 0.0, 100.0, 100.0];
        let bg = [100.0, 100.0, 0.0, 0.0];
        let edges = [(0, 1, 10.0), (1, 2, 0.1), (2, 3, 10.0)];
        let lab = binary_segmentation(&edges, &fg, &bg);
        assert_eq!(lab, vec![true, true, false, false]);
    }

    #[test]
    fn smoothness_overrides_weak_unary() {
        // middle nodes have no unary preference; strong links pull them together
        let fg = [0.0, 5.0, 5.0, 100.0];
        let bg = [100.0, 5.0, 5.0, 0.0];
        let edges = [(0, 1, 50.0), (1, 2, 50.0), (2, 3, 50.0)];
        let lab = binary_segmentation(&edges, &fg, &bg);
        assert!(lab[0], "node0 foreground");
        assert!(!lab[3], "node3 background");
        assert_eq!(lab[1], lab[2], "strong link keeps middle equal");
    }

    #[test]
    fn empty_and_mismatched() {
        assert!(binary_segmentation(&[], &[], &[]).is_empty());
        assert!(binary_segmentation(&[], &[1.0], &[1.0, 2.0]).is_empty());
    }

    #[test]
    fn mesh_segmentation_respects_unary() {
        let mesh = volpe_io::Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        };
        let fg = [0.0, 0.0, 100.0, 100.0];
        let bg = [100.0, 100.0, 0.0, 0.0];
        let lab = segment_mesh(&mesh, &fg, &bg, 0.01);
        assert_eq!(lab, vec![true, true, false, false]);
    }
}

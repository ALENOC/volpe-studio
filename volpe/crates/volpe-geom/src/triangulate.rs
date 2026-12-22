//! Planar triangulation: Delaunay, constrained Delaunay and centroidal Voronoi
//! tessellation.
//!
//! Delaunay triangulation uses incremental Bowyer-Watson insertion with a
//! super-triangle. Constrained edges are recovered by retriangulating the cavity
//! of triangles they cross, then non-constrained edges are flipped back to the
//! Delaunay state. CVT runs Lloyd iteration, clipping each Voronoi cell to a
//! convex domain by bisector half-planes and moving sites to cell centroids.
//! Hand-rolled; no external dependencies.

/// A planar point.
pub type P2 = [f64; 2];

/// Twice the signed area of triangle `abc` (positive when counter-clockwise).
fn orient(a: P2, b: P2, c: P2) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn span_scale(points: &[P2]) -> f64 {
    let (mut minx, mut miny, mut maxx, mut maxy) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for p in points {
        minx = minx.min(p[0]);
        miny = miny.min(p[1]);
        maxx = maxx.max(p[0]);
        maxy = maxy.max(p[1]);
    }
    (maxx - minx).max(maxy - miny).max(1e-9)
}

/// Whether `d` lies strictly inside the circumcircle of counter-clockwise `abc`.
fn in_circle(a: P2, b: P2, c: P2, d: P2, eps: f64) -> bool {
    let adx = a[0] - d[0];
    let ady = a[1] - d[1];
    let bdx = b[0] - d[0];
    let bdy = b[1] - d[1];
    let cdx = c[0] - d[0];
    let cdy = c[1] - d[1];
    let al = adx * adx + ady * ady;
    let bl = bdx * bdx + bdy * bdy;
    let cl = cdx * cdx + cdy * cdy;
    let det = adx * (bdy * cl - bl * cdy) - ady * (bdx * cl - bl * cdx) + al * (bdx * cdy - bdy * cdx);
    det > eps
}

/// Whether open segments `p1p2` and `q1q2` cross strictly interior to both.
fn proper_cross(p1: P2, p2: P2, q1: P2, q2: P2, eps: f64) -> bool {
    let d1 = orient(p1, p2, q1);
    let d2 = orient(p1, p2, q2);
    let d3 = orient(q1, q2, p1);
    let d4 = orient(q1, q2, p2);
    d1 * d2 < -eps && d3 * d4 < -eps
}

fn edge_key(a: usize, b: usize) -> (usize, usize) {
    if a < b { (a, b) } else { (b, a) }
}

fn has_edge(tris: &[[usize; 3]], a: usize, b: usize) -> bool {
    tris.iter().any(|t| {
        let k = edge_key(a, b);
        (0..3).any(|i| edge_key(t[i], t[(i + 1) % 3]) == k)
    })
}

/// Delaunay triangulation of a planar point set (Bowyer-Watson). Returns
/// counter-clockwise triangles indexing `points`. Empty when fewer than three
/// points or all points are collinear.
pub fn delaunay(points: &[P2]) -> Vec<[usize; 3]> {
    let n = points.len();
    if n < 3 {
        return Vec::new();
    }
    let s = span_scale(points);
    let eps_area = 1e-12 * s * s;
    let eps_circ = 1e-12 * s * s * s * s;
    let (mut minx, mut miny, mut maxx, mut maxy) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for p in points {
        minx = minx.min(p[0]);
        miny = miny.min(p[1]);
        maxx = maxx.max(p[0]);
        maxy = maxy.max(p[1]);
    }
    let dx = maxx - minx;
    let dy = maxy - miny;
    let d = dx.max(dy).max(1e-9);
    let mx = (minx + maxx) * 0.5;
    let my = (miny + maxy) * 0.5;
    let mut pts: Vec<P2> = points.to_vec();
    pts.push([mx - 20.0 * d, my - d]);
    pts.push([mx + 20.0 * d, my - d]);
    pts.push([mx, my + 20.0 * d]);
    let mut tris: Vec<[usize; 3]> = vec![[n, n + 1, n + 2]];

    for i in 0..n {
        let p = pts[i];
        let mut bad: Vec<usize> = Vec::new();
        for (ti, t) in tris.iter().enumerate() {
            if in_circle(pts[t[0]], pts[t[1]], pts[t[2]], p, eps_circ) {
                bad.push(ti);
            }
        }
        // cavity boundary: oriented edges used by exactly one bad triangle
        let mut count: std::collections::HashMap<(usize, usize), (usize, (usize, usize))> =
            std::collections::HashMap::new();
        for &ti in &bad {
            let t = tris[ti];
            for e in 0..3 {
                let (u, v) = (t[e], t[(e + 1) % 3]);
                let entry = count.entry(edge_key(u, v)).or_insert((0, (u, v)));
                entry.0 += 1;
                entry.1 = (u, v);
            }
        }
        let mut boundary: Vec<(usize, usize)> = Vec::new();
        for (_, (c, uv)) in count {
            if c == 1 {
                boundary.push(uv);
            }
        }
        bad.sort_unstable();
        for &ti in bad.iter().rev() {
            tris.swap_remove(ti);
        }
        for (u, v) in boundary {
            let t = [u, v, i];
            if orient(pts[u], pts[v], pts[i]) < 0.0 {
                tris.push([v, u, i]);
            } else {
                tris.push(t);
            }
        }
    }
    tris.retain(|t| t.iter().all(|&v| v < n));
    tris.retain(|t| orient(points[t[0]], points[t[1]], points[t[2]]).abs() > eps_area);
    tris
}

fn signed_area(points: &[P2], poly: &[usize]) -> f64 {
    let mut a = 0.0;
    for i in 0..poly.len() {
        let p = points[poly[i]];
        let q = points[poly[(i + 1) % poly.len()]];
        a += p[0] * q[1] - q[0] * p[1];
    }
    a * 0.5
}

fn point_in_tri(p: P2, a: P2, b: P2, c: P2, eps_area: f64) -> bool {
    let d1 = orient(a, b, p);
    let d2 = orient(b, c, p);
    let d3 = orient(c, a, p);
    let neg = d1 < -eps_area || d2 < -eps_area || d3 < -eps_area;
    let pos = d1 > eps_area || d2 > eps_area || d3 > eps_area;
    !(neg && pos)
}

/// Ear-clipping triangulation of a simple polygon given as vertex indices.
fn ear_clip(points: &[P2], poly: &[usize], eps_area: f64) -> Vec<[usize; 3]> {
    let mut idx: Vec<usize> = poly.to_vec();
    if idx.len() < 3 {
        return Vec::new();
    }
    if signed_area(points, &idx) < 0.0 {
        idx.reverse();
    }
    let mut tris = Vec::new();
    let mut guard = 0;
    while idx.len() > 3 && guard < 100000 {
        guard += 1;
        let m = idx.len();
        let mut cut = None;
        for i in 0..m {
            let prev = idx[(i + m - 1) % m];
            let cur = idx[i];
            let next = idx[(i + 1) % m];
            if orient(points[prev], points[cur], points[next]) <= eps_area {
                continue;
            }
            let mut ear = true;
            for &j in &idx {
                if j == prev || j == cur || j == next {
                    continue;
                }
                if point_in_tri(points[j], points[prev], points[cur], points[next], eps_area) {
                    ear = false;
                    break;
                }
            }
            if ear {
                tris.push([prev, cur, next]);
                cut = Some(i);
                break;
            }
        }
        match cut {
            Some(i) => {
                idx.remove(i);
            }
            None => break,
        }
    }
    if idx.len() == 3 {
        tris.push([idx[0], idx[1], idx[2]]);
    }
    tris
}

/// Constrained Delaunay triangulation: every `(a, b)` in `constraints` appears as
/// a triangle edge. Non-constrained edges are Delaunay where the constraints
/// allow. Constraints referencing out-of-range or equal indices are ignored.
pub fn constrained_delaunay(points: &[P2], constraints: &[(usize, usize)]) -> Vec<[usize; 3]> {
    let mut tris = delaunay(points);
    let n = points.len();
    if n < 3 {
        return tris;
    }
    let s = span_scale(points);
    let eps_area = 1e-12 * s * s;
    let eps_cross = 1e-12 * s * s * s * s;
    let eps_circ = 1e-12 * s * s * s * s;

    // Split constraints passing collinearly through intermediate vertices.
    let mut sub_constraints: Vec<(usize, usize)> = Vec::new();
    for &(a, b) in constraints {
        if a >= n || b >= n || a == b {
            continue;
        }
        let pa = points[a];
        let pb = points[b];
        let dx = pb[0] - pa[0];
        let dy = pb[1] - pa[1];
        let len2 = dx * dx + dy * dy;
        if len2 <= 0.0 {
            continue;
        }
        let mut via: Vec<(f64, usize)> = Vec::new();
        for c in 0..n {
            if c == a || c == b {
                continue;
            }
            let pc = points[c];
            if orient(pa, pb, pc).abs() <= eps_area {
                let t = ((pc[0] - pa[0]) * dx + (pc[1] - pa[1]) * dy) / len2;
                if t > 1e-9 && t < 1.0 - 1e-9 {
                    via.push((t, c));
                }
            }
        }
        via.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut prev = a;
        for (_, c) in via {
            sub_constraints.push((prev, c));
            prev = c;
        }
        sub_constraints.push((prev, b));
    }

    let cset: std::collections::HashSet<(usize, usize)> = sub_constraints
        .iter()
        .map(|&(a, b)| edge_key(a, b))
        .collect();

    for &(a, b) in &sub_constraints {
        if has_edge(&tris, a, b) {
            continue;
        }
        let pa = points[a];
        let pb = points[b];
        let bad: Vec<usize> = tris
            .iter()
            .enumerate()
            .filter(|(_, t)| {
                (0..3).any(|e| proper_cross(pa, pb, points[t[e]], points[t[(e + 1) % 3]], eps_cross))
            })
            .map(|(i, _)| i)
            .collect();
        if bad.is_empty() {
            continue;
        }
        // boundary of the cavity: oriented edges used by exactly one bad triangle
        let mut count: std::collections::HashMap<(usize, usize), (usize, (usize, usize))> =
            std::collections::HashMap::new();
        for &ti in &bad {
            let t = tris[ti];
            for e in 0..3 {
                let (u, v) = (t[e], t[(e + 1) % 3]);
                let entry = count.entry(edge_key(u, v)).or_insert((0, (u, v)));
                entry.0 += 1;
                entry.1 = (u, v);
            }
        }
        let mut next: std::collections::HashMap<usize, usize> = std::collections::HashMap::new();
        for (_, (c, (u, v))) in count {
            if c == 1 {
                next.insert(u, v);
            }
        }
        // walk the boundary loop from a; split at b into two chains
        let mut chain1: Vec<usize> = vec![a];
        let mut cur = a;
        let mut guard = 0;
        while guard < 100000 {
            guard += 1;
            let Some(&nx) = next.get(&cur) else { break };
            if nx == a {
                break;
            }
            chain1.push(nx);
            if nx == b {
                break;
            }
            cur = nx;
        }
        if chain1.last() != Some(&b) {
            continue;
        }
        let mut chain2: Vec<usize> = vec![b];
        cur = b;
        guard = 0;
        while guard < 100000 {
            guard += 1;
            let Some(&nx) = next.get(&cur) else { break };
            chain2.push(nx);
            if nx == a {
                break;
            }
            cur = nx;
        }
        if chain2.last() != Some(&a) {
            continue;
        }
        // both chains closed: remove the crossed cavity, then retriangulate
        let mut sorted_bad = bad.clone();
        sorted_bad.sort_unstable();
        for &ti in sorted_bad.iter().rev() {
            tris.swap_remove(ti);
        }
        for t in ear_clip(points, &chain1, eps_area) {
            tris.push(t);
        }
        for t in ear_clip(points, &chain2, eps_area) {
            tris.push(t);
        }
    }

    flip_to_delaunay(points, &mut tris, &cset, eps_circ);
    tris.retain(|t| orient(points[t[0]], points[t[1]], points[t[2]]).abs() > eps_area);
    tris
}

/// Flip non-constrained internal edges toward the Delaunay state using an edge worklist.
fn flip_to_delaunay(
    points: &[P2],
    tris: &mut Vec<[usize; 3]>,
    constraints: &std::collections::HashSet<(usize, usize)>,
    eps_circ: f64,
) {
    let mut adj: std::collections::HashMap<(usize, usize), Vec<usize>> =
        std::collections::HashMap::new();
    for (ti, t) in tris.iter().enumerate() {
        for e in 0..3 {
            adj.entry(edge_key(t[e], t[(e + 1) % 3])).or_default().push(ti);
        }
    }
    let mut queue: std::collections::VecDeque<(usize, usize)> = adj.keys().copied().collect();
    let mut in_queue: std::collections::HashSet<(usize, usize)> = queue.iter().copied().collect();
    let max_flips = tris.len().max(1) * 16 + 64;
    let mut flips = 0usize;

    while let Some(k) = queue.pop_front() {
        in_queue.remove(&k);
        if flips >= max_flips || constraints.contains(&k) {
            continue;
        }
        let Some(two) = adj.get(&k) else { continue };
        if two.len() != 2 {
            continue;
        }
        let (t1, t2) = (two[0], two[1]);
        if t1 == t2 || t1 >= tris.len() || t2 >= tris.len() {
            continue;
        }
        let tri1 = tris[t1];
        let tri2 = tris[t2];
        let opp1 = tri1.iter().copied().find(|&v| v != k.0 && v != k.1);
        let opp2 = tri2.iter().copied().find(|&v| v != k.0 && v != k.1);
        let (Some(o1), Some(o2)) = (opp1, opp2) else { continue };
        if o1 == o2 {
            continue;
        }
        let (u, v) = k;
        // Strict convexity of quad u-o1-v-o2: o1/o2 on opposite sides of u-v AND u/v on opposite sides of o1-o2.
        if orient(points[u], points[v], points[o1]) * orient(points[u], points[v], points[o2]) >= 0.0 {
            continue;
        }
        if orient(points[o1], points[o2], points[u]) * orient(points[o1], points[o2], points[v]) >= 0.0 {
            continue;
        }
        let a = points[u];
        let b = points[o1];
        let c = points[v];
        if orient(a, b, c) < 0.0 {
            if !in_circle(c, b, a, points[o2], eps_circ) {
                continue;
            }
        } else if !in_circle(a, b, c, points[o2], eps_circ) {
            continue;
        }

        // Remove old triangle edges from adjacency
        for (ti, tri) in [(t1, tri1), (t2, tri2)] {
            for e in 0..3 {
                let ek = edge_key(tri[e], tri[(e + 1) % 3]);
                if let Some(list) = adj.get_mut(&ek) {
                    list.retain(|&idx| idx != ti);
                }
            }
        }

        let mut new1 = [u, o1, o2];
        if orient(points[u], points[o1], points[o2]) < 0.0 {
            new1 = [u, o2, o1];
        }
        let mut new2 = [v, o2, o1];
        if orient(points[v], points[o2], points[o1]) < 0.0 {
            new2 = [v, o1, o2];
        }
        tris[t1] = new1;
        tris[t2] = new2;
        flips += 1;

        for (ti, tri) in [(t1, new1), (t2, new2)] {
            for e in 0..3 {
                let ek = edge_key(tri[e], tri[(e + 1) % 3]);
                adj.entry(ek).or_default().push(ti);
                if ek != edge_key(o1, o2) && in_queue.insert(ek) {
                    queue.push_back(ek);
                }
            }
        }
    }
}

/// Clip a polygon to the half-plane of points at least as close to `si` as to
/// `sj` (the `si` side of their perpendicular bisector). Sutherland-Hodgman.
fn clip_bisector(poly: &[P2], si: P2, sj: P2) -> Vec<P2> {
    let nx = sj[0] - si[0];
    let ny = sj[1] - si[1];
    let mx = (si[0] + sj[0]) * 0.5;
    let my = (si[1] + sj[1]) * 0.5;
    let side = |p: P2| (p[0] - mx) * nx + (p[1] - my) * ny;
    let mut out: Vec<P2> = Vec::new();
    if poly.is_empty() {
        return out;
    }
    for i in 0..poly.len() {
        let cur = poly[i];
        let prev = poly[(i + poly.len() - 1) % poly.len()];
        let dc = side(cur);
        let dp = side(prev);
        if dc <= 0.0 {
            if dp > 0.0 {
                let t = dp / (dp - dc);
                out.push([prev[0] + t * (cur[0] - prev[0]), prev[1] + t * (cur[1] - prev[1])]);
            }
            out.push(cur);
        } else if dp <= 0.0 {
            let t = dp / (dp - dc);
            out.push([prev[0] + t * (cur[0] - prev[0]), prev[1] + t * (cur[1] - prev[1])]);
        }
    }
    out
}

/// Area-weighted centroid of a polygon; the vertex mean when degenerate.
fn polygon_centroid(poly: &[P2]) -> P2 {
    let mut a = 0.0;
    let mut cx = 0.0;
    let mut cy = 0.0;
    for i in 0..poly.len() {
        let p = poly[i];
        let q = poly[(i + 1) % poly.len()];
        let cross = p[0] * q[1] - q[0] * p[1];
        a += cross;
        cx += (p[0] + q[0]) * cross;
        cy += (p[1] + q[1]) * cross;
    }
    if a.abs() < 1e-12 {
        let n = poly.len().max(1) as f64;
        let sx: f64 = poly.iter().map(|p| p[0]).sum();
        let sy: f64 = poly.iter().map(|p| p[1]).sum();
        return [sx / n, sy / n];
    }
    a *= 0.5;
    [cx / (6.0 * a), cy / (6.0 * a)]
}

/// Centroidal Voronoi tessellation by Lloyd iteration. `domain` must be a convex
/// polygon (counter-clockwise); each site moves to the centroid of its Voronoi
/// cell clipped to the domain. Returns the relaxed sites after `iterations`.
pub fn cvt(sites: &[P2], domain: &[P2], iterations: usize) -> Vec<P2> {
    let mut s: Vec<P2> = sites.to_vec();
    if s.is_empty() || domain.len() < 3 {
        return s;
    }
    for _ in 0..iterations {
        let mut next = Vec::with_capacity(s.len());
        for i in 0..s.len() {
            let mut cell: Vec<P2> = domain.to_vec();
            for j in 0..s.len() {
                if i == j {
                    continue;
                }
                cell = clip_bisector(&cell, s[i], s[j]);
                if cell.len() < 3 {
                    break;
                }
            }
            if cell.len() >= 3 {
                next.push(polygon_centroid(&cell));
            } else {
                next.push(s[i]);
            }
        }
        s = next;
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn jittered_grid(nx: usize, ny: usize) -> Vec<P2> {
        let mut s = 12345u64;
        let mut next = || {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((s >> 33) as f64 / (1u64 << 31) as f64) - 0.5
        };
        let mut pts = Vec::new();
        for y in 0..ny {
            for x in 0..nx {
                pts.push([x as f64 + 0.3 * next(), y as f64 + 0.3 * next()]);
            }
        }
        pts
    }

    fn all_ccw(points: &[P2], tris: &[[usize; 3]]) -> bool {
        tris.iter().all(|t| orient(points[t[0]], points[t[1]], points[t[2]]) > 0.0)
    }

    fn empty_circle(points: &[P2], tris: &[[usize; 3]]) -> bool {
        let s = span_scale(points);
        let eps = 1e-12 * s * s * s * s;
        for t in tris {
            for (i, p) in points.iter().enumerate() {
                if i == t[0] || i == t[1] || i == t[2] {
                    continue;
                }
                if in_circle(points[t[0]], points[t[1]], points[t[2]], *p, eps) {
                    return false;
                }
            }
        }
        true
    }

    #[test]
    fn delaunay_grid_is_valid_and_empty_circle() {
        let pts = jittered_grid(6, 5);
        let tris = delaunay(&pts);
        assert!(!tris.is_empty());
        assert!(all_ccw(&pts, &tris));
        assert!(empty_circle(&pts, &tris), "Delaunay empty-circle violated");
        // every interior point is referenced; hull coverage via triangle count
        let used: std::collections::HashSet<usize> = tris.iter().flat_map(|t| t.iter().copied()).collect();
        assert_eq!(used.len(), pts.len());
    }

    #[test]
    fn delaunay_square_two_triangles() {
        let pts = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        let tris = delaunay(&pts);
        assert_eq!(tris.len(), 2);
        assert!(all_ccw(&pts, &tris));
    }

    #[test]
    fn delaunay_degenerate_inputs() {
        assert!(delaunay(&[]).is_empty());
        assert!(delaunay(&[[0.0, 0.0], [1.0, 1.0]]).is_empty());
        let collinear = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]];
        assert!(delaunay(&collinear).is_empty());
    }

    #[test]
    fn constrained_edge_is_present() {
        // a long thin quad where the unconstrained diagonal differs from the
        // forced constraint
        let pts = [[0.0, 0.0], [10.0, 0.0], [10.0, 1.0], [0.0, 1.0], [5.0, 0.8]];
        let constraints = [(0usize, 2usize)];
        let tris = constrained_delaunay(&pts, &constraints);
        assert!(has_edge(&tris, 0, 2), "constraint edge missing");
        assert!(all_ccw(&pts, &tris));
        for t in &tris {
            assert!(orient(pts[t[0]], pts[t[1]], pts[t[2]]).abs() > 1e-9);
        }
    }

    #[test]
    fn constrained_grid_preserves_all_constraints() {
        let pts = jittered_grid(5, 4);
        // force a zig-zag chain of constraints across the grid
        let constraints: Vec<(usize, usize)> = (0..pts.len() - 1).step_by(3).map(|i| (i, i + 1)).collect();
        let tris = constrained_delaunay(&pts, &constraints);
        for &(a, b) in &constraints {
            assert!(has_edge(&tris, a, b), "constraint {a}-{b} missing");
        }
        assert!(all_ccw(&pts, &tris));
    }

    #[test]
    fn cvt_relaxes_toward_centroids() {
        let domain = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        let sites = [[0.2, 0.2], [0.8, 0.25], [0.3, 0.8], [0.75, 0.7], [0.5, 0.5]];
        let relaxed = cvt(&sites, &domain, 30);
        assert_eq!(relaxed.len(), sites.len());
        for p in &relaxed {
            assert!(p[0] >= -1e-9 && p[0] <= 1.0 + 1e-9);
            assert!(p[1] >= -1e-9 && p[1] <= 1.0 + 1e-9);
        }
        // after relaxation each site is close to its own clipped-cell centroid
        for i in 0..relaxed.len() {
            let mut cell = domain.to_vec();
            for j in 0..relaxed.len() {
                if i != j {
                    cell = clip_bisector(&cell, relaxed[i], relaxed[j]);
                }
            }
            let c = polygon_centroid(&cell);
            let d = ((c[0] - relaxed[i][0]).powi(2) + (c[1] - relaxed[i][1]).powi(2)).sqrt();
            assert!(d < 0.05, "site {i} not centroidal: {d}");
        }
    }

    #[test]
    fn cvt_single_site_is_domain_centroid() {
        let domain = [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]];
        let out = cvt(&[[0.1, 0.1]], &domain, 5);
        assert!((out[0][0] - 1.0).abs() < 1e-9);
        assert!((out[0][1] - 1.0).abs() < 1e-9);
    }
}

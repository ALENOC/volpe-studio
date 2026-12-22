//! Moves all views of a scan together until their surfaces agree.
//!
//! Tracking places each frame against what came before, so small errors add up
//! and an object seen again after a full turn can end up beside itself. Here
//! every pair of overlapping views votes at once. A point only votes along its
//! surface normal, and an outline point across its edge: directions a flat face
//! cannot tell stay open for other views to decide.

use volpe_geom::{linalg, pose::Pose};

use crate::{
    dense::{outline_share, Outline},
    linsolve,
    vmap::{bilateral_smooth_depth, Frame, Intrinsics},
};

type V3 = [f64; 3];

/// One view, ready to be compared with the others.
pub struct View {
    frame: Frame,
    outline: Outline,
    center: V3,
}

impl View {
    pub fn new(depth: &[f32], width: usize, height: usize, k: Intrinsics) -> Self {
        let frame = Frame::from_depth(&bilateral_smooth_depth(depth, width, height, 4.0), width, height, k);
        let (mut sum, mut count) = ([0.0; 3], 0usize);
        for (v, _) in frame.vertices.iter().zip(&frame.valid).filter(|(_, ok)| **ok) {
            sum = linalg::add(sum, *v);
            count += 1;
        }
        Self { outline: Outline::of(&frame), center: linalg::scale(sum, 1.0 / count.max(1) as f64), frame }
    }

    /// Share of this view that lands on surface of `other` facing the same way.
    fn overlap(&self, other: &View, motion: &Pose) -> f64 {
        let (mut all, mut hit) = (0usize, 0usize);
        for i in (0..self.frame.vertices.len()).step_by(37) {
            if !self.frame.valid[i] || linalg::norm2(self.frame.normals[i]) < 0.25 {
                continue;
            }
            all += 1;
            let p = motion.apply(self.frame.vertices[i]);
            hit += usize::from(other.frame.project(p).is_some_and(|j| {
                other.frame.valid[j] && linalg::dist(p, other.frame.vertices[j]) < 20.0
                    && linalg::dot(motion.apply_vec(self.frame.normals[i]), other.frame.normals[j]) > 0.7
            }));
        }
        if all < 30 { 0.0 } else { hit as f64 / all as f64 }
    }
}

/// Sums of one pair of views, for the moving and the fixed side.
#[derive(Clone)]
struct Votes {
    a: usize,
    b: usize,
    aa: [[f64; 6]; 6],
    ab: [[f64; 6]; 6],
    bb: [[f64; 6]; 6],
    ga: [f64; 6],
    gb: [f64; 6],
    error: f64,
    count: usize,
}

impl Votes {
    fn new(a: usize, b: usize) -> Self {
        let zero = [[0.0; 6]; 6];
        Self { a, b, aa: zero, ab: zero, bb: zero, ga: [0.0; 6], gb: [0.0; 6], error: 0.0, count: 0 }
    }

    /// `p` of view a should reach the plane through `q` of view b.
    fn add(&mut self, p: V3, q: V3, n: V3, weight: f64) {
        let miss = linalg::dot(linalg::sub(p, q), n);
        let (c, d) = (linalg::cross(p, n), linalg::cross(q, n));
        let ja = [c[0], c[1], c[2], n[0], n[1], n[2]];
        let jb = [-d[0], -d[1], -d[2], -n[0], -n[1], -n[2]];
        for r in 0..6 {
            self.ga[r] += weight * ja[r] * miss;
            self.gb[r] += weight * jb[r] * miss;
            for s in 0..6 {
                self.aa[r][s] += weight * ja[r] * ja[s];
                self.ab[r][s] += weight * ja[r] * jb[s];
                self.bb[r][s] += weight * jb[r] * jb[s];
            }
        }
    }
}

/// Pull between consecutive views, as a share of the votes of a typical pair.
const STIFFNESS: f64 = 0.02;

/// Collects what view `a` has to say about view `b`. Poses go to the world.
fn compare(views: &[View], world: &[Pose], origin: V3, (a, b): (usize, usize), reach: f64) -> Votes {
    let mut votes = Votes::new(a, b);
    let (source, target) = (&views[a], &views[b]);
    let motion = world[b].inverse().compose(&world[a]);
    let place = |view: usize, p: V3| linalg::sub(world[view].apply(p), origin);
    let soft = reach / 3.0;
    let robust = |miss: f64| if miss <= soft { 1.0 } else { soft / miss };
    let (w, h) = (source.frame.width, source.frame.height);
    for v in (0..h).step_by(2) {
        for u in (v / 2 % 2..w).step_by(2) {
            let i = v * w + u;
            if !source.frame.valid[i] || linalg::norm2(source.frame.normals[i]) < 0.25 {
                continue;
            }
            let p = motion.apply(source.frame.vertices[i]);
            let Some(j) = target.frame.project(p) else { continue };
            let (q, n) = (target.frame.vertices[j], target.frame.normals[j]);
            if !target.frame.valid[j] || linalg::norm2(n) < 0.25 || linalg::dist(p, q) > reach
                || linalg::dot(motion.apply_vec(source.frame.normals[i]), n) < 0.85
            {
                continue;
            }
            let miss = linalg::dot(linalg::sub(p, q), n).abs();
            votes.error += miss.min(soft);
            votes.count += 1;
            votes.add(place(a, source.frame.vertices[i]), place(b, q), world[b].apply_vec(n), robust(miss));
        }
    }
    let edges = target.outline.matches(&source.outline, &target.frame, &motion, reach);
    // The outline of a round shape moves with the viewpoint: it only counts
    // where the surfaces leave a direction open.
    let share = (outline_share(&votes.aa) * votes.count as f64 / edges.len().max(1) as f64).min(20.0);
    for (p, q, across) in edges {
        let miss = linalg::dot(linalg::sub(p, q), across).abs();
        votes.add(place(b, p), place(b, q), world[b].apply_vec(across), share * robust(miss));
    }
    votes
}

/// Pairs worth comparing: near neighbours in time and the best partners from
/// other moments of the scan.
fn partners(views: &[View], world: &[Pose]) -> Vec<(usize, usize)> {
    let n = views.len();
    let mut pairs = Vec::new();
    for a in 0..n {
        let mut found: Vec<(f64, usize)> = (0..n).filter(|&b| b != a).filter_map(|b| {
            let motion = world[b].inverse().compose(&world[a]);
            let (turn, _) = motion.to_rodrigues_trans();
            if linalg::norm(turn) > 1.0 {
                return None;
            }
            let share = views[a].overlap(&views[b], &motion);
            (share > 0.35).then_some((share, b))
        }).collect();
        found.sort_unstable_by(|x, y| y.0.total_cmp(&x.0));
        let mut taken: Vec<usize> = Vec::new();
        for (_, b) in found {
            // Neighbours say the same thing: spread the choice over the scan.
            if taken.len() < 12 && taken.iter().filter(|t| t.abs_diff(b) < 5).count() < 2 {
                taken.push(b);
            }
        }
        for b in [a.wrapping_sub(1), a + 1] {
            if b < n && !taken.contains(&b) {
                taken.push(b);
            }
        }
        pairs.extend(taken.into_iter().map(|b| (a, b)));
    }
    pairs
}

/// Adjusts world-to-camera poses in place. The first view stays where it is.
/// Returns the mean distance between overlapping surfaces before and after.
pub fn refine(views: &[View], poses: &mut [Pose]) -> Option<(f64, f64)> {
    let n = views.len();
    if n < 3 || poses.len() != n {
        return None;
    }
    let mut world: Vec<Pose> = poses.iter().map(Pose::inverse).collect();
    let start = world.clone();
    let origin = linalg::scale(world.iter().zip(views).map(|(p, v)| p.apply(v.center)).fold([0.0; 3], linalg::add), 1.0 / n as f64);
    let workers = std::thread::available_parallelism().map_or(4, |v| v.get()).min(12);
    let collect = |world: &[Pose], pairs: &[(usize, usize)], reach: f64| -> Vec<Votes> {
        std::thread::scope(|scope| {
            let parts: Vec<_> = pairs.chunks(pairs.len().div_ceil(workers).max(1))
                .map(|part| scope.spawn(move || part.iter().map(|&pair| compare(views, world, origin, pair, reach)).collect::<Vec<_>>()))
                .collect();
            parts.into_iter().flat_map(|p| p.join().unwrap_or_default()).collect()
        })
    };
    let mean = |votes: &[Votes]| {
        let count: usize = votes.iter().map(|v| v.count).sum();
        votes.iter().map(|v| v.error).sum::<f64>() / count.max(1) as f64
    };
    let mut pairs = partners(views, &world);
    // How far each view has moved so far, as a small turn and shift.
    let mut moved = vec![[0.0f64; 6]; n];
    const ROUNDS: usize = 16;
    const FAR: f64 = 20.0;
    const NEAR: f64 = 3.0;
    for step in 0..ROUNDS {
        // Look far for partners first, then trust only close ones.
        let reach = FAR * (NEAR / FAR).powf(step as f64 / (ROUNDS - 1) as f64);
        if step > 0 && step % 4 == 0 {
            pairs = partners(views, &world);
        }
        let votes = collect(&world, &pairs, reach);
        let mut h = vec![vec![0.0; 6 * n]; 6 * n];
        let mut g = vec![0.0; 6 * n];
        let mut typical = 0.0;
        for v in &votes {
            typical += v.count as f64 / votes.len() as f64;
            for r in 0..6 {
                g[6 * v.a + r] -= v.ga[r];
                g[6 * v.b + r] -= v.gb[r];
                for s in 0..6 {
                    h[6 * v.a + r][6 * v.a + s] += v.aa[r][s];
                    h[6 * v.b + r][6 * v.b + s] += v.bb[r][s];
                    h[6 * v.a + r][6 * v.b + s] += v.ab[r][s];
                    h[6 * v.b + s][6 * v.a + r] += v.ab[r][s];
                }
            }
        }
        // Views next to each other in time were tracked well: bend, do not break.
        for i in 1..n {
            for r in 0..6 {
                let hold = STIFFNESS * typical * if r < 3 { 2_500.0 } else { 1.0 };
                let (x, y) = (6 * (i - 1) + r, 6 * i + r);
                let gap = moved[i][r] - moved[i - 1][r];
                h[x][x] += hold;
                h[y][y] += hold;
                h[x][y] -= hold;
                h[y][x] -= hold;
                g[y] -= hold * gap;
                g[x] += hold * gap;
            }
        }
        for r in 0..6 {
            for c in 0..6 * n {
                h[r][c] = 0.0;
                h[c][r] = 0.0;
            }
            h[r][r] = 1.0;
            g[r] = 0.0;
        }
        let x = linsolve::solve(&h, &g)?;
        if x.iter().any(|v| !v.is_finite()) {
            return None;
        }
        let mut largest = 0.0f64;
        for (i, pose) in world.iter_mut().enumerate() {
            let d: [f64; 6] = std::array::from_fn(|r| x[6 * i + r]);
            let turn = Pose::from_rodrigues_trans([d[0], d[1], d[2]], [d[3], d[4], d[5]]);
            // The step turns about the common origin.
            let shift = linalg::add(linalg::sub(origin, linalg::mat3_vec(&turn.rot, origin)), turn.trans);
            *pose = Pose { rot: turn.rot, trans: shift }.compose(pose);
            for r in 0..6 {
                moved[i][r] += d[r];
            }
            largest = largest.max(linalg::norm([d[3], d[4], d[5]])).max(100.0 * linalg::norm([d[0], d[1], d[2]]));
        }
        if largest < 0.01 && step + 3 > ROUNDS {
            break;
        }
    }
    // Judge both states by the same pairs, counting surfaces that lie well apart.
    let before = mean(&collect(&start, &pairs, FAR));
    let after = mean(&collect(&world, &pairs, FAR));
    let sane = world.iter().zip(&start).zip(views).all(|((new, old), view)| {
        new.rot.iter().flatten().chain(&new.trans).all(|v| v.is_finite()) && linalg::dist(new.apply(view.center), old.apply(view.center)) < 60.0
    });
    if !sane {
        return None;
    }
    for (pose, new) in poses.iter_mut().zip(&world) {
        *pose = new.inverse();
    }
    Some((before, after))
}

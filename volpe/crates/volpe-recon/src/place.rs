//! Places single depth views on a known surface, from scratch if needed.
//!
//! Live tracking compares each view with the one before. Here every view is
//! compared with one surface, so a tracking error at one moment cannot carry
//! over to the views that follow it.

use volpe_geom::{
    kdtree::KdTree,
    linalg::{self, IcpSystem, V3},
    pose::Pose,
};

use crate::linsolve;

/// Search distance and rounds of each step, in millimetres.
const CLOSE: [(f64, usize); 4] = [(12.0, 6), (6.0, 6), (3.0, 5), (1.5, 5)];
const WIDE: [(f64, usize); 3] = [(25.0, 4), (12.0, 4), (5.0, 4)];
/// A view point this close to the surface agrees with it.
const AGREE: f64 = 0.6;
/// View points within this distance should lie on the surface.
const AROUND: f64 = 25.0;
/// Share of those points that must agree, and share of the whole view.
const MIN_FIT: f64 = 0.70;
const MIN_SHARE: f64 = 0.35;

/// A surface that views are placed on.
pub struct Model<'a> {
    points: &'a [[f32; 3]],
    normals: Vec<V3>,
    /// Points at the rim of what is known: the object may go on beyond them.
    rim: Vec<bool>,
    tree: KdTree<'a>,
}

/// Place of one view.
#[derive(Debug, Clone, Copy)]
pub struct Placed {
    /// World to camera.
    pub pose: Pose,
    /// Share of the view that lies on the surface.
    pub share: f64,
    /// Share of the points near the surface that lie on it.
    pub fit: f64,
}

impl Placed {
    /// True when the view belongs here beyond reasonable doubt.
    pub fn good(&self) -> bool {
        self.fit >= MIN_FIT && self.share >= MIN_SHARE
    }
}

fn wide(p: [f32; 3]) -> V3 {
    p.map(f64::from)
}

impl<'a> Model<'a> {
    pub fn new(points: &'a [[f32; 3]], normals: &[[f32; 3]]) -> Self {
        let tree = KdTree::new(points);
        let rim = points.iter().map(|&p| {
            let near = tree.k_nearest(p, 13);
            let (mut sum, mut far) = ([0.0; 3], 0.0f64);
            for &i in &near {
                let d = linalg::sub(wide(points[i]), wide(p));
                sum = linalg::add(sum, d);
                far = far.max(linalg::norm(d));
            }
            linalg::norm(sum) / near.len().max(1) as f64 > 0.30 * far
        }).collect();
        Self { points, normals: normals.iter().map(|&n| wide(n)).collect(), rim, tree }
    }

    fn step(&self, view: &[V3], world: &Pose, reach: f64) -> Option<Pose> {
        let eye = world.trans;
        let mut system = IcpSystem::new();
        for &p in view {
            let x = world.apply(p);
            let Some(i) = self.tree.nearest_within(x.map(|c| c as f32), reach) else { continue };
            let (q, n) = (wide(self.points[i]), self.normals[i]);
            if linalg::dot(n, linalg::sub(eye, q)) <= 0.0 {
                continue;
            }
            let miss = linalg::dot(linalg::sub(x, q), n) / (reach / 3.0);
            system.add_weighted(x, q, n, 1.0 / (1.0 + miss * miss).powi(2));
        }
        if system.count() < 60.max(view.len() / 20) {
            return None;
        }
        let a: Vec<Vec<f64>> = system.matrix().iter().enumerate().map(|(i, row)| {
            row.iter().enumerate().map(|(j, v)| if i == j { v + 1e-3 } else { *v }).collect()
        }).collect();
        let d = linsolve::solve(&a, system.rhs())?;
        let turn = Pose::from_rodrigues_trans([d[0], d[1], d[2]], [d[3], d[4], d[5]]);
        Some(turn.compose(world))
    }

    fn judge(&self, view: &[V3], world: &Pose) -> Placed {
        let (mut on, mut around, mut beyond) = (0usize, 0usize, 0usize);
        for &p in view {
            let x = world.apply(p);
            let Some(i) = self.tree.nearest_within(x.map(|c| c as f32), AROUND) else { continue };
            let (q, n) = (wide(self.points[i]), self.normals[i]);
            let d = linalg::sub(x, q);
            let faces = linalg::dot(n, linalg::sub(world.trans, q)) > 0.0;
            if faces && linalg::norm(d) < 2.0 && linalg::dot(d, n).abs() < AGREE {
                on += 1;
            } else if self.rim[i] {
                beyond += 1;
                continue;
            }
            around += 1;
        }
        // Most of a view cannot lie beyond the rim: that would prove nothing.
        let around = around.max((on + beyond) / 2);
        Placed {
            pose: world.inverse(),
            share: on as f64 / view.len().max(1) as f64,
            fit: on as f64 / around.max(1) as f64,
        }
    }

    fn follow(&self, view: &[V3], start: &Pose, steps: &[(f64, usize)]) -> Option<Placed> {
        let mut world = start.inverse();
        for &(reach, rounds) in steps {
            for _ in 0..rounds {
                world = self.step(view, &world, reach)?;
            }
        }
        Some(self.judge(view, &world))
    }

    /// Finds the place of a view, given as camera points. `guesses` are tried
    /// first; the poses in `known` serve as starting points when they fail.
    pub fn place(&self, view: &[V3], guesses: &[Pose], known: &[Pose]) -> Option<Placed> {
        let better = |best: &Option<Placed>, new: &Placed| best.is_none_or(|b| new.share * new.fit > b.share * b.fit);
        let mut best: Option<Placed> = None;
        for guess in guesses {
            if let Some(found) = self.follow(view, guess, &CLOSE) {
                if better(&best, &found) {
                    best = Some(found);
                }
            }
            if best.is_some_and(|b| b.fit > 0.85 && b.share > 0.6) {
                return best;
            }
        }
        if best.is_some_and(|b| b.good()) || known.is_empty() {
            return best;
        }
        let thin: Vec<V3> = view.iter().step_by(6).copied().collect();
        let mut starts: Vec<Placed> = known.iter().filter_map(|k| self.follow(&thin, k, &WIDE)).collect();
        starts.sort_by(|a, b| (b.share * b.fit).total_cmp(&(a.share * a.fit)));
        for start in starts.iter().take(3) {
            if let Some(found) = self.follow(view, &start.pose, &CLOSE) {
                if better(&best, &found) {
                    best = Some(found);
                }
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Bumpy closed shape with outward normals, and the part a camera sees.
    fn shape() -> (Vec<[f32; 3]>, Vec<[f32; 3]>) {
        let at = |a: f64, b: f64| {
            let r = 40.0 + 7.0 * (3.0 * a).sin() * b.sin() + 5.0 * (2.0 * b + a).cos();
            [r * b.sin() * a.cos(), r * b.sin() * a.sin(), 1.3 * r * b.cos()]
        };
        let (mut points, mut normals) = (Vec::new(), Vec::new());
        for i in 0..240 {
            for j in 4..116 {
                let (a, b) = (f64::from(i) * std::f64::consts::TAU / 240.0, f64::from(j) * std::f64::consts::PI / 120.0);
                let p = at(a, b);
                let n = linalg::cross(linalg::sub(at(a, b + 1e-4), p), linalg::sub(at(a + 1e-4, b), p));
                points.push(p.map(|c| c as f32));
                normals.push(linalg::normalize(n).map(|c| c as f32));
            }
        }
        (points, normals)
    }

    #[test]
    fn a_view_finds_its_place_from_a_wrong_start() {
        let (points, normals) = shape();
        let model = Model::new(&points, &normals);
        let pose = Pose::from_rodrigues_trans([0.3, 1.1, -0.4], [4.0, -7.0, 300.0]);
        let eye = pose.inverse().trans;
        let view: Vec<V3> = points.iter().zip(&normals)
            .filter(|(p, n)| linalg::dot(wide(**n), linalg::sub(eye, wide(**p))) > 60.0)
            .map(|(p, _)| pose.apply(wide(*p))).step_by(3).collect();
        let off = |shift: f64| Pose::from_rodrigues_trans([0.0, 0.0, 0.0], [shift, 0.0, 0.0]).compose(&pose);
        let error = |found: Placed| view.iter().map(|&p| linalg::dist(found.pose.inverse().apply(p), pose.inverse().apply(p))).fold(0.0, f64::max);
        let near = model.place(&view, &[off(4.0)], &[]).unwrap();
        assert!(near.good() && error(near) < 0.2, "{near:?} {}", error(near));
        // The guess belongs to the far side: only a known pose leads back.
        let wrong = Pose::from_rodrigues_trans([0.0, 3.1, 0.0], [0.0, 0.0, 300.0]);
        assert!(!model.place(&view, &[wrong], &[]).is_some_and(|p| p.good() && error(p) > 2.0));
        let back = model.place(&view, &[wrong], &[wrong, off(12.0)]).unwrap();
        assert!(back.good() && error(back) < 0.2, "{back:?} {}", error(back));
    }
}

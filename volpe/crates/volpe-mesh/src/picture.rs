//! Shaded pictures of a model from several sides, without a window.

use volpe_geom::linalg::{self, V3};
use volpe_io::{image::Image, Mesh};

/// Side a picture is taken from. Z points up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum View {
    Front,
    Back,
    Left,
    Right,
    Top,
    Bottom,
    FrontLeft,
    BackRight,
}

impl View {
    pub const ALL: [(&'static str, View); 8] = [
        ("front", View::Front), ("right", View::Right), ("back", View::Back), ("left", View::Left),
        ("top", View::Top), ("bottom", View::Bottom), ("front_left", View::FrontLeft), ("back_right", View::BackRight),
    ];

    /// Reads a name such as `front` or `back_right`.
    pub fn parse(name: &str) -> Option<View> {
        Self::ALL.iter().find(|(n, _)| *n == name).map(|(_, v)| *v)
    }

    /// Direction from the model to the camera.
    fn eye(self) -> V3 {
        linalg::normalize(match self {
            View::Front => [0.0, -1.0, 0.15],
            View::Back => [0.0, 1.0, 0.15],
            View::Left => [-1.0, 0.0, 0.15],
            View::Right => [1.0, 0.0, 0.15],
            View::Top => [0.0, -0.02, 1.0],
            View::Bottom => [0.0, -0.02, -1.0],
            View::FrontLeft => [-0.7, -0.7, 0.5],
            View::BackRight => [0.7, 0.7, 0.5],
        })
    }
}

const GROUND: [u8; 3] = [38, 36, 35];
const CLAY: [f64; 3] = [222.0, 178.0, 140.0];
/// Sides of a surface that is seen from the inside.
const INSIDE: [f64; 3] = [70.0, 110.0, 170.0];

struct Canvas {
    size: usize,
    depth: Vec<f64>,
    color: Vec<[u8; 3]>,
}

impl Canvas {
    fn put(&mut self, x: i64, y: i64, depth: f64, color: [u8; 3]) {
        if x < 0 || y < 0 || x >= self.size as i64 || y >= self.size as i64 {
            return;
        }
        let i = y as usize * self.size + x as usize;
        if depth > self.depth[i] {
            self.depth[i] = depth;
            self.color[i] = color;
        }
    }
}

fn wide(p: [f32; 3]) -> V3 {
    p.map(f64::from)
}

/// Draws one view with parallel projection, `size` pixels wide and high.
fn draw(mesh: &Mesh, view: View, size: usize, colors: bool) -> Canvas {
    let mut canvas = Canvas { size, depth: vec![f64::NEG_INFINITY; size * size], color: vec![GROUND; size * size] };
    let toward = view.eye();
    let right = linalg::normalize(linalg::cross([0.0, 0.0, 1.0], toward));
    let up = linalg::cross(toward, right);
    let flat: Vec<V3> = mesh.positions.iter().map(|&p| {
        let p = wide(p);
        [linalg::dot(p, right), linalg::dot(p, up), linalg::dot(p, toward)]
    }).collect();
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in &flat {
        for a in 0..2 {
            lo[a] = lo[a].min(p[a]);
            hi[a] = hi[a].max(p[a]);
        }
    }
    let span = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(1e-9);
    let scale = size as f64 * 0.92 / span;
    let middle = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
    let half = size as f64 / 2.0;
    let on: Vec<[f64; 3]> = flat.iter().map(|p| [half + (p[0] - middle[0]) * scale, half - (p[1] - middle[1]) * scale, p[2]]).collect();
    let light = linalg::normalize(linalg::add(toward, linalg::add(linalg::scale(up, 0.6), linalg::scale(right, -0.5))));
    let tint = |i: usize| mesh.colors.as_ref().filter(|_| colors).map_or(CLAY, |c| c[i].map(f64::from));
    let shade = |base: V3, n: V3| {
        let (base, n) = if linalg::dot(n, toward) < 0.0 { (INSIDE, linalg::scale(n, -1.0)) } else { (base, n) };
        let level = 0.28 + 0.72 * linalg::dot(n, light).max(0.0);
        base.map(|c| (c * level).round().clamp(0.0, 255.0) as u8)
    };
    let normals = mesh.normals.as_ref().filter(|n| n.len() == mesh.positions.len());
    if mesh.faces.is_empty() {
        let spot = ((mesh.positions.len() as f64).sqrt().recip() * size as f64 * 1.6).ceil().clamp(1.0, 7.0) as i64;
        for (i, p) in on.iter().enumerate() {
            let color = shade(tint(i), normals.map_or(toward, |n| wide(n[i])));
            for dy in 0..spot {
                for dx in 0..spot {
                    canvas.put(p[0] as i64 + dx - spot / 2, p[1] as i64 + dy - spot / 2, p[2], color);
                }
            }
        }
        return canvas;
    }
    for face in &mesh.faces {
        let id = face.map(|i| i as usize);
        let [a, b, c] = id.map(|i| on[i]);
        let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if area.abs() < 1e-12 {
            continue;
        }
        let own = linalg::normalize(linalg::cross(
            linalg::sub(wide(mesh.positions[id[1]]), wide(mesh.positions[id[0]])),
            linalg::sub(wide(mesh.positions[id[2]]), wide(mesh.positions[id[0]])),
        ));
        let range = |axis: usize| {
            let v = [a[axis], b[axis], c[axis]];
            let low = v.iter().copied().fold(f64::INFINITY, f64::min).floor().max(0.0) as i64;
            (low, v.iter().copied().fold(f64::NEG_INFINITY, f64::max).ceil().min(size as f64) as i64)
        };
        let ((x0, x1), (y0, y1)) = (range(0), range(1));
        for y in y0..y1 {
            for x in x0..x1 {
                let (px, py) = (x as f64 + 0.5, y as f64 + 0.5);
                let u = ((b[0] - px) * (c[1] - py) - (b[1] - py) * (c[0] - px)) / area;
                let v = ((c[0] - px) * (a[1] - py) - (c[1] - py) * (a[0] - px)) / area;
                let w = 1.0 - u - v;
                if u < -1e-9 || v < -1e-9 || w < -1e-9 {
                    continue;
                }
                let mix = |f: &dyn Fn(usize) -> V3| -> V3 {
                    let (p, q, r) = (f(id[0]), f(id[1]), f(id[2]));
                    std::array::from_fn(|k| u * p[k] + v * q[k] + w * r[k])
                };
                // The face decides which side is seen, the corners how it is lit.
                let mut n = normals.map_or(own, |n| linalg::normalize(mix(&|i| wide(n[i]))));
                if linalg::dot(own, toward) * linalg::dot(n, toward) < 0.0 {
                    n = own;
                }
                canvas.put(x, y, u * a[2] + v * b[2] + w * c[2], shade(mix(&tint), n));
            }
        }
    }
    canvas
}

/// Pictures of the model from the given sides on one sheet, up to four across.
/// `size` is the side of each picture in pixels, `colors` shows scanned colors.
pub fn sheet(mesh: &Mesh, views: &[View], size: usize, colors: bool) -> Result<Image, String> {
    if views.is_empty() || views.len() > 8 {
        return Err("choose one to eight views".into());
    }
    if !(64..=1024).contains(&size) {
        return Err("the picture size must be between 64 and 1024".into());
    }
    if mesh.positions.is_empty() || mesh.positions.iter().flatten().any(|v| !v.is_finite()) {
        return Err("the model is empty or damaged".into());
    }
    let across = views.len().min(if views.len() == 4 { 2 } else { 4 });
    let down = views.len().div_ceil(across);
    let (width, height) = (across * size, down * size);
    let mut data = GROUND.repeat(width * height);
    for (n, &view) in views.iter().enumerate() {
        let canvas = draw(mesh, view, size, colors);
        let (left, top) = (n % across * size, n / across * size);
        for (y, row) in canvas.color.chunks_exact(size).enumerate() {
            let start = ((top + y) * width + left) * 3;
            data[start..start + size * 3].copy_from_slice(row.as_flattened());
        }
    }
    Ok(Image { width, height, channels: 3, maxval: 255, samples: data.into_iter().map(u16::from).collect() })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_box_fills_its_picture_and_shows_its_inside() {
        let p = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 0.0, 10.0], [0.0, 0.0, 10.0]];
        let mesh = Mesh { positions: p.to_vec(), faces: vec![[0, 1, 2], [0, 2, 3]], ..Mesh::default() };
        let picture = |view| sheet(&mesh, &[view], 100, false).unwrap();
        let at = |img: &Image, x: usize, y: usize| -> Vec<u16> { img.samples[(y * 100 + x) * 3..][..3].to_vec() };
        let (front, back) = (picture(View::Front), picture(View::Back));
        assert_eq!((front.width, front.height), (100, 100));
        assert_eq!(at(&front, 1, 1), [38, 36, 35]);
        assert!(at(&front, 50, 50)[0] > 150, "{:?}", at(&front, 50, 50));
        assert!(at(&back, 50, 50)[2] > at(&back, 50, 50)[0]);
        assert_eq!(sheet(&mesh, &[View::Front; 5], 64, false).unwrap().width, 256);
        assert!(sheet(&mesh, &[], 100, false).is_err());
    }
}

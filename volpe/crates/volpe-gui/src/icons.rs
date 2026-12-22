//! Icon set drawn for Volpe Studio as strokes on a 24 x 24 grid.

use eframe::egui::{Color32, Painter, Pos2, Rect, Shape, Stroke, pos2};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Icon {
    Fit, Select, Through, Lasso, Rectangle, Polygon, Ellipse, Connected, Sphere,
    Clip, Trash, Move, Ruler, Surface, Angle, Path, Area, Volume, Dimensions, Texture, Keyboard,
    Undo, Redo, Sliders, Light, Layers, Align, Level, Import, Export, Copy, Eye, EyeOff,
    Link, Unlink, Minimize, Maximize, Close, House, Book,
}

pub fn paint(painter: &Painter, icon: Icon, rect: Rect, color: Color32) {
    let k = rect.width() / 24.0;
    let at = |x: f32, y: f32| pos2(rect.min.x + x * k, rect.min.y + y * k);
    let stroke = Stroke::new((1.9 * k).max(1.2), color);
    let line = |pts: &[(f32, f32)]| {
        painter.add(Shape::line(pts.iter().map(|&(x, y)| at(x, y)).collect(), stroke));
    };
    let closed = |pts: &[(f32, f32)]| {
        painter.add(Shape::closed_line(pts.iter().map(|&(x, y)| at(x, y)).collect(), stroke));
    };
    let ring = |x: f32, y: f32, r: f32| {
        painter.circle_stroke(at(x, y), r * k, stroke);
    };
    let dot = |x: f32, y: f32, r: f32| {
        painter.circle_filled(at(x, y), r * k, color);
    };
    let arc = |x: f32, y: f32, rx: f32, ry: f32, from: f32, to: f32| -> Vec<Pos2> {
        (0..=24).map(|i| {
            let a = (from + (to - from) * i as f32 / 24.0).to_radians();
            at(x + rx * a.cos(), y + ry * a.sin())
        }).collect()
    };
    let curve = |pts: Vec<Pos2>| {
        painter.add(Shape::line(pts, stroke));
    };
    let dashed = |pts: Vec<Pos2>| {
        painter.extend(Shape::dashed_line(&pts, stroke, 3.0 * k, 2.4 * k));
    };
    match icon {
        Icon::Fit => {
            ring(12.0, 12.0, 4.0);
            for (x, y, dx, dy) in [(2.0, 2.0, 1.0, 1.0), (22.0, 2.0, -1.0, 1.0), (2.0, 22.0, 1.0, -1.0), (22.0, 22.0, -1.0, -1.0)] {
                line(&[(x, y + 6.0 * dy), (x, y), (x + 6.0 * dx, y)]);
            }
        }
        Icon::Select => closed(&[(5.0, 3.0), (19.0, 12.0), (12.5, 13.5), (9.0, 20.0)]),
        Icon::Through => {
            closed(&[(3.0, 6.0), (10.0, 3.0), (10.0, 18.0), (3.0, 21.0)]);
            closed(&[(14.0, 6.0), (21.0, 3.0), (21.0, 18.0), (14.0, 21.0)]);
            line(&[(0.5, 12.0), (23.5, 12.0)]);
        }
        Icon::Lasso => {
            dashed(arc(12.0, 9.5, 9.5, 6.5, 110.0, 430.0));
            line(&[(8.5, 15.5), (7.0, 19.0), (10.0, 22.0)]);
        }
        Icon::Rectangle => dashed([(3.0, 5.0), (21.0, 5.0), (21.0, 19.0), (3.0, 19.0), (3.0, 5.0)].map(|(x, y)| at(x, y)).to_vec()),
        Icon::Polygon => {
            let p = [(4.0, 8.0), (13.0, 3.0), (21.0, 11.0), (16.0, 20.0), (6.0, 19.0)];
            closed(&p);
            p.iter().for_each(|&(x, y)| dot(x, y, 2.0));
        }
        Icon::Ellipse => dashed(arc(12.0, 12.0, 10.0, 7.0, 0.0, 360.0)),
        Icon::Connected => {
            for (a, b) in [((5.0, 6.0), (18.0, 5.0)), ((18.0, 5.0), (19.0, 18.0)), ((5.0, 6.0), (8.0, 18.0)), ((8.0, 18.0), (19.0, 18.0))] {
                line(&[a, b]);
            }
            for (x, y) in [(5.0, 6.0), (18.0, 5.0), (19.0, 18.0), (8.0, 18.0)] {
                dot(x, y, 2.8);
            }
        }
        Icon::Sphere => {
            ring(12.0, 12.0, 9.5);
            curve(arc(12.0, 12.0, 9.5, 3.5, 0.0, 180.0));
        }
        Icon::Clip => {
            closed(&[(4.0, 14.0), (12.0, 10.0), (20.0, 14.0), (12.0, 18.0)]);
            line(&[(12.0, 10.0), (12.0, 2.0)]);
            line(&[(8.5, 5.0), (12.0, 1.5), (15.5, 5.0)]);
            line(&[(4.0, 18.5), (12.0, 22.5), (20.0, 18.5)]);
        }
        Icon::Trash => {
            line(&[(3.0, 6.0), (21.0, 6.0)]);
            line(&[(9.0, 6.0), (10.0, 2.5), (14.0, 2.5), (15.0, 6.0)]);
            line(&[(5.5, 6.0), (7.0, 21.5), (17.0, 21.5), (18.5, 6.0)]);
        }
        Icon::Move => {
            line(&[(12.0, 1.5), (12.0, 22.5)]);
            line(&[(1.5, 12.0), (22.5, 12.0)]);
            for (x, y, dx, dy) in [(12.0, 1.5, 0.0, 1.0), (12.0, 22.5, 0.0, -1.0), (1.5, 12.0, 1.0, 0.0), (22.5, 12.0, -1.0, 0.0)] {
                line(&[(x + 3.0 * (dx + dy), y + 3.0 * (dy + dx)), (x, y), (x + 3.0 * (dx - dy), y + 3.0 * (dy - dx))]);
            }
        }
        Icon::Ruler => {
            closed(&[(2.0, 8.0), (22.0, 8.0), (22.0, 16.5), (2.0, 16.5)]);
            for x in [6.0, 10.0, 14.0, 18.0] {
                line(&[(x, 8.0), (x, 12.0)]);
            }
        }
        Icon::Surface => {
            curve(arc(12.0, 20.0, 9.5, 14.0, 180.0, 360.0));
            dot(2.5, 20.0, 2.4);
            dot(21.5, 20.0, 2.4);
        }
        Icon::Angle => {
            line(&[(20.0, 4.0), (3.0, 20.0), (22.0, 20.0)]);
            curve(arc(3.0, 20.0, 10.0, 10.0, -43.0, 0.0));
        }
        Icon::Path => {
            line(&[(3.0, 19.0), (9.0, 7.0), (15.0, 16.0), (21.0, 4.0)]);
            for (x, y) in [(3.0, 19.0), (9.0, 7.0), (15.0, 16.0), (21.0, 4.0)] {
                dot(x, y, 2.2);
            }
        }
        Icon::Area => {
            closed(&[(3.0, 5.0), (20.0, 3.0), (21.0, 20.0), (5.0, 21.0)]);
            line(&[(5.0, 15.0), (14.0, 4.0)]);
            line(&[(8.0, 20.0), (20.0, 7.0)]);
        }
        Icon::Volume | Icon::Layers => {
            let lift = if icon == Icon::Volume { 0.0 } else { 2.0 };
            closed(&[(12.0, 2.0), (21.0, 7.0), (12.0, 12.0 - lift), (3.0, 7.0)]);
            if icon == Icon::Volume {
                line(&[(3.0, 7.0), (3.0, 17.0), (12.0, 22.0), (21.0, 17.0), (21.0, 7.0)]);
                line(&[(12.0, 12.0), (12.0, 22.0)]);
            } else {
                line(&[(3.0, 12.0), (12.0, 16.0), (21.0, 12.0)]);
                line(&[(3.0, 17.0), (12.0, 21.5), (21.0, 17.0)]);
            }
        }
        Icon::Dimensions => {
            closed(&[(8.0, 3.0), (21.0, 3.0), (21.0, 16.0), (8.0, 16.0)]);
            line(&[(3.0, 3.0), (3.0, 16.0)]);
            line(&[(8.0, 21.0), (21.0, 21.0)]);
            for (x, y) in [(3.0, 3.0), (3.0, 16.0)] {
                line(&[(x - 1.8, y), (x + 1.8, y)]);
            }
            for (x, y) in [(8.0, 21.0), (21.0, 21.0)] {
                line(&[(x, y - 1.8), (x, y + 1.8)]);
            }
        }
        Icon::Texture => {
            closed(&[(3.0, 4.0), (21.0, 4.0), (21.0, 20.0), (3.0, 20.0)]);
            ring(8.5, 9.0, 1.8);
            line(&[(3.5, 18.0), (10.0, 12.5), (13.5, 16.0), (17.0, 11.0), (20.5, 15.0)]);
        }
        Icon::Keyboard => {
            closed(&[(2.0, 6.0), (22.0, 6.0), (22.0, 18.5), (2.0, 18.5)]);
            for x in [6.0, 10.0, 14.0, 18.0] {
                dot(x, 10.0, 1.1);
            }
            line(&[(7.0, 14.8), (17.0, 14.8)]);
        }
        Icon::Undo | Icon::Redo => {
            let m = |x: f32| if icon == Icon::Undo { x } else { 24.0 - x };
            line(&[(m(8.0), 3.5), (m(3.0), 8.5), (m(8.0), 13.5)]);
            line(&[(m(3.0), 8.5), (m(14.0), 8.5), (m(19.0), 10.5), (m(21.0), 14.5), (m(19.0), 18.5), (m(14.0), 20.5), (m(8.0), 20.5)]);
        }
        Icon::Sliders => {
            for (y, x) in [(5.5, 15.0), (12.0, 8.0), (18.5, 13.0)] {
                line(&[(2.5, y), (x - 2.6, y)]);
                line(&[(x + 2.6, y), (21.5, y)]);
                ring(x, y, 2.5);
            }
        }
        Icon::Light => {
            ring(12.0, 9.5, 6.5);
            line(&[(9.0, 19.0), (15.0, 19.0)]);
            line(&[(10.0, 22.5), (14.0, 22.5)]);
        }
        Icon::Align => {
            curve(arc(9.0, 12.0, 7.0, 7.0, 0.0, 360.0));
            dashed(arc(15.0, 12.0, 7.0, 7.0, 0.0, 360.0));
        }
        Icon::Level => {
            line(&[(2.0, 20.0), (22.0, 20.0)]);
            closed(&[(6.0, 16.0), (18.0, 16.0), (18.0, 5.0), (6.0, 5.0)]);
            line(&[(12.0, 8.0), (12.0, 13.0)]);
        }
        Icon::Import | Icon::Export => {
            line(&[(3.0, 14.0), (3.0, 21.0), (21.0, 21.0), (21.0, 14.0)]);
            line(&[(12.0, 2.5), (12.0, 15.0)]);
            if icon == Icon::Import {
                line(&[(7.0, 10.5), (12.0, 15.5), (17.0, 10.5)]);
            } else {
                line(&[(7.0, 7.0), (12.0, 2.0), (17.0, 7.0)]);
            }
        }
        Icon::Copy => {
            closed(&[(8.0, 8.0), (21.0, 8.0), (21.0, 21.0), (8.0, 21.0)]);
            line(&[(16.0, 4.5), (16.0, 3.0), (3.0, 3.0), (3.0, 16.0), (4.5, 16.0)]);
        }
        Icon::Eye | Icon::EyeOff => {
            curve(arc(12.0, 17.0, 11.5, 10.0, 205.0, 335.0));
            curve(arc(12.0, 7.0, 11.5, 10.0, 25.0, 155.0));
            dot(12.0, 12.0, 2.8);
            if icon == Icon::EyeOff {
                line(&[(4.0, 21.0), (20.0, 3.0)]);
            }
        }
        Icon::Link | Icon::Unlink => {
            closed(&[(2.0, 8.0), (9.0, 8.0), (9.0, 16.0), (2.0, 16.0)]);
            closed(&[(15.0, 8.0), (22.0, 8.0), (22.0, 16.0), (15.0, 16.0)]);
            if icon == Icon::Link {
                line(&[(9.0, 12.0), (15.0, 12.0)]);
            } else {
                line(&[(10.5, 18.5), (13.5, 5.5)]);
            }
        }
        Icon::Minimize => line(&[(4.0, 13.0), (20.0, 13.0)]),
        Icon::Maximize => closed(&[(4.5, 4.5), (19.5, 4.5), (19.5, 19.5), (4.5, 19.5)]),
        Icon::Close => {
            line(&[(5.0, 5.0), (19.0, 19.0)]);
            line(&[(19.0, 5.0), (5.0, 19.0)]);
        }
        Icon::House => {
            line(&[(2.0, 12.0), (12.0, 3.0), (22.0, 12.0)]);
            line(&[(5.0, 10.0), (5.0, 21.0), (19.0, 21.0), (19.0, 10.0)]);
        }
        Icon::Book => {
            closed(&[(12.0, 6.0), (12.0, 20.0), (3.0, 18.0), (3.0, 4.0)]);
            closed(&[(12.0, 6.0), (12.0, 20.0), (21.0, 18.0), (21.0, 4.0)]);
        }
    }
}

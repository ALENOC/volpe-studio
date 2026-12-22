//! Software rasterizer: z-buffer, point splats and flat-shaded triangles.

use eframe::egui::{Color32, ColorImage};
use volpe_io::Mesh;

use super::camera::{project, OrbitCamera, Projection};

/// Colors used by the renderer.
#[derive(Debug, Clone, Copy)]
pub struct Palette {
    pub bg: Color32,
    pub point: Color32,
    pub mesh: Color32,
}

/// Point clouds above this size are subsampled for interactive display.
pub const MAX_POINTS: usize = 1_000_000;

/// Background fill style.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Background {
    /// Flat palette background color.
    #[default]
    Solid,
    /// Vertical gradient from the background color (top) to a darker shade.
    Gradient,
}

/// Named scalar color schemes for height / confidence coloring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ColorScheme {
    Gray,
    Jet,
    Hot,
    Cool,
}

/// Maps a scalar `t` in [0, 1] to a color under the given scheme.
pub fn scheme_color(scheme: ColorScheme, t: f32) -> Color32 {
    let t = t.clamp(0.0, 1.0);
    let byte = |v: f32| (v.clamp(0.0, 1.0) * 255.0) as u8;
    match scheme {
        ColorScheme::Gray => {
            let g = byte(t);
            Color32::from_rgb(g, g, g)
        }
        ColorScheme::Hot => Color32::from_rgb(byte(t * 3.0), byte(t * 3.0 - 1.0), byte(t * 3.0 - 2.0)),
        ColorScheme::Cool => Color32::from_rgb(byte(t), byte(1.0 - t), 255),
        ColorScheme::Jet => {
            let r = (1.5 - (4.0 * t - 3.0).abs()).clamp(0.0, 1.0);
            let g = (1.5 - (4.0 * t - 2.0).abs()).clamp(0.0, 1.0);
            let b = (1.5 - (4.0 * t - 1.0).abs()).clamp(0.0, 1.0);
            Color32::from_rgb(byte(r), byte(g), byte(b))
        }
    }
}

/// Recolors a mesh's vertices by normalized height (z) under a scheme.
pub fn color_by_height(mesh: &Mesh, scheme: ColorScheme) -> Mesh {
    let mut out = mesh.clone();
    if mesh.positions.is_empty() {
        return out;
    }
    let mut lo = f32::MAX;
    let mut hi = f32::MIN;
    for p in &mesh.positions {
        lo = lo.min(p[2]);
        hi = hi.max(p[2]);
    }
    let span = (hi - lo).max(1e-9);
    out.colors = Some(mesh.positions.iter().map(|p| {
        let c = scheme_color(scheme, (p[2] - lo) / span);
        [c.r(), c.g(), c.b()]
    }).collect());
    out
}

/// A square grid of thin lines on the z = 0 plane, from -extent to +extent.
/// `step` is the cell size, `line_width` the thickness of each line.
pub fn grid_mesh(extent: f32, step: f32, line_width: f32) -> Mesh {
    let mut positions = Vec::new();
    let mut faces = Vec::new();
    let step = step.max(1e-6);
    let hw = (line_width * 0.5).max(1e-6);
    let n = (extent / step).floor() as i32;
    let mut quad = |a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3]| {
        let i = positions.len() as u32;
        positions.extend_from_slice(&[a, b, c, d]);
        faces.push([i, i + 1, i + 2]);
        faces.push([i, i + 2, i + 3]);
    };
    for k in -n..=n {
        let c = k as f32 * step;
        if c.abs() > extent {
            continue;
        }
        // line parallel to x at y = c
        quad([-extent, c - hw, 0.0], [extent, c - hw, 0.0], [extent, c + hw, 0.0], [-extent, c + hw, 0.0]);
        // line parallel to y at x = c
        quad([c - hw, -extent, 0.0], [c + hw, -extent, 0.0], [c + hw, extent, 0.0], [c - hw, extent, 0.0]);
    }
    Mesh { positions, faces, ..Default::default() }
}

/// Combines two meshes into one, offsetting the second mesh's face indices.
/// When either mesh has vertex colors the result is fully colored; vertices
/// without a color default to white.
/// Colored XYZ axes actor: three thin arms of length `len` and square
/// cross-section `width` along +X (red), +Y (green) and +Z (blue) from the
/// origin. Merged into the scene as an orientation reference.
pub fn axes_mesh(len: f32, width: f32) -> Mesh {
    let mut positions = Vec::new();
    let mut faces = Vec::new();
    let mut colors = Vec::new();
    let hw = (width * 0.5).max(1e-6);
    let len = len.max(1e-6);
    let mut arm = |min: [f32; 3], max: [f32; 3], col: [u8; 3]| {
        let i = positions.len() as u32;
        positions.extend_from_slice(&[
            [min[0], min[1], min[2]], [max[0], min[1], min[2]],
            [max[0], max[1], min[2]], [min[0], max[1], min[2]],
            [min[0], min[1], max[2]], [max[0], min[1], max[2]],
            [max[0], max[1], max[2]], [min[0], max[1], max[2]],
        ]);
        for _ in 0..8 {
            colors.push(col);
        }
        let quad = |a: u32, b: u32, c: u32, d: u32| [[a, b, c], [a, c, d]];
        for f in [
            quad(i, i + 1, i + 2, i + 3),
            quad(i + 4, i + 7, i + 6, i + 5),
            quad(i, i + 4, i + 5, i + 1),
            quad(i + 2, i + 6, i + 7, i + 3),
            quad(i, i + 3, i + 7, i + 4),
            quad(i + 1, i + 5, i + 6, i + 2),
        ] {
            faces.extend_from_slice(&f);
        }
    };
    arm([0.0, -hw, -hw], [len, hw, hw], [220, 60, 60]);
    arm([-hw, 0.0, -hw], [hw, len, hw], [60, 200, 60]);
    arm([-hw, -hw, 0.0], [hw, hw, len], [70, 110, 230]);
    Mesh { positions, faces, colors: Some(colors), ..Default::default() }
}

/// Polygon display mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DisplayMode {
    Points,
    Wireframe,
    #[default]
    Face,
    FaceEdge,
}

/// Surface shading model for triangle faces.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ShadingMode {
    #[default]
    Flat,
    Smooth,
}

/// Optional renderer settings.
#[derive(Debug, Clone, Copy)]
pub struct RenderOptions {
    /// Side length in pixels of a point splat (>= 1).
    pub point_size: usize,
    /// Background fill style.
    pub background: Background,
    /// Draw point splats as filled discs instead of squares.
    pub spheres: bool,
    /// Polygon / point display style.
    pub display: DisplayMode,
    /// Flat or Gouraud smooth shading.
    pub shading: ShadingMode,
    /// Edge color in Wireframe / FaceEdge mode.
    pub edge_color: Color32,
    /// Cull triangles facing away from the camera.
    pub backface_cull: bool,
    /// Direction towards the viewer: lights the model from the camera with a soft highlight.
    pub headlight: Option<[f32; 3]>,
    /// Color of the inner side of uncolored surfaces, so that open areas stand out.
    pub inner: Option<Color32>,
}

impl Default for RenderOptions {
    fn default() -> Self {
        RenderOptions {
            point_size: 2,
            background: Background::Solid,
            spheres: false,
            display: DisplayMode::Face,
            shading: ShadingMode::Flat,
            edge_color: Color32::from_rgb(55, 60, 70),
            backface_cull: false,
            headlight: None,
            inner: None,
        }
    }
}

/// A simple RGB texture sampled by UV during mesh rasterization.
#[derive(Debug, Clone)]
pub struct Texture {
    pub width: usize,
    pub height: usize,
    /// Row-major RGB pixels, `width * height` entries.
    pub pixels: Vec<[u8; 3]>,
}

impl Texture {
    pub fn from_atlas(image: volpe_mesh::texture::Image) -> Self {
        Self {
            width: image.width,
            height: image.height,
            pixels: image.rgb.chunks_exact(3).map(|p| [p[0], p[1], p[2]]).collect(),
        }
    }

    pub fn to_atlas(&self) -> volpe_mesh::texture::Image {
        volpe_mesh::texture::Image {
            width: self.width,
            height: self.height,
            rgb: self.pixels.iter().flatten().copied().collect(),
        }
    }

    /// Nearest-neighbor sample at `(u, v)` in [0, 1]; v = 0 is the bottom row.
    /// Out-of-range coordinates clamp to the edge. Empty textures yield white.
    pub fn sample(&self, u: f32, v: f32) -> [u8; 3] {
        if self.width == 0 || self.height == 0 || self.pixels.is_empty() {
            return [255, 255, 255];
        }
        let x = (u.clamp(0.0, 1.0) * (self.width - 1) as f32).round() as usize;
        let y = ((1.0 - v).clamp(0.0, 1.0) * (self.height - 1) as f32).round() as usize;
        self.pixels[(y * self.width + x).min(self.pixels.len() - 1)]
    }
}

/// Level-of-detail display mesh: keeps `mesh` when it already has at most
/// `max_faces` triangles, otherwise quadric-decimates down to that budget.
pub fn lod(mesh: &Mesh, max_faces: usize) -> Mesh {
    if mesh.faces.len() <= max_faces.max(1) {
        return mesh.clone();
    }
    volpe_mesh::simplify::quadric(mesh, max_faces.max(1))
}

/// Subsamples a point cloud to at most `max_points` evenly distributed vertices.
pub fn lod_cloud(mesh: &Mesh, max_points: usize) -> Mesh {
    let cap = max_points.max(1);
    if mesh.positions.len() <= cap {
        return mesh.clone();
    }
    let step = (mesh.positions.len() / cap).max(1);
    let mut positions = Vec::with_capacity(mesh.positions.len() / step + 1);
    let mut normals = mesh.normals.as_ref().map(|_| Vec::new());
    let mut colors = mesh.colors.as_ref().map(|_| Vec::new());
    let mut i = 0;
    while i < mesh.positions.len() {
        positions.push(mesh.positions[i]);
        if let (Some(dst), Some(src)) = (&mut normals, &mesh.normals) {
            if let Some(&n) = src.get(i) {
                dst.push(n);
            }
        }
        if let (Some(dst), Some(src)) = (&mut colors, &mesh.colors) {
            if let Some(&c) = src.get(i) {
                dst.push(c);
            }
        }
        i += step;
    }
    Mesh { positions, normals, colors, ..Default::default() }
}

/// Standard view directions for multi-view layouts and camera snapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ViewDir {
    Front,
    Back,
    Left,
    Right,
    Top,
    Bottom,
    Iso,
}

impl ViewDir {
    /// Orbit yaw/pitch (radians) looking from this direction toward the target.
    pub fn angles(self) -> (f32, f32) {
        let d = std::f32::consts::PI / 180.0;
        match self {
            ViewDir::Front => (-90.0 * d, 0.0),
            ViewDir::Back => (90.0 * d, 0.0),
            ViewDir::Right => (0.0, 0.0),
            ViewDir::Left => (180.0 * d, 0.0),
            ViewDir::Top => (0.0, 89.0 * d),
            ViewDir::Bottom => (0.0, -89.0 * d),
            ViewDir::Iso => (45.0 * d, 30.0 * d),
        }
    }
}

/// Copy of `base` aimed along a standard direction, keeping its target,
/// distance, field of view and projection mode.
pub fn view_camera(base: &OrbitCamera, dir: ViewDir) -> OrbitCamera {
    let (yaw, pitch) = dir.angles();
    OrbitCamera { yaw, pitch, ..*base }
}

fn edge(ax: f32, ay: f32, bx: f32, by: f32, px: f32, py: f32) -> f32 {
    (bx - ax) * (py - ay) - (by - ay) * (px - ax)
}

fn shade(base: Color32, light: f32) -> Color32 {
    let f = 0.35 + 0.65 * light;
    Color32::from_rgb(
        (base.r() as f32 * f) as u8,
        (base.g() as f32 * f) as u8,
        (base.b() as f32 * f) as u8,
    )
}

/// Renders with explicit options (point size, background style).
pub fn render_with(mesh: &Mesh, cam: &OrbitCamera, width: usize, height: usize, pal: &Palette, opts: &RenderOptions) -> ColorImage {
    render_layers(&[(mesh, None)], cam, width, height, pal, opts)
}

/// Renders a mesh with a texture sampled at interpolated vertex UVs. Faces
/// without UVs fall back to vertex colors / palette. Points ignore the texture.
#[cfg(test)]
fn render_textured(mesh: &Mesh, cam: &OrbitCamera, width: usize, height: usize, pal: &Palette, opts: &RenderOptions, tex: &Texture) -> ColorImage {
    render_layers(&[(mesh, Some(tex))], cam, width, height, pal, opts)
}

/// Renders independent meshes and point clouds with one depth buffer.
pub fn render_layers(layers: &[(&Mesh, Option<&Texture>)], cam: &OrbitCamera, width: usize, height: usize, pal: &Palette, opts: &RenderOptions) -> ColorImage {
    render_layers_with_lines(layers, &[], cam, width, height, pal, opts)
}

/// A 3D line segment rendered with z-buffering on top of scene layers.
#[derive(Debug, Clone, Copy)]
pub struct Line3D {
    pub a: [f32; 3],
    pub b: [f32; 3],
    pub color: Color32,
}

/// Renders independent meshes, point clouds, and 3D overlay line segments into one z-buffered image.
pub fn render_layers_with_lines(
    layers: &[(&Mesh, Option<&Texture>)],
    lines: &[Line3D],
    cam: &OrbitCamera,
    width: usize,
    height: usize,
    pal: &Palette,
    opts: &RenderOptions,
) -> ColorImage {
    render_scene(layers, &[], lines, cam, width, height, pal, opts)
}

/// Same as `render_layers_with_lines`, with one display color per layer. A layer
/// past the end of `tints` uses the palette; vertex colors and textures win over tints.
#[allow(clippy::too_many_arguments)]
pub fn render_scene(
    layers: &[(&Mesh, Option<&Texture>)],
    tints: &[Color32],
    lines: &[Line3D],
    cam: &OrbitCamera,
    width: usize,
    height: usize,
    pal: &Palette,
    opts: &RenderOptions,
) -> ColorImage {
    let n = width * height;
    let mut color = vec![pal.bg; n];
    if opts.background == Background::Gradient && height > 0 {
        let dark = Color32::from_rgb(pal.bg.r() / 2, pal.bg.g() / 2, pal.bg.b() / 2);
        for y in 0..height {
            let t = y as f32 / (height - 1).max(1) as f32;
            let c = Color32::from_rgb(
                (pal.bg.r() as f32 * (1.0 - t) + dark.r() as f32 * t) as u8,
                (pal.bg.g() as f32 * (1.0 - t) + dark.g() as f32 * t) as u8,
                (pal.bg.b() as f32 * (1.0 - t) + dark.b() as f32 * t) as u8,
            );
            for x in 0..width {
                color[y * width + x] = c;
            }
        }
    }
    if width == 0 || height == 0 {
        return ColorImage::new([width, height], color);
    }
    let mut zbuf = vec![f32::INFINITY; n];
    let vp = cam.view_proj(width as f32 / height as f32);
    for (i, &(mesh, texture)) in layers.iter().enumerate() {
        let target = Target { depth: &mut zbuf, color: Some(&mut color), items: None, active: false };
        let pal = tints.get(i).map_or(*pal, |&tint| Palette { point: tint, mesh: tint, ..*pal });
        draw_layer(mesh, texture, &vp, [width, height], &pal, opts, target);
    }
    for line in lines {
        draw_line_clip(&vp, [width, height], line.a, line.b, line.color, &mut zbuf, Some(&mut color), -2e-4);
    }
    ColorImage::new([width, height], color)
}

struct Target<'a> {
    depth: &'a mut [f32],
    color: Option<&'a mut [Color32]>,
    items: Option<&'a mut [usize]>,
    active: bool,
}

impl Target<'_> {
    fn write(&mut self, pixel: usize, depth: f32, index: usize, color: impl FnOnce() -> Color32) {
        if depth < self.depth[pixel] {
            self.depth[pixel] = depth;
            if let Some(colors) = &mut self.color {
                colors[pixel] = color();
            }
            if let Some(items) = &mut self.items {
                items[pixel] = if self.active { index } else { usize::MAX };
            }
        }
    }
}

/// Returns the visible face (or point for a cloud) of the active layer at
/// each pixel. Geometry in any other visible layer can occlude the pick.
pub fn visible_items(
    layers: &[(&Mesh, bool)], cam: &OrbitCamera, width: usize, height: usize, opts: &RenderOptions,
) -> Vec<usize> {
    let mut items = vec![usize::MAX; width * height];
    let mut depth = vec![f32::INFINITY; width * height];
    let vp = cam.view_proj(width as f32 / height as f32);
    let pal = Palette { bg: Color32::BLACK, point: Color32::WHITE, mesh: Color32::WHITE };
    for &(mesh, active) in layers {
        let target = Target { depth: &mut depth, color: None, items: Some(&mut items), active };
        draw_layer(mesh, None, &vp, [width, height], &pal, opts, target);
    }
    items
}

#[derive(Clone, Copy)]
struct ClipVert {
    clip: [f32; 4],
    col: [f32; 3],
    nrm: [f32; 3],
    uv: [f32; 2],
}

fn to_clip(vp: &[[f32; 4]; 4], p: [f32; 3]) -> [f32; 4] {
    [
        vp[0][0] * p[0] + vp[0][1] * p[1] + vp[0][2] * p[2] + vp[0][3],
        vp[1][0] * p[0] + vp[1][1] * p[1] + vp[1][2] * p[2] + vp[1][3],
        vp[2][0] * p[0] + vp[2][1] * p[1] + vp[2][2] * p[2] + vp[2][3],
        vp[3][0] * p[0] + vp[3][1] * p[1] + vp[3][2] * p[2] + vp[3][3],
    ]
}

fn lerp_clip_vert(a: &ClipVert, b: &ClipVert, t: f32) -> ClipVert {
    let mix3 = |x: [f32; 3], y: [f32; 3]| [
        x[0] + (y[0] - x[0]) * t,
        x[1] + (y[1] - x[1]) * t,
        x[2] + (y[2] - x[2]) * t,
    ];
    ClipVert {
        clip: [
            a.clip[0] + (b.clip[0] - a.clip[0]) * t,
            a.clip[1] + (b.clip[1] - a.clip[1]) * t,
            a.clip[2] + (b.clip[2] - a.clip[2]) * t,
            a.clip[3] + (b.clip[3] - a.clip[3]) * t,
        ],
        col: mix3(a.col, b.col),
        nrm: mix3(a.nrm, b.nrm),
        uv: [a.uv[0] + (b.uv[0] - a.uv[0]) * t, a.uv[1] + (b.uv[1] - a.uv[1]) * t],
    }
}

/// Clips polygon against `f(v) >= 0` (Sutherland-Hodgman).
fn clip_poly(poly: &[ClipVert], f: impl Fn(&ClipVert) -> f32) -> Vec<ClipVert> {
    let mut out = Vec::with_capacity(poly.len() + 2);
    if poly.is_empty() {
        return out;
    }
    let mut prev = poly[poly.len() - 1];
    let mut prev_d = f(&prev);
    for &cur in poly {
        let cur_d = f(&cur);
        if (cur_d >= 0.0) != (prev_d >= 0.0) {
            let denom = prev_d - cur_d;
            let t = if denom.abs() > 1e-12 { prev_d / denom } else { 0.5 };
            out.push(lerp_clip_vert(&prev, &cur, t.clamp(0.0, 1.0)));
        }
        if cur_d >= 0.0 {
            out.push(cur);
        }
        prev = cur;
        prev_d = cur_d;
    }
    out
}

fn project_clip(clip: [f32; 4], wf: f32, hf: f32) -> Option<(f32, f32, f32, f32)> {
    let w = clip[3];
    if !w.is_finite() || w <= 1e-6 {
        return None;
    }
    let inv_w = 1.0 / w;
    Some((
        (clip[0] * inv_w * 0.5 + 0.5) * wf,
        (0.5 - clip[1] * inv_w * 0.5) * hf,
        clip[2] * inv_w,
        inv_w,
    ))
}

fn draw_line_clip(
    vp: &[[f32; 4]; 4],
    [width, height]: [usize; 2],
    a: [f32; 3],
    b: [f32; 3],
    col: Color32,
    depth: &mut [f32],
    mut color: Option<&mut [Color32]>,
    z_bias: f32,
) {
    let mut ca = to_clip(vp, a);
    let mut cb = to_clip(vp, b);
    let clip_dist = |c: [f32; 4]| (c[2] + c[3]).min(c[3] - 1e-5);
    let mut da = clip_dist(ca);
    let mut db = clip_dist(cb);
    if da < 0.0 && db < 0.0 {
        return;
    }
    if da < 0.0 {
        let denom = da - db;
        let t = if denom.abs() > 1e-12 { (da / denom).clamp(0.0, 1.0) } else { 0.5 };
        ca = [
            ca[0] + (cb[0] - ca[0]) * t,
            ca[1] + (cb[1] - ca[1]) * t,
            ca[2] + (cb[2] - ca[2]) * t,
            ca[3] + (cb[3] - ca[3]) * t,
        ];
        da = 0.0;
    } else if db < 0.0 {
        let denom = da - db;
        let t = if denom.abs() > 1e-12 { (da / denom).clamp(0.0, 1.0) } else { 0.5 };
        cb = [
            ca[0] + (cb[0] - ca[0]) * t,
            ca[1] + (cb[1] - ca[1]) * t,
            ca[2] + (cb[2] - ca[2]) * t,
            ca[3] + (cb[3] - ca[3]) * t,
        ];
        db = 0.0;
    }
    let _ = (da, db);
    let Some((ax, ay, az, _)) = project_clip(ca, width as f32, height as f32) else { return };
    let Some((bx, by, bz, _)) = project_clip(cb, width as f32, height as f32) else { return };
    let dx = bx - ax;
    let dy = by - ay;
    let steps = dx.abs().max(dy.abs()).ceil().clamp(1.0, 8192.0) as i32;
    for s in 0..=steps {
        let t = s as f32 / steps as f32;
        let px = (ax + dx * t).floor() as i32;
        let py = (ay + dy * t).floor() as i32;
        if px >= 0 && py >= 0 && (px as usize) < width && (py as usize) < height {
            let idx = py as usize * width + px as usize;
            let z = az + (bz - az) * t + z_bias;
            if z < depth[idx] {
                depth[idx] = z;
                if let Some(buf) = &mut color {
                    buf[idx] = col;
                }
            }
        }
    }
}

fn smooth_normals(mesh: &Mesh) -> Vec<[f32; 3]> {
    if let Some(n) = &mesh.normals {
        if n.len() == mesh.positions.len() {
            return n.clone();
        }
    }
    let mut acc = vec![[0.0f32; 3]; mesh.positions.len()];
    for f in &mesh.faces {
        let (ia, ib, ic) = (f[0] as usize, f[1] as usize, f[2] as usize);
        if ia >= mesh.positions.len() || ib >= mesh.positions.len() || ic >= mesh.positions.len() {
            continue;
        }
        let (pa, pb, pc) = (mesh.positions[ia], mesh.positions[ib], mesh.positions[ic]);
        let e1 = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
        let e2 = [pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]];
        let nrm = [
            e1[1] * e2[2] - e1[2] * e2[1],
            e1[2] * e2[0] - e1[0] * e2[2],
            e1[0] * e2[1] - e1[1] * e2[0],
        ];
        for idx in [ia, ib, ic] {
            acc[idx][0] += nrm[0];
            acc[idx][1] += nrm[1];
            acc[idx][2] += nrm[2];
        }
    }
    for n in &mut acc {
        let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if l > 1e-12 {
            n[0] /= l;
            n[1] /= l;
            n[2] /= l;
        } else {
            *n = [0.0, 0.0, 1.0];
        }
    }
    acc
}

fn draw_layer(
    mesh: &Mesh,
    tex: Option<&Texture>,
    vp: &[[f32; 4]; 4],
    [width, height]: [usize; 2],
    pal: &Palette,
    opts: &RenderOptions,
    mut target: Target<'_>,
) {
    let (wf, hf) = (width as f32, height as f32);
    let ps = opts.point_size.max(1) as i32;
    let pick_pass = target.items.is_some();

    if mesh.faces.is_empty() || (!pick_pass && opts.display == DisplayMode::Points) {
        let step = (mesh.positions.len() / MAX_POINTS).max(1);
        let mut i = 0;
        while i < mesh.positions.len() {
            if let Some((x, y, z)) = project(vp, mesh.positions[i], wf, hf) {
                let c = match &mesh.colors {
                    Some(cs) if i < cs.len() => Color32::from_rgb(cs[i][0], cs[i][1], cs[i][2]),
                    _ => pal.point,
                };
                let (xi, yi) = (x as i32, y as i32);
                let half = ps / 2;
                let r = ps as f32 * 0.5;
                for dy in 0..ps {
                    for dx in 0..ps {
                        if opts.spheres {
                            let ox = dx as f32 + 0.5 - r;
                            let oy = dy as f32 + 0.5 - r;
                            if ox * ox + oy * oy > r * r {
                                continue;
                            }
                        }
                        let (px, py) = if opts.spheres { (xi + dx - half, yi + dy - half) } else { (xi + dx, yi + dy) };
                        if px >= 0 && py >= 0 && (px as usize) < width && (py as usize) < height {
                            let idx = py as usize * width + px as usize;
                            target.write(idx, z, i, || c);
                        }
                    }
                }
            }
            i += step;
        }
        return;
    }

    if !pick_pass && opts.display == DisplayMode::Wireframe {
        for f in &mesh.faces {
            let (ia, ib, ic) = (f[0] as usize, f[1] as usize, f[2] as usize);
            if ia >= mesh.positions.len() || ib >= mesh.positions.len() || ic >= mesh.positions.len() {
                continue;
            }
            let (pa, pb, pc) = (mesh.positions[ia], mesh.positions[ib], mesh.positions[ic]);
            let ec = match &mesh.colors {
                Some(cs) if ia < cs.len() => Color32::from_rgb(cs[ia][0], cs[ia][1], cs[ia][2]),
                _ => opts.edge_color,
            };
            draw_line_clip(vp, [width, height], pa, pb, ec, target.depth, target.color.as_deref_mut(), 0.0);
            draw_line_clip(vp, [width, height], pb, pc, ec, target.depth, target.color.as_deref_mut(), 0.0);
            draw_line_clip(vp, [width, height], pc, pa, ec, target.depth, target.color.as_deref_mut(), 0.0);
        }
        return;
    }

    let light = {
        let l = opts.headlight.unwrap_or([0.4f32, 0.3, 1.0]);
        let n = (l[0] * l[0] + l[1] * l[1] + l[2] * l[2]).sqrt();
        [l[0] / n, l[1] / n, l[2] / n]
    };
    let smooth_n = (!pick_pass && opts.shading == ShadingMode::Smooth).then(|| smooth_normals(mesh));
    let vcol = |idx: usize| -> [f32; 3] {
        match &mesh.colors {
            Some(cs) if idx < cs.len() => [cs[idx][0] as f32, cs[idx][1] as f32, cs[idx][2] as f32],
            _ => [pal.mesh.r() as f32, pal.mesh.g() as f32, pal.mesh.b() as f32],
        }
    };
    let vuv = |idx: usize| -> [f32; 2] {
        mesh.uvs.as_ref().and_then(|u| u.get(idx).copied()).unwrap_or([0.0, 0.0])
    };
    let has_uvs = tex.is_some() && mesh.uvs.is_some();
    let inner = opts.inner.filter(|_| mesh.colors.is_none() && !has_uvs);
    let shade = |base: Color32, light: f32| {
        let c = shade(base, light);
        if opts.headlight.is_none() || has_uvs {
            return c;
        }
        let glint = (light.powi(24) * 46.0) as u8;
        Color32::from_rgb(c.r().saturating_add(glint), c.g().saturating_add(glint), c.b().saturating_add(glint))
    };

    for (face_index, f) in mesh.faces.iter().enumerate() {
        let (ia, ib, ic) = (f[0] as usize, f[1] as usize, f[2] as usize);
        if ia >= mesh.positions.len() || ib >= mesh.positions.len() || ic >= mesh.positions.len() {
            continue;
        }
        let (pa, pb, pc) = (mesh.positions[ia], mesh.positions[ib], mesh.positions[ic]);
        let e1 = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
        let e2 = [pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]];
        let face_nrm = [
            e1[1] * e2[2] - e1[2] * e2[1],
            e1[2] * e2[0] - e1[0] * e2[2],
            e1[0] * e2[1] - e1[1] * e2[0],
        ];
        let nl = (face_nrm[0] * face_nrm[0] + face_nrm[1] * face_nrm[1] + face_nrm[2] * face_nrm[2]).sqrt();
        let face_unit = if nl < 1e-12 { [0.0, 0.0, 1.0] } else { [face_nrm[0] / nl, face_nrm[1] / nl, face_nrm[2] / nl] };
        let flat_lambert = if nl < 1e-12 {
            0.5
        } else {
            (face_unit[0] * light[0] + face_unit[1] * light[1] + face_unit[2] * light[2]).abs()
        };
        let vnrm = |idx: usize| -> [f32; 3] {
            smooth_n.as_ref().and_then(|ns| ns.get(idx).copied()).unwrap_or(face_unit)
        };
        let raw_poly = [
            ClipVert { clip: to_clip(vp, pa), col: vcol(ia), nrm: vnrm(ia), uv: vuv(ia) },
            ClipVert { clip: to_clip(vp, pb), col: vcol(ib), nrm: vnrm(ib), uv: vuv(ib) },
            ClipVert { clip: to_clip(vp, pc), col: vcol(ic), nrm: vnrm(ic), uv: vuv(ic) },
        ];
        // Fast path: all vertices safely in front of near plane.
        let fast_inside = raw_poly.iter().all(|v| v.clip[3] >= 1e-4 && v.clip[2] + v.clip[3] >= 0.0);
        let clipped_buf;
        let poly: &[ClipVert] = if fast_inside {
            &raw_poly
        } else if raw_poly.iter().all(|v| v.clip[3] < 1e-5 || v.clip[2] + v.clip[3] < 0.0) {
            continue;
        } else {
            let c1 = clip_poly(&raw_poly, |v| v.clip[3] - 1e-5);
            clipped_buf = clip_poly(&c1, |v| v.clip[2] + v.clip[3]);
            if clipped_buf.len() < 3 {
                continue;
            }
            &clipped_buf
        };

        for tri_i in 1..(poly.len() - 1) {
            let (va, vb, vc) = (&poly[0], &poly[tri_i], &poly[tri_i + 1]);
            let Some((ax, ay, az, iwa)) = project_clip(va.clip, wf, hf) else { continue };
            let Some((bx, by, bz, iwb)) = project_clip(vb.clip, wf, hf) else { continue };
            let Some((cx, cy, cz, iwc)) = project_clip(vc.clip, wf, hf) else { continue };
            let area = edge(ax, ay, bx, by, cx, cy);
            if area.abs() < 1e-6 {
                continue;
            }
            if opts.backface_cull && area >= 0.0 {
                continue;
            }
            let x0 = ax.min(bx).min(cx).floor().max(0.0) as usize;
            let x1 = ax.max(bx).max(cx).ceil().min(wf - 1.0) as usize;
            let y0 = ay.min(by).min(cy).floor().max(0.0) as usize;
            let y1 = ay.max(by).max(cy).ceil().min(hf - 1.0) as usize;
            if x1 < x0 || y1 < y0 {
                continue;
            }
            let inner = inner.filter(|_| area >= 0.0);
            let flat_col = if !has_uvs && smooth_n.is_none() {
                let base = Color32::from_rgb(
                    ((va.col[0] + vb.col[0] + vc.col[0]) / 3.0) as u8,
                    ((va.col[1] + vb.col[1] + vc.col[1]) / 3.0) as u8,
                    ((va.col[2] + vb.col[2] + vc.col[2]) / 3.0) as u8,
                );
                Some(shade(inner.unwrap_or(base), flat_lambert))
            } else {
                None
            };

            for py in y0..=y1 {
                for px in x0..=x1 {
                    let (fx, fy) = (px as f32 + 0.5, py as f32 + 0.5);
                    let w0 = edge(bx, by, cx, cy, fx, fy);
                    let w1 = edge(cx, cy, ax, ay, fx, fy);
                    let w2 = edge(ax, ay, bx, by, fx, fy);
                    let inside = if area > 0.0 {
                        w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0
                    } else {
                        w0 <= 0.0 && w1 <= 0.0 && w2 <= 0.0
                    };
                    if !inside {
                        continue;
                    }
                    let z = (w0 * az + w1 * bz + w2 * cz) / area;
                    let idx = py * width + px;
                    target.write(idx, z, face_index, || {
                        if let Some(c) = flat_col {
                            return c;
                        }
                        let pw0 = w0 * iwa;
                        let pw1 = w1 * iwb;
                        let pw2 = w2 * iwc;
                        let denom = pw0 + pw1 + pw2;
                        let (b0, b1, b2) = if denom.abs() > 1e-12 {
                            (pw0 / denom, pw1 / denom, pw2 / denom)
                        } else {
                            (w0 / area, w1 / area, w2 / area)
                        };
                        let lambert = if smooth_n.is_some() {
                            let nx = b0 * va.nrm[0] + b1 * vb.nrm[0] + b2 * vc.nrm[0];
                            let ny = b0 * va.nrm[1] + b1 * vb.nrm[1] + b2 * vc.nrm[1];
                            let nz = b0 * va.nrm[2] + b1 * vb.nrm[2] + b2 * vc.nrm[2];
                            let l = (nx * nx + ny * ny + nz * nz).sqrt();
                            if l > 1e-12 {
                                ((nx * light[0] + ny * light[1] + nz * light[2]) / l).abs()
                            } else {
                                flat_lambert
                            }
                        } else {
                            flat_lambert
                        };
                        if let (Some(t), true) = (tex, has_uvs) {
                            let u = b0 * va.uv[0] + b1 * vb.uv[0] + b2 * vc.uv[0];
                            let v = b0 * va.uv[1] + b1 * vb.uv[1] + b2 * vc.uv[1];
                            let s = t.sample(u, v);
                            shade(Color32::from_rgb(s[0], s[1], s[2]), lambert)
                        } else {
                            let base = Color32::from_rgb(
                                (b0 * va.col[0] + b1 * vb.col[0] + b2 * vc.col[0]).clamp(0.0, 255.0) as u8,
                                (b0 * va.col[1] + b1 * vb.col[1] + b2 * vc.col[1]).clamp(0.0, 255.0) as u8,
                                (b0 * va.col[2] + b1 * vb.col[2] + b2 * vc.col[2]).clamp(0.0, 255.0) as u8,
                            );
                            shade(inner.unwrap_or(base), lambert)
                        }
                    });
                }
            }
        }
        if !pick_pass && opts.display == DisplayMode::FaceEdge {
            draw_line_clip(vp, [width, height], pa, pb, opts.edge_color, target.depth, target.color.as_deref_mut(), -1e-4);
            draw_line_clip(vp, [width, height], pb, pc, opts.edge_color, target.depth, target.color.as_deref_mut(), -1e-4);
            draw_line_clip(vp, [width, height], pc, pa, opts.edge_color, target.depth, target.color.as_deref_mut(), -1e-4);
        }
    }
}

/// Gutter color between sub-views in a multi-view layout.
const VIEW_SEP: Color32 = Color32::from_rgb(40, 40, 40);

/// Renders the mesh from four standard directions (front, top, right, iso) in a
/// 2x2 layout with a one-pixel gutter, into a `width x height` image. Each
/// sub-view frames the mesh independently.
pub fn four_view(layers: &[(&Mesh, Option<&Texture>)], width: usize, height: usize, pal: &Palette, opts: &RenderOptions) -> ColorImage {
    let cw = (width.saturating_sub(1)) / 2;
    let ch = (height.saturating_sub(1)) / 2;
    let mut out = vec![VIEW_SEP; width * height];
    if cw == 0 || ch == 0 {
        return ColorImage::new([width, height], out);
    }
    let mut lo = [f32::INFINITY; 3];
    let mut hi = [f32::NEG_INFINITY; 3];
    for p in layers.iter().flat_map(|(mesh, _)| &mesh.positions) {
        for axis in 0..3 {
            lo[axis] = lo[axis].min(p[axis]);
            hi[axis] = hi[axis].max(p[axis]);
        }
    }
    for (i, dir) in [ViewDir::Front, ViewDir::Top, ViewDir::Right, ViewDir::Iso].iter().enumerate() {
        let mut cam = view_camera(&OrbitCamera::default(), *dir);
        if lo[0].is_finite() { cam.fit(&[lo, hi]); }
        let sub = render_layers(layers, &cam, cw, ch, pal, opts);
        let ox = (i % 2) * (cw + 1);
        let oy = (i / 2) * (ch + 1);
        for y in 0..ch {
            for x in 0..cw {
                let (dx, dy) = (ox + x, oy + y);
                if dx < width && dy < height {
                    out[dy * width + dx] = sub.pixels[y * cw + x];
                }
            }
        }
    }
    ColorImage::new([width, height], out)
}

/// Pixel positions of the six axis tips of the view-direction widget, each
/// paired with the view direction it snaps to. `size` is the widget edge length.
pub fn gizmo_tips(cam: &OrbitCamera, size: usize) -> [(ViewDir, [f32; 2]); 6] {
    let g = OrbitCamera {
        yaw: cam.yaw,
        pitch: cam.pitch,
        dist: 3.0,
        target: [0.0; 3],
        fov_y: 45.0f32.to_radians(),
        projection: Projection::Orthographic,
    };
    let vp = g.view_proj(1.0);
    let s = size as f32;
    let axes = [
        (ViewDir::Right, [1.0, 0.0, 0.0]),
        (ViewDir::Left, [-1.0, 0.0, 0.0]),
        (ViewDir::Back, [0.0, 1.0, 0.0]),
        (ViewDir::Front, [0.0, -1.0, 0.0]),
        (ViewDir::Top, [0.0, 0.0, 1.0]),
        (ViewDir::Bottom, [0.0, 0.0, -1.0]),
    ];
    let mut out = [(ViewDir::Iso, [0.0; 2]); 6];
    for (i, (dir, p)) in axes.iter().enumerate() {
        let (x, y, _) = project(&vp, *p, s, s).unwrap_or((s * 0.5, s * 0.5, 0.0));
        out[i] = (*dir, [x, y]);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn render(mesh: &Mesh, cam: &OrbitCamera, width: usize, height: usize, pal: &Palette) -> ColorImage {
        render_with(mesh, cam, width, height, pal, &RenderOptions::default())
    }

    fn pal() -> Palette {
        Palette { bg: Color32::BLACK, point: Color32::WHITE, mesh: Color32::from_rgb(200, 100, 50) }
    }

    fn front_camera() -> OrbitCamera {
        OrbitCamera { yaw: 0.0, pitch: 0.0, dist: 100.0, ..Default::default() }
    }

    #[test]
    fn triangle_covers_pixels() {
        let mesh = Mesh {
            positions: vec![[0.0, -20.0, -20.0], [0.0, 20.0, -20.0], [0.0, 0.0, 20.0]],
            faces: vec![[0, 1, 2]],
            ..Default::default()
        };
        let img = render(&mesh, &front_camera(), 100, 100, &pal());
        let covered = img.pixels.iter().filter(|&&c| c != Color32::BLACK).count();
        assert!(covered > 100, "covered {covered}");
    }

    #[test]
    fn zbuffer_keeps_nearer_point() {
        let mesh = Mesh { positions: vec![[-10.0, 0.0, 0.0], [10.0, 0.0, 0.0]], ..Default::default() };
        let p = Palette { bg: Color32::BLACK, point: Color32::RED, mesh: Color32::RED };
        let img = render(&mesh, &front_camera(), 100, 100, &p);
        let center = img.pixels[50 * 100 + 50];
        assert_eq!(center, Color32::RED);
        let mesh2 = Mesh { positions: vec![[10.0, 0.0, 0.0], [-10.0, 0.0, 0.0]], ..Default::default() };
        let img2 = render(&mesh2, &front_camera(), 100, 100, &p);
        assert_eq!(img.pixels, img2.pixels);
    }

    #[test]
    fn empty_mesh_is_background() {
        let img = render(&Mesh::default(), &front_camera(), 8, 8, &pal());
        assert!(img.pixels.iter().all(|&c| c == Color32::BLACK));
    }

    #[test]
    fn vertex_colors_used() {
        let mesh = Mesh {
            positions: vec![[0.0, 0.0, 0.0]],
            colors: Some(vec![[0, 255, 0]]),
            ..Default::default()
        };
        let img = render(&mesh, &front_camera(), 20, 20, &pal());
        assert!(img.pixels.iter().any(|c| c.g() == 255 && c.r() == 0));
    }

    #[test]
    fn scheme_endpoints() {
        assert_eq!(scheme_color(ColorScheme::Gray, 0.0), Color32::from_rgb(0, 0, 0));
        assert_eq!(scheme_color(ColorScheme::Gray, 1.0), Color32::from_rgb(255, 255, 255));
        assert_eq!(scheme_color(ColorScheme::Hot, 0.0), Color32::from_rgb(0, 0, 0));
        assert_eq!(scheme_color(ColorScheme::Hot, 1.0), Color32::from_rgb(255, 255, 255));
        assert_eq!(scheme_color(ColorScheme::Cool, 0.0).b(), 255);
        assert_eq!(scheme_color(ColorScheme::Cool, 1.0).r(), 255);
        let jet_lo = scheme_color(ColorScheme::Jet, 0.0);
        let jet_hi = scheme_color(ColorScheme::Jet, 1.0);
        assert!(jet_lo.b() > jet_lo.r());
        assert!(jet_hi.r() > jet_hi.b());
    }

    #[test]
    fn height_coloring_spans_range() {
        let mesh = Mesh {
            positions: vec![[0.0, 0.0, -10.0], [0.0, 0.0, 10.0]],
            ..Default::default()
        };
        let colored = color_by_height(&mesh, ColorScheme::Gray);
        let cs = colored.colors.unwrap();
        assert_eq!(cs[0], [0, 0, 0]);
        assert_eq!(cs[1], [255, 255, 255]);
    }

    #[test]
    fn grid_has_lines_on_plane() {
        let g = grid_mesh(20.0, 10.0, 0.5);
        assert_eq!(g.positions.len() % 4, 0);
        assert_eq!(g.faces.len(), g.positions.len() / 2);
        assert!(g.positions.iter().all(|p| p[2] == 0.0));
        let n = (20.0f32 / 10.0).floor() as i32;
        let lines = (2 * n + 1) as usize * 2;
        assert_eq!(g.positions.len(), lines * 4);
    }

    #[test]
    fn visible_cloud_and_mesh_are_rendered_together() {
        let cloud = Mesh {
            positions: vec![[0.0, -26.0, 0.0]],
            colors: Some(vec![[0, 255, 0]]),
            ..Mesh::default()
        };
        let mesh = Mesh {
            positions: vec![[0.0, 0.0, -15.0], [0.0, 22.0, -15.0], [0.0, 11.0, 18.0]],
            faces: vec![[0, 1, 2]],
            colors: Some(vec![[255, 0, 0]; 3]),
            ..Mesh::default()
        };
        let img = render_layers(&[(&cloud, None), (&mesh, None)], &front_camera(), 100, 100, &pal(), &RenderOptions::default());
        assert!(img.pixels.iter().any(|c| c.g() > 200 && c.r() == 0));
        assert!(img.pixels.iter().any(|c| c.r() > 100 && c.g() == 0));
    }

    #[test]
    fn gradient_background_darkens_downward() {
        let p = Palette { bg: Color32::from_rgb(200, 200, 200), point: Color32::RED, mesh: Color32::RED };
        let opts = RenderOptions { point_size: 1, background: Background::Gradient, ..Default::default() };
        let img = render_with(&Mesh::default(), &front_camera(), 8, 8, &p, &opts);
        let top = img.pixels[0].r();
        let bottom = img.pixels[7 * 8].r();
        assert_eq!(top, 200);
        assert!(bottom < top, "bottom {bottom} top {top}");
    }

    #[test]
    fn point_size_controls_splat_coverage() {
        let mesh = Mesh { positions: vec![[0.0, 0.0, 0.0]], ..Default::default() };
        let p = Palette { bg: Color32::BLACK, point: Color32::WHITE, mesh: Color32::WHITE };
        let small = render_with(&mesh, &front_camera(), 40, 40, &p, &RenderOptions { point_size: 1, background: Background::Solid, ..Default::default() });
        let big = render_with(&mesh, &front_camera(), 40, 40, &p, &RenderOptions { point_size: 4, background: Background::Solid, ..Default::default() });
        let count = |img: &ColorImage| img.pixels.iter().filter(|&&c| c == Color32::WHITE).count();
        assert!(count(&big) > count(&small));
        assert_eq!(count(&small), 1);
        assert_eq!(count(&big), 16);
    }

    #[test]
    fn spheres_splat_is_round() {
        let mesh = Mesh { positions: vec![[0.0, 0.0, 0.0]], ..Default::default() };
        let p = Palette { bg: Color32::BLACK, point: Color32::WHITE, mesh: Color32::WHITE };
        let square = render_with(&mesh, &front_camera(), 40, 40, &p, &RenderOptions { point_size: 4, background: Background::Solid, spheres: false, ..Default::default() });
        let disc = render_with(&mesh, &front_camera(), 40, 40, &p, &RenderOptions { point_size: 4, background: Background::Solid, spheres: true, ..Default::default() });
        let count = |img: &ColorImage| img.pixels.iter().filter(|&&c| c == Color32::WHITE).count();
        assert_eq!(count(&square), 16);
        assert_eq!(count(&disc), 12);
    }

    #[test]
    fn texture_sample_clamps_and_flips_v() {
        let t = Texture { width: 2, height: 2, pixels: vec![[10, 0, 0], [20, 0, 0], [30, 0, 0], [40, 0, 0]] };
        assert_eq!(t.sample(0.0, 1.0), [10, 0, 0]);
        assert_eq!(t.sample(1.0, 1.0), [20, 0, 0]);
        assert_eq!(t.sample(0.0, 0.0), [30, 0, 0]);
        assert_eq!(t.sample(1.0, 0.0), [40, 0, 0]);
        assert_eq!(t.sample(-1.0, 2.0), [10, 0, 0]);
        let empty = Texture { width: 0, height: 0, pixels: Vec::new() };
        assert_eq!(empty.sample(0.5, 0.5), [255, 255, 255]);
    }

    #[test]
    fn texture_on_mesh_uses_uv_sample() {
        let mesh = Mesh {
            positions: vec![[0.0, -20.0, -20.0], [0.0, 20.0, -20.0], [0.0, 0.0, 20.0]],
            faces: vec![[0, 1, 2]],
            uvs: Some(vec![[0.5, 0.5]; 3]),
            ..Default::default()
        };
        let tex = Texture { width: 2, height: 2, pixels: vec![[255, 0, 0]; 4] };
        let img = render_textured(&mesh, &front_camera(), 100, 100, &pal(), &RenderOptions::default(), &tex);
        assert!(img.pixels.iter().any(|c| c.r() > 0 && c.g() == 0 && c.b() == 0));
        let plain = render_with(&mesh, &front_camera(), 100, 100, &pal(), &RenderOptions::default());
        assert!(plain.pixels.iter().any(|c| c.g() > 0));
    }

    #[test]
    fn lod_decimates_only_over_budget() {
        let mut positions = Vec::new();
        let mut faces = Vec::new();
        let n = 8usize;
        for y in 0..n {
            for x in 0..n {
                positions.push([x as f32, y as f32, 0.0]);
            }
        }
        for y in 0..n - 1 {
            for x in 0..n - 1 {
                let a = (y * n + x) as u32;
                faces.push([a, a + 1, a + n as u32]);
                faces.push([a + 1, a + n as u32 + 1, a + n as u32]);
            }
        }
        let mesh = Mesh { positions, faces, ..Default::default() };
        let total = mesh.faces.len();
        let kept = lod(&mesh, total + 10);
        assert_eq!(kept.faces.len(), total);
        let reduced = lod(&mesh, 20);
        assert!(reduced.faces.len() < total);
        assert!(reduced.faces.len() <= 20);
    }

    fn asym_mesh() -> Mesh {
        Mesh {
            positions: vec![[0.0, 0.0, 0.0], [40.0, 0.0, 0.0], [0.0, 40.0, 20.0]],
            faces: vec![[0, 1, 2]],
            ..Default::default()
        }
    }

    #[test]
    fn view_camera_keeps_target_and_dist() {
        let base = OrbitCamera { target: [5.0, 6.0, 7.0], dist: 123.0, ..Default::default() };
        let top = view_camera(&base, ViewDir::Top);
        assert_eq!(top.target, base.target);
        assert_eq!(top.dist, base.dist);
        assert!(top.yaw.abs() < 1e-6);
        assert!((top.pitch - 89.0f32.to_radians()).abs() < 1e-4);
    }

    #[test]
    fn four_view_size_and_gutter() {
        let mesh = asym_mesh();
        let img = four_view(&[(&mesh, None)], 100, 80, &pal(), &RenderOptions::default());
        assert_eq!(img.size, [100, 80]);
        let cw = (100 - 1) / 2;
        let ch = (80 - 1) / 2;
        // vertical and horizontal gutters keep the separator color
        assert_eq!(img.pixels[10 * 100 + cw], VIEW_SEP);
        assert_eq!(img.pixels[ch * 100 + 10], VIEW_SEP);
        // the mesh appears somewhere (non-background, non-separator pixels)
        assert!(img.pixels.iter().any(|c| *c != Color32::BLACK && *c != VIEW_SEP));
    }

    #[test]
    fn gizmo_tips_in_bounds_and_move_with_yaw() {
        let a = OrbitCamera { yaw: 0.0, pitch: 0.0, ..Default::default() };
        let b = OrbitCamera { yaw: 90.0f32.to_radians(), pitch: 0.0, ..Default::default() };
        let ta = gizmo_tips(&a, 64);
        let tb = gizmo_tips(&b, 64);
        for (_, p) in ta {
            assert!((0.0..=64.0).contains(&p[0]) && (0.0..=64.0).contains(&p[1]));
        }
        // +X tip (index 0) shifts horizontally when yaw changes
        assert!((ta[0].1[0] - tb[0].1[0]).abs() > 1.0);
    }

    #[test]
    fn axes_mesh_has_three_colored_arms() {
        let m = axes_mesh(50.0, 2.0);
        let mut max = [0.0f32; 3];
        for p in &m.positions {
            for i in 0..3 {
                max[i] = max[i].max(p[i]);
            }
        }
        assert!((max[0] - 50.0).abs() < 1e-3 && (max[1] - 50.0).abs() < 1e-3 && (max[2] - 50.0).abs() < 1e-3);
        let cs = m.colors.unwrap();
        assert!(cs.iter().any(|c| c[0] > 150 && c[1] < 120), "red X arm");
        assert!(cs.iter().any(|c| c[1] > 150 && c[0] < 120), "green Y arm");
        assert!(cs.iter().any(|c| c[2] > 150 && c[0] < 120), "blue Z arm");
        assert_eq!(m.faces.len(), 36);
    }

    #[test]
    fn display_modes_and_near_plane_clip_work() {
        let mesh = Mesh {
            positions: vec![[0.0, -20.0, -20.0], [0.0, 20.0, -20.0], [180.0, 0.0, 20.0]],
            faces: vec![[0, 1, 2]],
            ..Default::default()
        };
        let cam = front_camera();
        let p = pal();
        for (display, shading) in [
            (DisplayMode::Points, ShadingMode::Flat),
            (DisplayMode::Wireframe, ShadingMode::Flat),
            (DisplayMode::FaceEdge, ShadingMode::Smooth),
        ] {
            let opts = RenderOptions { display, shading, ..Default::default() };
            let img = render_with(&mesh, &cam, 80, 80, &p, &opts);
            assert!(img.pixels.iter().any(|&c| c != Color32::BLACK));
        }
    }
}

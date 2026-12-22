//! Software-rendered 3D viewport of the current scene (points or mesh).

use std::path::PathBuf;
use std::sync::mpsc::Sender;

use eframe::egui;

use crate::lang::tr;
use crate::raster::camera::{pick_ray, project, screen_axes, OrbitCamera};
use volpe_geom::pose::Pose;
use volpe_io::Mesh;
use crate::raster::render::{
    axes_mesh, color_by_height, four_view, gizmo_tips, grid_mesh, lod, lod_cloud,
    render_scene, view_camera, visible_items,
    Line3D, Palette, RenderOptions, ShadingMode, Texture, ViewDir,
};
use crate::state::{
    MeasureTool, PickSide, SceneSelection, SelectCombine, SelectionTool, State, Tool, WorkerMsg, Extra,
};
use crate::theme::Theme;
use crate::worker;
use volpe_mesh::{connectivity, measure, select, tools};

const MAX_W: usize = 2600;

/// Procedural checkerboard used to preview UV mapping on a textured mesh.
fn checker_texture(n: usize) -> Texture {
    let mut pixels = Vec::with_capacity(n * n);
    for y in 0..n {
        for x in 0..n {
            let on = ((x / 8) + (y / 8)) % 2 == 0;
            pixels.push(if on { [230, 230, 230] } else { [70, 70, 70] });
        }
    }
    Texture { width: n, height: n, pixels }
}

/// Starts loading a mesh file into the scene.
pub fn load(s: &mut State, tx: &Sender<WorkerMsg>, ctx: &egui::Context, path: PathBuf) {
    if s.view.busy {
        return;
    }
    s.view.busy = true;
    s.view.status = tr("Loading...").into();
    s.settings.values.push_recent_file(&path.to_string_lossy());
    let epoch = s.project_epoch;
    worker::spawn(tx.clone(), ctx.clone(), move || {
        let name = path.file_stem().and_then(|part| part.to_str()).unwrap_or("Model").to_owned();
        use volpe_cli::reconstruct::texture::{load_obj_surfaces, ObjSurface, ObjSurfaces};
        let is_obj = path.extension().and_then(|ext| ext.to_str()).is_some_and(|ext| ext.eq_ignore_ascii_case("obj"));
        let mesh = if is_obj {
            load_obj_surfaces(&path)
        } else {
            volpe_cli::read_mesh(&path).map(|mesh| ObjSurfaces {
                surfaces: vec![ObjSurface { name: name.clone(), mesh, image: None }],
                warnings: Vec::new(),
            })
        };
        WorkerMsg::ModelLoaded(epoch, path, mesh)
    });
}

/// Draws the central 3D viewport, filling the available area.
pub fn viewport(ui: &mut egui::Ui, s: &mut State, ctx: &egui::Context) {
    let empty = Mesh::default();
    let editable = s.active_layer.is_some_and(|index| s.layer_visible(&s.layers[index]));
    let active = s.scene.clone();
    let mesh = active.as_deref().filter(|_| editable).unwrap_or(&empty);

    let picking = editable && !s.view.four_view;
    let w = (ui.available_width() as usize).clamp(64, MAX_W);
    let h = (ui.available_height() as usize).clamp(64, 1400);
    if s.view.dirty || s.view.tex_rev != s.scene_rev || s.view.tex_size != [w, h] || s.view.texture.is_none() {
        let dark = s.settings.values.dark_theme;
        let theme = Theme::new(dark);
        let tint = s.active_layer.map_or([214, 146, 98], |i| s.layers[i].color);
        let pal = Palette { bg: theme.canvas, point: rgb(tint), mesh: rgb(tint) };
        let textured = s.view.tex_map && mesh.uvs.is_some();
        let use_lod = s.view.lod && !s.view.select_mode && s.view.selection.is_none() && !textured;
        let base_mesh: std::borrow::Cow<'_, Mesh> = if use_lod {
            if s.view.lod_cache_rev != s.scene_rev || s.view.lod_cache_layer != s.active_layer || s.view.lod_cache_mesh.is_none() {
                let reduced = if mesh.faces.is_empty() {
                    lod_cloud(mesh, 40_000)
                } else {
                    lod(mesh, 20_000)
                };
                s.view.lod_cache_rev = s.scene_rev;
                s.view.lod_cache_layer = s.active_layer;
                s.view.lod_cache_mesh = Some(std::sync::Arc::new(reduced));
            }
            std::borrow::Cow::Borrowed(s.view.lod_cache_mesh.as_deref().unwrap())
        } else {
            std::borrow::Cow::Borrowed(mesh)
        };
        let display = match s.view.scheme {
            Some(sc) => color_by_height(&base_mesh, sc),
            None => base_mesh.into_owned(),
        };
        let mut selected_cloud_overlay: Option<Mesh> = None;
        let display = if let Some(SceneSelection::Vertices(sel)) = s.view.selection.as_ref().filter(|_| mesh.faces.is_empty()) {
            let mut m = display;
            let mut cs = m.colors.take().unwrap_or_else(|| vec![[pal.mesh.r(), pal.mesh.g(), pal.mesh.b()]; m.positions.len()]);
            cs.resize(m.positions.len(), [255, 255, 255]);
            let mut sel_pts = Vec::new();
            let scol = s.settings.values.selected_color;
            for (i, &b) in sel.iter().enumerate() {
                if b && i < cs.len() {
                    cs[i] = scol;
                    if textured {
                        sel_pts.push(m.positions[i]);
                    }
                }
            }
            if !sel_pts.is_empty() {
                let n = sel_pts.len();
                selected_cloud_overlay = Some(Mesh { positions: sel_pts, colors: Some(vec![scol; n]), ..Default::default() });
            }
            m.colors = Some(cs);
            m
        } else {
            display
        };
        let highlighted = s.view.selection.as_ref().and_then(|sel| match sel {
            SceneSelection::Faces(flags) => {
                let mut patch = connectivity::submesh(mesh, &face_ids(flags, true));
                let scol = s.settings.values.selected_color;
                patch.colors = Some(vec![scol; patch.positions.len()]);
                Some(patch)
            }
            SceneSelection::Vertices(on) if !mesh.faces.is_empty() && on.contains(&true) => {
                let inside: Vec<bool> = mesh.faces.iter().map(|f| f.iter().all(|&i| on[i as usize])).collect();
                let mut patch = connectivity::submesh(mesh, &face_ids(&inside, true));
                patch.colors = Some(vec![s.settings.values.selected_color; patch.positions.len()]);
                Some(patch)
            }
            SceneSelection::Vertices(_) => None,
        });
        let mut overlays = Vec::new();
        let mut overlay_lines = Vec::new();
        let moving_atlas = s.align.moving_layer.and_then(|i| s.layers.get(i))
            .and_then(|layer| layer.texture.as_deref()).filter(|_| s.view.tex_map);
        let moving_visible = s.align.moving_layer.is_none_or(|i| s.layer_visible(&s.layers[i]));
        let moving = s.align.moving.as_ref().filter(|_| editable && !s.view.select_mode && moving_visible && s.align.show_moving).map(|mesh| {
            let mut placed = match s.align.pose {
                Some(pose) => tools::transform(mesh, &pose),
                None => mesh.clone(),
            };
            if moving_atlas.is_none() {
                placed.colors = Some(vec![[90, 160, 230]; placed.positions.len()]);
            }
            placed
        });
        if s.view.show_grid {
            let extent = mesh.positions.iter().map(|p| p[0].abs().max(p[1].abs())).fold(10.0f32, f32::max);
            let mut grid = grid_mesh(extent, extent / 8.0, extent * 0.003);
            grid.colors = Some(vec![[90, 90, 90]; grid.positions.len()]);
            overlays.push(grid);
        }
        if s.view.show_axes {
            let extent = mesh.positions.iter().map(|p| p[0].abs().max(p[1].abs()).max(p[2].abs())).fold(10.0f32, f32::max);
            overlays.push(axes_mesh(extent * 0.6, extent * 0.01));
        }
        if s.view.show_boundaries && !mesh.faces.is_empty() {
            let hole_col = egui::Color32::from_rgb(0, 225, 240);
            for (ia, ib) in volpe_mesh::boundary_edges(mesh) {
                let (a, b) = (ia as usize, ib as usize);
                if a < mesh.positions.len() && b < mesh.positions.len() {
                    overlay_lines.push(Line3D { a: mesh.positions[a], b: mesh.positions[b], color: hole_col });
                }
            }
        }
        if s.view.show_bbox {
            if let Some((lo, hi)) = measure::bounding_box(mesh) {
                let bb_col = theme.weak;
                let c = [
                    [lo[0], lo[1], lo[2]], [hi[0], lo[1], lo[2]], [hi[0], hi[1], lo[2]], [lo[0], hi[1], lo[2]],
                    [lo[0], lo[1], hi[2]], [hi[0], lo[1], hi[2]], [hi[0], hi[1], hi[2]], [lo[0], hi[1], hi[2]],
                ];
                for (u, v) in [(0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),(0,4),(1,5),(2,6),(3,7)] {
                    overlay_lines.push(Line3D { a: c[u], b: c[v], color: bb_col });
                }
            }
        }
        for path in s.view.surface_path.windows(2) {
            overlay_lines.push(Line3D { a: path[0], b: path[1], color: egui::Color32::from_rgb(60, 214, 222) });
        }
        if s.view.show_clip_plane {
            if let (Some(pt), Some(nrm)) = (
                parse_vec3_strings(&s.align.clip_point),
                parse_vec3_strings(&s.align.clip_normal),
            ) {
                let nl = (nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2]).sqrt();
                if nl > 1e-6 {
                    let nn = [nrm[0] / nl, nrm[1] / nl, nrm[2] / nl];
                    let ref_v = if nn[2].abs() < 0.9 { [0.0f32, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
                    let u = [nn[1]*ref_v[2]-nn[2]*ref_v[1], nn[2]*ref_v[0]-nn[0]*ref_v[2], nn[0]*ref_v[1]-nn[1]*ref_v[0]];
                    let ul = (u[0]*u[0]+u[1]*u[1]+u[2]*u[2]).sqrt().max(1e-6);
                    let u = [u[0]/ul, u[1]/ul, u[2]/ul];
                    let v = [nn[1]*u[2]-nn[2]*u[1], nn[2]*u[0]-nn[0]*u[2], nn[0]*u[1]-nn[1]*u[0]];
                    let extent = s.view.camera.dist.max(20.0) * 0.45;
                    let corner = |su: f32, sv: f32| [
                        pt[0] + u[0] * su + v[0] * sv,
                        pt[1] + u[1] * su + v[1] * sv,
                        pt[2] + u[2] * su + v[2] * sv,
                    ];
                    let p0 = corner(-extent, -extent);
                    let p1 = corner(extent, -extent);
                    let p2 = corner(extent, extent);
                    let p3 = corner(-extent, extent);
                    let pc = egui::Color32::from_rgb(235, 110, 210);
                    for (a, b) in [(p0,p1),(p1,p2),(p2,p3),(p3,p0),(p0,p2),(p1,p3)] {
                        overlay_lines.push(Line3D { a, b, color: pc });
                    }
                    let tip = [pt[0] + nn[0] * extent * 0.4, pt[1] + nn[1] * extent * 0.4, pt[2] + nn[2] * extent * 0.4];
                    overlay_lines.push(Line3D { a: pt, b: tip, color: pc });
                }
            }
        }
        for pl in &s.measure.section_polylines {
            let sc = egui::Color32::from_rgb(255, 220, 40);
            for win in pl.windows(2) {
                overlay_lines.push(Line3D { a: win[0], b: win[1], color: sc });
            }
        }
        let checker = (textured && s.scene_texture.is_none() && mesh.colors.is_none()).then(|| checker_texture(64));
        let mut layers = Vec::new();
        let mut tints = Vec::new();
        for (i, layer) in s.layers.iter().enumerate().filter(|(_, layer)| s.layer_visible(layer)) {
            if moving.is_some() && s.align.moving_layer == Some(i) {
                continue;
            }
            if s.active_layer == Some(i) {
                let atlas = if textured { s.scene_texture.as_deref().or(checker.as_ref()) } else { None };
                if let Some(highlighted) = &highlighted {
                    layers.push((highlighted, None));
                    tints.push(pal.mesh);
                }
                layers.push((&display, atlas));
                tints.push(pal.mesh);
                if let Some(sel_pts) = &selected_cloud_overlay {
                    layers.push((sel_pts, None));
                    tints.push(pal.mesh);
                }
            } else {
                let atlas = if s.view.tex_map { layer.texture.as_deref() } else { None };
                layers.push((layer.mesh.as_ref(), atlas));
                tints.push(rgb(layer.color));
            }
        }
        if let Some(mesh) = &moving {
            layers.push((mesh, moving_atlas));
        }
        if let Some(cloud) = &s.view.frame_cloud {
            layers.push((cloud, None));
            tints.resize(layers.len() - 1, pal.mesh);
            tints.push(egui::Color32::from_rgb(60, 214, 222));
        }
        layers.extend(overlays.iter().map(|mesh| (mesh, None)));
        let ec = s.settings.values.edge_color;
        let opts = RenderOptions {
            point_size: s.view.point_size,
            background: s.view.background,
            spheres: s.view.spheres,
            display: s.view.display_mode,
            shading: s.view.shading_mode,
            edge_color: egui::Color32::from_rgb(ec[0], ec[1], ec[2]),
            backface_cull: s.view.backface_cull,
            headlight: Some(view_direction(&s.view.camera)),
            inner: Some(if dark { egui::Color32::from_rgb(92, 128, 136) } else { egui::Color32::from_rgb(120, 158, 166) }),
        };
        let img = if s.view.four_view {
            four_view(&layers, w, h, &pal, &opts)
        } else {
            render_scene(&layers, &tints, &overlay_lines, &s.view.camera, w, h, &pal, &opts)
        };
        if let Some(tex) = &mut s.view.texture {
            tex.set(img, egui::TextureOptions::LINEAR);
        } else {
            s.view.texture = Some(ctx.load_texture("volpe-scene", img, egui::TextureOptions::LINEAR));
        }
        s.view.tex_rev = s.scene_rev;
        s.view.tex_size = [w, h];
        s.view.dirty = false;
    }

    let size = egui::vec2(w as f32, h as f32);
    let resp = ui.allocate_response(size, egui::Sense::click_and_drag());
    let origin = resp.rect.min;
    let grect = egui::Rect::from_min_size(resp.rect.max - egui::vec2(GIZMO + 18.0, GIZMO + 18.0), egui::Vec2::splat(GIZMO));
    let mut gizmo_hit = false;
    if s.view.show_gizmo {
        let gr = ui.interact(grect, ui.scope_id().with("view-gizmo"), egui::Sense::click());
        gizmo_hit = gr.hovered() || gr.clicked();
        if let Some(p) = gr.interact_pointer_pos().filter(|_| gr.clicked()) {
            let hit = gizmo_tips(&s.view.camera, GIZMO as usize).into_iter()
                .map(|(dir, tip)| (dir, (p - grect.min - egui::vec2(tip[0], tip[1])).length()))
                .filter(|(_, d)| *d < 13.0)
                .min_by(|a, b| a.1.total_cmp(&b.1));
            s.view.camera = view_camera(&s.view.camera, hit.map_or(ViewDir::Iso, |h| h.0));
            s.view.dirty = true;
        }
    }
    let mods = ui.input(|i| i.modifiers);
    // Ctrl draws with the active tool, Alt (or Ctrl+Shift) subtracts, a plain drag moves the camera.
    let draw = mods.ctrl || mods.command || mods.alt;
    let combine = if mods.alt || mods.shift { SelectCombine::Subtract } else { SelectCombine::Add };
    let primary = egui::PointerButton::Primary;
    let drawing = s.view.sel_drag.is_some() || s.view.sel_poly.is_some();
    let mut pending_rotate: Option<[f32; 2]> = None;
    let mut pending_move: Option<[f32; 2]> = None;
    let press = ui.input(|input| input.pointer.press_origin()).unwrap_or(origin);
    let cutting = s.view.tool == Tool::Clip || s.view.measure_mode && s.measure.tool == MeasureTool::Volume;
    let marking = s.extra == Some(Extra::Photos) && !s.photos.photos.is_empty();
    let shape_tool = s.view.select_mode && matches!(s.view.select_tool, SelectionTool::Rectangle | SelectionTool::Ellipse)
        || cutting;
    if !gizmo_hit && picking && resp.drag_started_by(primary) && draw {
        if shape_tool {
            s.view.sel_drag = Some([press, press]);
        } else if s.view.select_mode && s.view.select_tool == SelectionTool::Lasso {
            s.view.sel_poly = Some(vec![press]);
        }
    }
    if s.view.sel_drag.is_some() || s.view.sel_poly.is_some() {
        if let Some(p) = resp.interact_pointer_pos().filter(|_| resp.dragged_by(primary)) {
            if let Some(d) = &mut s.view.sel_drag {
                d[1] = p;
            }
            if let Some(poly) = &mut s.view.sel_poly {
                if poly.last().is_none_or(|q| q.distance(p) > 1.5) {
                    poly.push(p);
                }
            }
        }
        if resp.drag_stopped() {
            let local = |p: egui::Pos2| [(p.x - origin.x).clamp(0.0, w as f32), (p.y - origin.y).clamp(0.0, h as f32)];
            if let Some([a, b]) = s.view.sel_drag.take() {
                let (a, b) = (local(a), local(b));
                if cutting {
                    s.view.cut = cut_plane(&s.view.camera, a, b, [w as f32, h as f32]);
                } else if (a[0] - b[0]).abs() > 2.0 && (a[1] - b[1]).abs() > 2.0 {
                    let corners = if s.view.select_tool == SelectionTool::Ellipse {
                        ellipse_points(a, b)
                    } else {
                        vec![a, [b[0], a[1]], b, [a[0], b[1]]]
                    };
                    select_region(s, mesh, [w, h], &corners, combine);
                }
            }
            if let Some(poly) = s.view.sel_poly.take().filter(|poly| poly.len() >= 3) {
                let corners: Vec<_> = poly.into_iter().map(local).collect();
                select_region(s, mesh, [w, h], &corners, combine);
            }
        }
    } else if !gizmo_hit && !drawing && (resp.dragged() || resp.drag_stopped()) {
        let d = resp.drag_delta();
        if resp.drag_started() || resp.drag_stopped() {
            s.view.rotate_recorded = false;
        }
        let moving_object = picking && s.view.rotate_mode && draw;
        if d == egui::Vec2::ZERO {
        } else if moving_object && resp.dragged_by(primary) {
            pending_rotate = Some([d.x, d.y]);
        } else if moving_object {
            pending_move = Some([d.x, d.y]);
        } else if mods.shift || !resp.dragged_by(primary) {
            s.view.camera.pan(d.x, d.y);
            s.view.dirty = true;
        } else {
            s.view.camera.orbit(d.x, d.y);
            s.view.dirty = true;
        }
    }
    // Polygon outlines are clicked point by point and closed with a double click or Enter.
    let outline_tool = s.view.select_mode && s.view.select_tool == SelectionTool::Polygon
        || s.view.measure_mode && s.measure.tool == MeasureTool::Area;
    if picking && outline_tool && !gizmo_hit {
        if let Some(p) = resp.interact_pointer_pos().filter(|_| resp.clicked_by(primary) && (draw || s.view.measure_mode)) {
            let p = (p - origin).to_pos2();
            if s.view.polygon.is_empty() {
                s.view.measured_area = None;
                if s.view.measure_mode {
                    s.view.selection = None;
                    s.view.dirty = true;
                }
            }
            if s.view.polygon.last().is_none_or(|q| q.distance(p) > 3.0) {
                s.view.polygon.push(p);
            }
        }
        let close = resp.double_clicked_by(primary) || ui.input(|i| i.key_pressed(egui::Key::Enter));
        if close && s.view.polygon.len() >= 3 {
            let corners: Vec<_> = std::mem::take(&mut s.view.polygon).into_iter().map(|p| [p.x, p.y]).collect();
            if s.view.measure_mode {
                let region = select_screen_items(s, mesh, [w, h], |x, y| select::in_polygon(&corners, x, y));
                if let SceneSelection::Faces(flags) = &region {
                    s.view.measured_area = Some(connectivity::area(mesh, &face_ids(flags, true)));
                    apply_selection(s, region, SelectCombine::Replace);
                }
            } else {
                select_region(s, mesh, [w, h], &corners, combine);
            }
        }
    }
    if !gizmo_hit {
        if let Some(p) = resp.interact_pointer_pos().filter(|_| picking && resp.clicked()) {
            let pixel = [p.x - resp.rect.min.x, p.y - resp.rect.min.y];
            let viewport = [w as f32, h as f32];
            if marking && !draw {
                if let Some(point) = pick_model(mesh, &s.view.camera, viewport, pixel, None) {
                    super::photos::mark_model(s, point);
                }
            }
            if s.view.select_mode && draw {
                select_at_pixel(s, mesh, [w, h], pixel, combine);
            }
            if s.view.measure_mode && !marking {
                if let Some(point) = pick_model(mesh, &s.view.camera, viewport, pixel, None) {
                    match s.measure.tool {
                        MeasureTool::Distance => {
                            if s.view.measure_pts.len() >= 2 {
                                s.view.measure_pts.clear();
                            }
                            s.view.measure_pts.push(point);
                        }
                        MeasureTool::Surface => {
                            if s.view.measure_pts.len() >= 2 {
                                s.clear_measure();
                            }
                            s.view.measure_pts.push(point);
                            if let [a, b] = s.view.measure_pts[..] {
                                let up = view_direction(&s.view.camera).map(f64::from);
                                match measure::surface_path(mesh, a.map(f64::from), b.map(f64::from), up) {
                                    Some(path) => s.view.surface_path = path.into_iter().map(|p| p.map(|c| c as f32)).collect(),
                                    None => s.status = s.t("The surface does not connect these points.", "La superficie non collega questi punti.").into(),
                                }
                                s.view.dirty = true;
                            }
                        }
                        MeasureTool::Area | MeasureTool::Volume => {}
                        MeasureTool::Angle => {
                            if s.view.measure_pts.len() >= 3 {
                                s.view.measure_pts.clear();
                            }
                            s.view.measure_pts.push(point);
                        }
                        MeasureTool::Polyline => {
                            s.view.measure_pts.push(point);
                        }
                        MeasureTool::PointToPlane => {
                            s.view.measure_pts = vec![point];
                        }
                    }
                }
            }
            if s.view.align_mode {
                match s.align.pick_side {
                    PickSide::Fixed => {
                        if let Some(point) = pick_model(mesh, &s.view.camera, viewport, pixel, None) {
                            s.align.fixed_pts.push(point);
                        }
                    }
                    PickSide::Moving if s.align.moving_layer.is_none_or(|i| s.layer_visible(&s.layers[i])) => {
                        if let Some(moving) = &s.align.moving {
                            // Return the moving point in its local frame for fitting.
                            if let Some(point) = pick_model(moving, &s.view.camera, viewport, pixel, s.align.pose) {
                                s.align.moving_pts.push(point);
                            }
                        }
                    }
                    PickSide::Moving => {}
                }
            }
        }
    }
    if resp.hovered() {
        let scroll = ui.input(|i| i.smooth_scroll_delta.y);
        if scroll != 0.0 {
            s.view.camera.zoom((-scroll * 0.001).exp());
            s.view.dirty = true;
        }
    }
    if let Some(tex) = &s.view.texture {
        ui.painter().image(tex.id(), resp.rect, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), egui::Color32::WHITE);
    }
    if s.view.show_gizmo {
        draw_gizmo(ui, &s.view.camera, grect);
    }
    if s.view.show_dims && !mesh.positions.is_empty() {
        draw_dimensions(ui, s, mesh, resp.rect);
    }
    if marking {
        if let Some(photo) = s.photos.photos.get(s.photos.current) {
            for (i, p) in photo.points.iter().enumerate() {
                if let Some(at) = screen_point(&s.view.camera, resp.rect, *p) {
                    super::photos::mark(ui.painter(), at, i);
                }
            }
        }
    }
    let theme = Theme::of(ui);
    let pen = egui::Stroke::new(1.5, theme.accent);
    if let Some([a, b]) = s.view.sel_drag {
        let r = egui::Rect::from_two_pos(a, b);
        if cutting {
            ui.painter().line_segment([a, b], pen);
        } else if s.view.select_tool == SelectionTool::Ellipse {
            let points = ellipse_points([a.x, a.y], [b.x, b.y]).into_iter().map(|p| egui::pos2(p[0], p[1])).collect();
            ui.painter().add(egui::Shape::closed_line(points, pen));
        } else {
            ui.painter().rect_stroke(r, 0.0, pen, egui::StrokeKind::Middle);
        }
        ctx.request_repaint();
    }
    if let Some(poly) = &s.view.sel_poly {
        ui.painter().add(egui::Shape::line(poly.clone(), pen));
    }
    if !s.view.polygon.is_empty() {
        let mut points: Vec<_> = s.view.polygon.iter().map(|p| origin + p.to_vec2()).collect();
        for p in &points {
            ui.painter().circle_filled(*p, 3.5, theme.accent);
        }
        points.extend(resp.hover_pos());
        ui.painter().add(egui::Shape::line(points, pen));
    }
    if let Some((point, normal)) = s.view.cut {
        draw_cut(ui, &s.view.camera, resp.rect, point, normal);
    }
    if !s.align.fixed_pts.is_empty() || !s.align.moving_pts.is_empty() {
        let vp = s.view.camera.view_proj(w as f32 / h as f32);
        let origin = resp.rect.min;
        let fixed_col = egui::Color32::from_rgb(80, 200, 90);
        let moving_col = egui::Color32::from_rgb(90, 160, 230);
        for p in &s.align.fixed_pts {
            if let Some((x, y, _)) = project(&vp, *p, w as f32, h as f32) {
                ui.painter().circle_filled(origin + egui::vec2(x, y), 4.0, fixed_col);
            }
        }
        for p in &s.align.moving_pts {
            let world = match s.align.pose {
                Some(pose) => {
                    let q = pose.apply([p[0] as f64, p[1] as f64, p[2] as f64]);
                    [q[0] as f32, q[1] as f32, q[2] as f32]
                }
                None => *p,
            };
            if let Some((x, y, _)) = project(&vp, world, w as f32, h as f32) {
                ui.painter().circle_filled(origin + egui::vec2(x, y), 4.0, moving_col);
            }
        }
    }
    if s.view.measure_mode && !s.view.measure_pts.is_empty() {
        let vp = s.view.camera.view_proj(w as f32 / h as f32);
        let origin = resp.rect.min;
        let guide = egui::Color32::from_rgb(230, 200, 60);
        let pts: Vec<egui::Pos2> = s.view.measure_pts.iter().filter_map(|p| {
            project(&vp, *p, w as f32, h as f32).map(|(x, y, _)| origin + egui::vec2(x, y))
        }).collect();
        for p in &pts {
            ui.painter().circle_filled(*p, 4.0, guide);
        }
        if pts.len() >= 2 && !matches!(s.measure.tool, MeasureTool::PointToPlane | MeasureTool::Surface) {
            for win in pts.windows(2) {
                ui.painter().line_segment([win[0], win[1]], egui::Stroke::new(2.0, guide));
            }
            let text = match s.measure.tool {
                MeasureTool::Distance if pts.len() == 2 => {
                    let d = measure::distance(s.view.measure_pts[0], s.view.measure_pts[1]);
                    Some((egui::pos2((pts[0].x + pts[1].x) * 0.5, (pts[0].y + pts[1].y) * 0.5), s.settings.values.unit.display(d)))
                }
                MeasureTool::Angle if pts.len() == 3 => {
                    let p: Vec<[f64; 3]> = s.view.measure_pts.iter().map(|v| v.map(f64::from)).collect();
                    measure::angle_deg(p[0], p[1], p[2]).map(|deg| (pts[1], format!("{deg:.2} deg")))
                }
                MeasureTool::Polyline => {
                    let pts64: Vec<[f64; 3]> = s.view.measure_pts.iter().map(|v| v.map(f64::from)).collect();
                    let len = measure::polyline_length(&pts64);
                    Some((*pts.last().unwrap(), s.settings.values.unit.display(len)))
                }
                _ => None,
            };
            if let Some((pos, lbl)) = text {
                ui.painter().text(pos, egui::Align2::CENTER_BOTTOM, lbl, egui::FontId::proportional(14.0), guide);
            }
        }
    }
    if let Some([dx, dy]) = pending_rotate {
        if s.active_layer.is_some() {
            let t = s.view.camera.target;
            let center = [t[0] as f64, t[1] as f64, t[2] as f64];
            let (right, _) = screen_axes(&s.view.camera);
            let right = [right[0] as f64, right[1] as f64, right[2] as f64];
            let first = !s.view.rotate_recorded;
            s.rotate_active_layer(dx as f64, dy as f64, right, center, first);
            s.view.rotate_recorded = true;
        }
    }
    if let Some([dx, dy]) = pending_move {
        let (right, up) = screen_axes(&s.view.camera);
        let scale = 2.0 * s.view.camera.dist * (s.view.camera.fov_y * 0.5).tan() / h as f32;
        let shift = std::array::from_fn(|i| f64::from((right[i] * dx - up[i] * dy) * scale));
        s.shift_active_layer(shift, !s.view.rotate_recorded);
        s.view.rotate_recorded = true;
    }
}

const GIZMO: f32 = 92.0;

fn rgb([r, g, b]: [u8; 3]) -> egui::Color32 {
    egui::Color32::from_rgb(r, g, b)
}

/// Unit vector from the scene towards the viewer.
pub fn view_direction(camera: &OrbitCamera) -> [f32; 3] {
    let eye = camera.eye();
    let d: [f32; 3] = std::array::from_fn(|i| eye[i] - camera.target[i]);
    let len = d.iter().map(|c| c * c).sum::<f32>().sqrt().max(1e-9);
    d.map(|c| c / len)
}

fn ellipse_points(a: [f32; 2], b: [f32; 2]) -> Vec<[f32; 2]> {
    let c = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
    let r = [(a[0] - b[0]) * 0.5, (a[1] - b[1]) * 0.5];
    (0..48).map(|i| {
        let (sin, cos) = (i as f32 / 48.0 * std::f32::consts::TAU).sin_cos();
        [c[0] + r[0] * cos, c[1] + r[1] * sin]
    }).collect()
}

/// Plane through the screen segment `a`-`b`, along the line of sight.
fn cut_plane(camera: &OrbitCamera, a: [f32; 2], b: [f32; 2], [w, h]: [f32; 2]) -> Option<([f32; 3], [f32; 3])> {
    if (a[0] - b[0]).hypot(a[1] - b[1]) < 8.0 {
        return None;
    }
    let (oa, da) = pick_ray(camera, a[0], a[1], w, h);
    let (ob, db) = pick_ray(camera, b[0], b[1], w, h);
    let at = |o: [f32; 3], d: [f32; 3]| -> [f32; 3] { std::array::from_fn(|i| o[i] + d[i] * camera.dist) };
    let (pa, pb) = (at(oa, da), at(ob, db));
    let along: [f32; 3] = std::array::from_fn(|i| pb[i] - pa[i]);
    let n = [along[1] * da[2] - along[2] * da[1], along[2] * da[0] - along[0] * da[2], along[0] * da[1] - along[1] * da[0]];
    let len = n.iter().map(|c| c * c).sum::<f32>().sqrt();
    (len > 1e-9).then(|| (pa, n.map(|c| c / len)))
}

fn screen_point(camera: &OrbitCamera, rect: egui::Rect, p: [f32; 3]) -> Option<egui::Pos2> {
    let vp = camera.view_proj(rect.width() / rect.height());
    project(&vp, p, rect.width(), rect.height()).map(|(x, y, _)| rect.min + egui::vec2(x, y))
}

/// Marks the cut line across the view with its two sides labeled A and B.
fn draw_cut(ui: &egui::Ui, camera: &OrbitCamera, rect: egui::Rect, point: [f32; 3], normal: [f32; 3]) {
    let view = view_direction(camera);
    let along = [normal[1] * view[2] - normal[2] * view[1], normal[2] * view[0] - normal[0] * view[2], normal[0] * view[1] - normal[1] * view[0]];
    let reach = camera.dist * 0.05;
    let offset = |dir: [f32; 3], k: f32| -> [f32; 3] { std::array::from_fn(|i| point[i] + dir[i] * k) };
    let (Some(a), Some(b), Some(side)) = (screen_point(camera, rect, point), screen_point(camera, rect, offset(along, reach)),
        screen_point(camera, rect, offset(normal, reach))) else { return };
    let dir = (b - a).normalized();
    let across = (side - a).normalized();
    let t = Theme::of(ui);
    let painter = ui.painter().with_clip_rect(rect);
    let middle = a + dir * dir.dot(rect.center() - a);
    painter.extend(egui::Shape::dashed_line(&[middle - dir * 4000.0, middle + dir * 4000.0], egui::Stroke::new(2.0, t.accent), 10.0, 6.0));
    for (label, sign) in [("A", 1.0), ("B", -1.0)] {
        let c = middle + across * 26.0 * sign;
        painter.circle_filled(c, 13.0, t.accent);
        painter.text(c, egui::Align2::CENTER_CENTER, label, crate::theme::strong(15.0), t.on_accent);
    }
}

/// Orientation widget: one labeled ball per axis, hollow for the negative side.
fn draw_gizmo(ui: &egui::Ui, camera: &OrbitCamera, rect: egui::Rect) {
    let t = Theme::of(ui);
    let painter = ui.painter();
    painter.circle_filled(rect.center(), rect.width() * 0.5, t.panel.gamma_multiply(0.55));
    let view = view_direction(camera);
    let mut tips: Vec<_> = gizmo_tips(camera, rect.width() as usize).into_iter().map(|(dir, tip)| {
        let (axis, name, color) = match dir {
            ViewDir::Right => ([1.0, 0.0, 0.0], "X", (224, 108, 92)),
            ViewDir::Left => ([-1.0, 0.0, 0.0], "", (224, 108, 92)),
            ViewDir::Back => ([0.0, 1.0, 0.0], "Y", (128, 186, 104)),
            ViewDir::Front => ([0.0, -1.0, 0.0], "", (128, 186, 104)),
            ViewDir::Top => ([0.0, 0.0, 1.0], "Z", (104, 156, 214)),
            _ => ([0.0, 0.0, -1.0], "", (104, 156, 214)),
        };
        let depth: f32 = (0..3).map(|i| axis[i] * view[i]).sum();
        let pos = rect.center() + (egui::vec2(tip[0], tip[1]) - rect.size() * 0.5) * 0.86;
        (depth, pos, name, egui::Color32::from_rgb(color.0, color.1, color.2))
    }).collect();
    tips.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (_, pos, name, color) in tips {
        if name.is_empty() {
            painter.circle(pos, 6.0, t.panel, egui::Stroke::new(1.5, color));
        } else {
            painter.line_segment([rect.center(), pos], egui::Stroke::new(2.5, color));
            painter.circle_filled(pos, 9.5, color);
            painter.text(pos, egui::Align2::CENTER_CENTER, name, crate::theme::strong(12.0), egui::Color32::from_rgb(28, 24, 22));
        }
    }
}

/// Ruler ticks along the three bounding box edges nearest to the silhouette.
fn draw_dimensions(ui: &egui::Ui, s: &State, mesh: &Mesh, rect: egui::Rect) {
    let Some((lo, hi)) = measure::bounding_box(mesh) else { return };
    let camera = &s.view.camera;
    let t = Theme::of(ui);
    let painter = ui.painter().with_clip_rect(rect);
    let unit = s.settings.values.unit;
    let view = view_direction(camera);
    let center: [f32; 3] = std::array::from_fn(|i| (lo[i] + hi[i]) * 0.5);
    let Some(middle) = screen_point(camera, rect, center) else { return };
    // The lower box edges on the viewer's side, plus the vertical edge at one end.
    let near = |i: usize| if view[i] >= 0.0 { hi[i] } else { lo[i] };
    let far = |i: usize| if view[i] >= 0.0 { lo[i] } else { hi[i] };
    let anchors = [[lo[0], near(1), lo[2]], [near(0), lo[1], lo[2]], [near(0), far(1), lo[2]]];
    for (axis, start) in anchors.into_iter().enumerate() {
        let span = f64::from(hi[axis] - lo[axis]) / unit.mm_per_unit();
        if span <= 0.0 {
            continue;
        }
        let raw = span / 6.0;
        let base = 10f64.powf(raw.log10().floor());
        let step = [1.0, 2.0, 5.0, 10.0].into_iter().map(|k| k * base).find(|&k| k >= raw).unwrap_or(raw);
        let at = |v: f64| {
            let mut p = start;
            p[axis] = lo[axis] + (v * unit.mm_per_unit()) as f32;
            screen_point(camera, rect, p)
        };
        let (Some(a), Some(b)) = (at(0.0), at(span)) else { continue };
        let mut out = (b - a).rot90().normalized();
        if out.dot(a + (b - a) * 0.5 - middle) < 0.0 {
            out = -out;
        }
        painter.line_segment([a, b], egui::Stroke::new(1.5, t.text));
        let ticks = (span / step + 1e-6).floor() as usize;
        for i in 0..=ticks {
            let v = i as f64 * step;
            let Some(p) = at(v) else { continue };
            painter.line_segment([p, p + out * 6.0], egui::Stroke::new(1.0, t.text));
            let decimals = if step < 1.0 { 2 } else { 0 };
            painter.text(p + out * 17.0, egui::Align2::CENTER_CENTER, format!("{v:.decimals$}"), egui::FontId::proportional(12.0), t.text);
        }
        let label = format!("{} {}", ["X", "Y", "Z"][axis], unit.display(span * unit.mm_per_unit()));
        painter.text(a + (b - a) * 0.5 + out * 38.0, egui::Align2::CENTER_CENTER, label, crate::theme::strong(13.0), t.accent);
    }
}

/// Selects what lies inside a screen outline, either all the way through or only what is visible.
fn select_region(s: &mut State, mesh: &Mesh, [w, h]: [usize; 2], outline: &[[f32; 2]], combine: SelectCombine) {
    let next = if s.view.visible_selection {
        select_screen_items(s, mesh, [w, h], |x, y| select::in_polygon(outline, x, y))
    } else {
        let vp = s.view.camera.view_proj(w as f32 / h as f32);
        SceneSelection::Vertices(select::select_polygon(&vp, w as f32, h as f32, mesh, outline))
    };
    // Vertex and face masks cannot be mixed: convert the current one first.
    if let (Some(SceneSelection::Faces(faces)), SceneSelection::Vertices(_)) = (&s.view.selection, &next) {
        s.view.selection = Some(SceneSelection::Vertices(select::faces_to_vertices(mesh, faces)));
    } else if let (Some(SceneSelection::Vertices(on)), SceneSelection::Faces(_)) = (&s.view.selection, &next) {
        let faces = mesh.faces.iter().map(|f| f.iter().all(|&i| on[i as usize])).collect();
        s.view.selection = Some(SceneSelection::Faces(faces));
    }
    if s.view.selection.is_none() && combine == SelectCombine::Subtract {
        return;
    }
    apply_selection(s, next, combine);
}

/// Removes the selected part of the active object.
pub fn delete_selection(s: &mut State) {
    let Some(mesh) = s.scene.clone() else { return };
    let Some(sel) = s.view.selection.take() else { return };
    if !sel.flags().contains(&true) {
        return;
    }
    let out = match &sel {
        SceneSelection::Faces(flags) => connectivity::submesh(&mesh, &face_ids(flags, false)),
        SceneSelection::Vertices(flags) => select::delete(&mesh, flags),
    };
    s.edit_scene(Some(out));
    s.log(s.t("Delete selection", "Elimina selezione"));
}

/// Copies the selected part of the active object to a new one.
pub fn copy_selection(s: &mut State) {
    let (Some(mesh), Some(sel), Some(index)) = (s.scene.clone(), &s.view.selection, s.active_layer) else { return };
    let out = match sel {
        SceneSelection::Faces(flags) => connectivity::submesh(&mesh, &face_ids(flags, true)),
        SceneSelection::Vertices(flags) if s.view.select_extract_any => select::extract_any_vertex(&mesh, flags),
        SceneSelection::Vertices(flags) => select::extract(&mesh, flags),
    };
    if out.positions.is_empty() {
        s.status = s.t("The selection is empty.", "La selezione e' vuota.").into();
        return;
    }
    let name = format!("{} {}", s.layers[index].name, s.t("part", "parte"));
    s.add_layer(name, out, s.scene_texture.clone());
    s.log(s.t("Copy selection", "Copia selezione"));
}

/// Vertex mask of the current selection, empty when nothing is selected.
fn selected_vertices(s: &State, mesh: &Mesh) -> Vec<bool> {
    match &s.view.selection {
        Some(SceneSelection::Vertices(flags)) => flags.clone(),
        Some(SceneSelection::Faces(flags)) => select::faces_to_vertices(mesh, flags),
        None => select::empty(mesh),
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum SelectCommand {
    All,
    Invert,
    Boundary,
    Plane,
    Color,
    Below,
    Clear,
}

/// Selection commands shared by the Edit menu, the tool strip and the shortcuts.
pub fn select_command(s: &mut State, command: SelectCommand) {
    let Some(mesh) = s.scene.clone() else { return };
    if command == SelectCommand::Clear {
        s.view.selection = None;
        s.view.polygon.clear();
        s.view.dirty = true;
        return;
    }
    let next = match command {
        SelectCommand::All => select::all(&mesh),
        SelectCommand::Invert => select::reverse(&selected_vertices(s, &mesh)),
        SelectCommand::Boundary => select::select_boundary(&mesh),
        SelectCommand::Color => select::select_material(&mesh, s.view.select_color, s.view.select_tolerance),
        SelectCommand::Below => select::select_basement(&mesh, [0.0, 0.0, s.view.basement_offset], [0.0, 0.0, 1.0]),
        _ => {
            let tolerance = measure::bounding_box(&mesh).map_or(0.0, |(lo, hi)| measure::distance(lo, hi) * 0.004);
            match select::select_plane(&mesh, &selected_vertices(s, &mesh), tolerance) {
                Some(sel) => sel,
                None => {
                    s.status = s.t("Select part of the flat area first, then extend it to its plane.",
                        "Seleziona prima una parte della zona piana, poi estendila al suo piano.").into();
                    return;
                }
            }
        }
    };
    if s.view.tool != Tool::Select {
        s.set_tool(Tool::Select);
    }
    s.view.selection = Some(SceneSelection::Vertices(next));
    s.view.dirty = true;
}

/// Applies the drawn cut, dropping side A (`true`) or side B.
pub fn apply_cut(s: &mut State, drop_a: bool) {
    let (Some((point, normal)), Some(mesh)) = (s.view.cut, s.scene.clone()) else { return };
    let out = volpe_mesh::split::clip_with_texture(&mesh, point, normal, !drop_a);
    if out.positions.is_empty() {
        s.status = s.t("Nothing would be left on that side.", "Non resterebbe nulla su quel lato.").into();
        return;
    }
    s.edit_scene(Some(out));
    s.log(s.t("Cut", "Taglio"));
}

/// Two side-by-side views for matching points: the fixed object and the moving one.
pub fn match_views(ui: &mut egui::Ui, s: &mut State, ctx: &egui::Context) {
    let area = ui.available_rect_before_wrap();
    let split = area.min.y + area.height() * 0.5;
    let half = area.width() * 0.5;
    let revision = s.scene_rev;
    let panes = [
        (egui::Rect::from_min_max(area.min, egui::pos2(area.min.x + half - 1.0, split - 1.0)), PickSide::Fixed),
        (egui::Rect::from_min_max(egui::pos2(area.min.x + half + 1.0, area.min.y), egui::pos2(area.max.x, split - 1.0)), PickSide::Moving),
    ];
    let theme = Theme::of(ui);
    for (index, (rect, side)) in panes.into_iter().enumerate() {
        let mesh = match side {
            PickSide::Fixed => s.scene.clone(),
            PickSide::Moving => s.align.moving_layer.and_then(|i| s.layers.get(i)).map(|l| l.mesh.clone()),
        };
        let color = match side {
            PickSide::Fixed => s.active_layer,
            PickSide::Moving => s.align.moving_layer,
        }.and_then(|i| s.layers.get(i)).map_or([170; 3], |l| l.color);
        let resp = ui.allocate_rect(rect, egui::Sense::click_and_drag());
        ui.painter().rect_filled(rect, 0.0, theme.canvas);
        let title = match side {
            PickSide::Fixed => s.t("Fixed object", "Oggetto fisso"),
            PickSide::Moving => s.t("Moving object", "Oggetto da allineare"),
        };
        if let Some(mesh) = mesh {
            let view = &mut s.view.mini[index];
            let camera = view.camera.get_or_insert_with(|| {
                let mut camera = OrbitCamera::default();
                camera.fit(&mesh.positions);
                camera
            });
            if resp.dragged_by(egui::PointerButton::Primary) {
                camera.orbit(resp.drag_delta().x, resp.drag_delta().y);
            } else if resp.dragged() {
                camera.pan(resp.drag_delta().x, resp.drag_delta().y);
            }
            if resp.hovered() {
                let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                camera.zoom((-scroll * 0.001).exp());
            }
            let camera = *camera;
            let size = [rect.width().max(64.0) as usize, rect.height().max(64.0) as usize];
            let key = (revision, size, camera, color.iter().fold(index as u64, |k, &c| k << 8 | u64::from(c)));
            if view.key != Some(key) {
                let pal = Palette { bg: theme.canvas, point: rgb(color), mesh: rgb(color) };
                let opts = RenderOptions { shading: ShadingMode::Smooth, headlight: Some(view_direction(&camera)), ..Default::default() };
                let img = render_scene(&[(&mesh, None)], &[], &[], &camera, size[0], size[1], &pal, &opts);
                match &mut view.texture {
                    Some(tex) => tex.set(img, egui::TextureOptions::LINEAR),
                    None => view.texture = Some(ctx.load_texture(format!("match-{}", &index), img, egui::TextureOptions::LINEAR)),
                }
                view.key = Some(key);
            }
            if let Some(tex) = &view.texture {
                ui.painter().image(tex.id(), rect, egui::Rect::from_min_max(egui::Pos2::ZERO, egui::pos2(1.0, 1.0)), egui::Color32::WHITE);
            }
            let points = if side == PickSide::Fixed { &mut s.align.fixed_pts } else { &mut s.align.moving_pts };
            if let Some(p) = resp.interact_pointer_pos().filter(|_| resp.clicked()) {
                let pixel = [p.x - rect.min.x, p.y - rect.min.y];
                points.extend(pick_model(&mesh, &camera, [rect.width(), rect.height()], pixel, None));
            }
            if resp.secondary_clicked() {
                points.pop();
            }
            for (i, p) in points.iter().enumerate() {
                if let Some(at) = screen_point(&camera, rect, *p).filter(|at| rect.contains(*at)) {
                    ui.painter().circle(at, 9.0, rgb(crate::theme::layer_color(i as u64 + 1)), egui::Stroke::new(1.5, theme.panel));
                    ui.painter().text(at, egui::Align2::CENTER_CENTER, (i + 1).to_string(), crate::theme::strong(12.0), egui::Color32::BLACK);
                }
            }
        } else {
            let text = s.t("Choose the object to align in the panel.", "Scegli nel pannello l'oggetto da allineare.");
            ui.painter().text(rect.center(), egui::Align2::CENTER_CENTER, text, egui::FontId::proportional(15.0), theme.weak);
        }
        ui.painter().text(rect.min + egui::vec2(14.0, 10.0), egui::Align2::LEFT_TOP, title, crate::theme::strong(15.0), theme.text);
    }
    let divider = egui::Stroke::new(2.0, theme.panel);
    ui.painter().vline(area.min.x + half, area.min.y..=split, divider);
    ui.painter().hline(area.x_range(), split, divider);
    let lower = egui::Rect::from_min_max(egui::pos2(area.min.x, split + 1.0), area.max);
    ui.scope_builder(egui::UiBuilder::new().max_rect(lower), |ui| viewport(ui, s, ctx));
}

fn apply_selection(s: &mut State, next: SceneSelection, combine: SelectCombine) {
    match (&mut s.view.selection, combine) {
        (Some(cur), SelectCombine::Add | SelectCombine::Subtract) => {
            cur.combine(&next, combine);
        }
        _ => {
            s.view.selection = Some(next);
        }
    }
    s.view.dirty = true;
}

fn parse_vec3_strings(s: &[String; 3]) -> Option<[f32; 3]> {
    let x = s[0].trim().parse::<f32>().ok()?;
    let y = s[1].trim().parse::<f32>().ok()?;
    let z = s[2].trim().parse::<f32>().ok()?;
    (x.is_finite() && y.is_finite() && z.is_finite()).then_some([x, y, z])
}

fn selection_pixels(s: &State, [width, height]: [usize; 2]) -> Vec<usize> {
    let layers: Vec<_> = s.layers.iter().enumerate().filter(|(_, layer)| s.layer_visible(layer))
        .map(|(i, layer)| (layer.mesh.as_ref(), s.active_layer == Some(i))).collect();
    let opts = RenderOptions { point_size: s.view.point_size, background: s.view.background, spheres: s.view.spheres, ..Default::default() };
    visible_items(&layers, &s.view.camera, width, height, &opts)
}

fn select_screen_items(
    s: &State, mesh: &Mesh, [width, height]: [usize; 2], contains: impl Fn(f32, f32) -> bool,
) -> SceneSelection {
    let point_cloud = mesh.faces.is_empty();
    let mut flags = vec![false; if point_cloud { mesh.positions.len() } else { mesh.faces.len() }];
    for (pixel, item) in selection_pixels(s, [width, height]).into_iter().enumerate() {
        if item < flags.len() && contains((pixel % width) as f32 + 0.5, (pixel / width) as f32 + 0.5) {
            flags[item] = true;
        }
    }
    if point_cloud { SceneSelection::Vertices(flags) } else { SceneSelection::Faces(flags) }
}

fn select_at_pixel(s: &mut State, mesh: &Mesh, [width, height]: [usize; 2], pixel: [f32; 2], combine: SelectCombine) {
    let method = s.view.select_tool;
    if !matches!(method, SelectionTool::Connected | SelectionTool::Sphere) {
        return;
    }
    let x = pixel[0] as usize;
    let y = pixel[1] as usize;
    if x >= width || y >= height {
        return;
    }
    let items = selection_pixels(s, [width, height]);
    let picked = items[y * width + x];
    if picked == usize::MAX {
        return;
    }
    match method {
        SelectionTool::Connected => {
            if let Some(region) = connectivity::regions(mesh).into_iter().find(|r| r.contains(&picked)) {
                let mut flags = vec![false; mesh.faces.len()];
                for face in region {
                    flags[face] = true;
                }
                apply_selection(s, SceneSelection::Faces(flags), combine);
            }
        }
        SelectionTool::Sphere => {
            let center = if mesh.faces.is_empty() {
                mesh.positions.get(picked).copied()
            } else {
                pick_model(mesh, &s.view.camera, [width as f32, height as f32], [x as f32 + 0.5, y as f32 + 0.5], None)
            };
            if let Some(center) = center {
                apply_selection(s, SceneSelection::Vertices(select::select_sphere(mesh, center, s.view.select_radius)), combine);
            }
        }
        _ => {}
    }
}

fn face_ids(flags: &[bool], keep: bool) -> Vec<usize> {
    flags.iter().enumerate().filter_map(|(i, &selected)| (selected == keep).then_some(i)).collect()
}


fn pick_model(
    mesh: &Mesh,
    camera: &OrbitCamera,
    [width, height]: [f32; 2],
    [px, py]: [f32; 2],
    pose: Option<Pose>,
) -> Option<[f32; 3]> {
    if mesh.faces.is_empty() {
        let vp = camera.view_proj(width / height);
        let mut nearest: Option<(f32, f32, [f32; 3])> = None;
        for &point in &mesh.positions {
            let world = pose.map_or(point, |pose| pose.apply(point.map(f64::from)).map(|v| v as f32));
            let Some((x, y, z)) = project(&vp, world, width, height) else { continue };
            let distance = (x - px).powi(2) + (y - py).powi(2);
            // Prefer the front-most point inside the pick cursor radius; tie-break by screen proximity.
            if distance <= 64.0 && nearest.is_none_or(|(best_d, best_z, _)| {
                z < best_z - 1e-4 || ((z - best_z).abs() <= 1e-4 && distance < best_d)
            }) {
                nearest = Some((distance, z, point));
            }
        }
        return nearest.map(|(_, _, point)| point);
    }
    let (origin, direction) = pick_ray(camera, px, py, width, height);
    let mut origin = origin.map(f64::from);
    let mut direction = direction.map(f64::from);
    if let Some(pose) = pose {
        let inverse = pose.inverse();
        origin = inverse.apply(origin);
        direction = inverse.apply_vec(direction);
    }
    measure::ray_mesh(origin, direction, mesh).map(|hit| hit.point.map(|v| v as f32))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::raster::camera::Projection;

    #[test]
    fn picks_posed_cloud_point_in_its_original_coordinates() {
        let camera = OrbitCamera { yaw: 0.0, pitch: 0.0, dist: 100.0, ..OrbitCamera::default() };
        let point = [0.0, 10.0, 0.0];
        let transform = Pose::from_rodrigues_trans([0.0; 3], [0.0, -10.0, 0.0]);
        let cloud = Mesh { positions: vec![point, [-15.0, 10.0, 0.0]], ..Mesh::default() };
        assert_eq!(pick_model(&cloud, &camera, [100.0, 100.0], [50.0, 50.0], Some(transform)), Some(point));
        assert_eq!(pick_model(&cloud, &camera, [100.0, 100.0], [0.0, 0.0], Some(transform)), None);
    }

    #[test]
    fn visible_rectangle_selects_exact_faces_and_respects_other_layers() {
        let mesh = Mesh {
            positions: vec![
                [0.0, -21.0, -10.0], [0.0, -1.0, -10.0], [0.0, -10.0, 10.0],
                [0.0, 1.0, -10.0], [0.0, 21.0, -10.0], [0.0, 10.0, 10.0],
            ],
            faces: vec![[0, 1, 2], [3, 4, 5]],
            ..Mesh::default()
        };
        let mut occluder = connectivity::submesh(&mesh, &[0]);
        for position in &mut occluder.positions {
            position[0] = 15.0;
        }
        let mut state = State::new(crate::settings::Settings::default(), PathBuf::new());
        state.add_layer("Target".into(), mesh.clone(), None);
        state.add_layer("Occluder".into(), occluder, None);
        state.select_layer(0);
        state.view.camera = OrbitCamera {
            yaw: 0.0, pitch: 0.0, dist: 100.0, target: [0.0; 3],
            projection: Projection::Orthographic,
            ..OrbitCamera::default()
        };
        let selection = select_screen_items(&state, &mesh, [200, 200], |_, _| true);
        assert!(matches!(selection, SceneSelection::Faces(ref flags) if flags == &[false, true]));
        let complement = connectivity::submesh(&mesh, &face_ids(selection.flags(), false));
        assert_eq!(complement.positions, mesh.positions[..3]);
        state.set_layer_visible(1, false);
        let selection = select_screen_items(&state, &mesh, [200, 200], |_, _| true);
        assert_eq!(selection.flags(), [true, true]);
    }
}

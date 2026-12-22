//! Vertex and face selection for the software renderer.
//!
//! Screen-space frustum (rectangle) and lasso (polygon) picking through a generic
//! 4x4 view-projection matrix, boundary / basement / material / sphere selection,
//! selection inversion and combination, back-face-aware face picking, visible-face
//! selection, and extraction / deletion of the selected region. Pure geometry on
//! `volpe_io::Mesh`; the viewport matrix is supplied by the caller so this module
//! carries no GUI dependency.

use volpe_io::Mesh;

use crate::octree::Octree;
use crate::views::{self, Camera};

/// A per-vertex selection mask, one flag per mesh position.
pub type Selection = Vec<bool>;

/// An empty selection (nothing selected).
pub fn empty(mesh: &Mesh) -> Selection {
    vec![false; mesh.positions.len()]
}

/// A full selection (every vertex selected).
pub fn all(mesh: &Mesh) -> Selection {
    vec![true; mesh.positions.len()]
}

/// Number of selected vertices.
pub fn count(sel: &Selection) -> usize {
    sel.iter().filter(|&&b| b).count()
}

/// Inverts a selection.
pub fn reverse(sel: &Selection) -> Selection {
    sel.iter().map(|&b| !b).collect()
}

/// Union of two selections (lengths must match).
pub fn union(a: &Selection, b: &Selection) -> Selection {
    a.iter().zip(b).map(|(&x, &y)| x || y).collect()
}

/// Intersection of two selections (lengths must match).
pub fn intersect(a: &Selection, b: &Selection) -> Selection {
    a.iter().zip(b).map(|(&x, &y)| x && y).collect()
}

/// Vertices in `a` but not in `b` (lengths must match).
pub fn subtract(a: &Selection, b: &Selection) -> Selection {
    a.iter().zip(b).map(|(&x, &y)| x && !y).collect()
}

/// Projects a world point to pixel coordinates and a normalized depth, matching
/// the renderer's convention (y down, depth increasing with distance). `None`
/// when the point is behind the camera.
fn screen(vp: &[[f32; 4]; 4], p: [f32; 3], width: f32, height: f32) -> Option<(f32, f32, f32)> {
    let x = vp[0][0] * p[0] + vp[0][1] * p[1] + vp[0][2] * p[2] + vp[0][3];
    let y = vp[1][0] * p[0] + vp[1][1] * p[1] + vp[1][2] * p[2] + vp[1][3];
    let z = vp[2][0] * p[0] + vp[2][1] * p[1] + vp[2][2] * p[2] + vp[2][3];
    let w = vp[3][0] * p[0] + vp[3][1] * p[1] + vp[3][2] * p[2] + vp[3][3];
    if w <= 1e-6 {
        return None;
    }
    Some(((x / w * 0.5 + 0.5) * width, (0.5 - y / w * 0.5) * height, z / w))
}

fn edge(ax: f32, ay: f32, bx: f32, by: f32, px: f32, py: f32) -> f32 {
    (bx - ax) * (py - ay) - (by - ay) * (px - ax)
}

/// Selects vertices whose projection falls inside the pixel rectangle
/// `[x0, y0, x1, y1]` (corners in any order). Vertices behind the camera are
/// never selected.
pub fn select_frustum(vp: &[[f32; 4]; 4], width: f32, height: f32, mesh: &Mesh, rect: [f32; 4]) -> Selection {
    let x0 = rect[0].min(rect[2]);
    let x1 = rect[0].max(rect[2]);
    let y0 = rect[1].min(rect[3]);
    let y1 = rect[1].max(rect[3]);
    mesh.positions
        .iter()
        .map(|&p| match screen(vp, p, width, height) {
            Some((x, y, _)) => x >= x0 && x <= x1 && y >= y0 && y <= y1,
            None => false,
        })
        .collect()
}

/// Ray-casting point-in-polygon test for a screen-space lasso.
pub fn in_polygon(poly: &[[f32; 2]], x: f32, y: f32) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = (poly[i][0], poly[i][1]);
        let (xj, yj) = (poly[j][0], poly[j][1]);
        if (yi > y) != (yj > y) {
            let t = (xj - xi) * (y - yi) / (yj - yi) + xi;
            if x < t {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Selects vertices whose projection falls inside a screen-space polygon (lasso).
/// Vertices behind the camera are never selected.
pub fn select_polygon(vp: &[[f32; 4]; 4], width: f32, height: f32, mesh: &Mesh, poly: &[[f32; 2]]) -> Selection {
    mesh.positions
        .iter()
        .map(|&p| match screen(vp, p, width, height) {
            Some((x, y, _)) => in_polygon(poly, x, y),
            None => false,
        })
        .collect()
}

/// Selects vertices that lie on a mesh boundary (an edge used by exactly one
/// face).
pub fn select_boundary(mesh: &Mesh) -> Selection {
    let mut sel = empty(mesh);
    for (a, b) in crate::boundary_edges(mesh) {
        if (a as usize) < sel.len() {
            sel[a as usize] = true;
        }
        if (b as usize) < sel.len() {
            sel[b as usize] = true;
        }
    }
    sel
}

/// Selects vertices on the negative side of a plane (the "basement" below a
/// cutting plane): `dot(p - point, normal) < 0`.
pub fn select_basement(mesh: &Mesh, point: [f32; 3], normal: [f32; 3]) -> Selection {
    mesh.positions
        .iter()
        .map(|p| {
            let d = (p[0] - point[0]) * normal[0]
                + (p[1] - point[1]) * normal[1]
                + (p[2] - point[2]) * normal[2];
            d < 0.0
        })
        .collect()
}

/// Selects every vertex within `tol` of the plane fitted to the `seed` vertices.
/// Returns `None` when the seed holds fewer than three points or is degenerate.
pub fn select_plane(mesh: &Mesh, seed: &Selection, tol: f64) -> Option<Selection> {
    let to_v3 = |p: &[f32; 3]| p.map(f64::from);
    let pts: Vec<_> = mesh.positions.iter().zip(seed).filter(|(_, &on)| on).map(|(p, _)| to_v3(p)).collect();
    let plane = volpe_geom::fit::plane(&pts)?;
    Some(mesh.positions.iter().map(|p| {
        let q = to_v3(p);
        let d: f64 = (0..3).map(|i| (q[i] - plane.point[i]) * plane.normal[i]).sum();
        d.abs() <= tol
    }).collect())
}

/// Selects vertices whose color is within `tol` (per-channel absolute difference)
/// of `color`. Vertices without a color are never selected.
pub fn select_material(mesh: &Mesh, color: [u8; 3], tol: u8) -> Selection {
    let mut sel = empty(mesh);
    if let Some(cs) = &mesh.colors {
        for (i, c) in cs.iter().enumerate() {
            if i >= sel.len() {
                break;
            }
            let d = (c[0] as i16 - color[0] as i16).abs().max((c[1] as i16 - color[1] as i16).abs()).max((c[2] as i16 - color[2] as i16).abs());
            sel[i] = d <= tol as i16;
        }
    }
    sel
}

/// Selects vertices within `radius` of `center` using the point octree.
pub fn select_sphere(mesh: &Mesh, center: [f32; 3], radius: f32) -> Selection {
    let mut sel = empty(mesh);
    if mesh.positions.is_empty() {
        return sel;
    }
    let tree = Octree::new(&mesh.positions);
    for i in tree.radius(center, radius) {
        if i < sel.len() {
            sel[i] = true;
        }
    }
    sel
}

/// Picks faces whose centroid projects inside the pixel rectangle. With
/// `pick_back` false only front-facing faces (positive screen winding) are
/// returned; with it true back-facing faces are included too.
pub fn pick_faces(vp: &[[f32; 4]; 4], width: f32, height: f32, mesh: &Mesh, rect: [f32; 4], pick_back: bool) -> Vec<usize> {
    let x0 = rect[0].min(rect[2]);
    let x1 = rect[0].max(rect[2]);
    let y0 = rect[1].min(rect[3]);
    let y1 = rect[1].max(rect[3]);
    let mut out = Vec::new();
    for (fi, f) in mesh.faces.iter().enumerate() {
        let (ia, ib, ic) = (f[0] as usize, f[1] as usize, f[2] as usize);
        if ia >= mesh.positions.len() || ib >= mesh.positions.len() || ic >= mesh.positions.len() {
            continue;
        }
        let Some((ax, ay, _)) = screen(vp, mesh.positions[ia], width, height) else { continue };
        let Some((bx, by, _)) = screen(vp, mesh.positions[ib], width, height) else { continue };
        let Some((cx, cy, _)) = screen(vp, mesh.positions[ic], width, height) else { continue };
        let area = edge(ax, ay, bx, by, cx, cy);
        if !pick_back && area >= 0.0 {
            continue;
        }
        let gx = (ax + bx + cx) / 3.0;
        let gy = (ay + by + cy) / 3.0;
        if gx >= x0 && gx <= x1 && gy >= y0 && gy <= y1 {
            out.push(fi);
        }
    }
    out
}

/// Selects the vertices of faces visible from a pinhole camera (software
/// z-buffer visibility, front-facing only).
pub fn select_visible(mesh: &Mesh, cam: &Camera) -> Selection {
    faces_to_vertices(mesh, &views::visible_faces(mesh, cam))
}

/// Converts a per-face mask into a per-vertex selection: a vertex is selected
/// when any face that references it is flagged.
pub fn faces_to_vertices(mesh: &Mesh, faces: &[bool]) -> Selection {
    let mut sel = empty(mesh);
    for (fi, f) in mesh.faces.iter().enumerate() {
        if fi < faces.len() && faces[fi] {
            for k in 0..3 {
                let v = f[k] as usize;
                if v < sel.len() {
                    sel[v] = true;
                }
            }
        }
    }
    sel
}

/// Keeps the selected vertices and the faces whose three vertices are all
/// selected, reindexing and carrying per-vertex attributes along.
pub fn extract(mesh: &Mesh, sel: &Selection) -> Mesh {
    let mut remap = vec![u32::MAX; mesh.positions.len()];
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut colors = Vec::new();
    let mut uvs = Vec::new();
    let has_n = mesh.normals.is_some();
    let has_c = mesh.colors.is_some();
    let has_u = mesh.uvs.is_some();
    let mut faces = Vec::new();
    let mut add = |old| {
        if remap[old] == u32::MAX {
            remap[old] = positions.len() as u32;
            positions.push(mesh.positions[old]);
            if let Some(value) = &mesh.normals {
                normals.push(value[old]);
            }
            if let Some(value) = &mesh.colors {
                colors.push(value[old]);
            }
            if let Some(value) = &mesh.uvs {
                uvs.push(value[old]);
            }
        }
        remap[old]
    };
    if mesh.faces.is_empty() {
        for (i, &selected) in sel.iter().take(mesh.positions.len()).enumerate() {
            if selected {
                add(i);
            }
        }
    }
    for f in &mesh.faces {
        let (a, b, c) = (f[0] as usize, f[1] as usize, f[2] as usize);
        if a >= sel.len() || b >= sel.len() || c >= sel.len() {
            continue;
        }
        if !(sel[a] && sel[b] && sel[c]) {
            continue;
        }
        faces.push([add(a), add(b), add(c)]);
    }
    Mesh {
        positions,
        faces,
        normals: if has_n { Some(normals) } else { None },
        colors: if has_c { Some(colors) } else { None },
        uvs: if has_u { Some(uvs) } else { None },
    }
}

/// Keeps the selected vertices and any face that touches at least one selected vertex,
/// reindexing and carrying per-vertex attributes along.
pub fn extract_any_vertex(mesh: &Mesh, sel: &Selection) -> Mesh {
    let mut remap = vec![u32::MAX; mesh.positions.len()];
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut colors = Vec::new();
    let mut uvs = Vec::new();
    let has_n = mesh.normals.is_some();
    let has_c = mesh.colors.is_some();
    let has_u = mesh.uvs.is_some();
    let mut faces = Vec::new();
    let mut add = |old| {
        if remap[old] == u32::MAX {
            remap[old] = positions.len() as u32;
            positions.push(mesh.positions[old]);
            if let Some(value) = &mesh.normals {
                normals.push(value[old]);
            }
            if let Some(value) = &mesh.colors {
                colors.push(value[old]);
            }
            if let Some(value) = &mesh.uvs {
                uvs.push(value[old]);
            }
        }
        remap[old]
    };
    if mesh.faces.is_empty() {
        for (i, &selected) in sel.iter().take(mesh.positions.len()).enumerate() {
            if selected {
                add(i);
            }
        }
    }
    for f in &mesh.faces {
        let (a, b, c) = (f[0] as usize, f[1] as usize, f[2] as usize);
        if a >= sel.len() || b >= sel.len() || c >= sel.len() {
            continue;
        }
        if !(sel[a] || sel[b] || sel[c]) {
            continue;
        }
        faces.push([add(a), add(b), add(c)]);
    }
    Mesh {
        positions,
        faces,
        normals: if has_n { Some(normals) } else { None },
        colors: if has_c { Some(colors) } else { None },
        uvs: if has_u { Some(uvs) } else { None },
    }
}

/// Removes the selected vertices (and any face touching them): the complement of
/// [`extract`].
pub fn delete(mesh: &Mesh, sel: &Selection) -> Mesh {
    extract(mesh, &reverse(sel))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cloud_selection_preserves_remaining_points_and_attributes() {
        let mesh = Mesh {
            positions: vec![[1.0, 0.0, 0.0], [2.0, 0.0, 0.0], [3.0, 0.0, 0.0]],
            colors: Some(vec![[3, 5, 7], [9, 11, 13], [15, 17, 19]]),
            ..Mesh::default()
        };
        let remaining = delete(&mesh, &vec![false, true, false]);
        assert_eq!(remaining.positions, vec![mesh.positions[0], mesh.positions[2]]);
        assert_eq!(remaining.colors, Some(vec![[3, 5, 7], [15, 17, 19]]));
    }

    /// Identity-ish view-projection: world x,y map straight to pixels on a
    /// 100x100 viewport, z is depth, w = 1 (orthographic, no flip on x).
    fn flat_vp() -> [[f32; 4]; 4] {
        // sx = (x*0.5+0.5)*100 => x in [-1,1] spans [0,100]; use scale 0.02 so
        // world [-50,50] spans the viewport. sy = (0.5 - y*0.5)*100.
        [
            [0.02, 0.0, 0.0, 0.0],
            [0.0, 0.02, 0.0, 0.0],
            [0.0, 0.0, 0.001, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
    }

    fn grid_mesh() -> Mesh {
        // 3x3 grid of vertices at x,y in {-40,0,40}, z = 0; two triangles per cell.
        let mut positions = Vec::new();
        for iy in 0..3 {
            for ix in 0..3 {
                positions.push([(ix as f32 - 1.0) * 40.0, (iy as f32 - 1.0) * 40.0, 0.0]);
            }
        }
        let mut faces = Vec::new();
        for iy in 0..2 {
            for ix in 0..2 {
                let a = (iy * 3 + ix) as u32;
                let b = a + 1;
                let c = a + 3;
                let d = c + 1;
                faces.push([a, b, d]);
                faces.push([a, d, c]);
            }
        }
        Mesh { positions, faces, ..Default::default() }
    }

    #[test]
    fn empty_all_reverse_count() {
        let m = grid_mesh();
        assert_eq!(count(&empty(&m)), 0);
        assert_eq!(count(&all(&m)), 9);
        let r = reverse(&empty(&m));
        assert_eq!(count(&r), 9);
        assert_eq!(reverse(&r), empty(&m));
    }

    #[test]
    fn combine_ops() {
        let a = vec![true, true, false, false];
        let b = vec![true, false, true, false];
        assert_eq!(union(&a, &b), vec![true, true, true, false]);
        assert_eq!(intersect(&a, &b), vec![true, false, false, false]);
        assert_eq!(subtract(&a, &b), vec![false, true, false, false]);
    }

    #[test]
    fn frustum_selects_center_region() {
        let m = grid_mesh();
        let vp = flat_vp();
        // center vertex (0,0) projects to (50,50); a tight box around it.
        let sel = select_frustum(&vp, 100.0, 100.0, &m, [45.0, 45.0, 55.0, 55.0]);
        assert_eq!(count(&sel), 1);
        assert!(sel[4]); // center of 3x3 grid
        // whole viewport selects everything.
        let full = select_frustum(&vp, 100.0, 100.0, &m, [0.0, 0.0, 100.0, 100.0]);
        assert_eq!(count(&full), 9);
    }

    #[test]
    fn frustum_corners_any_order() {
        let m = grid_mesh();
        let vp = flat_vp();
        let a = select_frustum(&vp, 100.0, 100.0, &m, [45.0, 45.0, 55.0, 55.0]);
        let b = select_frustum(&vp, 100.0, 100.0, &m, [55.0, 55.0, 45.0, 45.0]);
        assert_eq!(a, b);
    }

    #[test]
    fn polygon_lasso_matches_frustum_for_box() {
        let m = grid_mesh();
        let vp = flat_vp();
        let poly = [[45.0, 45.0], [55.0, 45.0], [55.0, 55.0], [45.0, 55.0]];
        let sel = select_polygon(&vp, 100.0, 100.0, &m, &poly);
        assert_eq!(count(&sel), 1);
        assert!(sel[4]);
        // degenerate polygon selects nothing.
        assert_eq!(count(&select_polygon(&vp, 100.0, 100.0, &m, &[[0.0, 0.0], [1.0, 1.0]])), 0);
    }

    #[test]
    fn behind_camera_not_selected() {
        let m = Mesh { positions: vec![[0.0, 0.0, -1000.0]], ..Default::default() };
        // w row makes w negative for this point: use a vp with w = -z*0.001.
        let vp = [
            [0.02, 0.0, 0.0, 0.0],
            [0.0, 0.02, 0.0, 0.0],
            [0.0, 0.0, 0.001, 0.0],
            [0.0, 0.0, 0.001, 0.0],
        ];
        // w = 0.001*(-1000) = -1 <= 1e-6 => behind.
        let sel = select_frustum(&vp, 100.0, 100.0, &m, [0.0, 0.0, 100.0, 100.0]);
        assert_eq!(count(&sel), 0);
    }

    #[test]
    fn boundary_of_open_grid() {
        let m = grid_mesh();
        let sel = select_boundary(&m);
        // center vertex (index 4) is interior; the 8 outer vertices are boundary.
        assert!(!sel[4]);
        assert_eq!(count(&sel), 8);
    }

    #[test]
    fn basement_below_plane() {
        let m = Mesh {
            positions: vec![[0.0, 0.0, -5.0], [0.0, 0.0, 0.0], [0.0, 0.0, 5.0]],
            ..Default::default()
        };
        let sel = select_basement(&m, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
        assert_eq!(sel, vec![true, false, false]);
    }

    #[test]
    fn material_by_color() {
        let m = Mesh {
            positions: vec![[0.0; 3]; 3],
            colors: Some(vec![[200, 10, 10], [10, 200, 10], [205, 12, 8]]),
            ..Default::default()
        };
        let sel = select_material(&m, [200, 10, 10], 8);
        assert_eq!(sel, vec![true, false, true]);
        // no colors => nothing selected.
        let plain = Mesh { positions: vec![[0.0; 3]; 3], ..Default::default() };
        assert_eq!(count(&select_material(&plain, [0, 0, 0], 255)), 0);
    }

    #[test]
    fn sphere_pick_radius() {
        let m = grid_mesh();
        let sel = select_sphere(&m, [0.0, 0.0, 0.0], 1.0);
        assert_eq!(count(&sel), 1);
        assert!(sel[4]);
        let wide = select_sphere(&m, [0.0, 0.0, 0.0], 100.0);
        assert_eq!(count(&wide), 9);
        assert_eq!(count(&select_sphere(&Mesh::default(), [0.0; 3], 1.0)), 0);
    }

    #[test]
    fn pick_faces_front_and_back() {
        // Single triangle facing the camera (positive screen winding).
        let m = Mesh {
            positions: vec![[-10.0, -10.0, 0.0], [10.0, -10.0, 0.0], [0.0, 10.0, 0.0]],
            faces: vec![[0, 1, 2]],
            ..Default::default()
        };
        let vp = flat_vp();
        let rect = [0.0, 0.0, 100.0, 100.0];
        let front = pick_faces(&vp, 100.0, 100.0, &m, rect, false);
        // winding of (a,b,c) under y-down screen: compute sign expectation.
        let both = pick_faces(&vp, 100.0, 100.0, &m, rect, true);
        assert_eq!(both.len(), 1);
        // reversed winding triangle is back-facing.
        let rev = Mesh { faces: vec![[0, 2, 1]], ..m.clone() };
        let rev_front = pick_faces(&vp, 100.0, 100.0, &rev, rect, false);
        let rev_both = pick_faces(&vp, 100.0, 100.0, &rev, rect, true);
        assert_eq!(rev_both.len(), 1);
        assert_eq!(front.len() + rev_front.len(), 1);
    }

    #[test]
    fn faces_to_vertices_and_extract() {
        let m = grid_mesh();
        let mut fm = vec![false; m.faces.len()];
        fm[0] = true; // first triangle [0,1,4]
        let sel = faces_to_vertices(&m, &fm);
        assert!(sel[0] && sel[1] && sel[4]);
        assert_eq!(count(&sel), 3);
        let sub = extract(&m, &sel);
        assert_eq!(sub.positions.len(), 3);
        assert_eq!(sub.faces.len(), 1);
        assert_eq!(sub.faces[0], [0, 1, 2]);
    }

    #[test]
    fn extract_carries_attributes() {
        let m = Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [9.0, 9.0, 9.0]],
            faces: vec![[0, 1, 2]],
            normals: Some(vec![[0.0, 0.0, 1.0]; 4]),
            colors: Some(vec![[10, 20, 30], [40, 50, 60], [70, 80, 90], [0, 0, 0]]),
            uvs: Some(vec![[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]]),
        };
        let sel = vec![true, true, true, false];
        let sub = extract(&m, &sel);
        assert_eq!(sub.positions.len(), 3);
        assert_eq!(sub.colors.unwrap()[2], [70, 80, 90]);
        assert_eq!(sub.uvs.unwrap()[1], [1.0, 0.0]);
        assert_eq!(sub.normals.unwrap().len(), 3);
    }

    #[test]
    fn delete_is_complement_of_extract() {
        // Two disjoint triangles: selecting one whole triangle partitions cleanly.
        let m = Mesh {
            positions: vec![
                [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0],
                [5.0, 0.0, 0.0], [6.0, 0.0, 0.0], [5.0, 1.0, 0.0],
            ],
            faces: vec![[0, 1, 2], [3, 4, 5]],
            ..Default::default()
        };
        let sel = vec![true, true, true, false, false, false];
        let kept = extract(&m, &sel);
        let removed = delete(&m, &sel);
        assert_eq!(kept.faces.len(), 1);
        assert_eq!(removed.faces.len(), 1);
        assert_eq!(kept.positions.len() + removed.positions.len(), m.positions.len());
        assert_eq!(removed.positions[0], [5.0, 0.0, 0.0]);
        // deleting nothing keeps the whole mesh.
        let none = delete(&m, &empty(&m));
        assert_eq!(none.positions.len(), m.positions.len());
        assert_eq!(none.faces.len(), m.faces.len());
    }

    #[test]
    fn visible_selection_uses_camera() {
        use volpe_geom::pose::Pose;
        // A single front-facing triangle seen by a camera at +Z looking toward -Z.
        let m = Mesh {
            positions: vec![[-10.0, -10.0, 0.0], [10.0, -10.0, 0.0], [0.0, 10.0, 0.0]],
            faces: vec![[0, 1, 2]],
            ..Default::default()
        };
        // pose maps world into camera frame (+Z forward): camera at z=100 looking
        // toward origin means world z -> camera depth = 100 - z.
        let pose = Pose { rot: [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]], trans: [0.0, 0.0, 100.0] };
        let cam = Camera { fx: 100.0, fy: 100.0, cx: 50.0, cy: 50.0, width: 100, height: 100, pose };
        let sel = select_visible(&m, &cam);
        assert_eq!(count(&sel), 3);
    }

    #[test]
    fn plane_selection_extends_the_seed() {
        let mut positions: Vec<[f32; 3]> = (0..25).map(|i| [(i % 5) as f32, (i / 5) as f32, 2.0]).collect();
        positions.push([1.0, 1.0, 5.0]);
        let mesh = Mesh { positions, ..Mesh::default() };
        let mut seed = empty(&mesh);
        for i in [0, 1, 5, 6] {
            seed[i] = true;
        }
        let sel = select_plane(&mesh, &seed, 0.1).unwrap();
        assert_eq!(count(&sel), 25);
        assert!(!sel[25]);
        assert!(select_plane(&mesh, &empty(&mesh), 0.1).is_none());
    }
}

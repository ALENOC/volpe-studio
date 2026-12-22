//! Face visibility and best-view selection for projective texturing.
//!
//! A software z-buffer decides which faces each pinhole camera can see; a greedy
//! score (viewing-angle cosine times projected resolution) then picks one source
//! view per face. A Potts-model MRF over the face adjacency graph, solved by
//! min-sum loopy belief propagation, refines those labels so neighbouring faces
//! prefer a common view unless the data cost strongly disagrees. Hand-rolled on
//! `volpe-geom`. Depth is interpolated linearly in screen space, which is
//! adequate for visibility ordering at scan scale.

use std::collections::HashMap;
use volpe_geom::linalg::{self, V3};
use volpe_geom::pose::Pose;
use volpe_io::Mesh;

/// Sentinel for a face that no camera can see.
pub const NO_VIEW: usize = usize::MAX;

/// A pinhole camera. `pose` maps world points into the camera frame (+Z forward).
#[derive(Debug, Clone, Copy)]
pub struct Camera {
    /// Focal length in pixels, x.
    pub fx: f64,
    /// Focal length in pixels, y.
    pub fy: f64,
    /// Principal point, x.
    pub cx: f64,
    /// Principal point, y.
    pub cy: f64,
    /// Sensor width in pixels.
    pub width: usize,
    /// Sensor height in pixels.
    pub height: usize,
    /// World-to-camera rigid transform.
    pub pose: Pose,
}

impl Camera {
    /// World-space position of the camera center.
    pub fn center(&self) -> V3 {
        self.pose.inverse().apply([0.0; 3])
    }

    /// Projects a world point to pixel coordinates and camera depth. `None` when
    /// the point is behind the image plane or outside the sensor.
    pub fn project(&self, p: V3) -> Option<([f64; 2], f64)> {
        let (uv, z) = project_raw(self, p)?;
        if uv[0] < 0.0 || uv[1] < 0.0 || uv[0] >= self.width as f64 || uv[1] >= self.height as f64 {
            return None;
        }
        Some((uv, z))
    }
}

/// Projection without the sensor bounds check, for rasterization clipping.
fn project_raw(cam: &Camera, p: V3) -> Option<([f64; 2], f64)> {
    let pc = cam.pose.apply(p);
    if pc[2] <= 1e-9 {
        return None;
    }
    Some(([cam.fx * pc[0] / pc[2] + cam.cx, cam.fy * pc[1] / pc[2] + cam.cy], pc[2]))
}

fn v3(p: [f32; 3]) -> V3 {
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

fn centroid(mesh: &Mesh, f: [u32; 3]) -> V3 {
    let a = v3(mesh.positions[f[0] as usize]);
    let b = v3(mesh.positions[f[1] as usize]);
    let c = v3(mesh.positions[f[2] as usize]);
    linalg::scale(linalg::add(linalg::add(a, b), c), 1.0 / 3.0)
}

/// Per-face visibility from one camera via a software z-buffer. A face is
/// visible when it is the closest front-facing surface at one or more pixels.
pub fn visible_faces(mesh: &Mesh, cam: &Camera) -> Vec<bool> {
    let normals = crate::normals::face_normals(mesh);
    raster_visibility(mesh, cam, &normals)
}

const NEAR_CLIP: f64 = 1e-3;

fn clip_cam_tri_near(cam: &Camera, tri: [V3; 3]) -> Vec<([f64; 2], f64)> {
    let mut cpts: Vec<V3> = Vec::with_capacity(4);
    for k in 0..3 {
        let a = cam.pose.apply(tri[k]);
        let b = cam.pose.apply(tri[(k + 1) % 3]);
        if a[2] >= NEAR_CLIP {
            cpts.push(a);
        }
        if (a[2] >= NEAR_CLIP) != (b[2] >= NEAR_CLIP) {
            let t = (NEAR_CLIP - a[2]) / (b[2] - a[2]);
            cpts.push([
                a[0] + t * (b[0] - a[0]),
                a[1] + t * (b[1] - a[1]),
                NEAR_CLIP,
            ]);
        }
    }
    cpts.into_iter()
        .map(|pc| ([cam.fx * pc[0] / pc[2] + cam.cx, cam.fy * pc[1] / pc[2] + cam.cy], pc[2]))
        .collect()
}

fn raster_visibility(mesh: &Mesh, cam: &Camera, normals: &[[f32; 3]]) -> Vec<bool> {
    let n = mesh.faces.len();
    let mut vis = vec![false; n];
    if cam.width == 0 || cam.height == 0 {
        return vis;
    }
    let npix = cam.width * cam.height;
    let mut zbuf = vec![f64::INFINITY; npix];
    let mut fbuf = vec![usize::MAX; npix];
    let center = cam.center();
    let (wf, hf) = (cam.width as f64, cam.height as f64);
    for (fi, &f) in mesh.faces.iter().enumerate() {
        let cen = centroid(mesh, f);
        let nrm = v3(normals[fi]);
        if linalg::dot(nrm, linalg::sub(center, cen)) <= 0.0 {
            continue; // back-facing
        }
        let poly = clip_cam_tri_near(
            cam,
            [
                v3(mesh.positions[f[0] as usize]),
                v3(mesh.positions[f[1] as usize]),
                v3(mesh.positions[f[2] as usize]),
            ],
        );
        if poly.len() < 3 {
            continue;
        }
        for ti in 1..poly.len() - 1 {
            let p = [poly[0].0, poly[ti].0, poly[ti + 1].0];
            let z = [poly[0].1, poly[ti].1, poly[ti + 1].1];
            let denom = (p[1][1] - p[2][1]) * (p[0][0] - p[2][0])
                + (p[2][0] - p[1][0]) * (p[0][1] - p[2][1]);
            if denom.abs() < 1e-12 {
                continue;
            }
            let min_x = p.iter().map(|q| q[0]).fold(f64::INFINITY, f64::min).floor().max(0.0) as usize;
            let max_x = p.iter().map(|q| q[0]).fold(f64::NEG_INFINITY, f64::max).ceil().min(wf) as usize;
            let min_y = p.iter().map(|q| q[1]).fold(f64::INFINITY, f64::min).floor().max(0.0) as usize;
            let max_y = p.iter().map(|q| q[1]).fold(f64::NEG_INFINITY, f64::max).ceil().min(hf) as usize;
            for y in min_y..max_y.min(cam.height) {
                for x in min_x..max_x.min(cam.width) {
                    let px = x as f64 + 0.5;
                    let py = y as f64 + 0.5;
                    let w0 = ((p[1][1] - p[2][1]) * (px - p[2][0])
                        + (p[2][0] - p[1][0]) * (py - p[2][1])) / denom;
                    let w1 = ((p[2][1] - p[0][1]) * (px - p[2][0])
                        + (p[0][0] - p[2][0]) * (py - p[2][1])) / denom;
                    let w2 = 1.0 - w0 - w1;
                    if w0 < -1e-9 || w1 < -1e-9 || w2 < -1e-9 {
                        continue;
                    }
                    let inv_z = w0 / z[0] + w1 / z[1] + w2 / z[2];
                    if inv_z <= 0.0 {
                        continue;
                    }
                    let depth = 1.0 / inv_z;
                    let idx = y * cam.width + x;
                    if depth < zbuf[idx] {
                        zbuf[idx] = depth;
                        fbuf[idx] = fi;
                    }
                }
            }
        }
    }
    for &fi in &fbuf {
        if fi != usize::MAX {
            vis[fi] = true;
        }
    }
    vis
}

/// Perspective-correct z-buffer depth image of a mesh seen from one camera.
/// Returns camera-space depth per pixel (same units as the mesh, millimetres),
/// `0.0` where no surface projects. The nearest surface wins at each pixel;
/// triangles straddling the near plane are clipped cleanly.
pub fn depth_image(mesh: &Mesh, cam: &Camera) -> Vec<f32> {
    let npix = cam.width * cam.height;
    let mut zbuf = vec![f64::INFINITY; npix];
    if npix == 0 {
        return Vec::new();
    }
    let (wf, hf) = (cam.width as f64, cam.height as f64);
    for &f in &mesh.faces {
        let poly = clip_cam_tri_near(
            cam,
            [
                v3(mesh.positions[f[0] as usize]),
                v3(mesh.positions[f[1] as usize]),
                v3(mesh.positions[f[2] as usize]),
            ],
        );
        if poly.len() < 3 {
            continue;
        }
        for ti in 1..poly.len() - 1 {
            let p = [poly[0].0, poly[ti].0, poly[ti + 1].0];
            let z = [poly[0].1, poly[ti].1, poly[ti + 1].1];
            let denom = (p[1][1] - p[2][1]) * (p[0][0] - p[2][0])
                + (p[2][0] - p[1][0]) * (p[0][1] - p[2][1]);
            if denom.abs() < 1e-12 {
                continue;
            }
            let min_x = p.iter().map(|q| q[0]).fold(f64::INFINITY, f64::min).floor().max(0.0) as usize;
            let max_x = p.iter().map(|q| q[0]).fold(f64::NEG_INFINITY, f64::max).ceil().min(wf) as usize;
            let min_y = p.iter().map(|q| q[1]).fold(f64::INFINITY, f64::min).floor().max(0.0) as usize;
            let max_y = p.iter().map(|q| q[1]).fold(f64::NEG_INFINITY, f64::max).ceil().min(hf) as usize;
            for y in min_y..max_y.min(cam.height) {
                for x in min_x..max_x.min(cam.width) {
                    let px = x as f64 + 0.5;
                    let py = y as f64 + 0.5;
                    let w0 = ((p[1][1] - p[2][1]) * (px - p[2][0])
                        + (p[2][0] - p[1][0]) * (py - p[2][1])) / denom;
                    let w1 = ((p[2][1] - p[0][1]) * (px - p[2][0])
                        + (p[0][0] - p[2][0]) * (py - p[2][1])) / denom;
                    let w2 = 1.0 - w0 - w1;
                    if w0 < -1e-9 || w1 < -1e-9 || w2 < -1e-9 {
                        continue;
                    }
                    let inv_z = w0 / z[0] + w1 / z[1] + w2 / z[2];
                    if inv_z <= 0.0 {
                        continue;
                    }
                    let depth = 1.0 / inv_z;
                    let idx = y * cam.width + x;
                    if depth < zbuf[idx] {
                        zbuf[idx] = depth;
                    }
                }
            }
        }
    }
    zbuf.iter().map(|&z| if z.is_finite() { z as f32 } else { 0.0 }).collect()
}

/// Per-face, per-camera view score (viewing-angle cosine times projected
/// resolution). A face not visible in a camera gets `NEG_INFINITY`.
fn view_scores(mesh: &Mesh, cams: &[Camera]) -> Vec<Vec<f64>> {
    let n = mesh.faces.len();
    let mut scores = vec![vec![f64::NEG_INFINITY; cams.len()]; n];
    let normals = crate::normals::face_normals(mesh);
    for (ci, cam) in cams.iter().enumerate() {
        let vis = raster_visibility(mesh, cam, &normals);
        let center = cam.center();
        for fi in 0..n {
            if !vis[fi] {
                continue;
            }
            let cen = centroid(mesh, mesh.faces[fi]);
            let nrm = v3(normals[fi]);
            let cos = linalg::dot(nrm, linalg::normalize(linalg::sub(center, cen))).max(0.0);
            let z = cam.pose.apply(cen)[2].max(1e-9);
            scores[fi][ci] = cos * cam.fx * cam.fy / (z * z);
        }
    }
    scores
}

/// Greedy best-view selection: for each face pick the visible camera with the
/// highest score (viewing-angle cosine times projected resolution). Faces seen
/// by no camera get [`NO_VIEW`].
pub fn select_views(mesh: &Mesh, cams: &[Camera]) -> Vec<usize> {
    view_scores(mesh, cams)
        .iter()
        .map(|row| {
            let mut best = NO_VIEW;
            let mut bs = f64::NEG_INFINITY;
            for (ci, &s) in row.iter().enumerate() {
                if s > bs {
                    bs = s;
                    best = ci;
                }
            }
            best
        })
        .collect()
}

/// Face adjacency: two faces are neighbours when they share an undirected edge.
fn face_adjacency(mesh: &Mesh) -> Vec<Vec<usize>> {
    let mut edge_faces: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (fi, f) in mesh.faces.iter().enumerate() {
        for k in 0..3 {
            let a = f[k];
            let b = f[(k + 1) % 3];
            let key = if a < b { (a, b) } else { (b, a) };
            edge_faces.entry(key).or_default().push(fi);
        }
    }
    let mut adj = vec![Vec::new(); mesh.faces.len()];
    for faces in edge_faces.values() {
        for i in 0..faces.len() {
            for j in 0..faces.len() {
                if i != j {
                    adj[faces[i]].push(faces[j]);
                }
            }
        }
    }
    for list in &mut adj {
        list.sort_unstable();
        list.dedup();
    }
    adj
}

/// Min-sum loopy belief propagation on a Potts-label MRF. `data[f][l]` is the
/// cost of assigning label `l` to node `f`; `adj[f]` lists neighbouring nodes.
/// Each directed edge carries a message; a sweep sets
/// `m_{f->g}(l_g) = min_{l_f} [ data_f(l_f) + sum_{h in N(f)\g} m_{h->f}(l_f)
/// + lambda * (l_f != l_g) ]`, normalized by its minimum. After `iters` sweeps
/// the label of `f` is the argmin of its belief
/// `data_f(l) + sum_{h in N(f)} m_{h->f}(l)`. With `lambda == 0` the nodes
/// decouple and each picks its own cheapest label. An empty label set yields
/// [`NO_VIEW`] for every node.
pub fn refine_labels(data: &[Vec<f64>], adj: &[Vec<usize>], lambda: f64, iters: usize) -> Vec<usize> {
    let n = data.len();
    let ncams = data.first().map(|r| r.len()).unwrap_or(0);
    if ncams == 0 {
        return vec![NO_VIEW; n];
    }
    let mut msgs: HashMap<(usize, usize), Vec<f64>> = HashMap::new();
    for f in 0..n {
        for &g in &adj[f] {
            msgs.insert((f, g), vec![0.0; ncams]);
        }
    }
    for _ in 0..iters {
        let mut next: HashMap<(usize, usize), Vec<f64>> = HashMap::new();
        for f in 0..n {
            for &g in &adj[f] {
                let mut a = data[f].clone();
                for &h in &adj[f] {
                    if h == g {
                        continue;
                    }
                    if let Some(m) = msgs.get(&(h, f)) {
                        for l in 0..ncams {
                            a[l] += m[l];
                        }
                    }
                }
                // Exact O(K) min-sum Potts transform using smallest & second-smallest belief
                let (mut min1_val, mut min1_idx) = (f64::INFINITY, 0usize);
                let mut min2_val = f64::INFINITY;
                for (lf, &val) in a.iter().enumerate() {
                    if val < min1_val {
                        min2_val = min1_val;
                        min1_val = val;
                        min1_idx = lf;
                    } else if val < min2_val {
                        min2_val = val;
                    }
                }
                let mut m = vec![0.0; ncams];
                for lg in 0..ncams {
                    let best_other = if lg == min1_idx { min2_val } else { min1_val };
                    m[lg] = a[lg].min(best_other + lambda);
                }
                let mn = m.iter().cloned().fold(f64::INFINITY, f64::min);
                if mn.is_finite() {
                    for v in &mut m {
                        *v -= mn;
                    }
                }
                next.insert((f, g), m);
            }
        }
        msgs = next;
    }
    let mut labels = vec![0usize; n];
    for f in 0..n {
        let mut b = data[f].clone();
        for &h in &adj[f] {
            if let Some(m) = msgs.get(&(h, f)) {
                for l in 0..ncams {
                    b[l] += m[l];
                }
            }
        }
        let mut best = 0;
        let mut bv = f64::INFINITY;
        for l in 0..ncams {
            if b[l] < bv {
                bv = b[l];
                best = l;
            }
        }
        labels[f] = best;
    }
    labels
}

/// Potts MRF energy of a labelling: sum of data costs plus `lambda` per adjacent
/// pair whose labels differ. Used to compare greedy and refined selections.
pub fn label_energy(data: &[Vec<f64>], adj: &[Vec<usize>], labels: &[usize], lambda: f64) -> f64 {
    let mut e = 0.0;
    for f in 0..data.len() {
        if let Some(&l) = labels.get(f) {
            if l < data[f].len() {
                e += data[f][l];
            }
        }
    }
    for f in 0..adj.len() {
        for &g in &adj[f] {
            if f < g {
                if let (Some(&a), Some(&b)) = (labels.get(f), labels.get(g)) {
                    if a != b {
                        e += lambda;
                    }
                }
            }
        }
    }
    e
}

/// Cost assigned to a (face, camera) pair the face is not visible in. Large
/// enough that smoothness never overrides visibility.
const INVISIBLE: f64 = 1e6;

/// MRF-refined best-view selection. Starts from the per-face view scores, turns
/// them into a normalized data cost (best view 0, other visible views in [0,1],
/// invisible views [`INVISIBLE`]), and runs [`refine_labels`] over the face
/// adjacency graph with Potts weight `lambda`. Faces seen by no camera keep
/// [`NO_VIEW`]. With `lambda == 0` this equals [`select_views`].
pub fn refine_views(mesh: &Mesh, cams: &[Camera], lambda: f64, iters: usize) -> Vec<usize> {
    let n = mesh.faces.len();
    if cams.is_empty() {
        return vec![NO_VIEW; n];
    }
    let scores = view_scores(mesh, cams);
    let ncams = cams.len();
    let active: Vec<bool> = scores.iter().map(|r| r.iter().any(|s| s.is_finite())).collect();
    let mut data = vec![vec![0.0; ncams]; n];
    for fi in 0..n {
        if !active[fi] {
            continue;
        }
        let m = scores[fi].iter().cloned().fold(f64::NEG_INFINITY, f64::max).max(1e-9);
        for l in 0..ncams {
            data[fi][l] = if scores[fi][l].is_finite() { (m - scores[fi][l]) / m } else { INVISIBLE };
        }
    }
    let mut adj = face_adjacency(mesh);
    for fi in 0..n {
        adj[fi].retain(|&g| active[fi] && active[g]);
    }
    let mut labels = refine_labels(&data, &adj, lambda, iters);
    for fi in 0..n {
        if !active[fi] {
            labels[fi] = NO_VIEW;
        }
    }
    labels
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cam_at_origin() -> Camera {
        Camera { fx: 100.0, fy: 100.0, cx: 50.0, cy: 50.0, width: 100, height: 100, pose: Pose::identity() }
    }

    /// Triangle at z = 2 whose normal points toward the camera at the origin.
    fn front_tri() -> Mesh {
        Mesh {
            positions: vec![[-0.5, -0.5, 2.0], [0.0, 0.5, 2.0], [0.5, -0.5, 2.0]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 1, 2]],
        }
    }

    #[test]
    fn front_triangle_visible_and_selected() {
        let m = front_tri();
        let cam = cam_at_origin();
        assert!(cam.project([0.0, 0.0, 2.0]).is_some());
        assert_eq!(visible_faces(&m, &cam), vec![true]);
        assert_eq!(select_views(&m, &[cam]), vec![0]);
    }

    #[test]
    fn back_triangle_not_visible() {
        let mut m = front_tri();
        m.faces = vec![[0, 2, 1]]; // reverse winding: normal points away
        let cam = cam_at_origin();
        assert_eq!(visible_faces(&m, &cam), vec![false]);
        assert_eq!(select_views(&m, &[cam]), vec![NO_VIEW]);
    }

    #[test]
    fn occlusion_front_wins() {
        let mut m = front_tri();
        // a second, farther triangle with the same footprint
        m.positions.extend_from_slice(&[[-0.5, -0.5, 4.0], [0.0, 0.5, 4.0], [0.5, -0.5, 4.0]]);
        m.faces.push([3, 4, 5]);
        let cam = cam_at_origin();
        assert_eq!(visible_faces(&m, &cam), vec![true, false]);
    }

    #[test]
    fn head_on_camera_beats_grazing() {
        let m = front_tri();
        let head_on = cam_at_origin();
        let mut grazing = cam_at_origin();
        grazing.pose = Pose::from_rt(linalg::mat3_identity(), [1.0, 0.0, 0.0]);
        assert_eq!(visible_faces(&m, &head_on), vec![true]);
        assert_eq!(visible_faces(&m, &grazing), vec![true]);
        assert_eq!(select_views(&m, &[grazing, head_on]), vec![1]);
    }

    #[test]
    fn no_cameras_all_no_view() {
        let m = front_tri();
        assert_eq!(select_views(&m, &[]), vec![NO_VIEW]);
    }

    fn quad(z: f32) -> Mesh {
        Mesh {
            positions: vec![[-0.5, -0.5, z], [0.5, -0.5, z], [0.5, 0.5, z], [-0.5, 0.5, z]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 1, 2], [0, 2, 3]],
        }
    }

    #[test]
    fn depth_image_fronto_parallel_quad() {
        let cam = cam_at_origin();
        let d = depth_image(&quad(2.0), &cam);
        assert!((d[50 * 100 + 50] - 2.0).abs() < 1e-3, "center {}", d[50 * 100 + 50]);
        assert_eq!(d[10 * 100 + 10], 0.0);
    }

    #[test]
    fn depth_image_nearer_surface_wins() {
        let mut m = quad(2.0);
        m.positions.extend_from_slice(&[[-0.5, -0.5, 4.0], [0.5, -0.5, 4.0], [0.5, 0.5, 4.0], [-0.5, 0.5, 4.0]]);
        m.faces.extend_from_slice(&[[4, 5, 6], [4, 6, 7]]);
        let d = depth_image(&m, &cam_at_origin());
        assert!((d[50 * 100 + 50] - 2.0).abs() < 1e-3);
    }

    #[test]
    fn depth_image_tilted_plane_is_perspective_correct() {
        // plane z = 2 + 0.5*x; a pixel ray hits it at t = 2 / (1 - 0.5*dx)
        let m = Mesh {
            positions: vec![[-1.0, -1.0, 1.5], [1.0, -1.0, 2.5], [1.0, 1.0, 2.5], [-1.0, 1.0, 1.5]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 1, 2], [0, 2, 3]],
        };
        let cam = cam_at_origin();
        let d = depth_image(&m, &cam);
        let dx = (75.5 - cam.cx) / cam.fx;
        let expected = 2.0 / (1.0 - 0.5 * dx);
        assert!((f64::from(d[50 * 100 + 75]) - expected).abs() < 1e-2, "got {} want {expected}", d[50 * 100 + 75]);
    }

    #[test]
    fn depth_image_empty_and_behind_camera() {
        let cam = cam_at_origin();
        assert!(depth_image(&Mesh::default(), &cam).iter().all(|&z| z == 0.0));
        let behind = Mesh {
            positions: vec![[-0.5, -0.5, -2.0], [0.5, -0.5, -2.0], [0.0, 0.5, -2.0]],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 1, 2]],
        };
        assert!(depth_image(&behind, &cam).iter().all(|&z| z == 0.0));
    }

    fn cube() -> Mesh {
        Mesh {
            positions: vec![
                [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0],
            ],
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![
                [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
                [2, 3, 7], [2, 7, 6], [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
            ],
        }
    }

    #[test]
    fn zero_smoothness_picks_cheapest_label_per_node() {
        let data = vec![vec![0.0, 1.0], vec![1.0, 0.0], vec![0.5, 0.2]];
        let adj = vec![vec![1], vec![0, 2], vec![1]];
        assert_eq!(refine_labels(&data, &adj, 0.0, 10), vec![0, 1, 1]);
    }

    #[test]
    fn smoothness_unifies_adjacent_nodes() {
        // node 0 mildly prefers label 0, node 1 strongly prefers label 1;
        // a large Potts weight makes both take label 1 to avoid the seam.
        let data = vec![vec![0.0, 0.1], vec![0.3, 0.0]];
        let adj = vec![vec![1], vec![0]];
        let lambda = 1.0;
        let refined = refine_labels(&data, &adj, lambda, 40);
        assert_eq!(refined, vec![1, 1]);
        let greedy = vec![0, 1];
        assert!(label_energy(&data, &adj, &refined, lambda) < label_energy(&data, &adj, &greedy, lambda));
    }

    #[test]
    fn smoothness_propagates_along_a_chain() {
        // ends pinned to opposite labels, neutral middle joins the cheaper side
        let data = vec![vec![0.0, INVISIBLE], vec![0.3, 0.4], vec![INVISIBLE, 0.0]];
        let adj = vec![vec![1], vec![0, 2], vec![1]];
        let labels = refine_labels(&data, &adj, 0.5, 40);
        assert_eq!(labels[0], 0);
        assert_eq!(labels[2], 1);
        assert_eq!(labels[1], 0);
    }

    #[test]
    fn empty_label_set_gives_no_view() {
        let data: Vec<Vec<f64>> = vec![vec![], vec![]];
        let adj = vec![vec![1], vec![0]];
        assert_eq!(refine_labels(&data, &adj, 1.0, 5), vec![NO_VIEW, NO_VIEW]);
    }

    #[test]
    fn refine_views_zero_lambda_matches_select() {
        let m = cube();
        let head_on = cam_at_origin();
        let mut side = cam_at_origin();
        side.pose = Pose::from_rt(linalg::mat3_identity(), [1.0, 0.0, 0.0]);
        let cams = [head_on, side];
        assert_eq!(refine_views(&m, &cams, 0.0, 10), select_views(&m, &cams));
        let t = front_tri();
        assert_eq!(refine_views(&t, &cams, 0.0, 10), select_views(&t, &cams));
    }

    #[test]
    fn refine_views_keeps_no_view_and_handles_no_cameras() {
        let mut m = front_tri();
        m.faces = vec![[0, 2, 1]]; // back-facing
        let cam = cam_at_origin();
        assert_eq!(refine_views(&m, &[cam], 0.5, 10), vec![NO_VIEW]);
        assert_eq!(refine_views(&m, &[], 0.5, 10), vec![NO_VIEW]);
    }

    #[test]
    fn refine_views_labels_are_valid_views() {
        let m = cube();
        let head_on = cam_at_origin();
        let mut side = cam_at_origin();
        side.pose = Pose::from_rt(linalg::mat3_identity(), [1.0, 0.0, 0.0]);
        let cams = [head_on, side];
        let labels = refine_views(&m, &cams, 0.5, 20);
        assert_eq!(labels.len(), m.faces.len());
        for l in labels {
            assert!(l == NO_VIEW || l < cams.len(), "label {}", l);
        }
    }
}

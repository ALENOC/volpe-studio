//! Editing tools operating on a whole mesh: mirror, reorientation, rigid
//! transform, merging and conversion to a point cloud.
//!
//! These are the mesh-level entry points behind the mirror, reorient and align
//! actions. Registration itself lives in `volpe-recon`; fusion, simplification,
//! denoising, hole filling and outlier removal live in `volpe-tsdf`,
//! `volpe-mesh` (smooth/simplify/holes) and `volpe-geom::filters`; export/import
//! live in `volpe-io`.

use crate::normals;
use volpe_geom::cloud::PointCloud;
use volpe_geom::fit;
use volpe_geom::linalg::{self, Mat3, V3};
use volpe_geom::pose::Pose;
use volpe_io::Mesh;

/// Reflects a mesh across the plane through the origin with the given normal.
/// Face winding is reversed so the surface keeps its outward orientation.
pub fn mirror(mesh: &Mesh, normal: V3) -> Mesh {
    mirror_about(mesh, [0.0, 0.0, 0.0], normal)
}

/// Reflects a mesh across an arbitrary plane (point + normal). Positions and
/// normals are mirrored; face winding is reversed; colors and UVs are kept.
pub fn mirror_about(mesh: &Mesh, point: V3, normal: V3) -> Mesh {
    if linalg::norm2(normal) < 1e-24 || !normal.iter().all(|v| v.is_finite()) {
        return mesh.clone();
    }
    let n = linalg::normalize(normal);
    let reflect = |v: V3| -> V3 {
        let d = linalg::dot(linalg::sub(v, point), n);
        linalg::sub(v, linalg::scale(n, 2.0 * d))
    };
    let positions = mesh.positions.iter().map(|p| to_f32(reflect(to_f64(*p)))).collect();
    let normals = mesh.normals.as_ref().map(|ns| {
        ns.iter()
            .map(|v| {
                let d = linalg::dot(to_f64(*v), n);
                to_f32(linalg::normalize(linalg::sub(to_f64(*v), linalg::scale(n, 2.0 * d))))
            })
            .collect()
    });
    let faces = mesh.faces.iter().map(|f| [f[0], f[2], f[1]]).collect();
    Mesh { positions, normals, colors: mesh.colors.clone(), uvs: mesh.uvs.clone(), faces }
}

/// Reorients a mesh so a fitted target face lies at the origin with its normal
/// aligned to `target`. `face_points` are samples on the face to align (at least
/// three). Returns `None` when the plane fit fails.
pub fn reorient(mesh: &Mesh, face_points: &[V3], target: V3) -> Option<Mesh> {
    if linalg::norm2(target) < 1e-24 || !target.iter().all(|v| v.is_finite()) {
        return None;
    }
    let mut plane = fit::plane(face_points)?;
    // Disambiguate SVD plane normal sign using nearby surface normals (or mean mesh normal).
    let surf_normals = mesh.normals.clone().unwrap_or_else(|| normals::angle_weighted(mesh));
    if !surf_normals.is_empty() && !mesh.positions.is_empty() {
        let mut scored: Vec<(f64, usize)> = mesh
            .positions
            .iter()
            .enumerate()
            .map(|(i, &p)| (linalg::dist(to_f64(p), plane.point), i))
            .collect();
        scored.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut ref_n = [0.0f64; 3];
        for &(_, i) in scored.iter().take(16) {
            ref_n = linalg::add(ref_n, to_f64(surf_normals[i]));
        }
        if linalg::norm2(ref_n) > 1e-18 && linalg::dot(plane.normal, ref_n) < 0.0 {
            plane.normal = linalg::scale(plane.normal, -1.0);
        }
    }
    let rot = rotation_between(plane.normal, linalg::normalize(target));
    let shift = linalg::scale(linalg::mat3_vec(&rot, plane.point), -1.0);
    let move_p = |p: V3| linalg::add(linalg::mat3_vec(&rot, p), shift);
    let positions = mesh.positions.iter().map(|p| to_f32(move_p(to_f64(*p)))).collect();
    let normals = mesh
        .normals
        .as_ref()
        .map(|ns| ns.iter().map(|v| to_f32(linalg::mat3_vec(&rot, to_f64(*v)))).collect());
    Some(Mesh {
        positions,
        normals,
        colors: mesh.colors.clone(),
        uvs: mesh.uvs.clone(),
        faces: mesh.faces.clone(),
    })
}

/// Builds a rigid `Pose` from `[tx, ty, tz]` translation and `[rx, ry, rz]` Euler angles in degrees (XYZ order).
pub fn pose_6axis(trans: [f64; 3], euler_deg: [f64; 3]) -> Pose {
    let rx = euler_deg[0].to_radians();
    let ry = euler_deg[1].to_radians();
    let rz = euler_deg[2].to_radians();
    let mx = linalg::rodrigues_to_mat3([rx, 0.0, 0.0]);
    let my = linalg::rodrigues_to_mat3([0.0, ry, 0.0]);
    let mz = linalg::rodrigues_to_mat3([0.0, 0.0, rz]);
    let r = linalg::mat3_mul(&mz, &linalg::mat3_mul(&my, &mx));
    Pose::from_rt(r, trans)
}

/// Applies a 6-axis manual transform (`[tx, ty, tz]` and `[rx, ry, rz]` degrees) to `mesh`.
pub fn transform_6axis(mesh: &Mesh, trans: [f64; 3], euler_deg: [f64; 3]) -> Mesh {
    transform(mesh, &pose_6axis(trans, euler_deg))
}

/// Translates `mesh` along +Z so its minimum Z coordinate sits on `z = 0`.
pub fn drop_to_floor(mesh: &Mesh) -> Mesh {
    let Some(min_z) = mesh.positions.iter().map(|p| p[2]).filter(|z| z.is_finite()).reduce(f32::min) else {
        return mesh.clone();
    };
    transform(mesh, &Pose::from_rt(linalg::mat3_identity(), [0.0, 0.0, -f64::from(min_z)]))
}

/// Rotates a mesh by `angle` radians about `axis` through `center`. Positions
/// and normals are rotated; colors, UVs and faces are kept. Used by the
/// interactive reorient dragger.
pub fn rotate_mesh(mesh: &Mesh, axis: V3, angle: f64, center: V3) -> Mesh {
    if angle.abs() < 1e-12 {
        return mesh.clone();
    }
    let rot = linalg::rodrigues_to_mat3(linalg::scale(linalg::normalize(axis), angle));
    let move_p = |p: V3| linalg::add(linalg::mat3_vec(&rot, linalg::sub(p, center)), center);
    let positions = mesh.positions.iter().map(|p| to_f32(move_p(to_f64(*p)))).collect();
    let normals = mesh
        .normals
        .as_ref()
        .map(|ns| ns.iter().map(|v| to_f32(linalg::mat3_vec(&rot, to_f64(*v)))).collect());
    Mesh { positions, normals, colors: mesh.colors.clone(), uvs: mesh.uvs.clone(), faces: mesh.faces.clone() }
}

/// Applies a rigid `pose` to a mesh: positions are transformed, normals are
/// rotated, and colors, UVs and faces are kept. This is how an alignment result
/// is baked into the moving layer before merging.
pub fn transform(mesh: &Mesh, pose: &Pose) -> Mesh {
    let positions = mesh.positions.iter().map(|p| to_f32(pose.apply(to_f64(*p)))).collect();
    let normals = mesh
        .normals
        .as_ref()
        .map(|ns| ns.iter().map(|v| to_f32(pose.apply_vec(to_f64(*v)))).collect());
    Mesh { positions, normals, colors: mesh.colors.clone(), uvs: mesh.uvs.clone(), faces: mesh.faces.clone() }
}

/// Concatenates two meshes into one, offsetting `b`'s face indices. Positions,
/// normals, colors and UVs are preserved per vertex; when one mesh lacks an
/// attribute the other supplies a default (white color, zero normal, zero UV) so
/// the merged mesh stays consistent. Used to join aligned layers into a scene.
pub fn merge(a: &Mesh, b: &Mesh) -> Mesh {
    let na = a.positions.len();
    let mut positions = a.positions.clone();
    positions.extend_from_slice(&b.positions);

    let normals = match (&a.normals, &b.normals) {
        (None, None) => None,
        (Some(x), Some(y)) => {
            let mut v = x.clone();
            v.extend_from_slice(y);
            Some(v)
        }
        (Some(x), None) => {
            let mut v = x.clone();
            v.extend(std::iter::repeat([0.0, 0.0, 0.0]).take(b.positions.len()));
            Some(v)
        }
        (None, Some(y)) => {
            let mut v = vec![[0.0, 0.0, 0.0]; na];
            v.extend_from_slice(y);
            Some(v)
        }
    };
    let colors = match (&a.colors, &b.colors) {
        (None, None) => None,
        (Some(x), Some(y)) => {
            let mut v = x.clone();
            v.extend_from_slice(y);
            Some(v)
        }
        (Some(x), None) => {
            let mut v = x.clone();
            v.extend(std::iter::repeat([255, 255, 255]).take(b.positions.len()));
            Some(v)
        }
        (None, Some(y)) => {
            let mut v = vec![[255, 255, 255]; na];
            v.extend_from_slice(y);
            Some(v)
        }
    };
    let uvs = match (&a.uvs, &b.uvs) {
        (None, None) => None,
        (Some(x), Some(y)) => {
            let mut v = x.clone();
            v.extend_from_slice(y);
            Some(v)
        }
        (Some(x), None) => {
            let mut v = x.clone();
            v.extend(std::iter::repeat([0.0, 0.0]).take(b.positions.len()));
            Some(v)
        }
        (None, Some(y)) => {
            let mut v = vec![[0.0, 0.0]; na];
            v.extend_from_slice(y);
            Some(v)
        }
    };
    let mut faces = a.faces.clone();
    faces.extend(b.faces.iter().map(|f| [f[0] + na as u32, f[1] + na as u32, f[2] + na as u32]));
    Mesh { positions, normals, colors, uvs, faces }
}

/// Builds a point cloud from a mesh: positions plus normals (the mesh's own
/// when present, otherwise angle-weighted vertex normals). This is the bridge
/// from the editor's mesh scene to the registration pipelines in `volpe-recon`.
pub fn to_cloud(mesh: &Mesh) -> PointCloud {
    let mut c = PointCloud::new(mesh.positions.clone());
    c.normals = mesh.normals.clone().unwrap_or_else(|| normals::angle_weighted(mesh));
    c.colors = mesh.colors.clone().unwrap_or_default();
    c
}

/// Rotation matrix carrying unit vector `a` onto unit vector `b`.
fn rotation_between(a: V3, b: V3) -> Mat3 {
    let d = linalg::dot(a, b).clamp(-1.0, 1.0);
    if d > 1.0 - 1e-12 {
        return linalg::mat3_identity();
    }
    if d < -1.0 + 1e-12 {
        // 180 degrees about any axis perpendicular to a
        let perp = if a[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
        let axis = linalg::normalize(linalg::cross(a, perp));
        return linalg::quat_to_mat3(linalg::quat_from_axis_angle(axis, std::f64::consts::PI));
    }
    let axis = linalg::normalize(linalg::cross(a, b));
    linalg::quat_to_mat3(linalg::quat_from_axis_angle(axis, d.acos()))
}

fn to_f64(p: [f32; 3]) -> V3 {
    [p[0] as f64, p[1] as f64, p[2] as f64]
}

fn to_f32(p: V3) -> [f32; 3] {
    [p[0] as f32, p[1] as f32, p[2] as f32]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tri() -> Mesh {
        Mesh {
            positions: vec![[1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 10.0]],
            normals: Some(vec![[0.0, 0.0, 1.0]; 3]),
            colors: Some(vec![[10, 20, 30], [40, 50, 60], [70, 80, 90]]),
            uvs: Some(vec![[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]]),
            faces: vec![[0, 1, 2]],
        }
    }

    #[test]
    fn mirror_x_negates_x_and_reverses_winding() {
        let m = mirror(&tri(), [1.0, 0.0, 0.0]);
        assert_eq!(m.positions[0], [-1.0, 2.0, 3.0]);
        assert_eq!(m.positions[2], [-7.0, 8.0, 10.0]);
        assert_eq!(m.faces[0], [0, 2, 1]);
        assert_eq!(m.colors, tri().colors);
        assert_eq!(m.uvs, tri().uvs);
        // normal along z is unchanged by an x mirror
        assert_eq!(m.normals.unwrap()[0], [0.0, 0.0, 1.0]);
    }

    #[test]
    fn mirror_about_offset_plane() {
        // plane x = 2: point 1 -> 3, point 4 -> 0
        let m = mirror_about(&tri(), [2.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        assert_eq!(m.positions[0][0], 3.0);
        assert_eq!(m.positions[1][0], 0.0);
    }

    #[test]
    fn mirror_is_involution() {
        let m = tri();
        let twice = mirror(&mirror(&m, [0.0, 1.0, 0.0]), [0.0, 1.0, 0.0]);
        assert_eq!(twice.positions, m.positions);
        assert_eq!(twice.faces, m.faces);
    }

    #[test]
    fn reorient_aligns_face_normal_to_z_and_centers() {
        // mesh vertices lie in the plane z = 5 (normal +z); target +z is identity
        // rotation, so the face centroid (1/3, 1/3, 5) is translated to origin
        let face = vec![[0.0, 0.0, 5.0], [1.0, 0.0, 5.0], [0.0, 1.0, 5.0]];
        let m = Mesh {
            positions: face.iter().map(|p| [p[0] as f32, p[1] as f32, p[2] as f32]).collect(),
            normals: None,
            colors: None,
            uvs: None,
            faces: vec![[0, 1, 2]],
        };
        let out = reorient(&m, &face, [0.0, 0.0, 1.0]).unwrap();
        let cx = (out.positions[0][0] + out.positions[1][0] + out.positions[2][0]) / 3.0;
        let cz = (out.positions[0][2] + out.positions[1][2] + out.positions[2][2]) / 3.0;
        assert!(cx.abs() < 1e-5);
        assert!(cz.abs() < 1e-5);
    }

    #[test]
    fn reorient_rotates_face_normal_to_x() {
        // face normal +z, target +x: after reorient the face normal points +x
        let face = vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let m = reorient(&tri(), &face, [1.0, 0.0, 0.0]).unwrap();
        let n = m.normals.unwrap()[0];
        assert!((n[0] - 1.0).abs() < 1e-5);
        assert!(n[1].abs() < 1e-5 && n[2].abs() < 1e-5);
    }

    #[test]
    fn reorient_needs_three_points() {
        assert!(reorient(&tri(), &[[0.0, 0.0, 0.0]], [0.0, 0.0, 1.0]).is_none());
    }

    fn point_mesh(p: [f32; 3]) -> Mesh {
        Mesh { positions: vec![p], normals: Some(vec![p]), colors: None, uvs: None, faces: vec![] }
    }

    #[test]
    fn rotate_mesh_quarter_turn_about_z() {
        let out = rotate_mesh(&point_mesh([1.0, 0.0, 0.0]), [0.0, 0.0, 1.0], std::f64::consts::FRAC_PI_2, [0.0, 0.0, 0.0]);
        assert!(out.positions[0][0].abs() < 1e-5);
        assert!((out.positions[0][1] - 1.0).abs() < 1e-5);
        assert!((out.normals.unwrap()[0][1] - 1.0).abs() < 1e-5);
    }

    #[test]
    fn rotate_mesh_about_offset_center() {
        // point x=2 rotated 180 deg about z through center x=1 lands at x=0
        let out = rotate_mesh(&point_mesh([2.0, 0.0, 0.0]), [0.0, 0.0, 1.0], std::f64::consts::PI, [1.0, 0.0, 0.0]);
        assert!(out.positions[0][0].abs() < 1e-5);
        assert!(out.positions[0][1].abs() < 1e-5);
    }

    #[test]
    fn rotate_mesh_zero_angle_is_identity() {
        let m = tri();
        let out = rotate_mesh(&m, [0.0, 0.0, 1.0], 0.0, [0.0, 0.0, 0.0]);
        assert_eq!(out.positions, m.positions);
        assert_eq!(out.faces, m.faces);
    }

    #[test]
    fn transform_applies_translation_and_rotation() {
        let pose = Pose::from_rodrigues_trans([0.0, 0.0, std::f64::consts::FRAC_PI_2], [10.0, 0.0, 0.0]);
        let m = point_mesh([1.0, 0.0, 0.0]);
        let out = transform(&m, &pose);
        // x=1 rotated 90 deg about z -> y=1, then translated x+10
        assert!((out.positions[0][0] - 10.0).abs() < 1e-4);
        assert!((out.positions[0][1] - 1.0).abs() < 1e-4);
        assert!((out.normals.unwrap()[0][1] - 1.0).abs() < 1e-4);
    }

    #[test]
    fn transform_identity_keeps_mesh() {
        let m = tri();
        let out = transform(&m, &Pose::identity());
        assert_eq!(out.positions, m.positions);
        assert_eq!(out.normals, m.normals);
        assert_eq!(out.faces, m.faces);
        assert_eq!(out.colors, m.colors);
        assert_eq!(out.uvs, m.uvs);
    }

    #[test]
    fn merge_offsets_faces_and_keeps_attributes() {
        let a = tri();
        let mut b = tri();
        for p in &mut b.positions {
            p[0] += 100.0;
        }
        let m = merge(&a, &b);
        assert_eq!(m.positions.len(), 6);
        assert_eq!(m.faces.len(), 2);
        assert_eq!(m.faces[1], [3, 4, 5]);
        assert_eq!(m.colors.unwrap().len(), 6);
        assert_eq!(m.uvs.unwrap().len(), 6);
        assert_eq!(m.normals.unwrap().len(), 6);
        assert!((m.positions[3][0] - 101.0).abs() < 1e-5);
    }

    #[test]
    fn merge_fills_missing_attributes_with_defaults() {
        let a = tri();
        let b = Mesh { positions: vec![[9.0, 9.0, 9.0]], normals: None, colors: None, uvs: None, faces: vec![] };
        let m = merge(&a, &b);
        assert_eq!(m.colors.unwrap()[3], [255, 255, 255]);
        assert_eq!(m.normals.unwrap()[3], [0.0, 0.0, 0.0]);
        assert_eq!(m.uvs.unwrap()[3], [0.0, 0.0]);
        // b has no attributes at all: result drops them entirely
        let plain = Mesh { positions: vec![[1.0, 1.0, 1.0]], normals: None, colors: None, uvs: None, faces: vec![] };
        let m2 = merge(&plain, &b);
        assert!(m2.colors.is_none() && m2.normals.is_none() && m2.uvs.is_none());
    }

    #[test]
    fn to_cloud_uses_mesh_normals_or_estimates() {
        let m = tri();
        let c = to_cloud(&m);
        assert!(c.has_normals());
        assert_eq!(c.normals, m.normals.unwrap());
        assert!(c.has_colors());
        let bare = Mesh { positions: m.positions.clone(), normals: None, colors: None, uvs: None, faces: m.faces.clone() };
        let c2 = to_cloud(&bare);
        assert!(c2.has_normals());
        assert!(!c2.has_colors());
    }
}

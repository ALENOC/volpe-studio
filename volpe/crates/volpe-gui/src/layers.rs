//! Editable project layers with immutable local geometry and rigid pose.

use std::sync::Arc;

use volpe_geom::{cloud::PointCloud, pose::Pose};
use volpe_io::Mesh;
use volpe_mesh::{project::{ObjectData, ProjectObject}, tools};

use crate::park::{self, Parked};
use crate::raster::render::Texture;

#[derive(Clone)]
pub struct Layer {
    id: u64,
    pub name: String,
    pub visible: bool,
    /// Display color used when the geometry carries no colors of its own.
    pub color: [u8; 3],
    /// Registered frames this scan was fused from.
    pub frames: Option<std::path::PathBuf>,
    pub parent: Option<u64>,
    pose: Pose,
    local: Option<Arc<ObjectData>>,
    pub mesh: Arc<Mesh>,
    pub texture: Option<Arc<Texture>>,
    /// Set while the geometry is out of memory; `mesh` is empty then.
    pub parked: Option<Arc<Parked>>,
}

fn world_from_local(data: &ObjectData, pose: &Pose) -> Mesh {
    match data {
        ObjectData::Mesh(mesh) => {
            if *pose == Pose::identity() {
                mesh.clone()
            } else {
                tools::transform(mesh, pose)
            }
        }
        ObjectData::Cloud(cloud) => {
            let mesh = Mesh {
                positions: cloud.points.clone(),
                normals: cloud.has_normals().then(|| cloud.normals.clone()),
                colors: cloud.has_colors().then(|| cloud.colors.clone()),
                ..Mesh::default()
            };
            if *pose == Pose::identity() {
                mesh
            } else {
                tools::transform(&mesh, pose)
            }
        }
    }
}

impl Layer {
    pub fn from_object(object: ProjectObject) -> Self {
        let (mesh, local) = match object.data {
            ObjectData::Mesh(mesh) if object.pose == Pose::identity() => (mesh, None),
            data => {
                let mesh = world_from_local(&data, &object.pose);
                (mesh, Some(Arc::new(data)))
            }
        };
        let texture = object.texture.map(|image| Arc::new(Texture::from_atlas(image)));
        Self {
            id: object.id,
            name: object.name,
            visible: object.visible,
            color: crate::theme::layer_color(object.id),
            frames: None,
            parent: object.parent,
            pose: object.pose,
            local,
            mesh: Arc::new(mesh),
            texture,
            parked: None,
        }
    }

    pub fn new(id: u64, name: String, mesh: Mesh, texture: Option<Arc<Texture>>) -> Self {
        Self {
            id,
            name,
            visible: true,
            color: crate::theme::layer_color(id),
            frames: None,
            parent: None,
            pose: Pose::identity(),
            local: None,
            mesh: Arc::new(mesh),
            texture,
            parked: None,
        }
    }

    pub fn id(&self) -> u64 {
        self.id
    }

    pub fn pose(&self) -> Pose {
        self.pose
    }

    /// Returns the layer geometry in its local coordinate frame.
    pub fn local_mesh(&self) -> Mesh {
        match self.local.as_deref() {
            Some(ObjectData::Mesh(m)) => m.clone(),
            Some(ObjectData::Cloud(cloud)) => Mesh {
                positions: cloud.points.clone(),
                normals: cloud.has_normals().then(|| cloud.normals.clone()),
                colors: cloud.has_colors().then(|| cloud.colors.clone()),
                ..Mesh::default()
            },
            None => self.mesh.as_ref().clone(),
        }
    }

    pub fn replace_geometry(&mut self, mesh: Mesh, texture: Option<Arc<Texture>>) {
        let point_cloud = matches!(self.local.as_deref(), Some(ObjectData::Cloud(_)))
            && mesh.faces.is_empty()
            && mesh.uvs.is_none();
        self.local = if self.pose == Pose::identity() && !point_cloud {
            None
        } else {
            let local = if self.pose == Pose::identity() {
                mesh.clone()
            } else {
                tools::transform(&mesh, &self.pose.inverse())
            };
            let data = if point_cloud {
                ObjectData::Cloud(PointCloud {
                    points: local.positions,
                    normals: local.normals.unwrap_or_default(),
                    colors: local.colors.unwrap_or_default(),
                })
            } else {
                ObjectData::Mesh(local)
            };
            Some(Arc::new(data))
        };
        self.mesh = Arc::new(mesh);
        self.texture = texture;
        self.parked = None;
    }

    /// Moves the geometry to a file and frees it. The pose stays editable.
    pub fn park(&mut self) -> Result<(), String> {
        if self.parked.is_none() {
            let owned;
            let data = match self.local.as_deref() {
                Some(data) => data,
                None => {
                    owned = ObjectData::Mesh(self.mesh.as_ref().clone());
                    &owned
                }
            };
            self.parked = Some(Arc::new(park::store(data, self.texture.as_deref())?));
            self.mesh = Arc::default();
            self.local = None;
            self.texture = None;
        }
        Ok(())
    }

    /// Reads parked geometry back into memory.
    pub fn unpark(&mut self) -> Result<(), String> {
        if let Some(parked) = &self.parked {
            let (data, texture) = park::load(parked)?;
            self.restore(Arc::new(data), texture.map(Arc::new));
        }
        Ok(())
    }

    fn restore(&mut self, data: Arc<ObjectData>, texture: Option<Arc<Texture>>) {
        self.mesh = Arc::new(world_from_local(&data, &self.pose));
        let plain = self.pose == Pose::identity() && matches!(*data, ObjectData::Mesh(_));
        self.local = (!plain).then_some(data);
        self.texture = texture;
        self.parked = None;
    }

    /// Whether both copies of an object hold the same geometry in memory.
    pub fn shares_geometry(&self, other: &Layer) -> bool {
        let local = match (&self.local, &other.local) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            _ => false,
        };
        self.id == other.id && self.parked.is_none() && (local || Arc::ptr_eq(&self.mesh, &other.mesh))
    }

    /// Makes an undo copy follow `other`, which was parked or loaded, at its own pose.
    pub fn follow(&mut self, other: &Layer) {
        if other.parked.is_some() || self.pose == other.pose {
            self.mesh = other.mesh.clone();
            self.local = other.local.clone();
        } else {
            let data = other.local.clone().unwrap_or_else(|| Arc::new(ObjectData::Mesh(other.mesh.as_ref().clone())));
            self.restore(data, None);
        }
        self.texture = other.texture.clone();
        self.parked = other.parked.clone();
    }

    /// Triangles, or points when there are none, also while parked.
    pub fn count(&self) -> usize {
        match &self.parked {
            Some(parked) => parked.count,
            None if self.mesh.faces.is_empty() => self.mesh.positions.len(),
            None => self.mesh.faces.len(),
        }
    }

    /// Replaces the rigid pose and recomputes world geometry directly from `local` (zero drift).
    pub fn set_pose(&mut self, pose: Pose) {
        if self.parked.is_some() {
            self.pose = pose;
            return;
        }
        if self.local.is_none() {
            self.local = Some(Arc::new(ObjectData::Mesh(self.mesh.as_ref().clone())));
        }
        self.pose = pose;
        if let Some(local) = &self.local {
            self.mesh = Arc::new(world_from_local(local, &self.pose));
        }
    }

    /// Composes a world-frame rigid transform onto this layer's pose without incremental vertex drift.
    pub fn move_by(&mut self, relative: Pose) {
        let next = relative.compose(&self.pose);
        self.set_pose(next);
    }

    /// Rotates this layer around a world-space axis through `center`.
    pub fn rotate_by(&mut self, axis: [f64; 3], angle: f64, center: [f64; 3]) {
        let len = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
        if len < 1e-12 || !angle.is_finite() {
            return;
        }
        let rot = Pose::from_rodrigues_trans(
            [axis[0] / len * angle, axis[1] / len * angle, axis[2] / len * angle],
            [0.0; 3],
        );
        let rc = rot.apply(center);
        let world_delta = Pose {
            rot: rot.rot,
            trans: [center[0] - rc[0], center[1] - rc[1], center[2] - rc[2]],
        };
        self.move_by(world_delta);
    }

    /// Contents to save with a project, read from disk when parked.
    pub fn to_object(&self) -> Result<ProjectObject, String> {
        let (data, texture) = match &self.parked {
            Some(parked) => {
                let (data, texture) = park::load(parked)?;
                (data, texture.map(|t| t.to_atlas()))
            }
            None => (
                self.local.as_deref().cloned().unwrap_or_else(|| ObjectData::Mesh(self.mesh.as_ref().clone())),
                self.texture.as_ref().map(|texture| texture.to_atlas()),
            ),
        };
        Ok(ProjectObject {
            id: self.id, name: self.name.clone(), pose: self.pose, data, texture, visible: self.visible, parent: self.parent,
        })
    }
}

//! Geometry and point-cloud math for Volpe Studio.
//!
//! Hand-rolled linear algebra, rigid poses, a 3D kd-tree, point clouds with
//! normals and colors, normal estimation/orientation, point-cloud filters,
//! point-cloud consolidation (smoothing, overlap, isolation), primitive fitting,
//! FPFH and SHOT/LFSH feature descriptors, a signed distance field, incremental
//! voxel-grid fusion and planar triangulation (Delaunay, constrained Delaunay,
//! centroidal Voronoi). No external dependencies.

pub mod cloud;
pub mod consolidate;
pub mod corres;
pub mod filters;
pub mod fit;
pub mod fpfh;
pub mod gridfuse;
pub mod kdtree;
pub mod linalg;
pub mod normals;
pub mod pose;
pub mod sdf;
pub mod shape;
pub mod triangulate;

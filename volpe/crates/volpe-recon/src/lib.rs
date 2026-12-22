//! Scan registration for Volpe Studio.
//!
//! Vertex and normal maps from depth, point-to-plane and projective ICP with a
//! coarse-to-fine pyramid, RANSAC absolute orientation, FPFH-based global
//! registration, pose-graph optimization, an RGBD SLAM session, a turntable
//! motion model, screened Poisson surface reconstruction, depth-image quality
//! filtering, point-cloud alignment (manual correspondences + automatic),
//! texture-to-mesh extrinsic refinement from 3D-2D correspondences, virtual
//! re-scan of a fused model from controlled viewpoints, bag-of-words place
//! recognition over feature descriptors, multi-group batch registration,
//! SIFT-like scale-space image features with 3D keypoint matching,
//! feature-based tracking with two-view triangulation and Schur-complement
//! bundle adjustment, embedded-deformation non-rigid registration, circular
//! marker detection with stereo 3D triangulation, and marker-anchored fusion
//! with laser-sheet (planar/quadric) triangulation.
//! Hand-rolled on top of `volpe-geom` and `volpe-tsdf`; no external dependencies.

pub mod backdrop;
pub mod align;
pub mod bow;
pub mod colorize;
pub mod dense;
pub mod depth;
pub mod extrinsic;
pub mod global;
pub mod gradient;
pub mod icp;
pub mod linsolve;
pub mod marker;
pub mod markerfusion;
pub mod multigroup;
pub mod multiview;
pub mod nonrigid;
pub mod poisson;
pub mod posegraph;
pub mod ransac;
pub mod sift;
pub mod slam;
pub mod photo;
pub mod place;
pub mod sparse;
pub mod table;
pub mod texture_track;
pub mod tracker;
pub mod turntable;
pub mod virtualscan;
pub mod vmap;

//! Point cloud with optional per-point normals and colors.

/// A set of points, optionally carrying a normal and an RGB color per point.
/// `normals` and `colors` are either empty (absent) or the same length as `points`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PointCloud {
    /// Point positions.
    pub points: Vec<[f32; 3]>,
    /// Unit normals, empty when absent.
    pub normals: Vec<[f32; 3]>,
    /// RGB colors, empty when absent.
    pub colors: Vec<[u8; 3]>,
}

impl PointCloud {
    /// Cloud from positions only.
    pub fn new(points: Vec<[f32; 3]>) -> Self {
        PointCloud { points, normals: Vec::new(), colors: Vec::new() }
    }

    /// Number of points.
    pub fn len(&self) -> usize {
        self.points.len()
    }

    /// Whether there are no points.
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    /// Whether a normal is present for every point.
    pub fn has_normals(&self) -> bool {
        !self.normals.is_empty() && self.normals.len() == self.points.len()
    }

    /// Whether a color is present for every point.
    pub fn has_colors(&self) -> bool {
        !self.colors.is_empty() && self.colors.len() == self.points.len()
    }

    /// Axis-aligned bounding box `(min, max)`; `None` when empty.
    pub fn bbox(&self) -> Option<([f32; 3], [f32; 3])> {
        let first = *self.points.first()?;
        let mut lo = first;
        let mut hi = first;
        for p in &self.points {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
        Some((lo, hi))
    }

    /// Mean position; `None` when empty.
    pub fn centroid(&self) -> Option<[f32; 3]> {
        if self.points.is_empty() {
            return None;
        }
        let mut s = [0.0f64; 3];
        for p in &self.points {
            for i in 0..3 {
                s[i] += f64::from(p[i]);
            }
        }
        let n = self.points.len() as f64;
        Some([(s[0] / n) as f32, (s[1] / n) as f32, (s[2] / n) as f32])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bbox_centroid() {
        let c = PointCloud::new(vec![[0.0, 0.0, 0.0], [2.0, 4.0, 6.0], [1.0, 1.0, 1.0]]);
        assert_eq!(c.len(), 3);
        assert!(!c.has_normals());
        let (lo, hi) = c.bbox().unwrap();
        assert_eq!(lo, [0.0, 0.0, 0.0]);
        assert_eq!(hi, [2.0, 4.0, 6.0]);
        let cen = c.centroid().unwrap();
        assert!((cen[0] - 1.0).abs() < 1e-6 && (cen[1] - 5.0 / 3.0).abs() < 1e-6);
        let empty = PointCloud::default();
        assert!(empty.is_empty());
        assert!(empty.bbox().is_none());
        assert!(empty.centroid().is_none());
    }
}

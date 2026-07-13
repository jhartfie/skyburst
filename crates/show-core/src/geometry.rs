//! Geometry primitives for the swarm.
//!
//! We standardize on [`glam::Vec3`] for positions and velocities so that the
//! whole engine shares one battle-tested, SIMD-friendly vector type. The
//! coordinate convention is **Y-up** (Y is altitude), matching the web viewer's
//! Three.js scene so exported positions need no axis remapping.

pub use glam::Vec3;

/// An axis-aligned bounding box, used for the geofence and formation bounds.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

impl Aabb {
    pub fn new(min: Vec3, max: Vec3) -> Self {
        Self { min, max }
    }

    /// Center of the box.
    pub fn center(&self) -> Vec3 {
        (self.min + self.max) * 0.5
    }

    /// Full extent (width, height, depth).
    pub fn size(&self) -> Vec3 {
        self.max - self.min
    }

    /// Returns true if `p` lies inside the box (inclusive of the faces).
    pub fn contains(&self, p: Vec3) -> bool {
        p.x >= self.min.x
            && p.y >= self.min.y
            && p.z >= self.min.z
            && p.x <= self.max.x
            && p.y <= self.max.y
            && p.z <= self.max.z
    }

    /// Signed distance by which `p` violates the box on its worst axis.
    /// Zero or negative means inside; positive is the overshoot distance.
    pub fn overshoot(&self, p: Vec3) -> f32 {
        let below = (self.min - p).max(Vec3::ZERO);
        let above = (p - self.max).max(Vec3::ZERO);
        below.max(above).max_element()
    }
}

/// Squared Euclidean distance. Preferred in hot loops (assignment, collision
/// checks) to avoid the `sqrt` when only ordering or a threshold matters.
#[inline]
pub fn dist_sq(a: Vec3, b: Vec3) -> f32 {
    (a - b).length_squared()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aabb_contains_and_overshoot() {
        let b = Aabb::new(Vec3::new(-1.0, 0.0, -1.0), Vec3::new(1.0, 2.0, 1.0));
        assert!(b.contains(Vec3::new(0.0, 1.0, 0.0)));
        assert!(!b.contains(Vec3::new(0.0, 3.0, 0.0)));
        assert_eq!(b.overshoot(Vec3::new(0.0, 1.0, 0.0)), 0.0);
        assert!((b.overshoot(Vec3::new(0.0, 3.5, 0.0)) - 1.5).abs() < 1e-6);
        assert_eq!(b.center(), Vec3::new(0.0, 1.0, 0.0));
    }
}

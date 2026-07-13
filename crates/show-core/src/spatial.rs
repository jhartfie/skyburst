//! A uniform spatial-hash grid for neighbor queries.
//!
//! Bucketing points into cubic cells turns the naive O(n²) "which drones are
//! near each other" scan into an ~O(n) one. It backs both the greedy assignment
//! ([`crate::assign`]) and the safety validator's separation checks
//! ([`crate::safety`]).
//!
//! Choose `cell ≈ query radius`: then every point within the radius of `p` is
//! guaranteed to live in `p`'s cell or one of its 26 neighbors, so
//! [`Grid::for_neighborhood`] visits every candidate.

use crate::geometry::Vec3;
use std::collections::HashMap;

type Key = (i32, i32, i32);

pub struct Grid {
    cell: f32,
    cells: HashMap<Key, Vec<u32>>,
    lo: Key,
    hi: Key,
}

#[inline]
fn key_of(p: Vec3, cell: f32) -> Key {
    (
        (p.x / cell).floor() as i32,
        (p.y / cell).floor() as i32,
        (p.z / cell).floor() as i32,
    )
}

impl Grid {
    /// Bucket `points` into cells of side `cell`.
    pub fn build(points: &[Vec3], cell: f32) -> Self {
        let cell = cell.max(1e-3);
        let mut cells: HashMap<Key, Vec<u32>> = HashMap::new();
        let mut lo = (i32::MAX, i32::MAX, i32::MAX);
        let mut hi = (i32::MIN, i32::MIN, i32::MIN);
        for (i, &p) in points.iter().enumerate() {
            let k = key_of(p, cell);
            lo = (lo.0.min(k.0), lo.1.min(k.1), lo.2.min(k.2));
            hi = (hi.0.max(k.0), hi.1.max(k.1), hi.2.max(k.2));
            cells.entry(k).or_default().push(i as u32);
        }
        Self { cell, cells, lo, hi }
    }

    pub fn cell(&self) -> f32 {
        self.cell
    }

    pub fn key_of(&self, p: Vec3) -> Key {
        key_of(p, self.cell)
    }

    /// Largest Chebyshev ring radius that can contain any point, measured from
    /// `center`. Ring search never needs to look past this.
    pub fn max_ring(&self, center: Key) -> i32 {
        if self.cells.is_empty() {
            return 0;
        }
        let dx = (center.0 - self.lo.0).abs().max((center.0 - self.hi.0).abs());
        let dy = (center.1 - self.lo.1).abs().max((center.1 - self.hi.1).abs());
        let dz = (center.2 - self.lo.2).abs().max((center.2 - self.hi.2).abs());
        dx.max(dy).max(dz)
    }

    /// Visit every point index in the 3×3×3 block of cells around `p`.
    pub fn for_neighborhood(&self, p: Vec3, mut f: impl FnMut(u32)) {
        let (cx, cy, cz) = self.key_of(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(v) = self.cells.get(&(cx + dx, cy + dy, cz + dz)) {
                        for &i in v {
                            f(i);
                        }
                    }
                }
            }
        }
    }

    /// Visit every point index in cells at Chebyshev distance exactly `r` from
    /// `center` (r = 0 is the center cell itself).
    pub fn for_ring(&self, center: Key, r: i32, mut f: impl FnMut(u32)) {
        if r == 0 {
            if let Some(v) = self.cells.get(&center) {
                for &i in v {
                    f(i);
                }
            }
            return;
        }
        let (cx, cy, cz) = center;
        for dx in -r..=r {
            for dy in -r..=r {
                for dz in -r..=r {
                    // Shell only: at least one axis at the extreme.
                    if dx.abs() == r || dy.abs() == r || dz.abs() == r {
                        if let Some(v) = self.cells.get(&(cx + dx, cy + dy, cz + dz)) {
                            for &i in v {
                                f(i);
                            }
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn neighborhood_finds_close_points() {
        let pts = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.5, 0.0, 0.0), // within 2.0 of the first
            Vec3::new(100.0, 0.0, 0.0),
        ];
        let g = Grid::build(&pts, 2.0);
        let mut seen = vec![];
        g.for_neighborhood(pts[0], |i| seen.push(i));
        assert!(seen.contains(&1));
        assert!(!seen.contains(&2));
    }

    #[test]
    fn rings_partition_all_points() {
        let pts: Vec<Vec3> = (0..50)
            .map(|i| Vec3::new(i as f32 * 3.0, 0.0, 0.0))
            .collect();
        let g = Grid::build(&pts, 2.0);
        let center = g.key_of(pts[0]);
        let mut count = 0;
        for r in 0..=g.max_ring(center) {
            g.for_ring(center, r, |_| count += 1);
        }
        assert_eq!(count, pts.len());
    }
}

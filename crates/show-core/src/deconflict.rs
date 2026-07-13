//! Altitude de-confliction for a synchronized formation-to-formation transition.
//!
//! Even with an optimal (non-crossing) assignment, drones that nearly swap
//! places can graze within `min_separation` mid-transit. We resolve this by
//! lifting drones onto distinct **altitude layers** during the crossing.
//!
//! The key simplification: every drone shares the same time-scaling *and* the
//! same [`bump_shape`], so whether two drones collide depends only on their
//! geometric paths — **not** on the transition's duration. That lets us solve
//! the whole thing in normalized parameter space `x ∈ [0,1]`:
//!
//! 1. Sample the (currently bumped) paths; find every pair that comes within
//!    `min_sep` and add it to a conflict graph.
//! 2. Greedily color the graph — each color is an altitude layer.
//! 3. Repeat until a pass adds no new conflicts (raising a drone can create a
//!    new conflict with a third drone, so iteration is required).
//!
//! Conflict graphs here are sparse (optimal assignment already removes the bulk),
//! so this converges in a couple of passes and uses only a handful of layers.

use crate::geometry::{dist_sq, Vec3};
use crate::spatial::Grid;
use crate::trajectory::{bump_shape, smoothstep5};
use std::collections::HashSet;

/// Vertical spacing between adjacent layers. Above `2·min_sep` so a layer
/// difference of one beats the worst adverse natural vertical offset a truly
/// conflicting pair can have — which is `< min_sep`, since at their closest
/// approach the *total* separation is `< min_sep` on every axis.
pub fn layer_gap(min_sep: f32) -> f32 {
    min_sep * 2.2
}

/// Compute a per-drone vertical bump height so the synchronized transition from
/// `starts[i]` to `ends[i]` keeps all drones at least `min_sep` apart.
pub fn deconflict(starts: &[Vec3], ends: &[Vec3], min_sep: f32) -> Vec<f32> {
    let n = starts.len();
    let gap = layer_gap(min_sep);
    // A pair truly conflicts if its closest approach is below `clearance`
    // (a hair above min_sep for margin vs. the validator's discrete sampling).
    let clearance2 = (min_sep * 1.03).powi(2);
    // A generous radius for *candidates*: any pair that will conflict passes
    // through this radius over a window wide enough for coarse sampling to
    // catch. Each candidate then gets an exact per-pair fine scan.
    let cand_r = min_sep * 4.0;
    const COARSE: usize = 256;
    const FINE: usize = 512;
    const MAX_PASSES: usize = 80;

    let mut adj: Vec<HashSet<u32>> = vec![HashSet::new(); n];
    let mut layers = vec![0u32; n];

    // Position of drone `i` at parameter `x`, given current layers. The
    // de-confliction offset is along Z (depth); the flat formations sit at
    // z = 0, so there is no natural z-offset for it to cancel against.
    let pos_at = |i: usize, s: f32, b: f32, layers: &[u32]| -> Vec3 {
        let mut p = starts[i].lerp(ends[i], s);
        p.z += layers[i] as f32 * gap * b;
        p
    };

    // Exact closest approach of a pair over the transition: (min distance², x*).
    let closest = |i: usize, j: usize, layers: &[u32]| -> (f32, f32) {
        let mut best = (f32::INFINITY, 0.0);
        for k in 0..=FINE {
            let x = k as f32 / FINE as f32;
            let (s, b) = (smoothstep5(x), bump_shape(x));
            let d2 = dist_sq(pos_at(i, s, b, layers), pos_at(j, s, b, layers));
            if d2 < best.0 {
                best = (d2, x);
            }
        }
        best
    };

    let mut converged = false;
    for _ in 0..MAX_PASSES {
        // Phase 1: gather candidate pairs with a generous spatial scan (a wide
        // radius so a fast crossing can't slip between coarse samples).
        let mut cands: HashSet<(u32, u32)> = HashSet::new();
        for k in 0..=COARSE {
            let x = k as f32 / COARSE as f32;
            let (s, b) = (smoothstep5(x), bump_shape(x));
            let pos: Vec<Vec3> = (0..n).map(|i| pos_at(i, s, b, &layers)).collect();
            let grid = Grid::build(&pos, cand_r);
            let cr2 = cand_r * cand_r;
            for i in 0..n {
                grid.for_neighborhood(pos[i], |jz| {
                    let j = jz as usize;
                    if j > i && dist_sq(pos[i], pos[j]) < cr2 {
                        cands.insert((i as u32, j as u32));
                    }
                });
            }
        }

        // Phase 2: confirm each candidate by its *exact* closest approach.
        let mut conflicts: Vec<(u32, u32, f32)> = Vec::new();
        for &(i, j) in &cands {
            let (d2, xstar) = closest(i as usize, j as usize, &layers);
            if d2 < clearance2 {
                conflicts.push((i, j, xstar));
            }
        }
        if conflicts.is_empty() {
            converged = true;
            break; // fully de-conflicted
        }

        // New conflicts → grow the graph and recolor into layers.
        let mut added = false;
        for &(i, j, _) in &conflicts {
            if adj[i as usize].insert(j) {
                adj[j as usize].insert(i);
                added = true;
            }
        }
        if added {
            layers = color(&adj);
            continue;
        }

        // Stuck: a conflict already has an edge (different layer numbers) yet the
        // offset is cancelled by the pair's natural depth gap (possible only for
        // transitions touching a 3-D formation). Push the nearer-camera drone
        // back one more layer (dedup per pass).
        let mut pushed: HashSet<u32> = HashSet::new();
        for &(i, j, xstar) in &conflicts {
            let b = bump_shape(xstar);
            let s = smoothstep5(xstar);
            let zi = pos_at(i as usize, s, b, &layers).z;
            let zj = pos_at(j as usize, s, b, &layers).z;
            let lower = if zi <= zj { i } else { j };
            if pushed.insert(lower) {
                layers[lower as usize] += 1;
            }
        }
    }

    if std::env::var("DECONFLICT_DEBUG").is_ok() {
        let edges: usize = adj.iter().map(|a| a.len()).sum::<usize>() / 2;
        let max_layer = layers.iter().copied().max().unwrap_or(0);
        eprintln!("  deconflict: n={n} edges={edges} max_layer={max_layer} converged={converged}");
    }

    layers.iter().map(|&l| l as f32 * gap).collect()
}

/// Greedy graph coloring (largest-degree-first): assign each node the smallest
/// layer not used by a neighbor.
fn color(adj: &[HashSet<u32>]) -> Vec<u32> {
    let n = adj.len();
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by_key(|&i| std::cmp::Reverse(adj[i].len()));
    let mut layers = vec![u32::MAX; n];
    for &i in &order {
        let mut used: Vec<u32> = adj[i]
            .iter()
            .filter_map(|&j| {
                let l = layers[j as usize];
                (l != u32::MAX).then_some(l)
            })
            .collect();
        used.sort_unstable();
        // Smallest non-negative integer not present ("mex").
        let mut c = 0u32;
        for &u in &used {
            if u == c {
                c += 1;
            } else if u > c {
                break;
            }
        }
        layers[i] = c;
    }
    layers
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trajectory::Segment;

    /// Two drones that swap positions along a line are given different layers,
    /// and the resulting bumped trajectories never come within `min_sep`.
    #[test]
    fn resolves_a_head_on_swap() {
        let min_sep = 2.0;
        let starts = vec![Vec3::new(-15.0, 50.0, 0.0), Vec3::new(15.0, 50.0, 0.0)];
        let ends = vec![Vec3::new(15.0, 50.0, 0.0), Vec3::new(-15.0, 50.0, 0.0)];
        let bumps = deconflict(&starts, &ends, min_sep);
        assert_ne!(bumps[0], bumps[1], "swapping drones must get different layers");

        // Verify on the actual trajectories across the transition.
        let dur = 10.0;
        let seg = |i: usize| Segment { start: starts[i], end: ends[i], t0: 0.0, dur, bump: bumps[i] };
        let (s0, s1) = (seg(0), seg(1));
        let mut worst = f32::INFINITY;
        for k in 0..=1000 {
            let t = k as f32 / 1000.0 * dur;
            worst = worst.min((s0.position(t) - s1.position(t)).length());
        }
        assert!(worst >= min_sep, "swap still collides: closest {worst} m");
    }

    #[test]
    fn leaves_well_separated_drones_on_the_ground_layer() {
        let min_sep = 2.0;
        // Two drones far apart, moving in parallel — no conflict, no bump.
        let starts = vec![Vec3::new(-40.0, 50.0, 0.0), Vec3::new(40.0, 50.0, 0.0)];
        let ends = vec![Vec3::new(-40.0, 70.0, 0.0), Vec3::new(40.0, 70.0, 0.0)];
        let bumps = deconflict(&starts, &ends, min_sep);
        assert_eq!(bumps, vec![0.0, 0.0]);
    }
}

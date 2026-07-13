//! Drone-to-target assignment.
//!
//! When the swarm morphs from formation A to formation B, we must decide *which*
//! drone flies to *which* target. Minimizing total travel keeps transitions
//! tight and — because short, direct paths cross less — reduces the collision
//! load the trajectory de-confliction and safety validator have to absorb.
//!
//! Two solvers, a deliberate engineering trade-off (see the benchmarks):
//!
//! * [`hungarian`] — the Kuhn–Munkres algorithm. **Optimal** minimum-cost
//!   perfect matching in O(n³). Exact, but ~1e9 ops at n = 1000.
//! * [`greedy`] — nearest-unused-target, accelerated by the spatial grid.
//!   Near-linear and good enough for large swarms; not optimal.
//!
//! [`assign`] with [`Method::Auto`] picks optimal below [`OPTIMAL_LIMIT`] and
//! greedy above it. Cost is squared Euclidean distance.

use crate::geometry::{dist_sq, Vec3};
use crate::spatial::Grid;

/// Which solver to use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Method {
    /// Optimal Hungarian matching (O(n³)).
    Optimal,
    /// Fast spatial greedy (near-optimal).
    Greedy,
    /// Optimal below [`OPTIMAL_LIMIT`], greedy above.
    Auto,
}

/// Swarm size at/below which [`Method::Auto`] uses the optimal solver.
pub const OPTIMAL_LIMIT: usize = 400;

/// Assign each current drone to a distinct target, returning `perm` where
/// `perm[i]` is the target index drone `i` flies to.
///
/// `current` and `targets` must have equal length.
pub fn assign(current: &[Vec3], targets: &[Vec3], method: Method) -> Vec<usize> {
    assert_eq!(current.len(), targets.len(), "current/target counts must match");
    let n = current.len();
    if n == 0 {
        return Vec::new();
    }
    match method {
        Method::Optimal => hungarian(&cost_matrix(current, targets)),
        Method::Greedy => greedy(current, targets),
        Method::Auto if n <= OPTIMAL_LIMIT => hungarian(&cost_matrix(current, targets)),
        Method::Auto => greedy(current, targets),
    }
}

/// Total squared-distance cost of an assignment (for tests/benchmarks).
pub fn total_cost(current: &[Vec3], targets: &[Vec3], perm: &[usize]) -> f64 {
    perm.iter()
        .enumerate()
        .map(|(i, &j)| dist_sq(current[i], targets[j]) as f64)
        .sum()
}

fn cost_matrix(current: &[Vec3], targets: &[Vec3]) -> Vec<Vec<f64>> {
    current
        .iter()
        .map(|&c| targets.iter().map(|&t| dist_sq(c, t) as f64).collect())
        .collect()
}

/// Optimal minimum-cost perfect matching on a square cost matrix, via the
/// Kuhn–Munkres (Hungarian) algorithm with potentials. Returns `perm` where
/// `perm[row] = col`. O(n³) time, O(n²) space.
pub fn hungarian(cost: &[Vec<f64>]) -> Vec<usize> {
    let n = cost.len();
    if n == 0 {
        return Vec::new();
    }
    let inf = f64::INFINITY;
    // 1-indexed working arrays; `p[j]` = row matched to column j.
    let mut u = vec![0.0f64; n + 1];
    let mut v = vec![0.0f64; n + 1];
    let mut p = vec![0usize; n + 1];
    let mut way = vec![0usize; n + 1];

    for i in 1..=n {
        p[0] = i;
        let mut j0 = 0usize;
        let mut minv = vec![inf; n + 1];
        let mut used = vec![false; n + 1];
        // Grow an augmenting path until it reaches a free column.
        loop {
            used[j0] = true;
            let i0 = p[j0];
            let mut delta = inf;
            let mut j1 = 0usize;
            for j in 1..=n {
                if !used[j] {
                    let cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
                    if cur < minv[j] {
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if minv[j] < delta {
                        delta = minv[j];
                        j1 = j;
                    }
                }
            }
            for j in 0..=n {
                if used[j] {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
            if p[j0] == 0 {
                break;
            }
        }
        // Walk the path back, flipping matches.
        loop {
            let j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
            if j0 == 0 {
                break;
            }
        }
    }

    let mut perm = vec![0usize; n];
    for j in 1..=n {
        perm[p[j] - 1] = j - 1;
    }
    perm
}

/// Greedy nearest-unused-target assignment, accelerated by the spatial grid.
/// Each drone (in index order) claims its closest still-free target via an
/// expanding ring search. Near-linear on average; not globally optimal.
pub fn greedy(current: &[Vec3], targets: &[Vec3]) -> Vec<usize> {
    let n = current.len();
    let grid = Grid::build(targets, target_cell_size(targets));
    let mut used = vec![false; n];
    let mut perm = vec![usize::MAX; n];
    for i in 0..n {
        let t = nearest_unused(&grid, current[i], targets, &used)
            .expect("an unused target must exist while assignments remain");
        used[t] = true;
        perm[i] = t;
    }
    perm
}

/// Pick a cell size giving ~1 target per cell, which keeps ring search cheap.
fn target_cell_size(targets: &[Vec3]) -> f32 {
    let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
    for &t in targets {
        lo = lo.min(t);
        hi = hi.max(t);
    }
    let ext = (hi - lo).max(Vec3::splat(1.0));
    let vol = ext.x * ext.y * ext.z;
    (vol / targets.len() as f32).cbrt().max(1.0)
}

/// Find the nearest target to `p` that is not yet `used`, searching cells in
/// expanding Chebyshev rings and stopping once no closer ring is possible.
fn nearest_unused(grid: &Grid, p: Vec3, targets: &[Vec3], used: &[bool]) -> Option<usize> {
    let center = grid.key_of(p);
    let max_r = grid.max_ring(center);
    let mut best = None;
    let mut best_d2 = f32::INFINITY;
    for r in 0..=max_r {
        // Once we have a candidate, stop when even the closest possible point in
        // ring r (at distance (r-1)*cell) can't beat it.
        if best.is_some() {
            let ring_min = (r - 1).max(0) as f32 * grid.cell();
            if ring_min * ring_min > best_d2 {
                break;
            }
        }
        grid.for_ring(center, r, |idx| {
            let i = idx as usize;
            if !used[i] {
                let d2 = dist_sq(p, targets[i]);
                if d2 < best_d2 {
                    best_d2 = d2;
                    best = Some(i);
                }
            }
        });
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::{Rng, SeedableRng};

    fn is_permutation(perm: &[usize]) -> bool {
        let mut seen = vec![false; perm.len()];
        for &j in perm {
            if j >= perm.len() || seen[j] {
                return false;
            }
            seen[j] = true;
        }
        true
    }

    fn random_points(n: usize, seed: u64) -> Vec<Vec3> {
        let mut rng = rand_chacha::ChaCha8Rng::seed_from_u64(seed);
        (0..n)
            .map(|_| {
                Vec3::new(
                    rng.gen_range(-50.0..50.0),
                    rng.gen_range(0.0..100.0),
                    rng.gen_range(-50.0..50.0),
                )
            })
            .collect()
    }

    /// Brute-force optimum over all permutations (only for tiny n).
    fn brute_force_cost(current: &[Vec3], targets: &[Vec3]) -> f64 {
        let n = current.len();
        let mut idx: Vec<usize> = (0..n).collect();
        let mut best = f64::INFINITY;
        permute(&mut idx, 0, &mut |perm| {
            best = best.min(total_cost(current, targets, perm));
        });
        best
    }

    fn permute(a: &mut [usize], k: usize, f: &mut impl FnMut(&[usize])) {
        if k == a.len() {
            f(a);
            return;
        }
        for i in k..a.len() {
            a.swap(k, i);
            permute(a, k + 1, f);
            a.swap(k, i);
        }
    }

    #[test]
    fn both_methods_return_valid_permutations() {
        for &n in &[1usize, 5, 50, 300] {
            let c = random_points(n, 1);
            let t = random_points(n, 2);
            assert!(is_permutation(&assign(&c, &t, Method::Optimal)));
            assert!(is_permutation(&assign(&c, &t, Method::Greedy)));
        }
    }

    #[test]
    fn hungarian_matches_brute_force_optimum() {
        for n in 1..=7 {
            let c = random_points(n, 10 + n as u64);
            let t = random_points(n, 100 + n as u64);
            let perm = hungarian(&cost_matrix(&c, &t));
            assert!(is_permutation(&perm));
            let got = total_cost(&c, &t, &perm);
            let opt = brute_force_cost(&c, &t);
            assert!((got - opt).abs() < 1e-4, "n={n}: got {got}, opt {opt}");
        }
    }

    #[test]
    fn greedy_is_never_cheaper_than_optimal() {
        for &n in &[10usize, 50, 200] {
            let c = random_points(n, 7);
            let t = random_points(n, 8);
            let opt = total_cost(&c, &t, &assign(&c, &t, Method::Optimal));
            let grd = total_cost(&c, &t, &assign(&c, &t, Method::Greedy));
            assert!(grd + 1e-6 >= opt, "greedy ({grd}) beat optimal ({opt})?!");
        }
    }
}

//! The safety validator — the safety-critical showpiece.
//!
//! It sweeps the *entire* compiled timeline at a fixed rate and independently
//! checks the constraints that keep a real show from ending in a pile of broken
//! drones:
//!
//! * **Separation** — no two drones closer than `min_separation`. Found with the
//!   spatial grid, so it's ~O(n) per frame instead of O(n²).
//! * **Geofence** — every drone stays inside the permitted volume.
//! * **Speed / acceleration** — kinematics stay within limits (read from the
//!   trajectories' *analytic* derivatives, so there's no finite-difference noise).
//!
//! It emits a [`ValidationReport`]: pass/fail, the worst values seen, a capped
//! list of offending [`Violation`]s, and per-frame traces the viewer HUD plots.
//! Frames are checked in parallel with `rayon`.

use crate::compile::CompiledShow;
use crate::geometry::{dist_sq, Vec3};
use crate::spatial::Grid;
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

/// Kinds of constraint a drone can violate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ViolationKind {
    Separation,
    Geofence,
    Speed,
    Acceleration,
}

/// A single constraint breach at a moment in time.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Violation {
    pub kind: ViolationKind,
    pub time: f32,
    pub drone: u32,
    /// The other drone, for [`ViolationKind::Separation`].
    pub other: Option<u32>,
    /// The offending value (distance, speed, accel, or geofence overshoot).
    pub value: f32,
    /// The limit it broke.
    pub limit: f32,
}

/// Result of a separation scan over one frame.
pub struct SepScan {
    /// Smallest pairwise distance seen among near pairs (∞ if none were near).
    pub min_dist: f32,
    /// Total number of pairs closer than the threshold.
    pub count: usize,
    /// Up to `max_report` of those pairs, as `(i, j, distance)` with `i < j`.
    pub pairs: Vec<(u32, u32, f32)>,
}

/// Find all pairs of `positions` closer than `threshold`, using the spatial
/// grid. Sizing cells at `threshold` guarantees any pair within `threshold`
/// shares a cell or a face/edge/corner neighbor, so none are missed.
pub fn separation_scan(positions: &[Vec3], threshold: f32, max_report: usize) -> SepScan {
    let grid = Grid::build(positions, threshold.max(1e-3));
    let thr2 = threshold * threshold;
    let mut min_dist = f32::INFINITY;
    let mut count = 0usize;
    let mut pairs = Vec::new();
    for (i, &p) in positions.iter().enumerate() {
        grid.for_neighborhood(p, |jz| {
            let j = jz as usize;
            if j <= i {
                return; // count each unordered pair once, skip self
            }
            let d2 = dist_sq(p, positions[j]);
            if d2 < min_dist {
                min_dist = d2;
            }
            if d2 < thr2 {
                count += 1;
                if pairs.len() < max_report {
                    pairs.push((i as u32, j as u32, d2.sqrt()));
                }
            }
        });
    }
    SepScan { min_dist: min_dist.sqrt(), count, pairs }
}

/// Options controlling how finely the timeline is sampled.
#[derive(Debug, Clone, Copy)]
pub struct ValidateOptions {
    /// Timeline sampling rate, Hz. Higher catches briefer violations.
    pub sample_hz: f32,
    /// Cap on how many violations to retain (all are still counted).
    pub max_violations: usize,
}

impl Default for ValidateOptions {
    fn default() -> Self {
        Self { sample_hz: 40.0, max_violations: 200 }
    }
}

/// Tally of violations by kind.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ViolationCounts {
    pub separation: usize,
    pub geofence: usize,
    pub speed: usize,
    pub acceleration: usize,
}

impl ViolationCounts {
    pub fn total(&self) -> usize {
        self.separation + self.geofence + self.speed + self.acceleration
    }
}

/// The full validation result.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ValidationReport {
    pub drone_count: usize,
    pub duration: f32,
    pub sample_hz: f32,
    pub samples: usize,
    pub worst_min_separation: f32,
    pub min_separation_limit: f32,
    pub peak_speed: f32,
    pub max_speed_limit: f32,
    pub peak_accel: f32,
    pub max_accel_limit: f32,
    pub counts: ViolationCounts,
    /// A capped, most-severe-first sample of violations.
    pub violations: Vec<Violation>,
    /// `(time, min_separation)` per frame — plotted by the viewer HUD.
    pub separation_trace: Vec<[f32; 2]>,
    /// `(time, max_speed)` per frame.
    pub speed_trace: Vec<[f32; 2]>,
}

impl ValidationReport {
    /// No violations of any kind.
    pub fn is_clean(&self) -> bool {
        self.counts.total() == 0
    }
}

/// Per-frame result, reduced into the final report.
struct FrameResult {
    t: f32,
    min_sep: f32,
    max_speed: f32,
    max_accel: f32,
    counts: ViolationCounts,
    violations: Vec<Violation>,
}

/// Validate an entire compiled show.
pub fn validate(show: &CompiledShow, opts: ValidateOptions) -> ValidationReport {
    let limits = show.limits;
    let dt = 1.0 / opts.sample_hz;
    let n_samples = (show.duration * opts.sample_hz).ceil() as usize + 1;
    // Keep a few violations of each kind per frame; the global cap is applied later.
    let per_frame_cap = 8usize;

    let frames: Vec<FrameResult> = (0..n_samples)
        .into_par_iter()
        .map(|k| {
            let t = (k as f32 * dt).min(show.duration);
            let mut positions = Vec::with_capacity(show.drone_count);
            show.fill_positions(t, &mut positions);

            let mut counts = ViolationCounts::default();
            let mut violations: Vec<Violation> = Vec::new();

            // Separation.
            let scan = separation_scan(&positions, limits.min_separation, per_frame_cap);
            counts.separation = scan.count;
            for (i, j, d) in scan.pairs {
                violations.push(Violation {
                    kind: ViolationKind::Separation,
                    time: t,
                    drone: i,
                    other: Some(j),
                    value: d,
                    limit: limits.min_separation,
                });
            }

            // Geofence + kinematics.
            let mut max_speed = 0.0_f32;
            let mut max_accel = 0.0_f32;
            for (idx, track) in show.tracks.iter().enumerate() {
                let p = positions[idx];
                let over = show.geofence.overshoot(p);
                if over > 1e-3 {
                    counts.geofence += 1;
                    push_capped(&mut violations, per_frame_cap, ViolationKind::Geofence, Violation {
                        kind: ViolationKind::Geofence, time: t, drone: idx as u32, other: None,
                        value: over, limit: 0.0,
                    });
                }
                let speed = track.velocity_at(t).length();
                let accel = track.acceleration_at(t).length();
                max_speed = max_speed.max(speed);
                max_accel = max_accel.max(accel);
                if speed > limits.max_speed * 1.001 {
                    counts.speed += 1;
                    push_capped(&mut violations, per_frame_cap, ViolationKind::Speed, Violation {
                        kind: ViolationKind::Speed, time: t, drone: idx as u32, other: None,
                        value: speed, limit: limits.max_speed,
                    });
                }
                if accel > limits.max_accel * 1.001 {
                    counts.acceleration += 1;
                    push_capped(&mut violations, per_frame_cap, ViolationKind::Acceleration, Violation {
                        kind: ViolationKind::Acceleration, time: t, drone: idx as u32, other: None,
                        value: accel, limit: limits.max_accel,
                    });
                }
            }

            FrameResult { t, min_sep: scan.min_dist, max_speed, max_accel, counts, violations }
        })
        .collect();

    // Reduce.
    let mut report = ValidationReport {
        drone_count: show.drone_count,
        duration: show.duration,
        sample_hz: opts.sample_hz,
        samples: frames.len(),
        worst_min_separation: f32::INFINITY,
        min_separation_limit: limits.min_separation,
        peak_speed: 0.0,
        max_speed_limit: limits.max_speed,
        peak_accel: 0.0,
        max_accel_limit: limits.max_accel,
        counts: ViolationCounts::default(),
        violations: Vec::new(),
        separation_trace: Vec::with_capacity(frames.len()),
        speed_trace: Vec::with_capacity(frames.len()),
    };
    for f in &frames {
        report.worst_min_separation = report.worst_min_separation.min(f.min_sep);
        report.peak_speed = report.peak_speed.max(f.max_speed);
        report.peak_accel = report.peak_accel.max(f.max_accel);
        report.counts.separation += f.counts.separation;
        report.counts.geofence += f.counts.geofence;
        report.counts.speed += f.counts.speed;
        report.counts.acceleration += f.counts.acceleration;
        report.separation_trace.push([f.t, f.min_sep.min(9.99)]);
        report.speed_trace.push([f.t, f.max_speed]);
        report.violations.extend(f.violations.iter().copied());
    }
    if !report.worst_min_separation.is_finite() {
        report.worst_min_separation = f32::NAN; // never got two drones near each other
    }
    // Keep the most severe violations first, then cap.
    report.violations.sort_by(|a, b| severity(b).total_cmp(&severity(a)));
    report.violations.truncate(opts.max_violations);
    report
}

/// A rough severity score so the worst breaches surface at the top of the list.
fn severity(v: &Violation) -> f32 {
    match v.kind {
        ViolationKind::Separation => (v.limit - v.value).max(0.0) / v.limit.max(1e-3),
        ViolationKind::Geofence => v.value,
        ViolationKind::Speed | ViolationKind::Acceleration => {
            (v.value - v.limit).max(0.0) / v.limit.max(1e-3)
        }
    }
}

fn push_capped(out: &mut Vec<Violation>, cap: usize, kind: ViolationKind, v: Violation) {
    if out.iter().filter(|x| x.kind == kind).count() < cap {
        out.push(v);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::compile::test_support::two_drone_swap;
    use proptest::prelude::*;

    /// Reference O(n²) separation scan.
    fn brute(positions: &[Vec3], threshold: f32) -> (f32, usize) {
        let mut min_d = f32::INFINITY;
        let mut count = 0;
        for i in 0..positions.len() {
            for j in i + 1..positions.len() {
                let d = (positions[i] - positions[j]).length();
                min_d = min_d.min(d);
                if d < threshold {
                    count += 1;
                }
            }
        }
        (min_d, count)
    }

    proptest! {
        /// The grid-accelerated scan must find *exactly* the pairs a brute-force
        /// O(n²) scan finds — the property a safety check absolutely cannot get
        /// wrong.
        #[test]
        fn scan_never_misses_a_violation(
            pts in prop::collection::vec(
                (-12.0f32..12.0, 0.0f32..12.0, -12.0f32..12.0).prop_map(|(x, y, z)| Vec3::new(x, y, z)),
                2..40usize,
            ),
        ) {
            let threshold = 5.0;
            let (bmin, bcount) = brute(&pts, threshold);
            let scan = separation_scan(&pts, threshold, usize::MAX);
            prop_assert_eq!(scan.count, bcount);
            if bmin < threshold {
                prop_assert!((scan.min_dist - bmin).abs() < 1e-3, "min {} vs {}", scan.min_dist, bmin);
            }
        }
    }

    #[test]
    fn clean_swap_passes() {
        // Two drones swap 20 m apart with generous spacing — no violations.
        let show = two_drone_swap(20.0);
        let report = validate(&show, ValidateOptions::default());
        assert!(report.is_clean(), "expected clean, got {:?}", report.counts);
        assert!(report.peak_speed <= show.limits.max_speed * 1.01);
    }

    #[test]
    fn collision_is_detected() {
        // Drones only 1 m apart (< 2 m min_separation) collide throughout.
        let show = two_drone_swap(1.0);
        let report = validate(&show, ValidateOptions::default());
        assert!(!report.is_clean());
        assert!(report.counts.separation > 0);
        assert!(report.worst_min_separation < show.limits.min_separation);
        assert_eq!(report.violations[0].kind, ViolationKind::Separation);
    }
}

//! Per-drone trajectory generation.
//!
//! A drone flies from its current spot `A` to its assigned target `B` over a
//! transition, then holds. We move it along the straight line `A→B` under a
//! **minimum-jerk** (quintic) time-scaling `s(τ)`, which starts and ends with
//! zero velocity *and* zero acceleration — smooth, and exactly the profile with
//! bounded, predictable peak speed/accel/jerk.
//!
//! For a move of distance `D` over time `T`, min-jerk has closed-form peaks:
//!
//! ```text
//!   v_peak = 1.875   · D / T
//!   a_peak = 5.7735  · D / T²      (= 10/√3)
//!   j_peak = 60      · D / T³
//! ```
//!
//! Inverting those gives [`min_transition_time`]: the shortest `T` that keeps a
//! move inside the [`Limits`]. The compiler stretches a scene's transition to at
//! least this, so trajectories are feasible *by construction*; the safety
//! validator then confirms it on the fully assembled timeline.
//!
//! Crossing paths are separated in altitude by a per-drone [`deconfliction_bump`]
//! (a smooth vertical arc during transit), so drones swapping places pass over/
//! under each other rather than through.

use crate::geometry::Vec3;
use crate::show::Limits;

/// Peak-velocity coefficient of the min-jerk profile (`max s'(x) = 1.875`).
pub const V_PEAK_COEF: f32 = 1.875;
/// Peak-acceleration coefficient (`max |s''(x)| = 10/√3`).
pub const A_PEAK_COEF: f32 = 5.773_503;
/// Peak-jerk coefficient (`max |s'''(x)| = 60`, at the endpoints).
pub const J_PEAK_COEF: f32 = 60.0;

/// Fraction of the transition spent ramping the vertical bump up (and down);
/// the middle `1 − 2·BUMP_RAMP` is held at full height. Kept short so the great
/// majority of the crossing window happens at full de-confliction height.
const BUMP_RAMP: f32 = 0.15;

/// Minimum-jerk time-scaling `s(x) = 6x⁵ − 15x⁴ + 10x³`, `x` clamped to `[0,1]`.
/// `s(0)=0`, `s(1)=1`, with zero 1st and 2nd derivatives at both ends.
#[inline]
pub fn smoothstep5(x: f32) -> f32 {
    let x = x.clamp(0.0, 1.0);
    x * x * x * (x * (x * 6.0 - 15.0) + 10.0)
}

// Derivatives of smoothstep5 (w.r.t. its argument).
#[inline]
fn s5_d1(u: f32) -> f32 {
    30.0 * u * u * (u - 1.0) * (u - 1.0)
}
#[inline]
fn s5_d2(u: f32) -> f32 {
    120.0 * u * u * u - 180.0 * u * u + 60.0 * u
}
#[inline]
fn s5_d3(u: f32) -> f32 {
    360.0 * u * u - 360.0 * u + 60.0
}

/// The de-confliction bump profile: a smooth **plateau** — ramp 0→1 over the
/// first `BUMP_RAMP`, hold at 1 across the middle, ramp 1→0 over the last
/// `BUMP_RAMP`. The offset is applied along **Z (depth)**: the show's flat
/// formations live in the X-Y plane (`z = 0`), so a depth offset separates
/// crossing drones with nothing to cancel against. Holding at full offset across
/// the middle keeps them apart for the whole crossing window, not just at
/// mid-transit. Zero value and velocity at both ends.
#[inline]
pub fn bump_shape(x: f32) -> f32 {
    let r = BUMP_RAMP;
    if x <= 0.0 || x >= 1.0 {
        0.0
    } else if x < r {
        smoothstep5(x / r)
    } else if x <= 1.0 - r {
        1.0
    } else {
        smoothstep5((1.0 - x) / r)
    }
}

#[inline]
fn bump_d1(x: f32) -> f32 {
    let r = BUMP_RAMP;
    if x <= 0.0 || x >= 1.0 || (x >= r && x <= 1.0 - r) {
        0.0
    } else if x < r {
        s5_d1(x / r) / r
    } else {
        -s5_d1((1.0 - x) / r) / r
    }
}

#[inline]
fn bump_d2(x: f32) -> f32 {
    let r = BUMP_RAMP;
    if x <= 0.0 || x >= 1.0 || (x >= r && x <= 1.0 - r) {
        0.0
    } else if x < r {
        s5_d2(x / r) / (r * r)
    } else {
        s5_d2((1.0 - x) / r) / (r * r)
    }
}

#[inline]
fn bump_d3(x: f32) -> f32 {
    let r = BUMP_RAMP;
    if x <= 0.0 || x >= 1.0 || (x >= r && x <= 1.0 - r) {
        0.0
    } else if x < r {
        s5_d3(x / r) / (r * r * r)
    } else {
        -s5_d3((1.0 - x) / r) / (r * r * r)
    }
}

/// Shortest transition time for a straight move of `dist` metres that keeps
/// peak speed, acceleration, and jerk within `limits`.
pub fn min_transition_time(dist: f32, limits: &Limits) -> f32 {
    if dist <= 1e-6 {
        return 0.0;
    }
    let t_v = V_PEAK_COEF * dist / limits.max_speed;
    let t_a = (A_PEAK_COEF * dist / limits.max_accel).sqrt();
    let t_j = (J_PEAK_COEF * dist / limits.max_jerk).cbrt();
    t_v.max(t_a).max(t_j)
}

/// Peak magnitudes of the 1st/2nd/3rd derivatives w.r.t. the normalized
/// parameter `x` for a **unit-duration** segment (straight-line `delta` plus a
/// `bump` vertical arc). Because velocity/accel/jerk scale as `Cᵥ/T`, `Cₐ/T²`,
/// `C_j/T³`, these constants let us solve for the minimum feasible `T`.
///
/// Sampled rather than closed-form because the horizontal move and the vertical
/// bump peak at different `x`, so their vector sum has no simple maximum.
pub fn segment_kinematics(delta: Vec3, bump: f32) -> (f32, f32, f32) {
    const STEPS: usize = 256;
    let (mut cv, mut ca, mut cj) = (0.0_f32, 0.0_f32, 0.0_f32);
    for k in 0..=STEPS {
        let x = k as f32 / STEPS as f32;
        // Derivatives of the min-jerk time-scaling s(x).
        let sp = 30.0 * x * x * (x - 1.0) * (x - 1.0); // s'
        let sa = 120.0 * x * x * x - 180.0 * x * x + 60.0 * x; // s''
        let sj = 360.0 * x * x - 360.0 * x + 60.0; // s'''
        // Derivatives of the plateau bump profile.
        let bp1 = bump * bump_d1(x);
        let bp2 = bump * bump_d2(x);
        let bp3 = bump * bump_d3(x);
        cv = cv.max((delta * sp + Vec3::new(0.0, 0.0, bp1)).length());
        ca = ca.max((delta * sa + Vec3::new(0.0, 0.0, bp2)).length());
        cj = cj.max((delta * sj + Vec3::new(0.0, 0.0, bp3)).length());
    }
    (cv, ca, cj)
}

/// Minimum feasible transition time for a single move (`delta`) with a vertical
/// `bump`, honoring speed, acceleration, *and* jerk limits.
pub fn min_time_for_segment(delta: Vec3, bump: f32, limits: &Limits) -> f32 {
    let (cv, ca, cj) = segment_kinematics(delta, bump);
    let t_v = cv / limits.max_speed;
    let t_a = (ca / limits.max_accel).sqrt();
    let t_j = (cj / limits.max_jerk).cbrt();
    t_v.max(t_a).max(t_j)
}

/// The transition duration for a whole scene: the largest of the desired
/// (authored) time and the minimum feasible time across every drone's move
/// (each drone's `delta` and de-confliction `bump`).
pub fn scene_transition_time(deltas: &[Vec3], bumps: &[f32], desired: f32, limits: &Limits) -> f32 {
    let needed = deltas
        .iter()
        .zip(bumps)
        .map(|(&d, &b)| min_time_for_segment(d, b, limits))
        .fold(0.0_f32, f32::max);
    // 3% headroom so discrete-time validation can't catch a peak just over.
    desired.max(needed * 1.03)
}

/// One piece of a drone's flight path: either a transition (`start != end`) or a
/// hold (`start == end`). Position is min-jerk along `start→end` plus a smooth
/// vertical `bump` arc that peaks mid-transit.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Segment {
    pub start: Vec3,
    pub end: Vec3,
    /// Absolute show time this segment begins, seconds.
    pub t0: f32,
    /// Segment length, seconds.
    pub dur: f32,
    /// Peak vertical arc height during transit, metres.
    pub bump: f32,
}

impl Segment {
    /// A stationary hold at `pos`.
    pub fn hold(pos: Vec3, t0: f32, dur: f32) -> Self {
        Self { start: pos, end: pos, t0, dur, bump: 0.0 }
    }

    /// Absolute time this segment ends.
    pub fn end_time(&self) -> f32 {
        self.t0 + self.dur
    }

    /// Position at absolute show time `t` (clamped to the segment's span).
    pub fn position(&self, t: f32) -> Vec3 {
        if self.dur <= 0.0 {
            return self.end;
        }
        let x = ((t - self.t0) / self.dur).clamp(0.0, 1.0);
        let s = smoothstep5(x);
        let mut p = self.start.lerp(self.end, s);
        p.z += self.bump * bump_shape(x);
        p
    }

    /// Analytic velocity (m/s) at absolute time `t`. Exact (no finite
    /// differencing), which the safety validator relies on for its speed check.
    pub fn velocity(&self, t: f32) -> Vec3 {
        if self.dur <= 0.0 {
            return Vec3::ZERO;
        }
        let x = ((t - self.t0) / self.dur).clamp(0.0, 1.0);
        let sp = 30.0 * x * x * (x - 1.0) * (x - 1.0); // s'(x)
        let mut v = (self.end - self.start) * (sp / self.dur);
        v.z += self.bump * bump_d1(x) / self.dur;
        v
    }

    /// Analytic acceleration (m/s²) at absolute time `t`.
    pub fn acceleration(&self, t: f32) -> Vec3 {
        if self.dur <= 0.0 {
            return Vec3::ZERO;
        }
        let x = ((t - self.t0) / self.dur).clamp(0.0, 1.0);
        let sa = 120.0 * x * x * x - 180.0 * x * x + 60.0 * x; // s''(x)
        let mut a = (self.end - self.start) * (sa / (self.dur * self.dur));
        a.z += self.bump * bump_d2(x) / (self.dur * self.dur);
        a
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn limits() -> Limits {
        Limits { max_speed: 6.0, max_accel: 3.0, max_jerk: 8.0, min_separation: 2.0 }
    }

    #[test]
    fn smoothstep_endpoints_and_midpoint() {
        assert!((smoothstep5(0.0)).abs() < 1e-6);
        assert!((smoothstep5(1.0) - 1.0).abs() < 1e-6);
        assert!((smoothstep5(0.5) - 0.5).abs() < 1e-6);
    }

    #[test]
    fn min_transition_time_is_positive_and_monotone() {
        let l = limits();
        assert_eq!(min_transition_time(0.0, &l), 0.0);
        let a = min_transition_time(10.0, &l);
        let b = min_transition_time(40.0, &l);
        assert!(a > 0.0 && b > a);
    }

    #[test]
    fn segment_hits_endpoints_exactly() {
        let seg = Segment { start: Vec3::ZERO, end: Vec3::new(30.0, 10.0, 0.0), t0: 2.0, dur: 8.0, bump: 12.0 };
        assert!((seg.position(2.0) - seg.start).length() < 1e-5);
        assert!((seg.position(10.0) - seg.end).length() < 1e-5);
        // The bump offsets the drone in depth (Z) from the straight line mid-transit.
        let mid = seg.position(6.0);
        let straight = seg.start.lerp(seg.end, 0.5);
        assert!(mid.z > straight.z + 5.0);
    }

    /// Sizing a move at exactly `min_transition_time` keeps the min-jerk peak
    /// speed and acceleration within limits. Evaluated from the closed-form
    /// derivatives of `smoothstep5` (finite-differencing f32 positions twice is
    /// far too noisy to measure acceleration).
    #[test]
    fn move_sized_at_min_time_respects_limits() {
        let l = limits();
        for &dist in &[5.0_f32, 20.0, 50.0, 120.0] {
            let t = min_transition_time(dist, &l);
            let (mut peak_v, mut peak_a) = (0.0_f32, 0.0_f32);
            let steps = 2000;
            for k in 0..=steps {
                let x = k as f32 / steps as f32;
                let sp = 30.0 * x * x * (x - 1.0) * (x - 1.0); // s'(x)
                let sa = 120.0 * x * x * x - 180.0 * x * x + 60.0 * x; // s''(x)
                peak_v = peak_v.max(dist * sp / t);
                peak_a = peak_a.max((dist * sa / (t * t)).abs());
            }
            assert!(peak_v <= l.max_speed * 1.001, "dist {dist}: peak speed {peak_v}");
            assert!(peak_a <= l.max_accel * 1.001, "dist {dist}: peak accel {peak_a}");
        }
    }

    /// The velocity produced by `Segment::position` (via central differences in
    /// f64) matches the analytic min-jerk velocity — confirms `position` really
    /// implements the profile the limits math assumes.
    #[test]
    fn position_velocity_matches_analytic() {
        let l = limits();
        let dist = 50.0;
        let dur = min_transition_time(dist, &l);
        let seg = Segment { start: Vec3::ZERO, end: Vec3::new(dist, 0.0, 0.0), t0: 0.0, dur, bump: 0.0 };
        let steps = 1000;
        let h = (dur / steps as f32) * 0.5;
        let mut max_err = 0.0_f64;
        for k in 1..steps {
            let x = k as f64 / steps as f64;
            let tau = x as f32 * dur;
            let v_num = (seg.position(tau + h).x as f64 - seg.position(tau - h).x as f64) / (2.0 * h as f64);
            let sp = 30.0 * x * x * (x - 1.0) * (x - 1.0);
            let v_ana = dist as f64 * sp / dur as f64;
            max_err = max_err.max((v_num - v_ana).abs());
        }
        assert!(max_err < 0.1, "position velocity deviates from analytic by {max_err}");
    }

    /// `Segment::velocity` matches a central-difference of `Segment::position`,
    /// including the vertical bump term.
    #[test]
    fn velocity_method_matches_position_derivative() {
        let seg = Segment { start: Vec3::ZERO, end: Vec3::new(30.0, 10.0, -5.0), t0: 0.0, dur: 8.0, bump: 12.0 };
        let steps = 1000;
        let h = (seg.dur / steps as f32) * 0.5;
        let mut max_err = 0.0_f64;
        for k in 1..steps {
            let t = k as f32 / steps as f32 * seg.dur;
            let num = (seg.position(t + h).as_dvec3() - seg.position(t - h).as_dvec3()) / (2.0 * h as f64);
            let ana = seg.velocity(t).as_dvec3();
            max_err = max_err.max((num - ana).length());
        }
        assert!(max_err < 0.2, "velocity() disagrees with d/dt position by {max_err}");
    }

    /// A move sized by `min_time_for_segment` — including a full-size vertical
    /// de-confliction bump — keeps analytic speed and acceleration within limits.
    #[test]
    fn bumped_segment_respects_limits() {
        let l = limits();
        let delta = Vec3::new(40.0, 5.0, 0.0);
        let bump = 16.0;
        let t = min_time_for_segment(delta, bump, &l);
        let seg = Segment { start: Vec3::ZERO, end: delta, t0: 0.0, dur: t, bump };
        let steps = 3000;
        let (mut pv, mut pa) = (0.0_f32, 0.0_f32);
        for k in 0..=steps {
            let tt = k as f32 / steps as f32 * t;
            pv = pv.max(seg.velocity(tt).length());
            pa = pa.max(seg.acceleration(tt).length());
        }
        assert!(pv <= l.max_speed * 1.01, "bumped peak speed {pv}");
        assert!(pa <= l.max_accel * 1.01, "bumped peak accel {pa}");
    }
}

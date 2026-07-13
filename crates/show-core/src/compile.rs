//! The compiled show: the intermediate the simulator, exporter, and safety
//! validator all read.
//!
//! This module defines the representation and how to *sample* it. The
//! [`compile`] builder that turns a [`Show`](crate::show::Show) into a
//! [`CompiledShow`] — running assignment and trajectory generation scene by
//! scene — is added in the next milestone.

use crate::assign::{self, Method};
use crate::formation::{self, Formed};
use crate::geometry::{Aabb, Vec3};
use crate::show::{ColorSpec, Effect, Limits, Show};
use crate::trajectory::{self, Segment};
use serde::{Deserialize, Serialize};

/// A single color keyframe: the drone is `rgb` from time `t` until the next stop.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ColorStop {
    pub t: f32,
    pub rgb: [f32; 3],
}

/// One drone's complete flight path and color timeline.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Track {
    /// Time-contiguous motion segments (transition, hold, transition, …).
    pub segments: Vec<Segment>,
    /// Color keyframes in time order (viewer holds each until the next).
    pub colors: Vec<ColorStop>,
}

impl Track {
    /// The segment active at time `t` (clamped to the track's span).
    fn segment_at(&self, t: f32) -> &Segment {
        for s in &self.segments {
            if t < s.end_time() {
                return s;
            }
        }
        self.segments.last().expect("track must have at least one segment")
    }

    pub fn position_at(&self, t: f32) -> Vec3 {
        self.segment_at(t).position(t)
    }

    pub fn velocity_at(&self, t: f32) -> Vec3 {
        self.segment_at(t).velocity(t)
    }

    pub fn acceleration_at(&self, t: f32) -> Vec3 {
        self.segment_at(t).acceleration(t)
    }

    /// Color active at time `t`.
    pub fn color_at(&self, t: f32) -> [f32; 3] {
        let mut c = self.colors.first().map(|s| s.rgb).unwrap_or([1.0; 3]);
        for stop in &self.colors {
            if stop.t <= t {
                c = stop.rgb;
            } else {
                break;
            }
        }
        c
    }
}

/// Marks where each scene begins on the timeline (drives the viewer HUD and
/// per-scene brightness effects).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneMark {
    pub name: String,
    pub start: f32,
    pub effect: Effect,
}

/// A fully compiled show: per-drone tracks plus the metadata every consumer needs.
#[derive(Debug, Clone)]
pub struct CompiledShow {
    pub name: String,
    pub drone_count: usize,
    pub duration: f32,
    pub limits: Limits,
    pub geofence: Aabb,
    pub tracks: Vec<Track>,
    pub scenes: Vec<SceneMark>,
}

impl CompiledShow {
    /// Fill `out` with every drone's position at time `t`.
    pub fn fill_positions(&self, t: f32, out: &mut Vec<Vec3>) {
        out.clear();
        out.extend(self.tracks.iter().map(|tr| tr.position_at(t)));
    }

    /// The scene name active at time `t`.
    pub fn scene_name_at(&self, t: f32) -> &str {
        let mut name = self.scenes.first().map(|s| s.name.as_str()).unwrap_or("");
        for s in &self.scenes {
            if s.start <= t {
                name = &s.name;
            } else {
                break;
            }
        }
        name
    }
}

/// Resolve a drone's color: an intrinsic per-point color (flag/burst) always
/// wins; otherwise the scene's [`ColorSpec`] is evaluated (rainbow varies by
/// altitude within the geofence).
fn resolve_color(spec: ColorSpec, intrinsic: Option<[f32; 3]>, pos: Vec3, geo: Aabb) -> [f32; 3] {
    if let Some(c) = intrinsic {
        return c;
    }
    match spec {
        ColorSpec::White => [1.0, 1.0, 1.0],
        ColorSpec::Red => [1.0, 0.08, 0.10],
        ColorSpec::Blue => [0.10, 0.16, 1.0],
        ColorSpec::Green => [0.10, 1.0, 0.20],
        ColorSpec::Gold => [1.0, 0.72, 0.12],
        ColorSpec::Rgb(r, g, b) => [r, g, b],
        ColorSpec::Multi => [1.0, 1.0, 1.0], // used with intrinsically-colored formations
        ColorSpec::Rainbow => {
            let span = (geo.max.y - geo.min.y).max(1.0);
            let h = ((pos.y - geo.min.y) / span).clamp(0.0, 1.0);
            formation::hsv_to_rgb(h, 0.85, 1.0)
        }
    }
}

/// Compile a declarative [`Show`] into per-drone tracks.
///
/// Scene 0 is the swarm's opening formation (drones spawn there and hold). Each
/// later scene: solve the drone→target [assignment](crate::assign), pick a
/// per-drone de-confliction [bump](crate::trajectory::deconfliction_bump), size
/// the [transition](crate::trajectory::scene_transition_time) so every move is
/// kinematically feasible, then emit a transition segment followed by a hold.
pub fn compile(show: &Show) -> CompiledShow {
    let n = show.drone_count;
    let limits = show.limits;
    let geo = show.geofence();
    let mut rng = crate::rng();

    // Realize every scene's target point cloud once (deterministic).
    let formed: Vec<Formed> = show
        .scenes
        .iter()
        .map(|s| formation::generate(&s.formation, n, limits.min_separation, &mut rng))
        .collect();

    let mut tracks: Vec<Track> =
        (0..n).map(|_| Track { segments: Vec::new(), colors: Vec::new() }).collect();
    let mut scenes: Vec<SceneMark> = Vec::with_capacity(show.scenes.len());

    // `current[d]` is where drone d is right now.
    let mut current: Vec<Vec3> = formed[0].positions.clone();
    let mut t = 0.0_f32;

    for (i, scene) in show.scenes.iter().enumerate() {
        let f = &formed[i];
        scenes.push(SceneMark { name: scene.name.clone(), start: t, effect: scene.effect });

        if i == 0 {
            // Opening formation: identity mapping, drones spawn in place and hold.
            let dur = scene.transition + scene.hold;
            for d in 0..n {
                let pos = f.positions[d];
                let col = resolve_color(scene.color, f.colors.as_ref().map(|c| c[d]), pos, geo);
                tracks[d].colors.push(ColorStop { t, rgb: col });
                tracks[d].segments.push(Segment::hold(pos, t, dur));
                current[d] = pos;
            }
            t += dur;
            continue;
        }

        // Assign drones to this scene's target points, minimizing total *squared*
        // travel. The optimal assignment for squared cost has no crossing
        // straight-line paths (swapping any crossing pair strictly lowers the
        // cost), which removes the dominant source of mid-transit collisions.
        let perm = assign::assign(&current, &f.positions, Method::Optimal);
        let ends: Vec<Vec3> = (0..n).map(|d| f.positions[perm[d]]).collect();

        // De-conflict crossing paths into altitude layers, then size the
        // transition so every (bumped) move stays within the limits.
        let bumps = crate::deconflict::deconflict(&current, &ends, limits.min_separation);
        let deltas: Vec<Vec3> = (0..n).map(|d| ends[d] - current[d]).collect();
        let dur = trajectory::scene_transition_time(&deltas, &bumps, scene.transition, &limits);

        // Transition: fly to the assigned target; switch to the scene color as it moves.
        for d in 0..n {
            let end = ends[d];
            let col = resolve_color(scene.color, f.colors.as_ref().map(|c| c[perm[d]]), end, geo);
            tracks[d].colors.push(ColorStop { t, rgb: col });
            tracks[d].segments.push(Segment { start: current[d], end, t0: t, dur, bump: bumps[d] });
        }
        t += dur;

        // Hold the formation.
        for d in 0..n {
            tracks[d].segments.push(Segment::hold(ends[d], t, scene.hold));
            current[d] = ends[d];
        }
        t += scene.hold;
    }

    CompiledShow {
        name: show.name.clone(),
        drone_count: n,
        duration: t,
        limits,
        geofence: geo,
        tracks,
        scenes,
    }
}

#[cfg(test)]
pub(crate) mod test_support {
    //! Helpers to build small synthetic shows for validator tests.
    use super::*;
    use crate::trajectory;

    /// Two drones swap X positions. One arcs 8 m overhead (de-confliction) so a
    /// wide swap is collision-free; the transition is sized to respect limits.
    pub fn two_drone_swap(sep: f32) -> CompiledShow {
        let a = Vec3::new(-sep * 0.5, 50.0, 0.0);
        let b = Vec3::new(sep * 0.5, 50.0, 0.0);
        let limits = Limits { max_speed: 6.0, max_accel: 3.0, max_jerk: 8.0, min_separation: 2.0 };
        let bump = 8.0;
        let dur = trajectory::min_time_for_segment(b - a, bump, &limits)
            .max(trajectory::min_time_for_segment(a - b, 0.0, &limits));
        let hold = 2.0;
        let mk = |start, end, bmp| Track {
            segments: vec![
                Segment { start, end, t0: 0.0, dur, bump: bmp },
                Segment::hold(end, dur, hold),
            ],
            colors: vec![ColorStop { t: 0.0, rgb: [1.0, 1.0, 1.0] }],
        };
        CompiledShow {
            name: "swap".into(),
            drone_count: 2,
            duration: dur + hold,
            limits,
            geofence: Aabb::new(Vec3::new(-50.0, 0.0, -50.0), Vec3::new(50.0, 120.0, 50.0)),
            tracks: vec![mk(a, b, bump), mk(b, a, 0.0)],
            scenes: vec![SceneMark { name: "swap".into(), start: 0.0, effect: Effect::None }],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn samples_active_segment_and_color() {
        let show = test_support::two_drone_swap(20.0);
        let mut pos = Vec::new();
        show.fill_positions(0.0, &mut pos);
        assert_eq!(pos.len(), 2);
        // At t=0 drone 0 sits at its start (-10, .., ..).
        assert!((pos[0].x + 10.0).abs() < 1e-4);
        // At the end of the swap transition the drones have exchanged X.
        let t_end = show.tracks[0].segments[0].end_time();
        show.fill_positions(t_end, &mut pos);
        assert!((pos[0].x - 10.0).abs() < 1e-3);
        assert_eq!(show.tracks[0].color_at(3.0), [1.0, 1.0, 1.0]);
        assert_eq!(show.scene_name_at(1.0), "swap");
    }

    #[test]
    fn compile_produces_contiguous_tracks() {
        use crate::show::{Bounds, ColorSpec, Formation, Limits, Scene, Show, Vec3Cfg};
        let show = Show {
            name: "T".into(),
            drone_count: 120,
            geofence: Bounds { min: Vec3Cfg(-100.0, 0.0, -100.0), max: Vec3Cfg(100.0, 120.0, 100.0) },
            limits: Limits { max_speed: 6.0, max_accel: 3.0, max_jerk: 8.0, min_separation: 2.0 },
            scenes: vec![
                Scene { name: "Launch".into(), transition: 4.0, hold: 2.0, formation: Formation::Grid, color: ColorSpec::White, effect: Default::default() },
                Scene { name: "Ball".into(), transition: 5.0, hold: 3.0, formation: Formation::Sphere { radius: 35.0 }, color: ColorSpec::Blue, effect: Default::default() },
            ],
        };
        let compiled = compile(&show);
        assert_eq!(compiled.tracks.len(), 120);
        assert!(compiled.duration > 0.0);
        // Every track's segments tile [0, duration] with no gaps.
        for tr in &compiled.tracks {
            assert!((tr.segments[0].t0 - 0.0).abs() < 1e-4);
            for w in tr.segments.windows(2) {
                assert!((w[0].end_time() - w[1].t0).abs() < 1e-4, "segment gap");
            }
            let last = tr.segments.last().unwrap();
            assert!((last.end_time() - compiled.duration).abs() < 1e-3);
        }
    }
}

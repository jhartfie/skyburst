//! Export a compiled show + its validation report to the JSON the web viewer
//! reads.
//!
//! We ship the **trajectory segments**, not baked per-frame positions: the
//! viewer re-evaluates each drone's position from the same min-jerk easing the
//! engine uses (see [`crate::trajectory`]). That keeps the file small (a handful
//! of segments per drone instead of thousands of frames) — the same idea real
//! show formats like Skybrush `.skyc` use.
//!
//! ## Wire format (evaluated identically in `viewer/`)
//! For a segment `{start, end, t0, dur, bump}` and time `t`:
//! ```text
//!   x = clamp((t - t0)/dur, 0, 1)
//!   s = 6x⁵ − 15x⁴ + 10x³
//!   pos = lerp(start, end, s);  pos.y += bump · ½(1 − cos 2πx)
//! ```
//! Color is the last `ColorStop` with `t ≤ now`.

use crate::compile::CompiledShow;
use crate::geometry::Vec3;
use crate::safety::ValidationReport;
use crate::show::Effect;
use serde::Serialize;

#[inline]
fn arr(v: Vec3) -> [f32; 3] {
    [v.x, v.y, v.z]
}

fn effect_str(e: Effect) -> &'static str {
    match e {
        Effect::None => "none",
        Effect::FadeIn => "fadeIn",
        Effect::Twinkle => "twinkle",
        Effect::Pulse => "pulse",
    }
}

#[derive(Serialize)]
struct SegDto {
    start: [f32; 3],
    end: [f32; 3],
    t0: f32,
    dur: f32,
    bump: f32,
}

#[derive(Serialize)]
struct ColorDto {
    t: f32,
    rgb: [f32; 3],
}

#[derive(Serialize)]
struct TrackDto {
    segments: Vec<SegDto>,
    colors: Vec<ColorDto>,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct SceneDto {
    name: String,
    start: f32,
    effect: &'static str,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct LimitsDto {
    max_speed: f32,
    max_accel: f32,
    max_jerk: f32,
    min_separation: f32,
}

#[derive(Serialize)]
struct GeoDto {
    min: [f32; 3],
    max: [f32; 3],
}

#[derive(Serialize)]
struct CountsDto {
    separation: usize,
    geofence: usize,
    speed: usize,
    acceleration: usize,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct SafetyDto {
    clean: bool,
    worst_min_separation: f32,
    min_separation_limit: f32,
    peak_speed: f32,
    max_speed_limit: f32,
    peak_accel: f32,
    max_accel_limit: f32,
    counts: CountsDto,
    separation_trace: Vec<[f32; 2]>,
    speed_trace: Vec<[f32; 2]>,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct ExportedShow {
    name: String,
    drone_count: usize,
    duration: f32,
    fps: u32,
    limits: LimitsDto,
    geofence: GeoDto,
    scenes: Vec<SceneDto>,
    safety: SafetyDto,
    tracks: Vec<TrackDto>,
}

/// Serialize a compiled show and its validation report to compact JSON.
pub fn to_json(show: &CompiledShow, report: &ValidationReport) -> String {
    let tracks = show
        .tracks
        .iter()
        .map(|tr| TrackDto {
            segments: tr
                .segments
                .iter()
                .map(|s| SegDto {
                    start: arr(s.start),
                    end: arr(s.end),
                    t0: s.t0,
                    dur: s.dur,
                    bump: s.bump,
                })
                .collect(),
            colors: tr.colors.iter().map(|c| ColorDto { t: c.t, rgb: c.rgb }).collect(),
        })
        .collect();

    let exported = ExportedShow {
        name: show.name.clone(),
        drone_count: show.drone_count,
        duration: show.duration,
        fps: 30,
        limits: LimitsDto {
            max_speed: show.limits.max_speed,
            max_accel: show.limits.max_accel,
            max_jerk: show.limits.max_jerk,
            min_separation: show.limits.min_separation,
        },
        geofence: GeoDto { min: arr(show.geofence.min), max: arr(show.geofence.max) },
        scenes: show
            .scenes
            .iter()
            .map(|s| SceneDto { name: s.name.clone(), start: s.start, effect: effect_str(s.effect) })
            .collect(),
        safety: SafetyDto {
            clean: report.is_clean(),
            worst_min_separation: report.worst_min_separation,
            min_separation_limit: report.min_separation_limit,
            peak_speed: report.peak_speed,
            max_speed_limit: report.max_speed_limit,
            peak_accel: report.peak_accel,
            max_accel_limit: report.max_accel_limit,
            counts: CountsDto {
                separation: report.counts.separation,
                geofence: report.counts.geofence,
                speed: report.counts.speed,
                acceleration: report.counts.acceleration,
            },
            separation_trace: report.separation_trace.clone(),
            speed_trace: report.speed_trace.clone(),
        },
        tracks,
    };

    serde_json::to_string(&exported).expect("ExportedShow is always serializable")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::compile::test_support::two_drone_swap;
    use crate::safety::{validate, ValidateOptions};

    #[test]
    fn exports_parseable_json_with_expected_shape() {
        let show = two_drone_swap(20.0);
        let report = validate(&show, ValidateOptions::default());
        let json = to_json(&show, &report);
        let v: serde_json::Value = serde_json::from_str(&json).unwrap();
        assert_eq!(v["droneCount"], 2);
        assert_eq!(v["tracks"].as_array().unwrap().len(), 2);
        assert!(v["tracks"][0]["segments"].as_array().unwrap().len() >= 2);
        assert_eq!(v["safety"]["clean"], true);
        assert!(v["scenes"][0]["name"].is_string());
    }
}

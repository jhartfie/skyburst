//! The declarative show format.
//!
//! A [`Show`] is authored as a `.ron` file (see `shows/july4.ron`): a sequence
//! of [`Scene`]s, each naming a target [`Formation`], a [`ColorSpec`], and the
//! time budget to *morph into* it (`transition`) then *hold* it (`hold`). The
//! compiler ([`crate::compile`]) turns this into per-drone trajectories.
//!
//! Config coordinates use the compact [`Vec3Cfg`] tuple so the RON reads like
//! `(-100.0, 0.0, -100.0)` rather than leaking `glam`'s internal encoding into
//! the hand-authored file.

use crate::geometry::{Aabb, Vec3};
use anyhow::Context;
use serde::{Deserialize, Serialize};
use std::path::Path;

/// A 3-component coordinate as written in the RON config, e.g. `(1.0, 2.0, 3.0)`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Vec3Cfg(pub f32, pub f32, pub f32);

impl From<Vec3Cfg> for Vec3 {
    fn from(v: Vec3Cfg) -> Self {
        Vec3::new(v.0, v.1, v.2)
    }
}

/// The geofence: the axis-aligned volume every drone must stay within.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Bounds {
    pub min: Vec3Cfg,
    pub max: Vec3Cfg,
}

impl Bounds {
    pub fn aabb(&self) -> Aabb {
        Aabb::new(self.min.into(), self.max.into())
    }
}

/// Kinematic and safety limits enforced by the trajectory generator and the
/// safety validator. Distances in metres, times in seconds.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Limits {
    /// Maximum horizontal/3D speed, m/s.
    pub max_speed: f32,
    /// Maximum acceleration magnitude, m/s².
    pub max_accel: f32,
    /// Maximum jerk magnitude, m/s³.
    pub max_jerk: f32,
    /// Minimum allowed centre-to-centre distance between any two drones, m.
    pub min_separation: f32,
}

/// A target shape for the swarm. Each variant is realized by
/// [`crate::formation`] as exactly `drone_count` points.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Formation {
    /// Even ground/launch grid centred at the origin.
    Grid,
    /// Fibonacci-sphere shell of the given radius.
    Sphere { radius: f32 },
    /// Horizontal ring (annulus) of the given radius.
    Ring { radius: f32 },
    /// Torus with the given major/minor radii.
    Torus { major: f32, minor: f32 },
    /// Filled `points`-pointed star standing vertically (facing +Z).
    Star { points: u32, radius: f32 },
    /// Text rendered from the built-in block font, standing vertically.
    Text(String),
    /// The US flag: 13 stripes + blue canton with stars (uses `Multi` colors).
    Flag,
    /// A multi-center radial fireworks burst.
    Burst,
}

/// How to color a formation.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum ColorSpec {
    White,
    Red,
    Blue,
    Green,
    Gold,
    /// Explicit linear-RGB color, components in `[0, 1]`.
    Rgb(f32, f32, f32),
    /// The formation decides per-point colors (e.g. [`Formation::Flag`]).
    Multi,
    /// Hue cycled across the swarm (by height/index) — used for the finale.
    Rainbow,
}

/// An optional brightness animation layered on top of a scene's base color.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub enum Effect {
    #[default]
    None,
    /// Ramp brightness up over the transition.
    FadeIn,
    /// Per-drone random shimmer.
    Twinkle,
    /// Global sinusoidal brightness pulse.
    Pulse,
}

/// One beat of the show: morph into `formation` over `transition` seconds, then
/// hold it for `hold` seconds.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Scene {
    pub name: String,
    /// Seconds spent morphing from the previous formation into this one.
    pub transition: f32,
    /// Seconds spent holding this formation.
    pub hold: f32,
    pub formation: Formation,
    pub color: ColorSpec,
    #[serde(default)]
    pub effect: Effect,
}

impl Scene {
    /// Total wall-clock time this scene occupies (transition + hold).
    pub fn duration(&self) -> f32 {
        self.transition + self.hold
    }
}

/// A complete show definition, deserialized from RON.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Show {
    pub name: String,
    pub drone_count: usize,
    pub geofence: Bounds,
    pub limits: Limits,
    pub scenes: Vec<Scene>,
}

impl Show {
    /// Parse a show from a RON string.
    pub fn from_ron_str(s: &str) -> anyhow::Result<Self> {
        let show: Show = ron::from_str(s).context("failed to parse show RON")?;
        show.validate_config()?;
        Ok(show)
    }

    /// Load and parse a show from a `.ron` file.
    pub fn from_ron_file(path: impl AsRef<Path>) -> anyhow::Result<Self> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("failed to read show file {}", path.display()))?;
        Self::from_ron_str(&text)
    }

    /// Serialize this show back to pretty RON (used to author/lock the file format).
    pub fn to_ron_string(&self) -> anyhow::Result<String> {
        let cfg = ron::ser::PrettyConfig::new().struct_names(true);
        ron::ser::to_string_pretty(self, cfg).context("failed to serialize show to RON")
    }

    /// The geofence as a runtime [`Aabb`].
    pub fn geofence(&self) -> Aabb {
        self.geofence.aabb()
    }

    /// Total show duration in seconds.
    pub fn total_duration(&self) -> f32 {
        self.scenes.iter().map(Scene::duration).sum()
    }

    /// Cheap structural sanity checks (not the physics — that's the safety
    /// validator's job). Catches obviously malformed configs early.
    pub fn validate_config(&self) -> anyhow::Result<()> {
        anyhow::ensure!(self.drone_count > 0, "drone_count must be > 0");
        anyhow::ensure!(!self.scenes.is_empty(), "show must have at least one scene");
        let l = &self.limits;
        anyhow::ensure!(
            l.max_speed > 0.0 && l.max_accel > 0.0 && l.max_jerk > 0.0 && l.min_separation > 0.0,
            "all limits must be > 0"
        );
        let gf = self.geofence();
        anyhow::ensure!(
            gf.size().min_element() > 0.0,
            "geofence must have positive extent on every axis"
        );
        for (i, s) in self.scenes.iter().enumerate() {
            anyhow::ensure!(
                s.transition >= 0.0 && s.hold >= 0.0,
                "scene {} ('{}') has negative timing",
                i,
                s.name
            );
            if let Formation::Text(t) = &s.formation {
                anyhow::ensure!(!t.trim().is_empty(), "scene {} has empty Text formation", i);
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = r#"
    Show(
        name: "Test",
        drone_count: 64,
        geofence: (min: (-50.0, 0.0, -50.0), max: (50.0, 80.0, 50.0)),
        limits: (max_speed: 6.0, max_accel: 3.0, max_jerk: 8.0, min_separation: 2.0),
        scenes: [
            Scene(name: "Launch", transition: 6.0, hold: 2.0, formation: Grid, color: White),
            Scene(name: "Ball", transition: 5.0, hold: 3.0, formation: Sphere(radius: 30.0), color: Blue),
            Scene(name: "Word", transition: 5.0, hold: 3.0, formation: Text("USA"), color: White, effect: Twinkle),
        ],
    )
    "#;

    #[test]
    fn parses_sample_ron() {
        let show = Show::from_ron_str(SAMPLE).expect("sample RON should parse");
        assert_eq!(show.drone_count, 64);
        assert_eq!(show.scenes.len(), 3);
        assert_eq!(show.scenes[1].formation, Formation::Sphere { radius: 30.0 });
        assert_eq!(show.scenes[2].effect, Effect::Twinkle);
        assert_eq!(show.scenes[0].effect, Effect::None); // omitted -> default
        assert!((show.total_duration() - 24.0).abs() < 1e-6);
    }

    #[test]
    fn round_trips_through_ron() {
        let show = Show::from_ron_str(SAMPLE).unwrap();
        let text = show.to_ron_string().unwrap();
        let back = Show::from_ron_str(&text).unwrap();
        assert_eq!(show, back);
    }

    #[test]
    fn rejects_bad_config() {
        let bad = SAMPLE.replace("drone_count: 64", "drone_count: 0");
        assert!(Show::from_ron_str(&bad).is_err());
    }
}

//! Deterministic playback: sample a [`CompiledShow`] into discrete frames.
//!
//! The web viewer plays the compact segment form directly, but frames are handy
//! for debugging, tests, and the `simulate` CLI command. Sampling is a pure
//! function of the compiled show, so it is fully reproducible.

use crate::compile::CompiledShow;
use crate::geometry::Vec3;

/// The swarm state at one instant.
#[derive(Debug, Clone)]
pub struct Frame {
    pub t: f32,
    pub positions: Vec<Vec3>,
    pub colors: Vec<[f32; 3]>,
}

/// Sample the whole show at `fps` frames per second (inclusive of the final instant).
pub fn simulate(show: &CompiledShow, fps: f32) -> Vec<Frame> {
    let dt = 1.0 / fps;
    let n_frames = (show.duration * fps).ceil() as usize + 1;
    (0..n_frames)
        .map(|k| {
            let t = (k as f32 * dt).min(show.duration);
            Frame {
                t,
                positions: show.tracks.iter().map(|tr| tr.position_at(t)).collect(),
                colors: show.tracks.iter().map(|tr| tr.color_at(t)).collect(),
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::compile::test_support::two_drone_swap;

    #[test]
    fn frames_cover_timeline_and_are_deterministic() {
        let show = two_drone_swap(20.0);
        let a = simulate(&show, 30.0);
        let b = simulate(&show, 30.0);
        assert!(a.len() >= (show.duration * 30.0) as usize);
        assert_eq!(a.first().unwrap().t, 0.0);
        assert!((a.last().unwrap().t - show.duration).abs() < 1e-4);
        for f in &a {
            assert_eq!(f.positions.len(), 2);
            assert_eq!(f.colors.len(), 2);
        }
        // Determinism: identical inputs → identical frames.
        for (fa, fb) in a.iter().zip(&b) {
            assert_eq!(fa.positions, fb.positions);
        }
    }
}

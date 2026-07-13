//! # show-core
//!
//! The engine behind **Skyburst**, a drone light-show tool: it *compiles* a
//! declarative show into per-drone trajectories, *validates* that the result is
//! physically flyable and collision-free, and *simulates* it deterministically.
//!
//! Pipeline:
//!
//! ```text
//!   Show (RON)                                                       CompiledShow
//!      │                                                                   │
//!      ▼            formation        assign        trajectory              ▼
//!   scenes ──▶ target point clouds ─▶ drone↔target ─▶ min-jerk curves ─▶ segments
//!                                       matching       (kinematic-              │
//!                                                        limited)               │
//!                                                                     ┌─────────┴─────────┐
//!                                                                     ▼                   ▼
//!                                                                  safety              sim / export
//!                                                              (validate the       (frames / JSON for
//!                                                               whole timeline)      the web viewer)
//! ```
//!
//! Everything is deterministic: formations that need randomness draw from a
//! fixed-seed [`rand_chacha::ChaCha8Rng`], so a given show always compiles to
//! the same trajectories — which matters for a safety story.

pub mod assign;
pub mod compile;
pub mod deconflict;
pub mod export;
pub mod font;
pub mod formation;
pub mod geometry;
pub mod safety;
pub mod show;
pub mod sim;
pub mod spatial;
pub mod trajectory;

pub use geometry::{Aabb, Vec3};
pub use show::{Bounds, ColorSpec, Effect, Formation, Limits, Scene, Show, Vec3Cfg};

/// The fixed RNG seed used everywhere randomness appears, so runs are reproducible.
pub const SHOW_SEED: u64 = 0x5359_4255_5253_5401; // "SYBURST\x01"

/// Convenience constructor for the seeded RNG used across the engine.
pub fn rng() -> rand_chacha::ChaCha8Rng {
    use rand::SeedableRng;
    rand_chacha::ChaCha8Rng::seed_from_u64(SHOW_SEED)
}

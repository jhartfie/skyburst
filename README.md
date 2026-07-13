# Skyburst — Drone Light-Show Choreography Compiler & Swarm Simulator

Skyburst turns a short, declarative description of a drone light show into
**per-drone flight trajectories**, proves those trajectories are **physically
flyable and collision-free**, and plays the result back as a cinematic 3-D show
in the browser.

It is written in **Rust** (the engine) with a **TypeScript + Three.js** viewer,
and is built around the concern a real aerial-display or defense-swarm team
cares about most: **safety**. Nothing flies until the validator says it is safe.

> *No real drones required — the whole show is compiled, validated, and simulated
> in software.*

```
 Show (RON)                                                          CompiledShow
    │            formation        assignment       trajectory              │
    ▼                                                                      ▼
 scenes ──▶ target point clouds ─▶ drone ↔ target ─▶ min-jerk curves ─▶ segments
              (sphere, star,        (optimal,          (velocity/accel/         │
               flag, text,           non-crossing)      jerk-limited +          │
               fireworks)                               de-conflicted)          │
                                                              ┌─────────────────┴──────────────┐
                                                              ▼                                ▼
                                                       safety validator                 export / sim
                                                    (min-separation, speed,        (compact JSON the web
                                                     accel, geofence over the       viewer replays; frame
                                                     entire timeline)               dumps for debugging)
```

---

## Quickstart

```bash
# 1. Build & validate the show, exporting JSON for the viewer.
cargo run --release -p show-cli -- build shows/july4.ron -o viewer/public/show.json

# 2. Watch it (opens a local dev server).
cd viewer && npm install && npm run dev
```

Or just validate a show (exits non-zero if any constraint is violated — handy in CI):

```bash
cargo run --release -p show-cli -- validate shows/july4.ron
```

```
── safety report ──────────────────────────────
  drones            300
  duration          131.7 s
  min separation    2.07 m  (limit ≥ 2.00 m)   OK
  peak speed        9.71 m/s (limit ≤ 10.00)   OK
  peak accel        4.72 m/s²(limit ≤ 5.00)    OK
  geofence breaches 0                          OK
PASS — no constraint violations.
```

---

## What the engine actually does

**1. Formations → point clouds** (`formation.rs`).
Each scene names a shape — sphere, ring, torus, 5-point star, the US flag, text
from a built-in block font ("1776", "USA"), or a multi-shell fireworks burst.
Filled shapes are placed on a **jittered lattice** sized so the closest pair
always stays above `min_separation`; a *held* formation is collision-free by
construction. The flag and fireworks carry their own per-drone colors.

**2. Assignment** (`assign.rs`).
Morphing formation A → B means deciding which drone flies to which target.
Skyburst minimizes total **squared** travel, which has a useful property: the
optimal assignment has **no crossing straight-line paths** (swapping any
crossing pair strictly lowers the cost). Two solvers, a deliberate trade-off:

- **Hungarian** (Kuhn–Munkres) — exact optimal, `O(n³)`.
- **Spatial greedy** — nearest-free-target via a spatial hash, near-linear, for
  large swarms.

**3. Trajectories** (`trajectory.rs`).
Drones follow a **minimum-jerk** (quintic) time-scaling — zero velocity *and*
acceleration at both ends. Because that profile has closed-form peak
speed/accel/jerk (`1.875·D/T`, `5.7735·D/T²`, `60·D/T³`), the compiler solves for
the shortest transition time that keeps every move inside the limits;
trajectories are feasible **by construction**.

**4. De-confliction** (`deconflict.rs`).
Even with non-crossing paths, drones that nearly swap places can graze. Skyburst
lifts crossing drones onto separate **depth layers** during the crossing:
it builds a conflict graph (which pairs come within `min_separation`), greedily
colors it, and iterates until clean. Because every drone shares the same
time-scaling, collisions are a purely *geometric* question independent of
timing — which makes the solve tractable.

**5. Safety validation** (`safety.rs`) — the showpiece.
The validator sweeps the **entire timeline** and independently checks
inter-drone separation (via the spatial hash, ~O(n) per frame instead of O(n²)),
geofence containment, and speed/acceleration (from the trajectories' *analytic*
derivatives — no finite-difference noise). It emits a report: pass/fail, the
worst values seen, and the per-frame traces the viewer's HUD plots. Runs in
parallel with `rayon`.

Everything is **deterministic** — formations draw from a fixed-seed RNG, so a
show always compiles to the same, re-validatable trajectories.

---

## Benchmarks

`cargo bench` (Apple Silicon, `--release`):

| Operation | N | Time |
|---|---:|---:|
| Assignment — Hungarian (optimal) | 200 | 2.5 ms |
| Assignment — Hungarian (optimal) | 400 | 7.5 ms |
| Assignment — spatial greedy | 1,000 | 3.0 ms |
| Assignment — spatial greedy | 10,000 | 94 ms |
| Separation scan (one frame) | 1,000 | 0.19 ms |
| Separation scan (one frame) | 20,000 | 4.7 ms |
| **Full safety validation** (4-scene show, whole timeline) | 300 | 27 ms |
| **Full safety validation** (4-scene show, whole timeline) | 1,000 | 91 ms |

The separation scan is ~linear in swarm size (spatial hashing); the greedy
assignment scales to swarms far larger than any real show.

---

## CLI

```
skyburst build <show.ron> -o <out.json> [--hz 40]   # compile + validate + export
skyburst validate <show.ron> [--hz 40]              # validate; non-zero exit on violation
skyburst simulate <show.ron> -o <frames.json> [--fps 30]  # per-frame dump (debug)
```

The validator is honest: tighten `min_separation` past what a show achieves and
`validate` fails with a non-zero exit and a list of the worst breaches.

---

## Authoring a show

Shows are plain [RON](https://github.com/ron-rs/ron). See `shows/july4.ron`:

```ron
Show(
    name: "Independence Day",
    drone_count: 300,
    geofence: (min: (-150.0, 0.0, -150.0), max: (150.0, 170.0, 150.0)),
    limits: (max_speed: 10.0, max_accel: 5.0, max_jerk: 25.0, min_separation: 2.0),
    scenes: [
        Scene(name: "Launch",  transition: 5.0, hold: 3.0, formation: Grid,                          color: White, effect: FadeIn),
        Scene(name: "Star",    transition: 7.0, hold: 4.0, formation: Star(points: 5, radius: 1.0),  color: White),
        Scene(name: "Old Glory", transition: 8.0, hold: 5.0, formation: Flag,                        color: Multi),
        // ...
    ],
)
```

`transition` is a *lower bound* — the compiler stretches it if a move would
otherwise exceed the limits.

---

## Project layout

```
crates/show-core/     the engine (library)
  src/formation.rs      shapes → point clouds (+ block font)
  src/assign.rs         Hungarian + spatial-greedy assignment
  src/trajectory.rs     min-jerk profiles, kinematic limits, bump profile
  src/deconflict.rs     conflict-graph layering
  src/spatial.rs        uniform spatial-hash grid
  src/safety.rs         timeline-wide constraint validation
  src/compile.rs        Show → CompiledShow orchestration
  src/sim.rs            deterministic frame sampling
  src/export.rs         compact JSON for the viewer
crates/show-cli/      `skyburst` binary (clap)
shows/july4.ron       the July 4th show
viewer/               Vite + TypeScript + Three.js playback (bloom, HUD, scrubber)
```

## Tests

```bash
cargo test          # unit + property (proptest) + integration
```

Highlights: the Hungarian solver is checked against brute-force optimum on small
inputs; the spatial separation scan is property-tested to find *exactly* the
pairs an O(n²) scan finds (a safety check can't afford to miss one); trajectory
peaks are checked against the analytic limits; and the viewer's segment
evaluation is verified to reproduce the engine's simulation to < 1e-4 m.

## License

MIT.

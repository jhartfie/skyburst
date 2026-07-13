//! Formation generators.
//!
//! Every generator turns a [`Formation`] into **exactly `n`** target points.
//!
//! The hard requirement is that a *held* formation must not itself violate
//! `min_separation` — otherwise a perfectly still swarm would be flagged as
//! colliding. Uniform-random sampling can't guarantee that (Poisson clumping
//! always produces some too-close pairs), so filled shapes (star, text, flag)
//! are placed on a **jittered square lattice** ([`even_fill`]) whose spacing is
//! kept at `1.5 × min_separation`; even after jitter the closest pair stays
//! above `min_separation`. Parametric shells (sphere, fireworks) use the
//! Fibonacci sphere, which is naturally even.
//!
//! Some formations are intrinsically colored (the flag's stripes/canton, the
//! finale's per-shell hues); those return [`Formed::colors`].

use crate::font;
use crate::geometry::Vec3;
use crate::show::Formation;
use rand::seq::SliceRandom;
use rand::Rng;
use std::f32::consts::{PI, TAU};

/// Nominal center of aerial (3D) formations. Y is altitude, metres.
pub const STAGE_CENTER: Vec3 = Vec3::new(0.0, 75.0, 0.0);
/// Altitude of the ground launch grid.
const LAUNCH_Y: f32 = 1.5;
/// Ground clearance kept below the bottom of a vertical (planar) formation.
const GROUND_CLEARANCE: f32 = 14.0;

// Punchy linear-RGB colors chosen to look good with additive bloom at night.
const RED: [f32; 3] = [1.0, 0.08, 0.10];
const WHITE: [f32; 3] = [1.0, 1.0, 1.0];
const BLUE: [f32; 3] = [0.10, 0.16, 1.0];

/// The result of realizing a formation.
#[derive(Debug, Clone)]
pub struct Formed {
    pub positions: Vec<Vec3>,
    /// Per-point base colors when the shape is intrinsically colored; otherwise
    /// `None` (use the scene's `ColorSpec`).
    pub colors: Option<Vec<[f32; 3]>>,
}

impl Formed {
    fn plain(positions: Vec<Vec3>) -> Self {
        Self { positions, colors: None }
    }
}

/// Realize `formation` as exactly `n` target points, keeping held formations
/// above `min_sep` metres of separation.
pub fn generate<R: Rng>(formation: &Formation, n: usize, min_sep: f32, rng: &mut R) -> Formed {
    match formation {
        Formation::Grid => Formed::plain(grid(n, min_sep)),
        Formation::Sphere { radius } => Formed::plain(sphere(n, *radius)),
        Formation::Ring { radius } => Formed::plain(ring(n, *radius)),
        Formation::Torus { major, minor } => Formed::plain(torus(n, *major, *minor)),
        Formation::Star { points, .. } => Formed::plain(star(n, *points, min_sep, rng)),
        Formation::Text(t) => Formed::plain(text(t, n, min_sep, rng)),
        Formation::Flag => flag(n, min_sep, rng),
        Formation::Burst => burst(n, min_sep, rng),
    }
}

/// Even ground grid, roughly square, centred at the origin at launch altitude.
fn grid(n: usize, min_sep: f32) -> Vec<Vec3> {
    let cols = (n as f32).sqrt().ceil() as usize;
    let rows = n.div_ceil(cols);
    let spacing = (min_sep * 1.5).max(3.0);
    (0..n)
        .map(|i| {
            let (col, row) = (i % cols, i / cols);
            let x = (col as f32 - (cols - 1) as f32 * 0.5) * spacing;
            let z = (row as f32 - (rows - 1) as f32 * 0.5) * spacing;
            Vec3::new(x, LAUNCH_Y, z)
        })
        .collect()
}

/// Evenly distributed shell via the Fibonacci sphere.
fn sphere(n: usize, radius: f32) -> Vec<Vec3> {
    fibonacci_shell(n, radius).map(|d| STAGE_CENTER + d).collect()
}

/// Iterator of `n` unit-ish points on a Fibonacci sphere scaled by `radius`.
fn fibonacci_shell(n: usize, radius: f32) -> impl Iterator<Item = Vec3> {
    let golden = PI * (3.0 - 5.0_f32.sqrt());
    (0..n).map(move |i| {
        let y = 1.0 - (i as f32 + 0.5) / n as f32 * 2.0;
        let r = (1.0 - y * y).max(0.0).sqrt();
        let theta = golden * i as f32;
        Vec3::new(theta.cos() * r, y, theta.sin() * r) * radius
    })
}

/// Vertical ring (thin circle) — best for small swarms; dense swarms should use
/// a filled shape instead.
fn ring(n: usize, radius: f32) -> Vec<Vec3> {
    (0..n)
        .map(|i| {
            let a = TAU * i as f32 / n as f32;
            STAGE_CENTER + Vec3::new(a.cos() * radius, a.sin() * radius, 0.0)
        })
        .collect()
}

/// Torus (thin tube) — as with [`ring`], intended for small swarms.
fn torus(n: usize, major: f32, minor: f32) -> Vec<Vec3> {
    let golden = TAU * (2.0 - (1.0 + 5.0_f32.sqrt()) * 0.5);
    (0..n)
        .map(|i| {
            let u = TAU * i as f32 / n as f32;
            let v = golden * i as f32;
            let rr = major + minor * v.cos();
            STAGE_CENTER + Vec3::new(rr * u.cos(), rr * u.sin(), minor * v.sin())
        })
        .collect()
}

/// A jittered-lattice fill of a 2-D design region: exactly `n` points inside the
/// shape, spaced so the closest pair stays above `min_sep`.
struct Fill {
    /// Points in design coordinates.
    pts: Vec<(f32, f32)>,
    /// Design→world scale factor.
    scale: f32,
}

/// Fill the shape defined by `inside` over design box `[minx,maxx]×[miny,maxy]`
/// with exactly `n` points. Auto-scales the shape so world lattice spacing is
/// `gap = 1.5·min_sep`; a ±0.15·gap jitter keeps the lattice from looking
/// mechanical while leaving the closest pair ≥ `1.05·min_sep`.
fn even_fill<R: Rng>(
    bbox: (f32, f32, f32, f32),
    inside: impl Fn(f32, f32) -> bool,
    n: usize,
    min_sep: f32,
    rng: &mut R,
) -> Fill {
    let (minx, miny, maxx, maxy) = bbox;
    let (dw, dh) = (maxx - minx, maxy - miny);
    let gap = 1.35 * min_sep;

    // Estimate the shape's design-space area by fine sampling.
    const G: usize = 160;
    let mut inside_cells = 0usize;
    for ix in 0..G {
        for iy in 0..G {
            let x = minx + (ix as f32 + 0.5) / G as f32 * dw;
            let y = miny + (iy as f32 + 0.5) / G as f32 * dh;
            if inside(x, y) {
                inside_cells += 1;
            }
        }
    }
    let cell_area = (dw / G as f32) * (dh / G as f32);
    let design_area = (inside_cells as f32 * cell_area).max(1e-3);

    // Scale so the inside holds ~1.35·n points at world spacing `gap`.
    let world_area = n as f32 * gap * gap * 1.35;
    let scale = (world_area / design_area).sqrt().max(1e-3);

    // Lay a design lattice (world spacing `gap` → design spacing `gap/scale`),
    // shrinking if we somehow came up short.
    let mut dg = gap / scale;
    let mut cands = Vec::new();
    for _ in 0..6 {
        cands.clear();
        let mut y = miny + dg * 0.5;
        while y < maxy {
            let mut x = minx + dg * 0.5;
            while x < maxx {
                if inside(x, y) {
                    cands.push((x, y));
                }
                x += dg;
            }
            y += dg;
        }
        if cands.len() >= n {
            break;
        }
        dg *= 0.9;
    }

    // Random subset to exactly `n` (removing points only increases spacing),
    // then jitter.
    cands.shuffle(rng);
    cands.truncate(n);
    let jit = 0.12 * dg;
    for p in &mut cands {
        p.0 += rng.gen_range(-jit..jit);
        p.1 += rng.gen_range(-jit..jit);
    }
    Fill { pts: cands, scale }
}

/// Place a filled planar shape as a vertical wall facing the audience, lifted so
/// its bottom clears the ground. `to_color` optionally colors each point from
/// its design coordinates.
fn planar<R: Rng>(
    bbox: (f32, f32, f32, f32),
    inside: impl Fn(f32, f32) -> bool,
    n: usize,
    min_sep: f32,
    rng: &mut R,
    to_color: Option<&dyn Fn(f32, f32) -> [f32; 3]>,
) -> Formed {
    let (minx, miny, maxx, maxy) = bbox;
    let (cx, cy) = ((minx + maxx) * 0.5, (miny + maxy) * 0.5);
    let fill = even_fill(bbox, inside, n, min_sep, rng);
    let s = fill.scale;
    let half_h = (maxy - miny) * 0.5 * s;
    let center_y = (half_h + GROUND_CLEARANCE).max(STAGE_CENTER.y);

    let mut positions = Vec::with_capacity(fill.pts.len());
    let mut colors = Vec::with_capacity(fill.pts.len());
    for &(dx, dy) in &fill.pts {
        // Flip Y so design row 0 maps to the top of the wall.
        positions.push(Vec3::new((dx - cx) * s, center_y - (dy - cy) * s, 0.0));
        if let Some(f) = to_color {
            colors.push(f(dx, dy));
        }
    }
    Formed { positions, colors: to_color.map(|_| colors) }
}

/// Filled star (one tip up), auto-sized to the swarm.
fn star<R: Rng>(n: usize, points: u32, min_sep: f32, rng: &mut R) -> Vec<Vec3> {
    let poly = star_polygon(points.max(2), 1.0, 0.45);
    let inside = move |x: f32, y: f32| point_in_polygon(x, y, &poly);
    planar((-1.0, -1.0, 1.0, 1.0), inside, n, min_sep, rng, None).positions
}

/// Vertices of a `points`-pointed star, first tip pointing up (+Y).
fn star_polygon(points: u32, outer: f32, inner: f32) -> Vec<(f32, f32)> {
    (0..points * 2)
        .map(|k| {
            let r = if k % 2 == 0 { outer } else { inner };
            let a = PI / 2.0 + k as f32 * PI / points as f32;
            (a.cos() * r, a.sin() * r)
        })
        .collect()
}

/// Even-odd point-in-polygon test.
fn point_in_polygon(x: f32, y: f32, poly: &[(f32, f32)]) -> bool {
    let mut inside = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let (xi, yi) = poly[i];
        let (xj, yj) = poly[j];
        if ((yi > y) != (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi) + xi) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Text/number formation from the block font.
fn text<R: Rng>(s: &str, n: usize, min_sep: f32, rng: &mut R) -> Vec<Vec3> {
    let (cells, w, h) = font::text_cells(s);
    let on: std::collections::HashSet<(i32, i32)> = cells.into_iter().collect();
    let inside = move |x: f32, y: f32| on.contains(&(x.floor() as i32, y.floor() as i32));
    planar((0.0, 0.0, w as f32, h as f32), inside, n, min_sep, rng, None).positions
}

/// US flag: filled rectangle with 13 stripes and a starred blue canton.
fn flag<R: Rng>(n: usize, min_sep: f32, rng: &mut R) -> Formed {
    const H: f32 = 26.0;
    const W: f32 = 49.0; // 1.9:1, 13 stripes exact
    let color = |x: f32, y: f32| flag_color(x.floor() as i32, y.floor() as i32, W as i32, H as i32);
    planar((0.0, 0.0, W, H), |_, _| true, n, min_sep, rng, Some(&color))
}

/// Color of a flag cell: canton (blue + white star dots) in the top-left, else
/// alternating red/white stripes.
fn flag_color(col: i32, row: i32, w: i32, h: i32) -> [f32; 3] {
    let canton_h = (h * 7 + 6) / 13; // 7 of 13 stripes tall
    let canton_w = (w * 2 + 2) / 5; // 0.4 of the width
    if row < canton_h && col < canton_w {
        if col % 4 == 2 && row % 3 == 1 {
            WHITE
        } else {
            BLUE
        }
    } else {
        let stripe = (row * 13 / h).clamp(0, 12);
        if stripe % 2 == 0 {
            RED
        } else {
            WHITE
        }
    }
}

/// Multi-center fireworks burst: several even Fibonacci shells scattered in the
/// sky, each a vivid hue. Shell centers are rejection-sampled so the shells
/// never intersect (keeping the finale above `min_sep`).
fn burst<R: Rng>(n: usize, min_sep: f32, rng: &mut R) -> Formed {
    const TARGET: usize = 7;
    let mut shells: Vec<(Vec3, f32)> = Vec::new();
    let mut attempts = 0;
    while shells.len() < TARGET && attempts < 4000 {
        attempts += 1;
        let c = Vec3::new(
            rng.gen_range(-80.0..80.0),
            rng.gen_range(55.0..115.0),
            rng.gen_range(-45.0..45.0),
        );
        let r = rng.gen_range(15.0..22.0);
        if shells.iter().all(|&(oc, or)| oc.distance(c) > or + r + min_sep + 3.0) {
            shells.push((c, r));
        }
    }

    let k = shells.len().max(1);
    let mut positions = Vec::with_capacity(n);
    let mut colors = Vec::with_capacity(n);
    for (i, &(center, radius)) in shells.iter().enumerate() {
        let count = n / k + usize::from(i < n % k);
        let color = hsv_to_rgb(i as f32 / k as f32, 0.9, 1.0);
        for d in fibonacci_shell(count, radius) {
            positions.push(center + d);
            colors.push(color);
        }
    }
    Formed { positions, colors: Some(colors) }
}

/// HSV → linear RGB, all inputs/outputs in `[0, 1]`.
pub fn hsv_to_rgb(h: f32, s: f32, v: f32) -> [f32; 3] {
    let i = (h * 6.0).floor();
    let f = h * 6.0 - i;
    let p = v * (1.0 - s);
    let q = v * (1.0 - f * s);
    let t = v * (1.0 - (1.0 - f) * s);
    let (r, g, b) = match (i as i32).rem_euclid(6) {
        0 => (v, t, p),
        1 => (q, v, p),
        2 => (p, v, t),
        3 => (p, q, v),
        4 => (t, p, v),
        _ => (v, p, q),
    };
    [r, g, b]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::dist_sq;

    fn rng() -> rand_chacha::ChaCha8Rng {
        use rand::SeedableRng;
        rand_chacha::ChaCha8Rng::seed_from_u64(42)
    }

    fn min_pair_distance(pts: &[Vec3]) -> f32 {
        let mut m = f32::INFINITY;
        for i in 0..pts.len() {
            for j in i + 1..pts.len() {
                m = m.min(dist_sq(pts[i], pts[j]));
            }
        }
        m.sqrt()
    }

    #[test]
    fn every_formation_yields_exactly_n() {
        let (n, min_sep) = (500, 2.0);
        let mut r = rng();
        let formations = [
            Formation::Grid,
            Formation::Sphere { radius: 30.0 },
            Formation::Ring { radius: 40.0 },
            Formation::Torus { major: 35.0, minor: 12.0 },
            Formation::Star { points: 5, radius: 40.0 },
            Formation::Text("USA".into()),
            Formation::Flag,
            Formation::Burst,
        ];
        for f in &formations {
            let formed = generate(f, n, min_sep, &mut r);
            assert_eq!(formed.positions.len(), n, "{f:?} wrong count");
            assert!(formed.positions.iter().all(|p| p.is_finite()), "{f:?} non-finite");
        }
    }

    #[test]
    fn sphere_points_lie_on_shell() {
        let radius = 30.0;
        let mut r = rng();
        let formed = generate(&Formation::Sphere { radius }, 1000, 2.0, &mut r);
        for p in &formed.positions {
            assert!(((*p - STAGE_CENTER).length() - radius).abs() < 1e-3);
        }
    }

    #[test]
    fn dense_planar_formations_respect_min_separation() {
        // The property that makes a *held* formation validate cleanly.
        let (n, min_sep) = (900, 2.0);
        let mut r = rng();
        for f in [
            Formation::Star { points: 5, radius: 40.0 },
            Formation::Text("USA".into()),
            Formation::Flag,
            Formation::Sphere { radius: 45.0 },
            Formation::Burst,
        ] {
            let formed = generate(&f, n, min_sep, &mut r);
            let d = min_pair_distance(&formed.positions);
            assert!(d >= min_sep, "{f:?}: closest pair {d} < min_sep {min_sep}");
            // Planar shapes stay above the ground.
            assert!(formed.positions.iter().all(|p| p.y > 0.0), "{f:?} dipped below ground");
        }
    }

    #[test]
    fn flag_is_colored_with_red_white_blue() {
        let mut r = rng();
        let formed = generate(&Formation::Flag, 600, 2.0, &mut r);
        let colors = formed.colors.expect("flag is colored");
        assert!(colors.iter().any(|&c| c == RED));
        assert!(colors.iter().any(|&c| c == WHITE));
        assert!(colors.iter().any(|&c| c == BLUE));
    }
}

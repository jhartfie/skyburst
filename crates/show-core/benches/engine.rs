//! Criterion benchmarks for the hot paths that carry the scalability story:
//! assignment (optimal vs. scalable), the spatial-hash separation scan, and a
//! full-timeline safety validation.

use criterion::{criterion_group, criterion_main, BenchmarkId, Criterion, Throughput};
use rand::{Rng, SeedableRng};
use show_core::assign::{assign, Method};
use show_core::compile::{compile, CompiledShow};
use show_core::geometry::Vec3;
use show_core::safety::{separation_scan, validate, ValidateOptions};
use show_core::show::{Bounds, ColorSpec, Formation, Limits, Scene, Show, Vec3Cfg};

fn cloud(n: usize, seed: u64, spread: f32) -> Vec<Vec3> {
    let mut r = rand_chacha::ChaCha8Rng::seed_from_u64(seed);
    (0..n)
        .map(|_| {
            Vec3::new(
                r.gen_range(-spread..spread),
                r.gen_range(0.0..spread),
                r.gen_range(-spread..spread),
            )
        })
        .collect()
}

fn bench_assignment(c: &mut Criterion) {
    let mut g = c.benchmark_group("assignment");
    // Optimal (Hungarian, O(n³)) — feasible for the low hundreds.
    for &n in &[100usize, 200, 400] {
        let (a, b) = (cloud(n, 1, 60.0), cloud(n, 2, 60.0));
        g.bench_with_input(BenchmarkId::new("hungarian", n), &n, |bn, _| {
            bn.iter(|| assign(&a, &b, Method::Optimal))
        });
    }
    // Greedy (spatial) — scales to large swarms.
    for &n in &[1000usize, 3000, 10000] {
        let (a, b) = (cloud(n, 3, 120.0), cloud(n, 4, 120.0));
        g.bench_with_input(BenchmarkId::new("greedy", n), &n, |bn, _| {
            bn.iter(|| assign(&a, &b, Method::Greedy))
        });
    }
    g.finish();
}

fn bench_separation_scan(c: &mut Criterion) {
    let mut g = c.benchmark_group("separation_scan");
    for &n in &[1000usize, 5000, 20000] {
        let pts = cloud(n, 7, (n as f32).cbrt() * 12.0); // keep density roughly constant
        g.throughput(Throughput::Elements(n as u64));
        g.bench_with_input(BenchmarkId::from_parameter(n), &n, |bn, _| {
            bn.iter(|| separation_scan(&pts, 2.0, 0))
        });
    }
    g.finish();
}

fn demo_show(n: usize) -> Show {
    Show {
        name: "bench".into(),
        drone_count: n,
        geofence: Bounds { min: Vec3Cfg(-150.0, 0.0, -150.0), max: Vec3Cfg(150.0, 180.0, 150.0) },
        limits: Limits { max_speed: 10.0, max_accel: 5.0, max_jerk: 25.0, min_separation: 2.0 },
        scenes: vec![
            Scene { name: "Grid".into(), transition: 5.0, hold: 2.0, formation: Formation::Grid, color: ColorSpec::White, effect: Default::default() },
            Scene { name: "Sphere".into(), transition: 6.0, hold: 2.0, formation: Formation::Sphere { radius: 46.0 }, color: ColorSpec::Blue, effect: Default::default() },
            Scene { name: "Star".into(), transition: 6.0, hold: 2.0, formation: Formation::Star { points: 5, radius: 1.0 }, color: ColorSpec::White, effect: Default::default() },
            Scene { name: "Flag".into(), transition: 6.0, hold: 3.0, formation: Formation::Flag, color: ColorSpec::Multi, effect: Default::default() },
        ],
    }
}

fn bench_validate(c: &mut Criterion) {
    let mut g = c.benchmark_group("validate");
    g.sample_size(20);
    for &n in &[300usize, 1000] {
        let compiled: CompiledShow = compile(&demo_show(n));
        g.bench_with_input(BenchmarkId::from_parameter(n), &n, |bn, _| {
            bn.iter(|| validate(&compiled, ValidateOptions::default()))
        });
    }
    g.finish();
}

criterion_group!(benches, bench_assignment, bench_separation_scan, bench_validate);
criterion_main!(benches);

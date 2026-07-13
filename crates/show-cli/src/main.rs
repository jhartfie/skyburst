//! Skyburst CLI: `build`, `validate`, and `simulate` a drone light show.

use anyhow::{Context, Result};
use clap::{Parser, Subcommand};
use show_core::compile::{compile, CompiledShow};
use show_core::safety::{validate, ValidateOptions, ValidationReport};
use show_core::{export, sim, Show};
use std::path::{Path, PathBuf};
use std::time::Instant;

#[derive(Parser)]
#[command(name = "skyburst", version, about = "Drone light-show compiler, validator, and simulator")]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Compile a show, validate it, and export JSON for the web viewer.
    Build {
        /// Path to a `.ron` show definition.
        show: PathBuf,
        /// Output JSON path (viewer reads this).
        #[arg(short, long, default_value = "viewer/public/show.json")]
        out: PathBuf,
        /// Timeline sampling rate for validation, Hz.
        #[arg(long, default_value_t = 40.0)]
        hz: f32,
    },
    /// Compile and validate a show; exits non-zero if any constraint is violated.
    Validate {
        show: PathBuf,
        #[arg(long, default_value_t = 40.0)]
        hz: f32,
    },
    /// Compile a show and dump per-frame positions/colors to JSON (debug).
    Simulate {
        show: PathBuf,
        #[arg(short, long, default_value = "frames.json")]
        out: PathBuf,
        #[arg(long, default_value_t = 30.0)]
        fps: f32,
    },
}

fn main() -> Result<()> {
    match Cli::parse().command {
        Command::Build { show, out, hz } => build(&show, &out, hz),
        Command::Validate { show, hz } => validate_cmd(&show, hz),
        Command::Simulate { show, out, fps } => simulate_cmd(&show, &out, fps),
    }
}

fn load_and_compile(path: &Path) -> Result<CompiledShow> {
    let show = Show::from_ron_file(path)?;
    let t = Instant::now();
    let compiled = compile(&show);
    eprintln!(
        "compiled '{}' — {} drones, {} scenes, {:.1}s in {:.0} ms",
        compiled.name,
        compiled.drone_count,
        compiled.scenes.len(),
        compiled.duration,
        t.elapsed().as_secs_f64() * 1000.0
    );
    Ok(compiled)
}

fn build(show_path: &Path, out: &Path, hz: f32) -> Result<()> {
    let compiled = load_and_compile(show_path)?;
    let t = Instant::now();
    let report = validate(&compiled, ValidateOptions { sample_hz: hz, ..Default::default() });
    eprintln!("validated in {:.0} ms", t.elapsed().as_secs_f64() * 1000.0);
    print_report(&report);

    let json = export::to_json(&compiled, &report);
    if let Some(parent) = out.parent() {
        std::fs::create_dir_all(parent).ok();
    }
    std::fs::write(out, &json).with_context(|| format!("writing {}", out.display()))?;
    println!("wrote {} ({:.1} KB)", out.display(), json.len() as f64 / 1024.0);
    if !report.is_clean() {
        eprintln!("warning: exported show has {} constraint violation(s)", report.counts.total());
    }
    Ok(())
}

fn validate_cmd(show_path: &Path, hz: f32) -> Result<()> {
    let compiled = load_and_compile(show_path)?;
    let report = validate(&compiled, ValidateOptions { sample_hz: hz, ..Default::default() });
    print_report(&report);
    if report.is_clean() {
        println!("\n\x1b[32mPASS\x1b[0m — no constraint violations.");
        Ok(())
    } else {
        println!("\n\x1b[31mFAIL\x1b[0m — {} violation(s).", report.counts.total());
        std::process::exit(1);
    }
}

fn simulate_cmd(show_path: &Path, out: &Path, fps: f32) -> Result<()> {
    let compiled = load_and_compile(show_path)?;
    let frames = sim::simulate(&compiled, fps);
    // Compact debug dump: [{ t, p: [[x,y,z]...], c: [[r,g,b]...] }, ...]
    let json: Vec<serde_json::Value> = frames
        .iter()
        .map(|f| {
            serde_json::json!({
                "t": f.t,
                "p": f.positions.iter().map(|p| [p.x, p.y, p.z]).collect::<Vec<_>>(),
                "c": f.colors,
            })
        })
        .collect();
    std::fs::write(out, serde_json::to_string(&json)?).with_context(|| format!("writing {}", out.display()))?;
    println!("wrote {} frames to {}", frames.len(), out.display());
    Ok(())
}

fn print_report(r: &ValidationReport) {
    println!("── safety report ──────────────────────────────");
    println!("  drones            {}", r.drone_count);
    println!("  duration          {:.1} s", r.duration);
    println!("  samples @ {:>4.0} Hz {}", r.sample_hz, r.samples);
    println!(
        "  min separation    {:.2} m  (limit ≥ {:.2} m)  {}",
        r.worst_min_separation,
        r.min_separation_limit,
        mark(r.counts.separation == 0)
    );
    println!(
        "  peak speed        {:.2} m/s (limit ≤ {:.2})   {}",
        r.peak_speed,
        r.max_speed_limit,
        mark(r.counts.speed == 0)
    );
    println!(
        "  peak accel        {:.2} m/s²(limit ≤ {:.2})   {}",
        r.peak_accel,
        r.max_accel_limit,
        mark(r.counts.acceleration == 0)
    );
    println!("  geofence breaches {}  {}", r.counts.geofence, mark(r.counts.geofence == 0));
    if !r.is_clean() {
        println!("  ── worst violations ──");
        for v in r.violations.iter().take(6) {
            println!(
                "    {:?} @ {:.2}s  drone {}{}  value {:.2} (limit {:.2})",
                v.kind,
                v.time,
                v.drone,
                v.other.map(|o| format!("↔{o}")).unwrap_or_default(),
                v.value,
                v.limit,
            );
        }
    }
}

fn mark(ok: bool) -> &'static str {
    if ok {
        "\x1b[32mOK\x1b[0m"
    } else {
        "\x1b[31mVIOLATION\x1b[0m"
    }
}

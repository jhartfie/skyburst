// Types for the JSON exported by `skyburst build`, plus the position/color
// evaluation. The easing here MUST match crates/show-core/src/trajectory.rs so
// the browser reproduces the exact trajectories the engine validated.

export type Vec3 = [number, number, number];

export interface Segment {
  start: Vec3;
  end: Vec3;
  t0: number;
  dur: number;
  bump: number;
}

export interface ColorStop {
  t: number;
  rgb: Vec3;
}

export interface Track {
  segments: Segment[];
  colors: ColorStop[];
}

export interface SceneMark {
  name: string;
  start: number;
  effect: "none" | "fadeIn" | "twinkle" | "pulse";
}

export interface Safety {
  clean: boolean;
  worstMinSeparation: number;
  minSeparationLimit: number;
  peakSpeed: number;
  maxSpeedLimit: number;
  peakAccel: number;
  maxAccelLimit: number;
  counts: { separation: number; geofence: number; speed: number; acceleration: number };
  separationTrace: [number, number][];
  speedTrace: [number, number][];
}

export interface Show {
  name: string;
  droneCount: number;
  duration: number;
  fps: number;
  limits: { maxSpeed: number; maxAccel: number; maxJerk: number; minSeparation: number };
  geofence: { min: Vec3; max: Vec3 };
  scenes: SceneMark[];
  safety: Safety;
  tracks: Track[];
}

const clamp01 = (x: number) => (x < 0 ? 0 : x > 1 ? 1 : x);

/** Minimum-jerk time-scaling s(x) = 6x⁵ − 15x⁴ + 10x³. */
export function smoothstep5(x: number): number {
  x = clamp01(x);
  return x * x * x * (x * (x * 6 - 15) + 10);
}

// Plateau de-confliction profile (applied on the Z axis) — matches BUMP_RAMP.
const BUMP_RAMP = 0.15;
function bumpShape(x: number): number {
  const r = BUMP_RAMP;
  if (x <= 0 || x >= 1) return 0;
  if (x < r) return smoothstep5(x / r);
  if (x <= 1 - r) return 1;
  return smoothstep5((1 - x) / r);
}

/** The segment active at time `t` (clamped to the track's span). */
function segmentAt(track: Track, t: number): Segment {
  for (const s of track.segments) {
    if (t < s.t0 + s.dur) return s;
  }
  return track.segments[track.segments.length - 1];
}

/** Evaluate a drone's position at time `t` into `out` (indices o, o+1, o+2). */
export function evalPosition(track: Track, t: number, out: Float32Array, o: number): void {
  const seg = segmentAt(track, t);
  if (seg.dur <= 0) {
    out[o] = seg.end[0];
    out[o + 1] = seg.end[1];
    out[o + 2] = seg.end[2];
    return;
  }
  const x = clamp01((t - seg.t0) / seg.dur);
  const s = smoothstep5(x);
  out[o] = seg.start[0] + (seg.end[0] - seg.start[0]) * s;
  out[o + 1] = seg.start[1] + (seg.end[1] - seg.start[1]) * s;
  out[o + 2] = seg.start[2] + (seg.end[2] - seg.start[2]) * s + seg.bump * bumpShape(x);
}

/** Color active at time `t`. */
export function colorAt(track: Track, t: number): Vec3 {
  let c = track.colors.length ? track.colors[0].rgb : [1, 1, 1];
  for (const stop of track.colors) {
    if (stop.t <= t) c = stop.rgb;
    else break;
  }
  return c as Vec3;
}

export function sceneNameAt(show: Show, t: number): string {
  let name = show.scenes.length ? show.scenes[0].name : "";
  for (const s of show.scenes) {
    if (s.start <= t) name = s.name;
    else break;
  }
  return name;
}

/** Effect active at time `t` (drives brightness animation in the viewer). */
export function effectAt(show: Show, t: number): SceneMark["effect"] {
  let effect: SceneMark["effect"] = "none";
  for (const s of show.scenes) {
    if (s.start <= t) effect = s.effect;
    else break;
  }
  return effect;
}

/** Linearly-interpolated value from a `[time, value]` trace. */
export function sampleTrace(trace: [number, number][], t: number): number {
  if (trace.length === 0) return NaN;
  if (t <= trace[0][0]) return trace[0][1];
  for (let i = 1; i < trace.length; i++) {
    if (t <= trace[i][0]) {
      const [t0, v0] = trace[i - 1];
      const [t1, v1] = trace[i];
      const f = t1 > t0 ? (t - t0) / (t1 - t0) : 0;
      return v0 + (v1 - v0) * f;
    }
  }
  return trace[trace.length - 1][1];
}

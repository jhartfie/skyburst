// Skyburst web viewer: loads the compiled show.json and plays it back in a 3-D
// night sky. Drone positions are re-evaluated from the exported trajectory
// segments every frame (see show.ts) — the same easing the Rust engine used.

import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { EffectComposer } from "three/examples/jsm/postprocessing/EffectComposer.js";
import { RenderPass } from "three/examples/jsm/postprocessing/RenderPass.js";
import { UnrealBloomPass } from "three/examples/jsm/postprocessing/UnrealBloomPass.js";
import {
  colorAt,
  effectAt,
  evalPosition,
  sampleTrace,
  sceneNameAt,
  type Show,
} from "./show";

const $ = (id: string) => document.getElementById(id)!;

async function main() {
  const show: Show = await fetch("./show.json").then((r) => {
    if (!r.ok) throw new Error("show.json not found — run `skyburst build` first");
    return r.json();
  });

  // ---- renderer / scene / camera ----
  const app = $("app");
  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.setSize(innerWidth, innerHeight);
  app.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x05070f);
  scene.fog = new THREE.FogExp2(0x05070f, 0.0016);

  const camera = new THREE.PerspectiveCamera(55, innerWidth / innerHeight, 0.5, 4000);
  camera.position.set(6, 92, 250);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.06;
  controls.target.set(0, 72, 0);
  controls.minDistance = 60;
  controls.maxDistance = 900;
  controls.maxPolarAngle = Math.PI * 0.52; // don't drop under the ground

  buildEnvironment(scene, show);

  // ---- drones as glowing points ----
  const n = show.droneCount;
  const positions = new Float32Array(n * 3);
  const colors = new Float32Array(n * 3);
  const geom = new THREE.BufferGeometry();
  geom.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geom.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  const drones = new THREE.Points(
    geom,
    new THREE.PointsMaterial({
      size: 3.4,
      map: glowSprite(),
      vertexColors: true,
      transparent: true,
      depthWrite: false,
      blending: THREE.AdditiveBlending,
      sizeAttenuation: true,
    })
  );
  drones.frustumCulled = false;
  scene.add(drones);

  // ---- bloom ----
  const composer = new EffectComposer(renderer);
  composer.addPass(new RenderPass(scene, camera));
  const bloom = new UnrealBloomPass(new THREE.Vector2(innerWidth, innerHeight), 1.15, 0.55, 0.0);
  composer.addPass(bloom);

  // ---- transport state ----
  let time = 0;
  let playing = true;
  let speed = 1;
  const seek = $("seek") as HTMLInputElement;
  const playBtn = $("play") as HTMLButtonElement;

  playBtn.onclick = () => {
    playing = !playing;
    playBtn.textContent = playing ? "❚❚" : "►";
  };
  seek.oninput = () => {
    time = (Number(seek.value) / 1000) * show.duration;
    playing = false;
    playBtn.textContent = "►";
  };
  ($("speed") as HTMLSelectElement).onchange = (e) => {
    speed = Number((e.target as HTMLSelectElement).value);
  };

  // static HUD fields
  $("drone-count").textContent = String(show.droneCount);
  const verdict = $("verdict");
  verdict.textContent = show.safety.clean ? "✓ Safety validated" : "✗ Violations";
  verdict.className = show.safety.clean ? "ok" : "bad";
  $("loading").remove();

  addEventListener("resize", () => {
    camera.aspect = innerWidth / innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(innerWidth, innerHeight);
    composer.setSize(innerWidth, innerHeight);
  });

  // ---- animation loop ----
  const clock = new THREE.Clock();
  function frame() {
    requestAnimationFrame(frame);
    const dt = Math.min(clock.getDelta(), 0.1);
    if (playing) {
      time += dt * speed;
      if (time >= show.duration) time = 0; // loop
    }

    updateDrones(show, time, positions, colors);
    geom.attributes.position.needsUpdate = true;
    geom.attributes.color.needsUpdate = true;

    controls.update();
    composer.render();
    updateHud(show, time);
    seek.value = String((time / show.duration) * 1000);
  }
  frame();
}

/** Fill position/color buffers for the whole swarm at time `t`. */
function updateDrones(show: Show, t: number, positions: Float32Array, colors: Float32Array) {
  const effect = effectAt(show, t);
  const intro = Math.min(t / 1.5, 1); // gentle fade-in at the very start
  const pulse = 0.72 + 0.28 * Math.sin(t * 3.0);
  for (let i = 0; i < show.droneCount; i++) {
    const track = show.tracks[i];
    evalPosition(track, t, positions, i * 3);
    const c = colorAt(track, t);
    let b = intro;
    if (effect === "twinkle") b *= 0.55 + 0.45 * (0.5 + 0.5 * Math.sin(t * 9 + i * 12.9898));
    else if (effect === "pulse") b *= pulse;
    else if (effect === "fadeIn") b *= intro;
    colors[i * 3] = c[0] * b;
    colors[i * 3 + 1] = c[1] * b;
    colors[i * 3 + 2] = c[2] * b;
  }
}

function updateHud(show: Show, t: number) {
  $("scene-name").textContent = sceneNameAt(show, t);
  const sep = sampleTrace(show.safety.separationTrace, t);
  const spd = sampleTrace(show.safety.speedTrace, t);
  setStat("sep", `${fmt(sep)} m`, sep >= show.limits.minSeparation);
  setStat("speed-val", `${fmt(spd)} m/s`, spd <= show.limits.maxSpeed + 0.05);
  setStat("accel-val", `${fmt(show.safety.peakAccel)} m/s²`, show.safety.peakAccel <= show.limits.maxAccel + 0.05);
  $("clock").textContent = `${clock(t)} / ${clock(show.duration)}`;
}

function setStat(id: string, text: string, ok: boolean) {
  const el = $(id);
  el.textContent = text;
  el.className = "v " + (ok ? "ok" : "bad");
}

const fmt = (x: number) => (Number.isFinite(x) ? x.toFixed(2) : "—");
function clock(s: number) {
  const m = Math.floor(s / 60);
  const sec = Math.floor(s % 60);
  return `${m}:${sec.toString().padStart(2, "0")}`;
}

/** Night sky: starfield, ground plane + grid, and the geofence outline. */
function buildEnvironment(scene: THREE.Scene, show: Show) {
  // Starfield
  const starN = 1400;
  const starPos = new Float32Array(starN * 3);
  for (let i = 0; i < starN; i++) {
    const r = 1400 + Math.random() * 900;
    const th = Math.random() * Math.PI * 2;
    const ph = Math.acos(2 * Math.random() - 1);
    starPos[i * 3] = r * Math.sin(ph) * Math.cos(th);
    starPos[i * 3 + 1] = Math.abs(r * Math.cos(ph)) * 0.7 + 20;
    starPos[i * 3 + 2] = r * Math.sin(ph) * Math.sin(th);
  }
  const starGeom = new THREE.BufferGeometry();
  starGeom.setAttribute("position", new THREE.BufferAttribute(starPos, 3));
  scene.add(
    new THREE.Points(
      starGeom,
      new THREE.PointsMaterial({ size: 1.6, color: 0x8ea0c8, transparent: true, opacity: 0.75, sizeAttenuation: false })
    )
  );

  // Ground
  const ground = new THREE.Mesh(
    new THREE.CircleGeometry(1600, 64).rotateX(-Math.PI / 2),
    new THREE.MeshBasicMaterial({ color: 0x0a0e1a })
  );
  scene.add(ground);
  const grid = new THREE.GridHelper(1200, 60, 0x1b2540, 0x121a30);
  (grid.material as THREE.Material).transparent = true;
  (grid.material as THREE.Material).opacity = 0.5;
  scene.add(grid);

  // Geofence wireframe (the validated airspace)
  const gmin = show.geofence.min;
  const gmax = show.geofence.max;
  const box = new THREE.Box3(
    new THREE.Vector3(gmin[0], gmin[1], gmin[2]),
    new THREE.Vector3(gmax[0], gmax[1], gmax[2])
  );
  const helper = new THREE.Box3Helper(box, new THREE.Color(0x223a63));
  ((helper as THREE.LineSegments).material as THREE.Material).transparent = true;
  ((helper as THREE.LineSegments).material as THREE.Material).opacity = 0.28;
  scene.add(helper);
}

/** A soft radial-gradient sprite so each drone reads as a glowing orb. */
function glowSprite(): THREE.Texture {
  const s = 64;
  const c = document.createElement("canvas");
  c.width = c.height = s;
  const g = c.getContext("2d")!;
  const grad = g.createRadialGradient(s / 2, s / 2, 0, s / 2, s / 2, s / 2);
  grad.addColorStop(0.0, "rgba(255,255,255,1)");
  grad.addColorStop(0.25, "rgba(255,255,255,0.85)");
  grad.addColorStop(0.5, "rgba(255,255,255,0.35)");
  grad.addColorStop(1.0, "rgba(255,255,255,0)");
  g.fillStyle = grad;
  g.fillRect(0, 0, s, s);
  const tex = new THREE.CanvasTexture(c);
  tex.needsUpdate = true;
  return tex;
}

main().catch((e) => {
  const el = document.getElementById("loading");
  if (el) el.textContent = String(e);
  console.error(e);
});

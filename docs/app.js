/**
 * AnimAi — Standalone Static AI-Assisted 3D R15 Animation Studio
 * -----------------------------------------------------------------
 * - Real Cascadeur R15 Physics Solver (`./engine/physics-solver.js`):
 *   Center of Mass, ZMP balance hull, ballistic gravity arcs, airborne
 *   angular momentum conservation (L = I*w), 240Hz spring-damper secondary
 *   dynamics, 2-bone Foot Pin IK, and vestibular head stabilization.
 * - Real Three.js WebGL PBR R15 Rig Preview (`./engine/r15-rig.js`).
 * - Real ASCII FBX 7.4 Skeletal Exporter (`./engine/fbx-exporter.js`).
 * - Direct Browser BYOK Gemini API + Web Speech API Dictation.
 * - Works 100% client-side with zero backend server (GitHub Pages ready).
 */

import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import {
  applyCameraPreset,
  createPhysicsOverlay,
  createR15Rig,
  createStudioEnvironment,
} from "./engine/r15-rig.js";
import {
  R15_PART_NAMES,
  sampleAnimationAtTime,
  wrapTimestamp,
} from "./engine/easing.js";
import {
  DEFAULT_PHYSICS_OPTIONS,
  solvePhysicsAnimation,
} from "./engine/physics-solver.js";
import {
  buildBlockingPresets,
  buildSeedAnimations,
} from "./engine/seed-animations.js";
import { generateFbxAscii } from "./engine/fbx-exporter.js";

/* ==========================================================================
   1. Storage Keys, Mood Profiles & Constants
   ========================================================================== */

const KEY_STORAGE = "animai_gemini_api_key";
const MODEL_STORAGE = "animai_gemini_model";
const THEME_STORAGE = "animai_theme";
const SESSIONS_STORAGE = "animai_saved_sessions_v1";
const DEFAULT_MODEL = "gemini-helium";
const ALLOWED_FREE_MODELS = new Set([
  "gemini-helium",
  "gemini-4-hydrogen",
  "gemini-3.5-flash-lite",
]);

// Moods shape BOTH the Gemini pose direction AND the real Cascauder physics solver tuning
const MOOD_PROFILES = {
  general: {
    label: "General",
    promptHint: "natural, balanced human movement with clean timing and readable silhouette",
    physics: {
      gravity: 38,
      balanceStrength: 0.65,
      secondaryStiffness: 190,
      secondaryDamping: 16,
      anticipationAmount: 0.25,
      headStabilization: 0.6,
    },
  },
  fighting: {
    label: "Fighting",
    promptHint: "explosive combat choreography with sharp anticipation, strong hip/torso twist, grounded stance, and snappy follow-through",
    physics: {
      gravity: 46,
      balanceStrength: 0.72,
      secondaryStiffness: 260,
      secondaryDamping: 18,
      anticipationAmount: 0.35,
      headStabilization: 0.72,
    },
  },
  soft: {
    label: "Soft",
    promptHint: "gentle, calm, fluid motion with cushioned settling and graceful overlapping follow-through",
    physics: {
      gravity: 28,
      balanceStrength: 0.75,
      secondaryStiffness: 115,
      secondaryDamping: 14,
      anticipationAmount: 0.14,
      headStabilization: 0.8,
    },
  },
  energetic: {
    label: "Energetic",
    promptHint: "dynamic high-energy athletic motion with big arcs, springy bounce, and expressive airborne hang time",
    physics: {
      gravity: 34,
      balanceStrength: 0.58,
      secondaryStiffness: 210,
      secondaryDamping: 12,
      anticipationAmount: 0.32,
      headStabilization: 0.48,
    },
  },
  stealth: {
    label: "Stealth",
    promptHint: "low crouched controlled movement, minimal vertical bounce, deliberate weight transfers, and alert steady head",
    physics: {
      gravity: 42,
      balanceStrength: 0.85,
      secondaryStiffness: 240,
      secondaryDamping: 26,
      anticipationAmount: 0.18,
      headStabilization: 0.88,
    },
  },
  cinematic: {
    label: "Cinematic",
    promptHint: "dramatic heroic silhouette, deliberate anticipation holds, sweeping limb arcs, and weighted follow-through",
    physics: {
      gravity: 32,
      balanceStrength: 0.68,
      secondaryStiffness: 155,
      secondaryDamping: 13,
      anticipationAmount: 0.38,
      headStabilization: 0.65,
    },
  },
};

const BLOCKING_PRESETS = buildBlockingPresets();
const SEED_ANIMS = buildSeedAnimations();

const STARTER_ITEMS = [
  { id: "blocking_leap_slash", type: "blocking", label: "Leap Slash", meta: "Fighting · Physics" },
  { id: "blocking_vault_jump", type: "blocking", label: "Vault Jump", meta: "Energetic · Physics" },
  { id: "blocking_walk_stride", type: "blocking", label: "Walk Stride", meta: "General · Loop" },
  { id: "sword_slash", type: "seed", label: "Sword Slash Combo", meta: "Fighting · 1.2s" },
  { id: "walk_cycle", type: "seed", label: "Natural Walk Cycle", meta: "General · 0.8s" },
];

/* ==========================================================================
   2. Application State
   ========================================================================== */

const state = {
  screen: "welcome", // welcome | apikey | studio
  studioView: "compose", // compose | preview
  theme: loadTheme(),
  mood: "general",
  refineMood: "general",

  // Active animation data (full real 16-bone R15 SyncedAnimation)
  activeSessionId: null,
  solvedAnimation: null,
  rawAnimation: null,
  physicsReport: null,
  blockingPoses: null,
  viewMode: "physics", // physics | raw
  savedForCurrent: false,

  // Saved sessions in localStorage
  savedSessions: loadSessions(),

  // Playback
  playing: true,
  loop: true,
  speed: 1.0,
  currentTime: 0,
  cameraPreset: "three_quarter",
  showGuides: true,
  lastFrameMs: performance.now(),

  // Speech recognition
  recognition: null,
  listeningTarget: null, // "compose" | "refine" | null
  busy: false,
};

/* ==========================================================================
   3. DOM References
   ========================================================================== */

const $ = (id) => document.getElementById(id);

const dom = {
  html: document.documentElement,
  brandLink: $("brand-link"),
  btnSidebarToggle: $("btn-sidebar-toggle"),
  sidebar: $("sidebar"),
  sidebarBackdrop: $("sidebar-backdrop"),
  btnThemeToggle: $("btn-theme-toggle"),
  iconMoon: $("icon-moon"),
  iconSun: $("icon-sun"),
  themeLabel: $("theme-label"),

  // Screens
  screenWelcome: $("screen-welcome"),
  screenApiKey: $("screen-apikey"),
  screenStudio: $("screen-studio"),

  // Welcome
  btnGetStarted: $("btn-get-started"),

  // API Key Setup
  apikeyForm: $("apikey-form"),
  setupKeyInput: $("setup-key-input"),
  btnToggleKeyVis: $("btn-toggle-key-vis"),
  setupModelSelect: $("setup-model-select"),
  apikeyError: $("apikey-error"),
  btnSaveApiKey: $("btn-save-apikey"),
  btnClearApiKey: $("btn-clear-apikey"),

  // Sidebar
  btnNewSession: $("btn-new-session"),
  savedList: $("saved-list"),
  savedCount: $("saved-count"),
  savedEmpty: $("saved-empty"),
  starterList: $("starter-list"),
  btnSidebarGuides: $("btn-sidebar-guides"),
  guidesState: $("guides-state"),
  btnManageKey: $("btn-manage-key"),
  sidebarKeyState: $("sidebar-key-state"),

  // Views inside Studio
  viewCompose: $("view-compose"),
  viewPreview: $("view-preview"),

  // Compose
  promptTextarea: $("prompt-textarea"),
  speechStatus: $("speech-status"),
  speechStatusText: $("speech-status-text"),
  moodBtns: Array.from(document.querySelectorAll("[data-mood]")),
  composeDuration: $("compose-duration"),
  durationParsed: $("duration-parsed"),
  btnSpeak: $("btn-speak"),
  speakLabel: $("speak-label"),
  btnGenerate: $("btn-generate"),
  generateLabel: $("generate-label"),
  composeStatus: $("compose-status"),
  exampleChips: Array.from(document.querySelectorAll("[data-example]")),

  // Preview Header & Three.js
  animTitleInput: $("anim-title-input"),
  metaMood: $("meta-mood"),
  metaDuration: $("meta-duration"),
  metaFrames: $("meta-frames"),
  metaSource: $("meta-source"),
  camBtns: Array.from(document.querySelectorAll("[data-cam]")),
  btnBackCompose: $("btn-back-compose"),
  threeViewport: $("three-viewport"),
  threeCanvas: $("three-canvas"),
  solvingOverlay: $("solving-overlay"),
  solvingLabel: $("solving-label"),

  // Transport
  btnPlayPause: $("btn-play-pause"),
  iconPause: $("icon-pause"),
  iconPlay: $("icon-play"),
  playLabel: $("play-label"),
  btnLoop: $("btn-loop"),
  timeNow: $("time-now"),
  timeMax: $("time-max"),
  btnModeToggle: $("btn-mode-toggle"),
  viewModeLabel: $("view-mode-label"),
  speedSelect: $("speed-select"),
  scrubber: $("scrubber"),
  scrubberMarkers: $("scrubber-markers"),

  // Physics stats
  statZmp: $("stat-zmp"),
  statSpeed: $("stat-speed"),
  statSlide: $("stat-slide"),
  statAir: $("stat-air"),
  statGravity: $("stat-gravity"),

  // Approval, Refine, Export
  approvalCard: $("approval-card"),
  btnRequestChanges: $("btn-request-changes"),
  btnApproveSave: $("btn-approve-save"),
  refineCard: $("refine-card"),
  btnCloseRefine: $("btn-close-refine"),
  refineTextarea: $("refine-textarea"),
  refineMoodBtns: Array.from(document.querySelectorAll("[data-refine-mood]")),
  btnRefineSpeak: $("btn-refine-speak"),
  btnApplyRefine: $("btn-apply-refine"),
  exportCard: $("export-card"),
  btnExportFbx: $("btn-export-fbx"),
  btnExportJson: $("btn-export-json"),
  previewNotice: $("preview-notice"),

  toast: $("toast"),
};

/* ==========================================================================
   4. Storage Helpers & Theme Management
   ========================================================================== */

function getApiKey() {
  try {
    return (localStorage.getItem(KEY_STORAGE) || "").trim();
  } catch {
    return "";
  }
}

function getModel() {
  try {
    const saved = (localStorage.getItem(MODEL_STORAGE) || DEFAULT_MODEL).trim();
    return ALLOWED_FREE_MODELS.has(saved) ? saved : DEFAULT_MODEL;
  } catch {
    return DEFAULT_MODEL;
  }
}

function saveKey(key, model) {
  const safeModel = ALLOWED_FREE_MODELS.has(model) ? model : DEFAULT_MODEL;
  try {
    if (key) localStorage.setItem(KEY_STORAGE, key.trim());
    else localStorage.removeItem(KEY_STORAGE);
    localStorage.setItem(MODEL_STORAGE, safeModel);
  } catch {
    // Ignore storage errors in restricted environments
  }
  updateKeyBadges();
}

function loadTheme() {
  try {
    const saved = localStorage.getItem(THEME_STORAGE);
    if (saved === "dark" || saved === "light") return saved;
  } catch {
    // Fallback
  }
  return "light";
}

function applyTheme(theme) {
  state.theme = theme === "dark" ? "dark" : "light";
  dom.html.setAttribute("data-theme", state.theme);
  try {
    localStorage.setItem(THEME_STORAGE, state.theme);
  } catch {
    // Ignore
  }
  const isDark = state.theme === "dark";
  dom.iconMoon.classList.toggle("hidden", isDark);
  dom.iconSun.classList.toggle("hidden", !isDark);
  dom.themeLabel.textContent = isDark ? "Light" : "Dark";
  if (envHandle) envHandle.setTheme(isDark);
}

function loadSessions() {
  try {
    const raw = localStorage.getItem(SESSIONS_STORAGE);
    if (!raw) return [];
    const arr = JSON.parse(raw);
    return Array.isArray(arr) ? arr : [];
  } catch {
    return [];
  }
}

function persistSessions() {
  try {
    localStorage.setItem(SESSIONS_STORAGE, JSON.stringify(state.savedSessions));
  } catch {
    showNotice(dom.previewNotice, "Browser storage is full — please download your .fbx file now.", "warn");
  }
}

function updateKeyBadges() {
  const hasKey = Boolean(getApiKey());
  dom.sidebarKeyState.textContent = hasKey ? "Connected" : "Not set";
  dom.btnClearApiKey.classList.toggle("hidden", !hasKey);
}

/* ==========================================================================
   5. Three.js WebGL PBR Scene Setup (Real R15 Rig + Physics Overlays)
   ========================================================================== */

let renderer = null;
let scene = null;
let camera = null;
let controls = null;
let rig = null;
let physicsOverlay = null;
let envHandle = null;

function ensureThreeScene() {
  if (renderer) return;

  scene = new THREE.Scene();
  envHandle = createStudioEnvironment(scene, state.theme === "dark");

  rig = createR15Rig();
  scene.add(rig.root);

  physicsOverlay = createPhysicsOverlay();
  scene.add(physicsOverlay.group);

  const w = Math.max(300, dom.threeViewport.clientWidth || 800);
  const h = Math.max(260, dom.threeViewport.clientHeight || 440);

  camera = new THREE.PerspectiveCamera(42, w / h, 0.1, 120);
  renderer = new THREE.WebGLRenderer({
    canvas: dom.threeCanvas,
    antialias: true,
    powerPreference: "high-performance",
  });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(w, h, false);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.outputColorSpace = THREE.SRGBColorSpace;

  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.minDistance = 4.2;
  controls.maxDistance = 24;
  controls.maxPolarAngle = Math.PI * 0.49;

  applyCameraPreset(camera, controls, state.cameraPreset);

  const resizeObserver = new ResizeObserver(() => resizeThreeViewport());
  resizeObserver.observe(dom.threeViewport);
}

function resizeThreeViewport() {
  if (!renderer || !camera) return;
  const w = Math.max(260, dom.threeViewport.clientWidth);
  const h = Math.max(240, dom.threeViewport.clientHeight);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h, false);
}

function getActiveAnimation() {
  if (state.viewMode === "raw" && state.rawAnimation) return state.rawAnimation;
  return state.solvedAnimation;
}

/* ==========================================================================
   6. Real Gemini Pose Drafting + Cascauder Physics Solver Pipeline
   ========================================================================== */

function sanitizeBlockingPoses(rawPoses, duration) {
  if (!Array.isArray(rawPoses) || rawPoses.length < 2) {
    throw new Error("At least 2 base poses are required.");
  }

  const validSet = new Set(R15_PART_NAMES);
  const cleaned = rawPoses
    .slice(0, 12)
    .map((kf, idx) => {
      const t = Number.isFinite(Number(kf?.time))
        ? Math.max(0, Math.min(duration, Number(kf.time)))
        : (duration * idx) / Math.max(1, rawPoses.length - 1);

      const poses = Array.isArray(kf?.poses)
        ? kf.poses
            .filter((p) => p && validSet.has(p.joint))
            .map((p) => {
              const rot = Array.isArray(p.rotationDeg)
                ? [
                    clampNum(p.rotationDeg[0], -180, 180),
                    clampNum(p.rotationDeg[1], -180, 180),
                    clampNum(p.rotationDeg[2], -180, 180),
                  ]
                : [0, 0, 0];
              const pos = Array.isArray(p.position)
                ? [
                    clampNum(p.position[0], -4, 4),
                    clampNum(p.position[1], -3, 6),
                    clampNum(p.position[2], -6, 6),
                  ]
                : undefined;
              return {
                joint: p.joint,
                rotationDeg: rot,
                ...(pos ? { position: pos } : {}),
                easingStyle: "CubicV2",
                easingDirection: "InOut",
              };
            })
        : [];

      const contacts = {};
      if (kf?.contacts && typeof kf.contacts === "object") {
        if (typeof kf.contacts.LeftFoot === "boolean") contacts.LeftFoot = kf.contacts.LeftFoot;
        if (typeof kf.contacts.RightFoot === "boolean") contacts.RightFoot = kf.contacts.RightFoot;
      }

      return {
        time: Math.round(t * 1000) / 1000,
        name: typeof kf?.name === "string" ? kf.name.slice(0, 32) : `Pose_${idx + 1}`,
        ...(Object.keys(contacts).length ? { contacts } : {}),
        ...(typeof kf?.airborne === "boolean" ? { airborne: kf.airborne } : {}),
        poses,
      };
    })
    .filter((kf) => kf.poses.length > 0);

  if (cleaned.length < 2) {
    throw new Error("Could not extract enough valid R15 joint poses.");
  }

  cleaned.sort((a, b) => a.time - b.time);
  cleaned[0].time = 0;
  for (let i = 1; i < cleaned.length; i++) {
    if (cleaned[i].time <= cleaned[i - 1].time) {
      cleaned[i].time = Math.min(duration, Math.round((cleaned[i - 1].time + 0.04) * 1000) / 1000);
    }
  }
  return cleaned;
}

function clampNum(v, min, max) {
  const n = Number(v);
  if (!Number.isFinite(n)) return 0;
  return Math.round(Math.max(min, Math.min(max, n)) * 100) / 100;
}

/**
 * Parse flexible user duration strings in seconds or milliseconds:
 * "1", "2.5", "2 s", "2.5 secs", "2.5 seconds", "800ms", "1500 ms", "1500 millis", "1500".
 * Bare numbers > 10 are interpreted as milliseconds. Clamped to [0.25, 10.0] seconds.
 */
function parseDurationInput(raw) {
  const text = String(raw ?? "").trim().toLowerCase();
  if (!text) return { ok: false, seconds: null, clamped: false, label: "Required" };

  const match = text.match(/^(\d+(?:\.\d+)?)\s*(ms|msec|msecs|milli|millis|millisecond|milliseconds|s|sec|secs|second|seconds)?$/);
  if (!match) return { ok: false, seconds: null, clamped: false, label: "Invalid" };

  const value = Number(match[1]);
  if (!Number.isFinite(value) || value <= 0) {
    return { ok: false, seconds: null, clamped: false, label: "Invalid" };
  }

  const unit = match[2] || "";
  const isMs = unit.startsWith("m") || (!unit && value > 10);
  const rawSeconds = isMs ? value / 1000 : value;
  const clampedSeconds = Math.max(0.25, Math.min(10.0, rawSeconds));
  const clamped = Math.abs(clampedSeconds - rawSeconds) > 1e-6;
  const rounded = Math.round(clampedSeconds * 1000) / 1000;

  return {
    ok: true,
    seconds: rounded,
    clamped,
    label: `${rounded.toFixed(2)}s${clamped ? "*" : ""}`,
  };
}

function updateDurationPreview() {
  if (!dom.composeDuration || !dom.durationParsed) return { ok: true, seconds: 1.2 };
  const parsed = parseDurationInput(dom.composeDuration.value);
  dom.durationParsed.textContent = parsed.label;
  dom.durationParsed.classList.toggle("invalid", !parsed.ok);
  dom.durationParsed.title = parsed.ok
    ? parsed.clamped
      ? `Clamped to ${parsed.seconds.toFixed(2)}s (supported range: 0.25s – 10s)`
      : `Parsed duration: ${parsed.seconds.toFixed(2)}s`
    : "Enter seconds (e.g. 1.5s, 2 secs) or milliseconds (e.g. 800ms, 1500)";
  return parsed;
}

async function draftPosesWithGemini({ prompt, mood, duration, existingPoses }) {
  const apiKey = getApiKey();
  if (!apiKey) throw new Error("NO_KEY");

  const model = getModel();
  const profile = MOOD_PROFILES[mood] || MOOD_PROFILES.general;
  const endpoint = `https://generativelanguage.googleapis.com/v1beta/models/${encodeURIComponent(
    model
  )}:generateContent?key=${encodeURIComponent(apiKey)}`;

  const sysPrompt = [
    "You are a senior Roblox R15 animation director preparing sparse blocking poses for a Cascadeur-style physics solver.",
    "The physics solver automatically computes Center of Mass balance, parabolic gravity arcs, angular momentum, spring-damper secondary motion, and 2-bone foot pin IK.",
    "So your job is ONLY to author 4 to 6 clean, expressive sparse blocking poses in pure JSON.",
    "Valid joints: LowerTorso, UpperTorso, Head, LeftUpperArm, LeftLowerArm, LeftHand, RightUpperArm, RightLowerArm, RightHand, LeftUpperLeg, LeftLowerLeg, LeftFoot, RightUpperLeg, RightLowerLeg, RightFoot.",
    "Roblox coordinate conventions (character faces -Z):",
    "- rotationDeg: [rx, ry, rz] in degrees. Positive arm rx lifts arm forward/up; negative knee rx bends leg backward; positive LowerTorso position[1] lifts hips off floor (jump).",
    "- LowerTorso position: [x, y, z] offset in studs relative to neutral standing hips.",
    "- Set contacts: { LeftFoot: bool, RightFoot: bool } and airborne: true during jumps/leaps.",
    "Respond ONLY with raw valid JSON matching this schema:",
    `{"name": string, "loop": boolean, "blockingPoses": [{"time": number, "name": string, "airborne": boolean, "contacts": {"LeftFoot": boolean, "RightFoot": boolean}, "poses": [{"joint": string, "position": [number,number,number], "rotationDeg": [number,number,number]}]}]}`,
  ].join("\n");

  const userParts = [
    `Animation description: "${prompt}"`,
    `Mood & feel: ${profile.label} (${profile.promptHint})`,
    `Target duration: ${duration} seconds`,
    existingPoses
      ? `Refine these existing blocking poses according to the feedback:\n${JSON.stringify(existingPoses)}`
      : "",
  ]
    .filter(Boolean)
    .join("\n\n");

  const res = await fetch(endpoint, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({
      systemInstruction: { parts: [{ text: sysPrompt }] },
      contents: [{ role: "user", parts: [{ text: userParts }] }],
      generationConfig: {
        temperature: 0.5,
        responseMimeType: "application/json",
      },
    }),
  });

  if (!res.ok) {
    let detail = `HTTP ${res.status}`;
    try {
      const errJson = await res.json();
      if (errJson?.error?.message) detail = errJson.error.message;
    } catch {
      // Keep status text
    }
    throw new Error(detail);
  }

  const data = await res.json();
  const rawText = data?.candidates?.[0]?.content?.parts?.[0]?.text;
  if (!rawText) throw new Error("Empty response from Gemini.");

  const stripped = rawText
    .trim()
    .replace(/^```json\s*/i, "")
    .replace(/^```\s*/i, "")
    .replace(/\s*```$/, "");

  const parsed = JSON.parse(stripped);
  const blockingPoses = sanitizeBlockingPoses(parsed.blockingPoses, duration);

  return {
    name: typeof parsed.name === "string" && parsed.name.trim() ? parsed.name.trim().slice(0, 64) : "AI Motion",
    loop: typeof parsed.loop === "boolean" ? parsed.loop : false,
    blockingPoses,
    model,
  };
}

/**
 * Intelligent full-body local blocking pose fallback — still fed directly
 * into the REAL Cascauder 16-bone physics solver!
 */
function buildFallbackBlockingPoses(prompt, mood, duration) {
  const p = (prompt || "").toLowerCase();

  let presetKey = "blocking_leap_slash";
  if (/\b(jump|vault|leap|hop|flip|parkour)\b/.test(p) && !/\b(slash|sword)\b/.test(p)) {
    presetKey = "blocking_vault_jump";
  } else if (/\b(walk|stride|run|march|stealth|sneak|patrol|jog)\b/.test(p)) {
    presetKey = "blocking_walk_stride";
  } else if (/\b(slash|sword|strike|fight|punch|kick|combo|attack)\b/.test(p)) {
    presetKey = "blocking_leap_slash";
  } else if (mood === "stealth" || mood === "soft") {
    presetKey = "blocking_walk_stride";
  } else if (mood === "energetic") {
    presetKey = "blocking_vault_jump";
  }

  const preset = BLOCKING_PRESETS[presetKey];
  const scale = duration / Math.max(0.05, preset.duration);

  const scaledPoses = preset.blockingPoses.map((kf) => ({
    ...kf,
    time: Math.round(kf.time * scale * 1000) / 1000,
    poses: kf.poses.map((pose) => ({ ...pose })),
  }));

  const label = prompt.trim()
    ? prompt
        .trim()
        .split(/\s+/)
        .slice(0, 4)
        .map((w) => w.charAt(0).toUpperCase() + w.slice(1).toLowerCase())
        .join(" ")
    : preset.name;

  return {
    name: label.slice(0, 48),
    loop: preset.loop,
    blockingPoses: scaledPoses,
    duration,
  };
}

function runPhysicsSolve({ name, duration, loop, mood, blockingPoses, source }) {
  const profile = MOOD_PROFILES[mood] || MOOD_PROFILES.general;
  const result = solvePhysicsAnimation({
    name,
    duration,
    loop,
    priority: mood === "stealth" || mood === "general" && loop ? "Movement" : "Action",
    source,
    fps: 30,
    bakeMode: "dense",
    blockingPoses,
    physics: {
      ...DEFAULT_PHYSICS_OPTIONS,
      ...profile.physics,
    },
  });

  state.solvedAnimation = result.solvedAnimation;
  state.rawAnimation = result.rawAnimation;
  state.physicsReport = result.physicsReport;
  state.blockingPoses = blockingPoses;
  state.viewMode = "physics";
  state.currentTime = 0;
  state.playing = true;
  state.loop = result.solvedAnimation.loop;
  state.savedForCurrent = false;
  state.activeSessionId = null;
}

async function handleGenerate(prompt, mood, duration, isRefine = false) {
  const trimmed = (prompt || "").trim();
  if (!trimmed) {
    showNotice(dom.composeStatus, "Please describe the animation you want to create.", "warn");
    dom.promptTextarea.focus();
    return;
  }

  if (!getApiKey()) {
    setScreen("apikey");
    showNotice(dom.apikeyError, "Add your Gemini API key to generate custom animations.", "warn");
    return;
  }

  state.busy = true;
  dom.btnGenerate.disabled = true;
  dom.btnApplyRefine.disabled = true;
  dom.generateLabel.textContent = "Working…";
  showNotice(dom.composeStatus, "", "");
  showNotice(dom.previewNotice, "", "");

  if (isRefine) {
    dom.solvingLabel.textContent = "Refining poses with Gemini…";
    dom.solvingOverlay.classList.remove("hidden");
  }

  try {
    let draft;
    let usedFallback = false;
    let fallbackMsg = "";

    dom.generateLabel.textContent = "Drafting poses…";
    try {
      draft = await draftPosesWithGemini({
        prompt: trimmed,
        mood,
        duration,
        existingPoses: isRefine ? state.blockingPoses : null,
      });
    } catch (err) {
      usedFallback = true;
      fallbackMsg = err.message || "Request failed";
    }

    if (!draft) {
      draft = buildFallbackBlockingPoses(trimmed, mood, duration);
    }

    // Always run the REAL Cascauder physics solver on the drafted poses
    dom.solvingLabel.textContent = "Solving balance, gravity & IK…";
    await new Promise((r) => setTimeout(r, 20)); // Let UI paint progress state

    const sourceLabel = usedFallback
      ? "Cascauder Physics (Fallback)"
      : `Gemini (${draft.model}) + Cascauder Physics`;

    runPhysicsSolve({
      name: isRefine ? state.solvedAnimation?.name || draft.name : draft.name,
      duration,
      loop: draft.loop,
      mood,
      blockingPoses: draft.blockingPoses,
      source: sourceLabel,
    });

    state.mood = mood;
    openPreviewView();

    if (usedFallback) {
      showNotice(
        dom.previewNotice,
        `Could not reach Gemini (${fallbackMsg}). Applied local pose blocking and solved real physics instead.`,
        "warn"
      );
    } else if (isRefine) {
      showNotice(dom.previewNotice, "Updated poses and re-solved physics successfully.", "ok");
    }

    dom.refineCard.classList.add("hidden");
  } catch (err) {
    const target = isRefine ? dom.previewNotice : dom.composeStatus;
    showNotice(target, `Could not generate animation: ${err.message}`, "error");
  } finally {
    state.busy = false;
    dom.btnGenerate.disabled = false;
    dom.btnApplyRefine.disabled = false;
    dom.generateLabel.textContent = "Generate";
    dom.solvingOverlay.classList.add("hidden");
  }
}

/* ==========================================================================
   7. Speech-to-Text (Web Speech API)
   ========================================================================== */

function getSpeechRecognitionCtor() {
  return window.SpeechRecognition || window.webkitSpeechRecognition || null;
}

function stopSpeech() {
  if (state.recognition) {
    try {
      state.recognition.stop();
    } catch {
      // Ignore
    }
    state.recognition = null;
  }
  state.listeningTarget = null;
  dom.btnSpeak.classList.remove("listening");
  dom.btnRefineSpeak.classList.remove("listening");
  dom.speakLabel.textContent = "Speak";
  dom.speechStatus.classList.add("hidden");
}

function toggleSpeech(target) {
  if (state.listeningTarget === target) {
    stopSpeech();
    return;
  }
  stopSpeech();

  const SpeechCtor = getSpeechRecognitionCtor();
  if (!SpeechCtor) {
    const msg = "Voice dictation isn't supported in this browser. Try Chrome, Edge, or Safari.";
    if (target === "compose") showNotice(dom.composeStatus, msg, "warn");
    else showNotice(dom.previewNotice, msg, "warn");
    return;
  }

  const inputEl = target === "compose" ? dom.promptTextarea : dom.refineTextarea;
  const btnEl = target === "compose" ? dom.btnSpeak : dom.btnRefineSpeak;

  const rec = new SpeechCtor();
  rec.lang = "en-US";
  rec.interimResults = true;
  rec.continuous = false;

  const baseText = inputEl.value.trim();
  let finalTranscript = "";

  rec.onstart = () => {
    state.recognition = rec;
    state.listeningTarget = target;
    btnEl.classList.add("listening");
    if (target === "compose") {
      dom.speakLabel.textContent = "Stop";
      dom.speechStatusText.textContent = "Listening… describe your animation aloud.";
      dom.speechStatus.classList.remove("hidden");
    } else {
      showNotice(dom.previewNotice, "Listening… speak the changes you'd like.", "ok");
    }
  };

  rec.onresult = (event) => {
    let interim = "";
    for (let i = event.resultIndex; i < event.results.length; i++) {
      const text = event.results[i][0].transcript;
      if (event.results[i].isFinal) finalTranscript += text + " ";
      else interim += text;
    }
    const combined = [baseText, (finalTranscript + interim).trim()].filter(Boolean).join(" ");
    inputEl.value = combined;
  };

  rec.onerror = (event) => {
    const errMsg =
      event.error === "not-allowed"
        ? "Microphone permission was denied. Enable mic access in your browser settings."
        : `Voice input stopped (${event.error}).`;
    if (target === "compose") showNotice(dom.composeStatus, errMsg, "warn");
    else showNotice(dom.previewNotice, errMsg, "warn");
    stopSpeech();
  };

  rec.onend = () => {
    stopSpeech();
  };

  try {
    rec.start();
  } catch {
    stopSpeech();
  }
}

/* ==========================================================================
   8. Screen Routing & UI Rendering
   ========================================================================== */

function setScreen(screen) {
  state.screen = screen;
  dom.screenWelcome.classList.toggle("hidden", screen !== "welcome");
  dom.screenApiKey.classList.toggle("hidden", screen !== "apikey");
  dom.screenStudio.classList.toggle("hidden", screen !== "studio");
  dom.btnSidebarToggle.classList.toggle("hidden", screen !== "studio");

  if (screen === "apikey") {
    dom.setupKeyInput.value = getApiKey();
    dom.setupModelSelect.value = getModel();
    dom.apikeyError.classList.add("hidden");
    updateKeyBadges();
    setTimeout(() => dom.setupKeyInput.focus(), 30);
  }
  if (screen === "studio") {
    updateKeyBadges();
    renderSidebar();
    if (state.studioView === "preview") {
      ensureThreeScene();
      resizeThreeViewport();
    }
  }
}

function openComposeView() {
  state.studioView = "compose";
  dom.viewCompose.classList.remove("hidden");
  dom.viewPreview.classList.add("hidden");
  dom.refineCard.classList.add("hidden");
  showNotice(dom.composeStatus, "", "");
  closeMobileSidebar();
}

function openPreviewView() {
  state.studioView = "preview";
  dom.viewCompose.classList.add("hidden");
  dom.viewPreview.classList.remove("hidden");
  ensureThreeScene();
  resizeThreeViewport();
  applyCameraPreset(camera, controls, state.cameraPreset);
  syncPreviewUI();
  closeMobileSidebar();
}

function syncPreviewUI() {
  const anim = getActiveAnimation();
  if (!anim) return;

  const moodLabel = MOOD_PROFILES[state.mood]?.label || "General";
  dom.animTitleInput.value = anim.name;
  dom.metaMood.textContent = moodLabel;
  dom.metaDuration.textContent = `${anim.duration.toFixed(2)}s`;
  dom.metaFrames.textContent = `${anim.keyframes.length} frames`;
  dom.metaSource.textContent = anim.source || "Cascauder Physics";

  dom.timeMax.textContent = anim.duration.toFixed(2);
  dom.scrubber.max = String(anim.duration);
  dom.viewModeLabel.textContent = state.viewMode === "raw" ? "Base poses" : "Physics-solved";
  dom.btnModeToggle.classList.toggle("hidden", !state.rawAnimation);

  // Scrubber keyframe diamonds (sparse raw poses if available, else sampled markers)
  const markerKfs = state.rawAnimation?.keyframes || anim.keyframes;
  const maxMarkers = 14;
  const picked =
    markerKfs.length <= maxMarkers
      ? markerKfs
      : markerKfs.filter((_, i) => i % Math.ceil(markerKfs.length / maxMarkers) === 0);
  dom.scrubberMarkers.innerHTML = picked
    .map((kf) => {
      const pct = Math.max(0, Math.min(100, (kf.time / Math.max(0.01, anim.duration)) * 100));
      return `<span class="kf-dot" style="left:${pct.toFixed(2)}%"></span>`;
    })
    .join("");

  // Real physics report metrics (Cascadeur-R15-ZMP-Verlet-v2)
  const rep = state.physicsReport;
  const zmpPct = rep?.momentum?.zmpStabilityPct;
  dom.statZmp.textContent =
    typeof zmpPct === "number"
      ? `${zmpPct.toFixed(0)}%`
      : zmpPct === null
        ? "Airborne"
        : "—";
  dom.statZmp.title = "Percentage of grounded stance frames with Zero-Moment Point inside the support polygon";
  dom.statSpeed.textContent =
    typeof rep?.momentum?.peakLinearSpeed === "number"
      ? `${rep.momentum.peakLinearSpeed.toFixed(1)} st/s`
      : "—";
  dom.statSlide.textContent =
    typeof rep?.footSlideStuds?.maxStuds === "number"
      ? `${rep.footSlideStuds.maxStuds.toFixed(2)} st`
      : "—";
  dom.statSlide.title = "Maximum horizontal slip of a planted foot during grounded contact frames";
  dom.statAir.textContent =
    typeof rep?.momentum?.airborneFrames === "number"
      ? String(rep.momentum.airborneFrames)
      : "0";
  dom.statGravity.textContent =
    typeof rep?.options?.gravity === "number" ? `${rep.options.gravity.toFixed(0)} st/s²` : "38 st/s²";

  // Toggle Approval vs Export panel
  dom.approvalCard.classList.toggle("hidden", state.savedForCurrent);
  dom.exportCard.classList.toggle("hidden", !state.savedForCurrent);

  updateTransportUI();
  renderSidebar();
}

function updateTransportUI() {
  const anim = getActiveAnimation();
  if (!anim) return;
  dom.timeNow.textContent = state.currentTime.toFixed(2);
  dom.scrubber.value = String(Math.max(0, Math.min(anim.duration, state.currentTime)));
  dom.playLabel.textContent = state.playing ? "Pause" : "Play";
  dom.iconPause.classList.toggle("hidden", !state.playing);
  dom.iconPlay.classList.toggle("hidden", state.playing);
  dom.btnLoop.classList.toggle("active-icon", state.loop);
  dom.btnLoop.setAttribute("aria-pressed", String(state.loop));
}

function renderSidebar() {
  dom.savedCount.textContent = String(state.savedSessions.length);
  dom.savedEmpty.classList.toggle("hidden", state.savedSessions.length > 0);
  dom.savedList.innerHTML = state.savedSessions
    .map((s) => {
      const active = state.activeSessionId === s.id ? " active" : "";
      return `
        <li class="nav-item">
          <button class="nav-item-btn${active}" type="button" data-load-session="${escapeHtml(s.id)}">
            <span class="nav-item-title">${escapeHtml(s.name)}</span>
            <span class="nav-item-meta">${escapeHtml(MOOD_PROFILES[s.mood]?.label || "General")} · ${Number(s.duration).toFixed(1)}s</span>
          </button>
          <button class="nav-item-del" type="button" data-del-session="${escapeHtml(s.id)}" aria-label="Delete ${escapeHtml(s.name)}">
            <svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round">
              <line x1="6" y1="6" x2="18" y2="18" />
              <line x1="18" y1="6" x2="6" y2="18" />
            </svg>
          </button>
        </li>
      `;
    })
    .join("");

  dom.starterList.innerHTML = STARTER_ITEMS.map(
    (item) => `
      <li class="nav-item">
        <button class="nav-item-btn" type="button" data-load-starter="${item.id}" data-starter-type="${item.type}">
          <span class="nav-item-title">${escapeHtml(item.label)}</span>
          <span class="nav-item-meta">${escapeHtml(item.meta)}</span>
        </button>
      </li>
    `
  ).join("");

  dom.guidesState.textContent = state.showGuides ? "On" : "Off";
  dom.btnSidebarGuides.setAttribute("aria-pressed", String(state.showGuides));
}

function showNotice(el, message, tone = "") {
  if (!message) {
    el.classList.add("hidden");
    el.textContent = "";
    return;
  }
  el.textContent = message;
  el.className = `inline-notice${tone ? ` ${tone}` : ""}`;
}

let toastTimer;
function showToast(msg) {
  dom.toast.textContent = msg;
  dom.toast.classList.remove("hidden");
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => dom.toast.classList.add("hidden"), 2400);
}

function escapeHtml(str) {
  return String(str ?? "")
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;");
}

function downloadBlob(filename, content, mimeType) {
  const blob = new Blob([content], { type: mimeType });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  a.remove();
  URL.revokeObjectURL(url);
}

function openMobileSidebar() {
  dom.sidebar.classList.add("open");
  dom.sidebarBackdrop.classList.remove("hidden");
  dom.btnSidebarToggle.setAttribute("aria-expanded", "true");
}

function closeMobileSidebar() {
  dom.sidebar.classList.remove("open");
  dom.sidebarBackdrop.classList.add("hidden");
  dom.btnSidebarToggle.setAttribute("aria-expanded", "false");
}

/* ==========================================================================
   9. Save Session & .fbx Export
   ========================================================================== */

function saveCurrentSession() {
  if (!state.solvedAnimation) return;
  const id = state.activeSessionId || `session-${Date.now()}`;
  const entry = {
    id,
    name: state.solvedAnimation.name,
    mood: state.mood,
    duration: state.solvedAnimation.duration,
    savedAt: new Date().toISOString(),
    solvedAnimation: state.solvedAnimation,
    rawAnimation: state.rawAnimation,
    physicsReport: state.physicsReport,
    blockingPoses: state.blockingPoses,
  };

  const existingIdx = state.savedSessions.findIndex((s) => s.id === id);
  if (existingIdx >= 0) state.savedSessions[existingIdx] = entry;
  else state.savedSessions.unshift(entry);

  state.savedSessions = state.savedSessions.slice(0, 12);
  state.activeSessionId = id;
  state.savedForCurrent = true;
  persistSessions();
  syncPreviewUI();
  showToast("Animation saved to this browser");
}

function exportCurrentFbx() {
  const anim = state.solvedAnimation;
  if (!anim) return;
  const fbxText = generateFbxAscii(anim, { name: anim.name, fps: 30 });
  const safeFile =
    anim.name.replace(/[^a-zA-Z0-9_-]+/g, "_").replace(/^_+|_+$/g, "") || "AnimAi_Animation";
  downloadBlob(`${safeFile}.fbx`, fbxText, "application/octet-stream");
  showToast(`Downloaded ${safeFile}.fbx`);
}

function exportCurrentJson() {
  const anim = state.solvedAnimation;
  if (!anim) return;
  const safeFile =
    anim.name.replace(/[^a-zA-Z0-9_-]+/g, "_").replace(/^_+|_+$/g, "") || "AnimAi_Animation";
  downloadBlob(`${safeFile}.json`, JSON.stringify(anim, null, 2), "application/json");
  showToast(`Downloaded ${safeFile}.json`);
}

/* ==========================================================================
   10. Event Wiring
   ========================================================================== */

function bindEvents() {
  // Theme toggle
  dom.btnThemeToggle.addEventListener("click", () => {
    applyTheme(state.theme === "dark" ? "light" : "dark");
  });

  // Brand click returns to active studio compose or welcome
  dom.brandLink.addEventListener("click", (e) => {
    e.preventDefault();
    if (state.screen === "studio") openComposeView();
  });

  // Mobile sidebar
  dom.btnSidebarToggle.addEventListener("click", () => {
    if (dom.sidebar.classList.contains("open")) closeMobileSidebar();
    else openMobileSidebar();
  });
  dom.sidebarBackdrop.addEventListener("click", closeMobileSidebar);

  // Welcome screen -> API Key screen
  dom.btnGetStarted.addEventListener("click", () => setScreen("apikey"));

  // API key form
  dom.btnToggleKeyVis.addEventListener("click", () => {
    const isPass = dom.setupKeyInput.type === "password";
    dom.setupKeyInput.type = isPass ? "text" : "password";
    dom.btnToggleKeyVis.textContent = isPass ? "Hide" : "Show";
  });

  dom.apikeyForm.addEventListener("submit", (e) => {
    e.preventDefault();
    const key = dom.setupKeyInput.value.trim();
    const model = dom.setupModelSelect.value || DEFAULT_MODEL;
    if (!key) {
      showNotice(dom.apikeyError, "Please paste your Gemini API key to continue.", "error");
      dom.setupKeyInput.focus();
      return;
    }
    saveKey(key, model);
    setScreen("studio");
    openComposeView();
    showToast("API key saved in browser storage");
  });

  dom.btnClearApiKey.addEventListener("click", () => {
    saveKey("", DEFAULT_MODEL);
    dom.setupKeyInput.value = "";
    showToast("Removed saved API key");
    setScreen("welcome");
  });

  // Sidebar actions
  dom.btnNewSession.addEventListener("click", () => {
    stopSpeech();
    openComposeView();
    dom.promptTextarea.focus();
  });

  dom.btnManageKey.addEventListener("click", () => {
    closeMobileSidebar();
    setScreen("apikey");
  });

  dom.btnSidebarGuides.addEventListener("click", () => {
    state.showGuides = !state.showGuides;
    renderSidebar();
  });

  dom.savedList.addEventListener("click", (e) => {
    const delBtn = e.target.closest("[data-del-session]");
    if (delBtn) {
      const id = delBtn.dataset.delSession;
      state.savedSessions = state.savedSessions.filter((s) => s.id !== id);
      persistSessions();
      if (state.activeSessionId === id) {
        state.activeSessionId = null;
        state.savedForCurrent = false;
      }
      renderSidebar();
      showToast("Deleted saved animation");
      return;
    }
    const loadBtn = e.target.closest("[data-load-session]");
    if (!loadBtn) return;
    const session = state.savedSessions.find((s) => s.id === loadBtn.dataset.loadSession);
    if (!session) return;
    state.activeSessionId = session.id;
    state.mood = session.mood || "general";
    state.solvedAnimation = session.solvedAnimation;
    state.rawAnimation = session.rawAnimation || null;
    state.physicsReport = session.physicsReport || null;
    state.blockingPoses = session.blockingPoses || null;
    state.viewMode = "physics";
    state.savedForCurrent = true;
    state.currentTime = 0;
    state.playing = true;
    state.loop = Boolean(session.solvedAnimation?.loop);
    openPreviewView();
  });

  dom.starterList.addEventListener("click", (e) => {
    const btn = e.target.closest("[data-load-starter]");
    if (!btn) return;
    const id = btn.dataset.loadStarter;
    const type = btn.dataset.starterType;

    if (type === "blocking" && BLOCKING_PRESETS[id]) {
      const preset = BLOCKING_PRESETS[id];
      const mood = id.includes("slash") ? "fighting" : id.includes("vault") ? "energetic" : "general";
      runPhysicsSolve({
        name: preset.name,
        duration: preset.duration,
        loop: preset.loop,
        mood,
        blockingPoses: preset.blockingPoses,
        source: "Cascauder Physics (Starter)",
      });
      state.mood = mood;
      openPreviewView();
    } else if (type === "seed" && SEED_ANIMS[id]) {
      const seed = SEED_ANIMS[id];
      const mood = id === "sword_slash" ? "fighting" : "general";
      const report = solvePhysicsAnimation({
        name: seed.name,
        duration: seed.duration,
        loop: seed.loop,
        priority: seed.priority,
        source: "Cascauder Physics (Starter)",
        fps: 30,
        bakeMode: "dense",
        blockingPoses: seed.keyframes.map((kf) => ({
          time: kf.time,
          name: kf.name,
          poses: kf.poses,
        })),
        physics: {
          ...DEFAULT_PHYSICS_OPTIONS,
          ...MOOD_PROFILES[mood].physics,
        },
      });
      state.solvedAnimation = report.solvedAnimation;
      state.rawAnimation = report.rawAnimation;
      state.physicsReport = report.physicsReport;
      state.blockingPoses = seed.keyframes;
      state.mood = mood;
      state.viewMode = "physics";
      state.savedForCurrent = false;
      state.activeSessionId = null;
      state.currentTime = 0;
      state.playing = true;
      state.loop = report.solvedAnimation.loop;
      openPreviewView();
    }
  });

  // Mood selectors
  dom.moodBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      state.mood = btn.dataset.mood;
      dom.moodBtns.forEach((b) => b.classList.toggle("active", b === btn));
    });
  });

  dom.refineMoodBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      state.refineMood = btn.dataset.refineMood;
      dom.refineMoodBtns.forEach((b) => b.classList.toggle("active", b === btn));
    });
  });

  // Example prompt chips
  dom.exampleChips.forEach((chip) => {
    chip.addEventListener("click", () => {
      dom.promptTextarea.value = chip.dataset.example || "";
      const m = chip.dataset.exampleMood || "general";
      state.mood = m;
      dom.moodBtns.forEach((b) => b.classList.toggle("active", b.dataset.mood === m));
      dom.promptTextarea.focus();
    });
  });

  // Speech dictation buttons
  dom.btnSpeak.addEventListener("click", () => toggleSpeech("compose"));
  dom.btnRefineSpeak.addEventListener("click", () => toggleSpeech("refine"));

  // Live duration input parsing (seconds or milliseconds)
  dom.composeDuration.addEventListener("input", updateDurationPreview);
  dom.composeDuration.addEventListener("keydown", (e) => {
    if (e.key === "Enter") {
      e.preventDefault();
      dom.btnGenerate.click();
    }
  });

  // Generate
  dom.btnGenerate.addEventListener("click", () => {
    stopSpeech();
    const parsedDuration = updateDurationPreview();
    if (!parsedDuration.ok) {
      showNotice(
        dom.composeStatus,
        "Enter a valid duration like 1.5s, 2 secs, or 800ms (0.25s – 10s).",
        "warn"
      );
      dom.composeDuration.focus();
      return;
    }
    handleGenerate(
      dom.promptTextarea.value,
      state.mood,
      parsedDuration.seconds,
      false
    );
  });

  dom.promptTextarea.addEventListener("keydown", (e) => {
    if ((e.metaKey || e.ctrlKey) && e.key === "Enter") {
      e.preventDefault();
      dom.btnGenerate.click();
    }
  });

  // Preview toolbar
  dom.animTitleInput.addEventListener("input", () => {
    if (state.solvedAnimation) {
      state.solvedAnimation.name = dom.animTitleInput.value.trim() || "Untitled Animation";
    }
  });

  dom.camBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      state.cameraPreset = btn.dataset.cam;
      dom.camBtns.forEach((b) => b.classList.toggle("active", b === btn));
      if (camera && controls) applyCameraPreset(camera, controls, state.cameraPreset);
    });
  });

  dom.btnBackCompose.addEventListener("click", openComposeView);

  // Transport controls
  dom.btnPlayPause.addEventListener("click", () => {
    state.playing = !state.playing;
    const anim = getActiveAnimation();
    if (state.playing && anim && state.currentTime >= anim.duration && !state.loop) {
      state.currentTime = 0;
    }
    state.lastFrameMs = performance.now();
    updateTransportUI();
  });

  dom.btnLoop.addEventListener("click", () => {
    state.loop = !state.loop;
    if (state.solvedAnimation) state.solvedAnimation.loop = state.loop;
    updateTransportUI();
  });

  dom.btnModeToggle.addEventListener("click", () => {
    if (!state.rawAnimation) return;
    state.viewMode = state.viewMode === "physics" ? "raw" : "physics";
    syncPreviewUI();
  });

  dom.speedSelect.addEventListener("change", () => {
    state.speed = Number(dom.speedSelect.value) || 1.0;
  });

  dom.scrubber.addEventListener("input", () => {
    state.playing = false;
    state.currentTime = Number(dom.scrubber.value) || 0;
    updateTransportUI();
  });

  // Approval, Refinement & Export
  dom.btnApproveSave.addEventListener("click", saveCurrentSession);

  dom.btnRequestChanges.addEventListener("click", () => {
    state.refineMood = state.mood;
    dom.refineMoodBtns.forEach((b) => b.classList.toggle("active", b.dataset.refineMood === state.refineMood));
    dom.refineCard.classList.remove("hidden");
    dom.refineTextarea.focus();
  });

  dom.btnCloseRefine.addEventListener("click", () => {
    stopSpeech();
    dom.refineCard.classList.add("hidden");
  });

  dom.btnApplyRefine.addEventListener("click", () => {
    stopSpeech();
    const changePrompt = dom.refineTextarea.value.trim();
    if (!changePrompt) {
      showNotice(dom.previewNotice, "Tell us what you'd like to adjust first.", "warn");
      dom.refineTextarea.focus();
      return;
    }
    handleGenerate(
      changePrompt,
      state.refineMood,
      state.solvedAnimation?.duration || 1.2,
      true
    );
  });

  dom.btnExportFbx.addEventListener("click", exportCurrentFbx);
  dom.btnExportJson.addEventListener("click", exportCurrentJson);

  // Spacebar play/pause when in preview
  window.addEventListener("keydown", (e) => {
    if (
      e.key === " " &&
      state.screen === "studio" &&
      state.studioView === "preview" &&
      !["INPUT", "TEXTAREA", "SELECT", "BUTTON"].includes(document.activeElement?.tagName || "")
    ) {
      e.preventDefault();
      dom.btnPlayPause.click();
    }
  });
}

/* ==========================================================================
   11. Real-Time Three.js Render Loop
   ========================================================================== */

function animate(now) {
  requestAnimationFrame(animate);

  if (state.screen !== "studio" || state.studioView !== "preview" || !renderer) {
    state.lastFrameMs = now;
    return;
  }

  const dt = Math.min(0.1, (now - state.lastFrameMs) / 1000);
  state.lastFrameMs = now;

  const anim = getActiveAnimation();
  if (anim) {
    if (state.playing && anim.duration > 0) {
      state.currentTime += dt * state.speed;
      if (state.currentTime >= anim.duration) {
        if (state.loop) {
          state.currentTime = wrapTimestamp(state.currentTime, anim.duration, true);
        } else {
          state.currentTime = anim.duration;
          state.playing = false;
        }
      }
      updateTransportUI();
    }

    const sampled = sampleAnimationAtTime(anim, state.currentTime);
    rig.applySampledPose(sampled);

    if (state.showGuides && state.physicsReport && state.viewMode === "physics") {
      physicsOverlay.update(state.physicsReport, sampled.wrappedTime, rig);
    } else {
      physicsOverlay.setVisible(false);
    }
  }

  controls.update();
  renderer.render(scene, camera);
}

/* ==========================================================================
   12. Bootstrap (Auto-detect saved Gemini key -> jump straight to Studio!)
   ========================================================================== */

applyTheme(state.theme);
bindEvents();
updateKeyBadges();
updateDurationPreview();

if (getApiKey()) {
  setScreen("studio");
  openComposeView();
} else {
  setScreen("welcome");
}

requestAnimationFrame(animate);

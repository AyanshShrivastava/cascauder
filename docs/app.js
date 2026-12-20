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
  eulerDegToQuat,
  R15_PART_NAMES,
  samplePoseFast,
  wrapTimestamp,
} from "./engine/easing.js";
import {
  DEFAULT_PHYSICS_OPTIONS,
  solvePhysicsAnimation,
} from "./engine/physics-solver.js";
import {
  executeValidateR15Poses,
  repairBlockingPoses,
} from "./engine/pose-tools.js";
import { generateFbxAscii } from "./engine/fbx-exporter.js";
import {
  PhysicsVideoLab,
  TEST_SCENARIOS,
  TWO_CHAR_SCENARIOS,
  runAllScenarios,
  runAllTwoCharScenarios,
} from "./engine/video-lab.js";
import {
  POSE_PRESETS,
  POSE_PRESET_KEYS,
  coordinateTwoCharacterInteraction,
} from "./engine/two-char-coordinator.js";

/* ==========================================================================
   1. Storage Keys, Mood Profiles & Constants
   ========================================================================== */

const MODEL_STORAGE = "animai_gemini_model";
const THEME_STORAGE = "animai_theme";
const SESSIONS_STORAGE = "animai_saved_sessions_v1";
const DEFAULT_MODEL = "gemini-helium";
const RETIRED_OR_NON_TEXT_RE = /(gemini-1\.5|gemini-2\.0|gemini-pro$|embedding|imagen|veo|omni|lyria|tts|transcribe|live|audio|image|banana|genie|decision|robotics)/i;
const PAID_ONLY_IDS = new Set([
  "gemini-4-carbon",
  "gemini-4-neon",
  "gemini-4-argon",
]);

function isAllowedModelId(id) {
  const clean = String(id || "").trim();
  if (!clean) return false;
  if (PAID_ONLY_IDS.has(clean)) return false;
  if (RETIRED_OR_NON_TEXT_RE.test(clean)) return false;
  return /^(gemini-|gemma-)/i.test(clean);
}

// Moods drive BOTH Gemini pose direction AND distinct real-world physics laws (weight, gravity, aerodynamics & mid-air control)
const MOOD_PROFILES = {
  general: {
    label: "General",
    summary: "Earth-like human baseline",
    promptHint: "natural, balanced human movement with clean timing, readable silhouette, and natural momentum",
    physics: {
      massKg: 72,
      gravity: 35,
      airDensity: 1.225,
      dragCoefficient: 0.95,
      liftCoefficient: 0.34,
      magnusScale: 0.42,
      aerialControl: 0.6,
      balanceStrength: 0.78,
      secondaryStiffness: 190,
      secondaryDamping: 17,
      anticipationAmount: 0.25,
      landingCushion: 0.78,
      footLockStrength: 0.96,
      headStabilization: 0.7,
      conserveAngularMomentum: true,
    },
  },
  fighting: {
    label: "Fighting",
    summary: "Heavy armored high-impulse combat",
    promptHint: "explosive combat choreography with sharp anticipation, hip/torso twist, grounded strikes, flying kicks or aerial slashes when fitting, and heavy follow-through",
    physics: {
      massKg: 86,
      gravity: 44,
      airDensity: 1.225,
      dragCoefficient: 0.78,
      liftCoefficient: 0.22,
      magnusScale: 0.36,
      aerialControl: 0.76,
      balanceStrength: 0.86,
      secondaryStiffness: 300,
      secondaryDamping: 21,
      anticipationAmount: 0.48,
      landingCushion: 0.96,
      footLockStrength: 1.0,
      headStabilization: 0.78,
      conserveAngularMomentum: true,
    },
  },
  soft: {
    label: "Soft",
    summary: "Light floaty fluid motion",
    promptHint: "gentle, calm, weightless fluid motion with graceful floating air drift, cushioned settling, and soft overlapping follow-through",
    physics: {
      massKg: 54,
      gravity: 24,
      airDensity: 1.35,
      dragCoefficient: 1.3,
      liftCoefficient: 0.62,
      magnusScale: 0.28,
      aerialControl: 0.42,
      balanceStrength: 0.82,
      secondaryStiffness: 105,
      secondaryDamping: 16,
      anticipationAmount: 0.14,
      landingCushion: 1.08,
      footLockStrength: 0.92,
      headStabilization: 0.86,
      conserveAngularMomentum: true,
    },
  },
  energetic: {
    label: "Energetic",
    summary: "Light agile high-arc aerials",
    promptHint: "dynamic high-energy athletic motion with big parabolic arcs, expressive mid-air tucks/spins/kicks, springy bounce, and lively hang time",
    physics: {
      massKg: 62,
      gravity: 30,
      airDensity: 1.225,
      dragCoefficient: 1.05,
      liftCoefficient: 0.42,
      magnusScale: 0.58,
      aerialControl: 0.88,
      balanceStrength: 0.68,
      secondaryStiffness: 235,
      secondaryDamping: 14,
      anticipationAmount: 0.42,
      landingCushion: 0.9,
      footLockStrength: 0.94,
      headStabilization: 0.56,
      conserveAngularMomentum: true,
    },
  },
  stealth: {
    label: "Stealth",
    summary: "Dense silent overdamped control",
    promptHint: "low crouched controlled movement, minimal vertical bounce, deliberate weight transfers, tight silent landings, and alert steady head",
    physics: {
      massKg: 78,
      gravity: 40,
      airDensity: 1.225,
      dragCoefficient: 0.85,
      liftCoefficient: 0.18,
      magnusScale: 0.22,
      aerialControl: 0.65,
      balanceStrength: 0.94,
      secondaryStiffness: 260,
      secondaryDamping: 30,
      anticipationAmount: 0.16,
      landingCushion: 1.15,
      footLockStrength: 1.0,
      headStabilization: 0.94,
      conserveAngularMomentum: true,
    },
  },
  cinematic: {
    label: "Cinematic",
    summary: "Heroic weighted sweeping hang time",
    promptHint: "dramatic heroic silhouette, deliberate anticipation holds, sweeping mid-air poses with dramatic hang time, and weighted landing recovery",
    physics: {
      massKg: 82,
      gravity: 26,
      airDensity: 1.3,
      dragCoefficient: 1.22,
      liftCoefficient: 0.54,
      magnusScale: 0.5,
      aerialControl: 0.82,
      balanceStrength: 0.76,
      secondaryStiffness: 145,
      secondaryDamping: 14,
      anticipationAmount: 0.52,
      landingCushion: 1.04,
      footLockStrength: 0.96,
      headStabilization: 0.72,
      conserveAngularMomentum: true,
    },
  },
};

/* ==========================================================================
   2. Application State
   ========================================================================== */

function makeNeutralStudioPose(time, name) {
  return {
    time,
    name,
    airborne: false,
    contacts: { LeftFoot: true, RightFoot: true },
    poses: R15_PART_NAMES.filter((j) => j !== "HumanoidRootPart").map((joint) => ({
      joint,
      position: [0, 0, 0],
      rotationDeg: [0, 0, 0],
    })),
  };
}

const state = {
  screen: "welcome", // welcome | apikey | studio
  studioView: "compose", // compose | preview | studio
  theme: loadTheme(),
  mood: "general",
  refineMood: "general",
  currentFps: 60,
  lastPoseScore: null,
  lastToolCalls: [],

  // Active animation data (full real 16-bone R15 SyncedAnimation)
  activeSessionId: null,
  solvedAnimation: null,
  rawAnimation: null,
  physicsReport: null,
  blockingPoses: null,
  viewMode: "physics", // physics | raw
  savedForCurrent: false,

  // Pose Studio blocking data
  studioPoses: [
    makeNeutralStudioPose(0, "Pose 1"),
    makeNeutralStudioPose(1.2, "Pose 2"),
  ],
  studioSelectedPoseIdx: 0,
  studioSelectedJoint: "LowerTorso",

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
  physicsOverrides: null,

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
  btnOpenLabWelcome: $("btn-open-lab-welcome"),

  // Model Settings
  apikeyForm: $("apikey-form"),
  setupModelSelect: $("setup-model-select"),
  btnRefreshModels: $("btn-refresh-models"),
  apikeyError: $("apikey-error"),
  btnSaveApiKey: $("btn-save-apikey"),

  // Sidebar
  btnModeCompose: $("btn-mode-compose"),
  btnModeStudio: $("btn-mode-studio"),
  btnModeLab: $("btn-mode-lab"),
  btnNewSession: $("btn-new-session"),
  savedList: $("saved-list"),
  savedCount: $("saved-count"),
  savedEmpty: $("saved-empty"),
  spMood: $("sp-mood"),
  spMass: $("sp-mass"),
  spGravity: $("sp-gravity"),
  spDrag: $("sp-drag"),
  spAerial: $("sp-aerial"),
  spBalance: $("sp-balance"),
  spFootlock: $("sp-footlock"),
  btnSidebarGuides: $("btn-sidebar-guides"),
  guidesState: $("guides-state"),
  btnManageKey: $("btn-manage-key"),
  sidebarKeyState: $("sidebar-key-state"),

  // Views inside Studio
  viewCompose: $("view-compose"),
  viewPreview: $("view-preview"),
  viewStudio: $("view-studio"),
  viewLab: $("view-lab"),

  // Physics Lab
  labCanvas: $("lab-canvas"),
  labViewport: $("lab-viewport"),
  labScenarioSelect: $("lab-scenario-select"),
  labScenarioCat: $("lab-scenario-cat"),
  labScenarioDesc: $("lab-scenario-desc"),
  labCamBtns: Array.from(document.querySelectorAll("[data-lab-cam]")),
  btnLabPlay: $("btn-lab-play"),
  btnLabRestart: $("btn-lab-restart"),
  labSpeedSelect: $("lab-speed-select"),
  labOvCom: $("lab-ov-com"),
  labOvVel: $("lab-ov-vel"),
  labOvOmega: $("lab-ov-omega"),
  labOvContacts: $("lab-ov-contacts"),
  labOvImpulses: $("lab-ov-impulses"),
  labOvCapsules: $("lab-ov-capsules"),
  labOvGhost: $("lab-ov-ghost"),
  labTabBtns: Array.from(document.querySelectorAll("[data-lab-tab]")),
  labCoordPanel: $("lab-coordinator-panel"),
  coordAStartPose: $("coord-a-start-pose"),
  coordAEndPose: $("coord-a-end-pose"),
  coordAMass: $("coord-a-mass"),
  coordAScale: $("coord-a-scale"),
  coordAMode: $("coord-a-mode"),
  coordAVy: $("coord-a-vy"),
  coordASx: $("coord-a-sx"),
  coordASz: $("coord-a-sz"),
  coordAEx: $("coord-a-ex"),
  coordAEz: $("coord-a-ez"),
  coordBStartPose: $("coord-b-start-pose"),
  coordBEndPose: $("coord-b-end-pose"),
  coordBMass: $("coord-b-mass"),
  coordBScale: $("coord-b-scale"),
  coordBMode: $("coord-b-mode"),
  coordBVy: $("coord-b-vy"),
  coordBSx: $("coord-b-sx"),
  coordBSz: $("coord-b-sz"),
  coordBEx: $("coord-b-ex"),
  coordBEz: $("coord-b-ez"),
  coordInteraction: $("coord-interaction"),
  coordDuration: $("coord-duration"),
  btnCoordSolve: $("btn-coord-solve"),
  btnCoordRecord: $("btn-coord-record"),
  btnCoordExport: $("btn-coord-export"),
  coordSummary: $("coord-summary"),
  labStatTime: $("lab-stat-time"),
  labStatContacts: $("lab-stat-contacts"),
  labStatPen: $("lab-stat-pen"),
  labStatEnergy: $("lab-stat-energy"),
  labStatDiss: $("lab-stat-diss"),
  labStatAngMom: $("lab-stat-angmom"),
  labStatArea: $("lab-stat-area"),
  labStatDrag: $("lab-stat-drag"),
  labStatSub: $("lab-stat-sub"),
  labStatOmega: $("lab-stat-omega"),
  btnLabRunTests: $("btn-lab-run-tests"),
  btnLabRecordOne: $("btn-lab-record-one"),
  btnLabRecordBatch: $("btn-lab-record-batch"),
  btnLabExportReport: $("btn-lab-export-report"),
  labRecordStatus: $("lab-record-status"),
  labAuditSection: $("lab-audit-section"),
  labAuditSummary: $("lab-audit-summary"),
  labFrSummary: $("lab-fr-summary"),
  labAuditTbody: $("lab-audit-tbody"),
  labGallerySection: $("lab-gallery-section"),
  labVideoGallery: $("lab-video-gallery"),

  // Compose
  promptTextarea: $("prompt-textarea"),
  speechStatus: $("speech-status"),
  speechStatusText: $("speech-status-text"),
  moodBtns: Array.from(document.querySelectorAll("[data-mood]")),
  moodPhysicsText: $("mood-physics-text"),
  composeDuration: $("compose-duration"),
  durationParsed: $("duration-parsed"),
  composeFps: $("compose-fps"),
  composeFpsCustom: $("compose-fps-custom"),
  btnSpeak: $("btn-speak"),
  speakLabel: $("speak-label"),
  btnGenerate: $("btn-generate"),
  generateLabel: $("generate-label"),
  composeStatus: $("compose-status"),

  // Preview Header & Three.js
  animTitleInput: $("anim-title-input"),
  metaMood: $("meta-mood"),
  metaDuration: $("meta-duration"),
  metaFrames: $("meta-frames"),
  metaSource: $("meta-source"),
  camBtns: Array.from(document.querySelectorAll("[data-cam]")),
  btnEditInStudio: $("btn-edit-in-studio"),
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
  statMass: $("stat-mass"),
  statImpact: $("stat-impact"),
  statDrag: $("stat-drag"),
  statSpeed: $("stat-speed"),
  statSlide: $("stat-slide"),
  statAir: $("stat-air"),

  // AutoPhysics V4.5 tuning drawer
  btnPhysicsDrawer: $("btn-physics-drawer"),
  autophysicsDrawer: $("autophysics-drawer"),
  apMass: $("ap-mass"),
  apMassVal: $("ap-mass-val"),
  apGravity: $("ap-gravity"),
  apGravityVal: $("ap-gravity-val"),
  apDrag: $("ap-drag"),
  apDragVal: $("ap-drag-val"),
  apAerial: $("ap-aerial"),
  apAerialVal: $("ap-aerial-val"),
  apBalance: $("ap-balance"),
  apBalanceVal: $("ap-balance-val"),
  apFootlock: $("ap-footlock"),
  apFootlockVal: $("ap-footlock-val"),
  apCushion: $("ap-cushion"),
  apCushionVal: $("ap-cushion-val"),
  apSpring: $("ap-spring"),
  apSpringVal: $("ap-spring-val"),
  apLift: $("ap-lift"),
  apLiftVal: $("ap-lift-val"),
  apWind: $("ap-wind"),
  apWindVal: $("ap-wind-val"),
  apMomentum: $("ap-momentum"),
  btnApReset: $("btn-ap-reset"),
  btnApResolve: $("btn-ap-resolve"),

  // Pose Studio Mode
  studioAnimName: $("studio-anim-name"),
  studioPoseCount: $("studio-pose-count"),
  studioDurationMeta: $("studio-duration-meta"),
  studioScoreMeta: $("studio-score-meta"),
  studioFps: $("studio-fps"),
  studioFpsCustom: $("studio-fps-custom"),
  btnStudioValidate: $("btn-studio-validate"),
  btnStudioSolve: $("btn-studio-solve"),
  studioViewport: $("studio-viewport"),
  btnStudioAddPose: $("btn-studio-add-pose"),
  btnStudioDupPose: $("btn-studio-dup-pose"),
  btnStudioDelPose: $("btn-studio-del-pose"),
  studioPoseList: $("studio-pose-list"),
  studioNotice: $("studio-notice"),
  studioActivePoseLabel: $("studio-active-pose-label"),
  studioPoseTime: $("studio-pose-time"),
  studioMood: $("studio-mood"),
  studioPoseAirborne: $("studio-pose-airborne"),
  studioPoseLFoot: $("studio-pose-lfoot"),
  studioPoseRFoot: $("studio-pose-rfoot"),
  studioJointSelect: $("studio-joint-select"),
  studioRx: $("studio-rx"),
  studioRxVal: $("studio-rx-val"),
  studioRy: $("studio-ry"),
  studioRyVal: $("studio-ry-val"),
  studioRz: $("studio-rz"),
  studioRzVal: $("studio-rz-val"),
  studioPosControls: $("studio-pos-controls"),
  studioPx: $("studio-px"),
  studioPxVal: $("studio-px-val"),
  studioPy: $("studio-py"),
  studioPyVal: $("studio-py-val"),
  studioPz: $("studio-pz"),
  studioPzVal: $("studio-pz-val"),
  btnStudioMirror: $("btn-studio-mirror"),
  btnStudioResetJoint: $("btn-studio-reset-joint"),
  btnStudioResetPose: $("btn-studio-reset-pose"),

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

function getModel() {
  try {
    const saved = (localStorage.getItem(MODEL_STORAGE) || DEFAULT_MODEL).trim();
    return isAllowedModelId(saved) ? saved : DEFAULT_MODEL;
  } catch {
    return DEFAULT_MODEL;
  }
}

function saveModel(model) {
  const safeModel = isAllowedModelId(model) ? model.trim() : DEFAULT_MODEL;
  try {
    localStorage.setItem(MODEL_STORAGE, safeModel);
  } catch {
    // Ignore storage errors in restricted environments
  }
  updateKeyBadges();
}

function ensureModelOption(modelId) {
  if (!dom.setupModelSelect || !isAllowedModelId(modelId)) return;
  const exists = Array.from(dom.setupModelSelect.options).some((opt) => opt.value === modelId);
  if (!exists) {
    const opt = document.createElement("option");
    opt.value = modelId;
    opt.textContent = modelId;
    dom.setupModelSelect.appendChild(opt);
  }
  dom.setupModelSelect.value = modelId;
}

async function refreshLiveModels() {
  dom.btnRefreshModels.disabled = true;
  dom.btnRefreshModels.textContent = "Loading…";
  showNotice(dom.apikeyError, "", "");

  try {
    const res = await fetch("/api/gemini/models");
    const payload = await res.json().catch(() => ({}));
    if (!res.ok || payload.ok === false) {
      throw new Error(payload.error || `HTTP ${res.status}`);
    }

    const usable = Array.isArray(payload.models)
      ? payload.models.filter((m) => m && isAllowedModelId(m.id))
      : [];

    if (usable.length === 0) {
      throw new Error("No compatible text models were returned by the server.");
    }

    const geminiList = usable.filter((m) => m.id.startsWith("gemini-"));
    const gemmaList = usable.filter((m) => m.id.startsWith("gemma-"));
    const current = dom.setupModelSelect.value || getModel();

    dom.setupModelSelect.innerHTML = "";
    const addGroup = (label, items) => {
      if (!items.length) return;
      const og = document.createElement("optgroup");
      og.label = label;
      for (const item of items) {
        const opt = document.createElement("option");
        opt.value = item.id;
        opt.textContent = item.label;
        og.appendChild(opt);
      }
      dom.setupModelSelect.appendChild(og);
    };

    addGroup("Gemini Models (Live)", geminiList);
    addGroup("Gemma Open Models (Live)", gemmaList);

    if (Array.from(dom.setupModelSelect.options).some((o) => o.value === current)) {
      dom.setupModelSelect.value = current;
    }
    showNotice(dom.apikeyError, `Loaded ${usable.length} live Gemini & Gemma models from the server.`, "ok");
  } catch (err) {
    showNotice(dom.apikeyError, `Could not load live models: ${err.message}`, "error");
  } finally {
    dom.btnRefreshModels.disabled = false;
    dom.btnRefreshModels.textContent = "Refresh live list";
  }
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
  if (physicsLab) physicsLab.setTheme(isDark);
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
  if (dom.sidebarKeyState) {
    dom.sidebarKeyState.textContent = getModel();
  }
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

  const host = dom.threeCanvas.parentElement || dom.threeViewport;
  const w = Math.max(300, host.clientWidth || 800);
  const h = Math.max(260, host.clientHeight || 440);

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
  if (dom.studioViewport) resizeObserver.observe(dom.studioViewport);
}

function mountCanvasIn(container) {
  if (!container || !dom.threeCanvas) return;
  if (dom.threeCanvas.parentElement !== container) {
    container.insertBefore(dom.threeCanvas, container.firstChild);
  }
  resizeThreeViewport();
}

function resizeThreeViewport() {
  if (!renderer || !camera) return;
  const host = dom.threeCanvas.parentElement || dom.threeViewport;
  const w = Math.max(260, host.clientWidth || 640);
  const h = Math.max(240, host.clientHeight || 360);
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

function resolveFps(selectEl, customEl) {
  if (!selectEl) return 60;
  const v = selectEl.value;
  if (customEl) customEl.classList.toggle("hidden", v !== "custom");
  if (v === "custom") {
    const num = Math.round(Number(customEl?.value) || 90);
    return Math.max(12, Math.min(240, num));
  }
  const parsed = Math.round(Number(v) || 60);
  return Math.max(12, Math.min(240, parsed));
}

function syncFpsControls(fps) {
  const safe = Math.max(12, Math.min(240, Math.round(Number(fps) || 60)));
  state.currentFps = safe;
  const preset = ["30", "60", "120", "240"].includes(String(safe)) ? String(safe) : "custom";
  [
    [dom.composeFps, dom.composeFpsCustom],
    [dom.studioFps, dom.studioFpsCustom],
  ].forEach(([sel, inp]) => {
    if (!sel) return;
    sel.value = preset;
    if (inp) {
      inp.classList.toggle("hidden", preset !== "custom");
      if (preset === "custom") inp.value = String(safe);
    }
  });
}

async function draftPosesWithGemini({ prompt, mood, duration, existingPoses, onToolStatus }) {
  const model = getModel();
  const profile = MOOD_PROFILES[mood] || MOOD_PROFILES.general;

  const res = await fetch("/api/gemini/draft-poses", {
    method: "POST",
    headers: {
      "Content-Type": "application/json",
      Accept: "text/event-stream",
    },
    body: JSON.stringify({
      prompt,
      mood,
      moodLabel: profile.label,
      moodHint: profile.promptHint,
      duration,
      model,
      existingPoses: existingPoses || null,
      physicsOptions: { ...DEFAULT_PHYSICS_OPTIONS, ...profile.physics },
      stream: true,
    }),
  });

  if (!res.ok) {
    let detail = `HTTP ${res.status}`;
    try {
      const errJson = await res.json();
      if (errJson?.error) detail = errJson.error;
    } catch {
      // Keep HTTP status message
    }
    const err = new Error(detail);
    err.status = res.status;
    throw err;
  }

  let rawText = "";
  let usedModel = model;
  let toolCallsUsed = [];
  const contentType = res.headers.get("content-type") || "";

  if (contentType.includes("text/event-stream") && res.body) {
    const reader = res.body.getReader();
    const decoder = new TextDecoder();
    let buffer = "";
    while (true) {
      const { value, done } = await reader.read();
      if (done) break;
      buffer += decoder.decode(value, { stream: true });
      const blocks = buffer.split("\n\n");
      buffer = blocks.pop() || "";
      for (const block of blocks) {
        const line = block
          .split("\n")
          .find((l) => l.startsWith("data:"));
        if (!line) continue;
        const jsonStr = line.slice(5).trim();
        if (!jsonStr) continue;
        const evt = JSON.parse(jsonStr);
        if (evt.type === "tool" && evt.name && onToolStatus) {
          onToolStatus(`Using tool: ${String(evt.name).replace(/_/g, " ")}…`);
        } else if (evt.type === "error") {
          const err = new Error(evt.error || "Gemini API error.");
          err.status = evt.status || 500;
          throw err;
        } else if (evt.type === "done") {
          rawText = String(evt.text || "").trim();
          if (evt.model) usedModel = evt.model;
          if (Array.isArray(evt.toolCallsUsed)) toolCallsUsed = evt.toolCallsUsed;
        }
      }
    }
  } else {
    const payload = await res.json();
    if (!payload?.ok) {
      throw new Error(payload?.error || "Empty response from Gemini.");
    }
    rawText = String(payload.text || "").trim();
    if (payload.model) usedModel = payload.model;
    if (Array.isArray(payload.toolCallsUsed)) toolCallsUsed = payload.toolCallsUsed;
  }

  if (!rawText) throw new Error("Empty response from Gemini.");

  const stripped = rawText
    .replace(/^```json\s*/i, "")
    .replace(/^```\s*/i, "")
    .replace(/\s*```$/, "");

  const jsonStart = stripped.indexOf("{");
  const jsonEnd = stripped.lastIndexOf("}");
  const jsonCandidate =
    jsonStart >= 0 && jsonEnd > jsonStart ? stripped.slice(jsonStart, jsonEnd + 1) : stripped;

  const parsed = JSON.parse(jsonCandidate);
  const sanitized = sanitizeBlockingPoses(parsed.blockingPoses, duration);
  const repaired = repairBlockingPoses(sanitized, {
    ...DEFAULT_PHYSICS_OPTIONS,
    ...profile.physics,
    ...(state.physicsOverrides || {}),
  });

  return {
    name: typeof parsed.name === "string" && parsed.name.trim() ? parsed.name.trim().slice(0, 64) : "AI Motion",
    loop: typeof parsed.loop === "boolean" ? parsed.loop : false,
    blockingPoses: repaired.poses,
    model: usedModel,
    poseScore: repaired.score,
    poseFixes: repaired.fixes,
    toolCallsUsed,
  };
}

function renderMoodPhysicsInfo(moodKey = state.mood) {
  const profile = MOOD_PROFILES[moodKey] || MOOD_PROFILES.general;
  const p = { ...DEFAULT_PHYSICS_OPTIONS, ...profile.physics, ...(state.physicsOverrides || {}) };
  const massKg = Math.round(p.massKg ?? 72);
  const cd = Number(p.dragCoefficient ?? 0.95).toFixed(2);
  const cl = Number(p.liftCoefficient ?? 0.34).toFixed(2);
  if (dom.moodPhysicsText) {
    dom.moodPhysicsText.textContent =
      `${profile.label} physics · ${massKg} kg · ${Math.round(p.gravity)} st/s² · Cd ${cd} / CL ${cl} aero · ${profile.summary}`;
  }
  if (dom.spMood) {
    dom.spMood.textContent = profile.label;
    dom.spMass.textContent = `${massKg} kg`;
    dom.spGravity.textContent = `${Math.round(p.gravity)} st/s²`;
    dom.spDrag.textContent = `Cd ${cd}`;
    dom.spAerial.textContent = `${Math.round((p.aerialControl ?? 0.6) * 100)}%`;
    dom.spBalance.textContent = `${Math.round(p.balanceStrength * 100)}%`;
    dom.spFootlock.textContent = `${Math.round((p.footLockStrength ?? 0.96) * 100)}%`;
  }
}

function runPhysicsSolve({ name, duration, loop, mood, blockingPoses, source, customPhysics = null, fps = null }) {
  const profile = MOOD_PROFILES[mood] || MOOD_PROFILES.general;
  const safeFps = Math.max(12, Math.min(240, Math.round(Number(fps ?? state.currentFps) || 60)));
  state.currentFps = safeFps;
  const mergedPhysics = {
    ...DEFAULT_PHYSICS_OPTIONS,
    ...profile.physics,
    ...(customPhysics || state.physicsOverrides || {}),
  };
  const result = solvePhysicsAnimation({
    name,
    duration,
    loop,
    priority: mood === "stealth" || (mood === "general" && loop) ? "Movement" : "Action",
    source,
    fps: safeFps,
    bakeMode: "dense",
    blockingPoses,
    physics: mergedPhysics,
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

function syncAutoPhysicsSliders(opts) {
  if (!dom.apGravity) return;
  const p = opts || state.physicsReport?.options || DEFAULT_PHYSICS_OPTIONS;
  const massKg = Math.round(p.massKg ?? 72);
  dom.apMass.value = String(massKg);
  dom.apMassVal.textContent = `${massKg} kg`;
  const grav = Math.round(p.gravity ?? 35);
  dom.apGravity.value = String(grav);
  dom.apGravityVal.textContent = `${grav} st/s²`;
  const cd = Number(p.dragCoefficient ?? 0.95);
  dom.apDrag.value = String(cd.toFixed(2));
  dom.apDragVal.textContent = cd.toFixed(2);
  const aerPct = Math.round((p.aerialControl ?? 0.6) * 100);
  dom.apAerial.value = String(aerPct);
  dom.apAerialVal.textContent = `${aerPct}%`;
  const balPct = Math.round((p.balanceStrength ?? 0.76) * 100);
  dom.apBalance.value = String(balPct);
  dom.apBalanceVal.textContent = `${balPct}%`;
  const lockPct = Math.round((p.footLockStrength ?? 0.96) * 100);
  dom.apFootlock.value = String(lockPct);
  dom.apFootlockVal.textContent = `${lockPct}%`;
  const cushPct = Math.round((p.landingCushion ?? 0.78) * 100);
  dom.apCushion.value = String(cushPct);
  dom.apCushionVal.textContent = `${cushPct}%`;
  const spr = Math.round(p.secondaryStiffness ?? 190);
  dom.apSpring.value = String(spr);
  dom.apSpringVal.textContent = String(spr);
  if (dom.apLift) {
    const cl = Number(p.liftCoefficient ?? 0.34);
    dom.apLift.value = cl.toFixed(2);
    dom.apLiftVal.textContent = cl.toFixed(2);
  }
  if (dom.apWind) {
    const windZ = Math.round(Array.isArray(p.windVelocity) ? p.windVelocity[2] || 0 : 0);
    dom.apWind.value = String(windZ);
    dom.apWindVal.textContent = `${windZ} st/s`;
  }
  dom.apMomentum.checked = p.conserveAngularMomentum !== false;
}

function readAutoPhysicsFromDrawer() {
  const windZ = dom.apWind ? Number(dom.apWind.value) || 0 : 0;
  return {
    massKg: Number(dom.apMass.value) || 72,
    gravity: Number(dom.apGravity.value) || 35,
    dragCoefficient: Number(dom.apDrag.value),
    liftCoefficient: dom.apLift ? Number(dom.apLift.value) : 0.34,
    windVelocity: [0, 0, windZ],
    aerialControl: (Number(dom.apAerial.value) || 0) / 100,
    balanceStrength: (Number(dom.apBalance.value) || 0) / 100,
    footLockStrength: (Number(dom.apFootlock.value) || 0) / 100,
    landingCushion: (Number(dom.apCushion.value) || 0) / 100,
    secondaryStiffness: Number(dom.apSpring.value) || 190,
    conserveAngularMomentum: Boolean(dom.apMomentum.checked),
  };
}

async function handleGenerate(prompt, mood, duration, isRefine = false) {
  const trimmed = (prompt || "").trim();
  if (!trimmed) {
    showNotice(dom.composeStatus, "Please describe the animation you want to create.", "warn");
    dom.promptTextarea.focus();
    return;
  }

  const targetFps = resolveFps(dom.composeFps, dom.composeFpsCustom);
  syncFpsControls(targetFps);

  state.busy = true;
  dom.btnGenerate.disabled = true;
  dom.btnApplyRefine.disabled = true;
  dom.generateLabel.textContent = "Drafting…";
  showNotice(dom.composeStatus, "", "");
  showNotice(dom.previewNotice, "", "");

  if (isRefine) {
    dom.solvingLabel.textContent = "Refining poses with Gemini…";
    dom.solvingOverlay.classList.remove("hidden");
  }

  try {
    const draft = await draftPosesWithGemini({
      prompt: trimmed,
      mood,
      duration,
      existingPoses: isRefine ? state.blockingPoses : null,
      onToolStatus: (msg) => {
        dom.generateLabel.textContent = "Tool check…";
        if (isRefine) dom.solvingLabel.textContent = msg;
        else showNotice(dom.composeStatus, msg, "");
      },
    });

    state.lastPoseScore = draft.poseScore ?? null;
    state.lastToolCalls = draft.toolCallsUsed || [];

    // Always run real-world mood-calibrated physics on the AI-drafted poses
    dom.solvingLabel.textContent = `Solving ${MOOD_PROFILES[mood]?.label || ""} AeroPro physics @ ${targetFps} FPS…`;
    await new Promise((r) => setTimeout(r, 12));

    const toolNote = draft.toolCallsUsed?.length ? ` · ${draft.toolCallsUsed.length} tools` : "";
    const sourceLabel = `Gemini (${draft.model})${toolNote} + AutoPhysics V4.5 (${targetFps} FPS)`;

    if (!isRefine) state.physicsOverrides = null;
    runPhysicsSolve({
      name: isRefine ? state.solvedAnimation?.name || draft.name : draft.name,
      duration,
      loop: draft.loop,
      mood,
      blockingPoses: draft.blockingPoses,
      source: sourceLabel,
      fps: targetFps,
    });

    state.mood = mood;
    renderMoodPhysicsInfo(mood);
    openPreviewView();

    const fixCount = Number(draft.poseFixes) || 0;
    const fixNote = fixCount > 0 ? ` Auto-repaired ${fixCount} joint/floor issue(s).` : "";
    if (isRefine) {
      showNotice(dom.previewNotice, `Updated poses and re-solved AeroPro physics at ${targetFps} FPS.${fixNote}`, "ok");
    } else if (fixNote) {
      showNotice(dom.previewNotice, `Pose score ${draft.poseScore}/100.${fixNote}`, "ok");
    }

    dom.refineCard.classList.add("hidden");
  } catch (err) {
    const target = isRefine ? dom.previewNotice : dom.composeStatus;
    showNotice(
      target,
      `Could not generate poses from Gemini: ${err.message}.`,
      "error"
    );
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

function triggerViewEnter(el) {
  if (!el) return;
  el.classList.remove("view-enter");
  void el.offsetWidth;
  el.classList.add("view-enter");
}

function syncModeTabs() {
  const isStudio = state.studioView === "studio";
  const isLab = state.studioView === "lab";
  const isCompose = !isStudio && !isLab;
  dom.btnModeCompose?.classList.toggle("active", isCompose);
  dom.btnModeCompose?.setAttribute("aria-selected", String(isCompose));
  dom.btnModeStudio?.classList.toggle("active", isStudio);
  dom.btnModeStudio?.setAttribute("aria-selected", String(isStudio));
  dom.btnModeLab?.classList.toggle("active", isLab);
  dom.btnModeLab?.setAttribute("aria-selected", String(isLab));
}

function setScreen(screen) {
  state.screen = screen;
  dom.screenWelcome.classList.toggle("hidden", screen !== "welcome");
  dom.screenApiKey.classList.toggle("hidden", screen !== "apikey");
  dom.screenStudio.classList.toggle("hidden", screen !== "studio");
  dom.btnSidebarToggle.classList.toggle("hidden", screen !== "studio");

  if (screen === "welcome") triggerViewEnter(dom.screenWelcome);
  if (screen === "apikey") {
    ensureModelOption(getModel());
    dom.apikeyError.classList.add("hidden");
    updateKeyBadges();
    triggerViewEnter(dom.screenApiKey);
  }
  if (screen === "studio") {
    updateKeyBadges();
    renderSidebar();
    syncModeTabs();
    if (state.studioView === "preview") {
      ensureThreeScene();
      mountCanvasIn(dom.threeViewport);
    } else if (state.studioView === "studio") {
      ensureThreeScene();
      mountCanvasIn(dom.studioViewport);
    }
  }
}

function openComposeView() {
  state.studioView = "compose";
  dom.viewCompose.classList.remove("hidden");
  dom.viewPreview.classList.add("hidden");
  dom.viewStudio?.classList.add("hidden");
  dom.viewLab?.classList.add("hidden");
  dom.refineCard.classList.add("hidden");
  showNotice(dom.composeStatus, "", "");
  syncModeTabs();
  triggerViewEnter(dom.viewCompose);
  closeMobileSidebar();
}

function openPreviewView() {
  state.studioView = "preview";
  dom.viewCompose.classList.add("hidden");
  dom.viewStudio?.classList.add("hidden");
  dom.viewLab?.classList.add("hidden");
  dom.viewPreview.classList.remove("hidden");
  ensureThreeScene();
  mountCanvasIn(dom.threeViewport);
  applyCameraPreset(camera, controls, state.cameraPreset);
  syncModeTabs();
  syncPreviewUI();
  triggerViewEnter(dom.viewPreview);
  closeMobileSidebar();
}

function openStudioView(posesToLoad = null) {
  state.studioView = "studio";
  if (Array.isArray(posesToLoad) && posesToLoad.length >= 2) {
    state.studioPoses = posesToLoad.map((kf, idx) => ({
      time: Math.round(Number(kf.time || 0) * 100) / 100,
      name: kf.name || `Pose ${idx + 1}`,
      airborne: Boolean(kf.airborne),
      contacts: {
        LeftFoot: kf.contacts?.LeftFoot !== false && !kf.airborne,
        RightFoot: kf.contacts?.RightFoot !== false && !kf.airborne,
      },
      poses: R15_PART_NAMES.filter((j) => j !== "HumanoidRootPart").map((joint) => {
        const found = (kf.poses || []).find((p) => p.joint === joint);
        return {
          joint,
          position: found?.position ? [...found.position] : [0, 0, 0],
          rotationDeg: found?.rotationDeg ? [...found.rotationDeg] : [0, 0, 0],
        };
      }),
    }));
    state.studioSelectedPoseIdx = 0;
  }
  if (dom.studioMood) dom.studioMood.value = state.mood;
  syncFpsControls(state.currentFps);
  dom.viewCompose.classList.add("hidden");
  dom.viewPreview.classList.add("hidden");
  dom.viewLab?.classList.add("hidden");
  dom.viewStudio?.classList.remove("hidden");
  ensureThreeScene();
  mountCanvasIn(dom.studioViewport);
  physicsOverlay?.setVisible(false);
  applyCameraPreset(camera, controls, state.cameraPreset);
  syncModeTabs();
  renderStudioPoseList();
  syncStudioInspector();
  applySelectedStudioPoseToRig();
  triggerViewEnter(dom.viewStudio);
  closeMobileSidebar();
}

/* ---------- Deterministic Multi-Character Physics & Video Lab ---------- */
let physicsLab = null;
let labResizeObserver = null;
let lastLabAuditReport = null;
let lastLabAuditIsTwoChar = true;
let lastBakedCoord = null;
let labTab = "two_char"; // "two_char" | "coordinator" | "original"
let labBusy = false;

function getActiveLabList() {
  return labTab === "original" ? TEST_SCENARIOS : TWO_CHAR_SCENARIOS;
}

function populateCoordinatorPresets() {
  const selects = [
    [dom.coordAStartPose, "sprint_lean"],
    [dom.coordAEndPose, "push_extend"],
    [dom.coordBStartPose, "guard_stance"],
    [dom.coordBEndPose, "neutral"],
  ];
  for (const [el, defVal] of selects) {
    if (!el || el.options.length > 0) continue;
    for (const key of POSE_PRESET_KEYS) {
      const opt = document.createElement("option");
      opt.value = key;
      opt.textContent = POSE_PRESETS[key]?.label || key;
      el.appendChild(opt);
    }
    el.value = defVal;
  }
}

function populateLabScenarios(forceRebuild = false) {
  if (!dom.labScenarioSelect) return;
  if (!forceRebuild && dom.labScenarioSelect.options.length > 0) return;
  dom.labScenarioSelect.textContent = "";
  const list = getActiveLabList();
  const groups = new Map();
  for (const sc of list) {
    if (!groups.has(sc.category)) groups.set(sc.category, []);
    groups.get(sc.category).push(sc);
  }
  for (const [cat, items] of groups.entries()) {
    const og = document.createElement("optgroup");
    og.label = cat;
    for (const sc of items) {
      const opt = document.createElement("option");
      opt.value = String(sc.id);
      opt.textContent = `#${String(sc.id).padStart(2, "0")} — ${sc.title}`;
      og.appendChild(opt);
    }
    dom.labScenarioSelect.appendChild(og);
  }
}

function getSelectedLabScenario() {
  const list = getActiveLabList();
  const defaultSc = labTab === "original" ? TEST_SCENARIOS[10] : TWO_CHAR_SCENARIOS[6];
  const id = Number(dom.labScenarioSelect?.value || defaultSc.id);
  return list.find((s) => s.id === id) || defaultSc;
}

function updateLabScenarioHeader(sc) {
  if (!sc) return;
  if (dom.labScenarioCat) dom.labScenarioCat.textContent = sc.category;
  if (dom.labScenarioDesc) dom.labScenarioDesc.textContent = `${sc.duration.toFixed(1)}s deterministic simulation · ${sc.notes || "Rigid-body + capsule solver"}`;
}

function readCoordinatorConfig() {
  const num = (el, fallback) => {
    const v = Number(el?.value);
    return Number.isFinite(v) ? v : fallback;
  };
  const modeA = dom.coordAMode?.value || "ground";
  const modeB = dom.coordBMode?.value || "ground";
  const scaleA = num(dom.coordAScale, 1.0);
  const scaleB = num(dom.coordBScale, 0.92);
  const vyA = num(dom.coordAVy, 0);
  const vyB = num(dom.coordBVy, 0);
  return {
    duration: num(dom.coordDuration, 2.2),
    interaction: dom.coordInteraction?.value || "collision",
    charA: {
      label: "Character A",
      startPose: dom.coordAStartPose?.value || "sprint_lean",
      endPose: dom.coordAEndPose?.value || "push_extend",
      massKg: num(dom.coordAMass, 75),
      bodyScale: scaleA,
      mode: modeA,
      launchVy: vyA,
      startPos: [num(dom.coordASx, -5), modeA === "airborne" ? 4.5 : 2.25 * scaleA, num(dom.coordASz, 0)],
      endPos: [num(dom.coordAEx, 4), modeA === "airborne" ? 4.5 : 2.25 * scaleA, num(dom.coordAEz, 0)],
    },
    charB: {
      label: "Character B",
      startPose: dom.coordBStartPose?.value || "guard_stance",
      endPose: dom.coordBEndPose?.value || "neutral",
      massKg: num(dom.coordBMass, 65),
      bodyScale: scaleB,
      mode: modeB,
      launchVy: vyB,
      startPos: [num(dom.coordBSx, 5), modeB === "airborne" ? 4.5 : 2.25 * scaleB, num(dom.coordBSz, 0)],
      endPos: [num(dom.coordBEx, -4), modeB === "airborne" ? 4.5 : 2.25 * scaleB, num(dom.coordBEz, 0)],
    },
  };
}

function solveAndLoadCoordinator() {
  const lab = ensurePhysicsLab();
  if (!lab) return;
  const cfg = readCoordinatorConfig();
  const baked = coordinateTwoCharacterInteraction(cfg);
  lastBakedCoord = baked;
  lab.loadBakedInteraction(baked);
  if (dom.btnLabPlay) dom.btnLabPlay.textContent = "Pause";
  if (dom.labScenarioCat) dom.labScenarioCat.textContent = "Two-Char Coordinator";
  if (dom.labScenarioDesc) dom.labScenarioDesc.textContent = `${cfg.interaction} · Before (ghost) vs After (coupled) playback`;
  if (dom.coordSummary) {
    const p = baked.prediction;
    const s = baked.summary;
    const contactTxt = s.firstContactTime !== null ? `${s.firstContactTime.toFixed(2)}s (${s.totalContacts} events)` : "none";
    dom.coordSummary.textContent =
      `Predicted approach: ${p.willLikelyInteract ? "CONTACT" : "MISS"} @ ${p.tClosest.toFixed(2)}s (min d=${p.minDistanceStuds.toFixed(2)}st) · ` +
      `Actual contact: ${contactTxt} · Peak J=${s.peakImpulseNs} N·s · Max pen=${s.maxPenetrationStuds}st · ` +
      `Deviation A=${s.maxDeviationAStuds}st / B=${s.maxDeviationBStuds}st · Dissipated=${s.energyDissipatedJ} J`;
    dom.coordSummary.classList.remove("hidden");
  }
  setLabStatus(`Solved ${cfg.interaction} interaction (${baked.summary.frameCount} baked frames at ${baked.summary.sampleFps} FPS).`);
}

function switchLabTab(nextTab) {
  labTab = nextTab;
  dom.labTabBtns.forEach((btn) => {
    const active = btn.dataset.labTab === nextTab;
    btn.classList.toggle("active", active);
    btn.setAttribute("aria-selected", String(active));
  });
  const isCoord = nextTab === "coordinator";
  dom.labCoordPanel?.classList.toggle("hidden", !isCoord);
  if (dom.labScenarioSelect) dom.labScenarioSelect.classList.toggle("hidden", isCoord);
  if (dom.btnLabRunTests) {
    dom.btnLabRunTests.textContent = nextTab === "original" ? "Run All 30 Tests" : "Run All 20 Two-Char Tests";
  }
  const lab = ensurePhysicsLab();
  if (!lab) return;
  if (isCoord) {
    populateCoordinatorPresets();
    if (lastBakedCoord) {
      lab.loadBakedInteraction(lastBakedCoord);
    } else {
      solveAndLoadCoordinator();
    }
  } else {
    populateLabScenarios(true);
    const sc = nextTab === "original" ? TEST_SCENARIOS[10] : TWO_CHAR_SCENARIOS[6];
    if (dom.labScenarioSelect) dom.labScenarioSelect.value = String(sc.id);
    updateLabScenarioHeader(sc);
    lab.loadScenario(sc, nextTab === "two_char");
  }
  if (dom.btnLabPlay) dom.btnLabPlay.textContent = "Pause";
}

function onLabTelemetry(t) {
  if (dom.labStatTime) dom.labStatTime.textContent = `${t.time.toFixed(2)} / ${t.duration.toFixed(2)}s`;
  if (dom.labStatContacts) dom.labStatContacts.textContent = String(t.contacts);
  if (dom.labStatPen) dom.labStatPen.textContent = `${t.maxPenetration.toFixed(3)} st`;
  if (dom.labStatEnergy) dom.labStatEnergy.textContent = `${Math.round(t.energyJ)} J`;
  if (dom.labStatDiss) dom.labStatDiss.textContent = `${Math.round(t.dissipatedJ)} J`;
  if (dom.labStatAngMom) dom.labStatAngMom.textContent = `${t.angMomMag.toFixed(1)} N·m·s`;
  if (dom.labStatArea) dom.labStatArea.textContent = `${t.areaM2.toFixed(2)} m²`;
  if (dom.labStatDrag) dom.labStatDrag.textContent = `${t.dragN.toFixed(1)} N`;
  if (dom.labStatSub) dom.labStatSub.textContent = String(t.substeps);
  if (dom.labStatOmega) dom.labStatOmega.textContent = `${t.omegaMag.toFixed(1)} rad/s`;
}

function ensurePhysicsLab() {
  if (physicsLab || !dom.labCanvas) return physicsLab;
  populateCoordinatorPresets();
  populateLabScenarios(true);
  physicsLab = new PhysicsVideoLab(dom.labCanvas, onLabTelemetry);
  physicsLab.setTheme(state.theme === "dark");
  const initialSc = physicsLab.activeScenario || TWO_CHAR_SCENARIOS[6];
  if (dom.labScenarioSelect) dom.labScenarioSelect.value = String(initialSc.id);
  updateLabScenarioHeader(initialSc);
  if (dom.labViewport && !labResizeObserver) {
    labResizeObserver = new ResizeObserver(() => physicsLab?.resize());
    labResizeObserver.observe(dom.labViewport);
  }
  return physicsLab;
}

function openLabView() {
  state.studioView = "lab";
  dom.viewCompose.classList.add("hidden");
  dom.viewPreview.classList.add("hidden");
  dom.viewStudio?.classList.add("hidden");
  dom.viewLab?.classList.remove("hidden");
  const lab = ensurePhysicsLab();
  if (lab) {
    lab.setTheme(state.theme === "dark");
    lab.resize();
    lab.lastFrameMs = performance.now();
  }
  syncModeTabs();
  triggerViewEnter(dom.viewLab);
  closeMobileSidebar();
}

function setLabStatus(msg, show = true) {
  if (!dom.labRecordStatus) return;
  dom.labRecordStatus.textContent = msg;
  dom.labRecordStatus.classList.toggle("hidden", !show || !msg);
}

function renderLabAuditReport(report, isTwoChar = false) {
  lastLabAuditReport = report;
  lastLabAuditIsTwoChar = isTwoChar;
  if (!dom.labAuditSection || !dom.labAuditTbody) return;
  dom.labAuditSection.classList.remove("hidden");
  const total = report.results.length;
  const passed = report.passed ?? report.results.filter((r) => r.passed).length;
  const heading = dom.labAuditSection.querySelector("h2");
  if (heading) {
    heading.textContent = isTwoChar
      ? "Two-Character Interaction Audit (20 Scenarios + Frame-Rate Independence)"
      : "Verification Audit (30 Scenarios + Frame-Rate Independence)";
  }
  if (dom.labAuditSummary) {
    dom.labAuditSummary.textContent = `${passed} / ${total} PASSED`;
    dom.labAuditSummary.classList.toggle("has-fail", passed < total);
  }
  const fr = report.frameRateAudit;
  if (dom.labFrSummary && fr) {
    const status = fr.passed ? "PASS" : "CHECK";
    dom.labFrSummary.textContent = `${fr.title || "Frame-Rate Independence (30 / 60 / 120 Hz)"}: ${status} · Max CoM divergence = ${Number(fr.maxComDiffStuds || 0).toFixed(4)} studs`;
  }
  dom.labAuditTbody.textContent = "";
  const list = isTwoChar ? TWO_CHAR_SCENARIOS : TEST_SCENARIOS;
  for (const r of report.results) {
    const tr = document.createElement("tr");

    const tdId = document.createElement("td");
    tdId.textContent = `#${String(r.id).padStart(2, "0")}`;
    tr.appendChild(tdId);

    const tdTitle = document.createElement("td");
    const titleBtn = document.createElement("button");
    titleBtn.type = "button";
    titleBtn.className = "btn btn-ghost btn-sm";
    titleBtn.style.padding = "2px 6px";
    titleBtn.style.textAlign = "left";
    titleBtn.style.whiteSpace = "normal";
    titleBtn.textContent = r.title;
    titleBtn.addEventListener("click", () => {
      const targetTab = isTwoChar ? "two_char" : "original";
      if (labTab !== targetTab) switchLabTab(targetTab);
      const sc = list.find((s) => s.id === r.id);
      if (!sc) return;
      const lab = ensurePhysicsLab();
      if (dom.labScenarioSelect) dom.labScenarioSelect.value = String(sc.id);
      updateLabScenarioHeader(sc);
      lab?.loadScenario(sc, isTwoChar);
      if (dom.btnLabPlay) dom.btnLabPlay.textContent = "Pause";
    });
    tdTitle.appendChild(titleBtn);
    tr.appendChild(tdTitle);

    const tdCat = document.createElement("td");
    tdCat.textContent = r.category;
    tr.appendChild(tdCat);

    const tdStatus = document.createElement("td");
    const badge = document.createElement("span");
    badge.className = `lab-status-badge ${r.passed ? "pass" : "fail"}`;
    badge.textContent = r.passed ? "PASS" : "FAIL";
    tdStatus.appendChild(badge);
    tr.appendChild(tdStatus);

    const tdMetrics = document.createElement("td");
    tdMetrics.className = "lab-metrics-cell";
    const m = r.metrics || {};
    const metricParts = [
      `maxPen=${Number(m.maxPenetrationStuds ?? 0).toFixed(3)}st`,
      `jointViol=${Number(m.maxJointViolationDeg ?? 0).toFixed(2)}°`,
      `contacts=${m.totalContactEvents ?? 0}`,
      `diss=${Math.round(m.energyDissipatedJ ?? 0)}J`,
      `subMax=${m.substepsMax ?? 1}`,
    ];
    if (isTwoChar) {
      metricParts.push(`Jmax=${Number(m.peakImpulseNs ?? 0).toFixed(1)}N·s`);
      metricParts.push(`devA=${Number(m.maxDeviationA ?? 0).toFixed(2)}st`);
      metricParts.push(`devB=${Number(m.maxDeviationB ?? 0).toFixed(2)}st`);
      if (m.constraintStretchMax > 0) metricParts.push(`stretch=${Number(m.constraintStretchMax).toFixed(2)}st`);
    }
    if (m.linMomRelDriftPct !== undefined && m.linMomRelDriftPct > 0) metricParts.push(`ΔP=${Number(m.linMomRelDriftPct).toFixed(3)}%`);
    if (m.angMomRelDriftPct !== undefined && m.angMomRelDriftPct > 0) metricParts.push(`ΔL=${Number(m.angMomRelDriftPct).toFixed(3)}%`);
    if (m.maxAngMomDriftNms !== undefined && m.maxAngMomDriftNms > 0) metricParts.push(`ΔL=${Number(m.maxAngMomDriftNms).toFixed(3)}`);
    if (m.maxLinMomDriftNs !== undefined && m.maxLinMomDriftNs > 0) metricParts.push(`ΔP=${Number(m.maxLinMomDriftNs).toFixed(3)}`);
    tdMetrics.textContent = metricParts.join(" · ");
    tr.appendChild(tdMetrics);

    const tdChecks = document.createElement("td");
    tdChecks.className = "lab-checks-cell";
    const checksText = (r.checks || [])
      .map((c) => `${c.pass ? "✓" : "✗"} ${c.name}: ${c.value}`)
      .join(" | ");
    tdChecks.textContent = checksText;
    if (r.energyNote) {
      const note = document.createElement("div");
      note.className = "lab-energy-note";
      note.textContent = r.energyNote;
      tdChecks.appendChild(note);
    }
    tr.appendChild(tdChecks);

    dom.labAuditTbody.appendChild(tr);
  }
}

function appendRecordedVideoCard(rec) {
  if (!dom.labGallerySection || !dom.labVideoGallery) return;
  dom.labGallerySection.classList.remove("hidden");

  const card = document.createElement("article");
  card.className = "lab-video-card";

  const head = document.createElement("div");
  head.className = "lab-video-card-head";

  const title = document.createElement("div");
  title.className = "lab-video-card-title";
  title.textContent = `#${String(rec.scenarioId).padStart(2, "0")} ${rec.title}`;
  head.appendChild(title);

  const badge = document.createElement("span");
  badge.className = `lab-status-badge ${rec.audit?.passed ? "pass" : "fail"}`;
  badge.textContent = `${rec.audit?.passed ? "PASS" : "FAIL"} · ${rec.videoSizeKb} KB`;
  head.appendChild(badge);
  card.appendChild(head);

  const meta = document.createElement("div");
  meta.className = "preview-meta";
  meta.textContent = `${rec.category} · ${rec.mimeType}`;
  card.appendChild(meta);

  const video = document.createElement("video");
  video.controls = true;
  video.loop = true;
  video.playsInline = true;
  video.muted = true;
  video.src = rec.videoUrl;
  card.appendChild(video);

  if (Array.isArray(rec.snapshots) && rec.snapshots.length > 0) {
    const row = document.createElement("div");
    row.className = "lab-snap-row";
    for (const snap of rec.snapshots) {
      const item = document.createElement("div");
      item.className = "lab-snap-item";
      const img = document.createElement("img");
      img.src = snap.dataUrl;
      img.alt = `${rec.title} at ${snap.time}s`;
      const cap = document.createElement("span");
      cap.textContent = `${snap.time.toFixed(2)}s`;
      item.appendChild(img);
      item.appendChild(cap);
      row.appendChild(item);
    }
    card.appendChild(row);
  }

  const dlRow = document.createElement("div");
  const dlLink = document.createElement("a");
  dlLink.href = rec.videoUrl;
  dlLink.download = `animai_scenario_${String(rec.scenarioId).padStart(2, "0")}.webm`;
  dlLink.className = "btn btn-secondary btn-sm";
  dlLink.textContent = "Download .webm";
  dlRow.appendChild(dlLink);
  card.appendChild(dlRow);

  dom.labVideoGallery.prepend(card);
}

async function runLabVideoBatch(scenarios, isTwoChar = false) {
  if (labBusy) return;
  const lab = ensurePhysicsLab();
  if (!lab) return;
  labBusy = true;
  try {
    for (let i = 0; i < scenarios.length; i++) {
      const sc = scenarios[i];
      if (dom.labScenarioSelect) dom.labScenarioSelect.value = String(sc.id);
      updateLabScenarioHeader(sc);
      setLabStatus(`Recording ${i + 1}/${scenarios.length}: #${String(sc.id).padStart(2, "0")} ${sc.title} (0%)…`);
      const rec = await lab.recordScenarioVideo(sc, (frac) => {
        setLabStatus(`Recording ${i + 1}/${scenarios.length}: #${String(sc.id).padStart(2, "0")} ${sc.title} (${Math.round(frac * 100)}%)…`);
      }, isTwoChar);
      appendRecordedVideoCard(rec);
    }
    setLabStatus(`Finished recording ${scenarios.length} real WebM simulation video${scenarios.length === 1 ? "" : "s"}.`);
    lab.playing = true;
    if (dom.btnLabPlay) dom.btnLabPlay.textContent = "Pause";
  } catch (err) {
    setLabStatus(`Recording failed: ${err?.message || err}`);
  } finally {
    labBusy = false;
  }
}

function syncPreviewUI() {
  const anim = getActiveAnimation();
  if (!anim) return;

  const moodLabel = MOOD_PROFILES[state.mood]?.label || "General";
  const fpsUsed = state.physicsReport?.fps || state.currentFps;
  dom.animTitleInput.value = anim.name;
  dom.metaMood.textContent = moodLabel;
  dom.metaDuration.textContent = `${anim.duration.toFixed(2)}s`;
  dom.metaFrames.textContent = `${anim.keyframes.length} frames · ${fpsUsed} FPS`;
  const scoreSuffix = typeof state.lastPoseScore === "number" ? ` · Pose ${state.lastPoseScore}/100` : "";
  dom.metaSource.textContent = `${anim.source || "AutoPhysics V4.5"}${scoreSuffix}`;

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

  // Real physics report metrics (AnimAi-AutoPhysics-V4.5-AeroPro)
  const rep = state.physicsReport;
  const aero = rep?.aerodynamics;
  const zmpPct = rep?.momentum?.zmpStabilityPct;
  dom.statZmp.textContent =
    typeof zmpPct === "number"
      ? `${zmpPct.toFixed(0)}%`
      : zmpPct === null
        ? "Airborne"
        : "—";
  dom.statZmp.title = "Percentage of grounded stance frames with Zero-Moment Point inside the support polygon";

  const massKg = aero?.effectiveMassKg ?? rep?.options?.massKg;
  if (dom.statMass) {
    dom.statMass.textContent = typeof massKg === "number" ? `${Math.round(massKg)} kg` : "—";
    dom.statMass.title = typeof aero?.weightNewtons === "number"
      ? `Character weight: ${aero.weightNewtons.toFixed(0)} N (${Math.round(massKg)} kg at ${(rep?.gravity * 0.28).toFixed(2)} m/s²)`
      : "Effective character body mass";
  }

  if (dom.statImpact) {
    const grfBw = rep?.momentum?.peakGrfBw;
    const grfN = rep?.momentum?.peakGrfNewtons;
    dom.statImpact.textContent = typeof grfBw === "number" ? `${grfBw.toFixed(2)}× BW` : "—";
    dom.statImpact.title = typeof grfN === "number"
      ? `Peak Ground Reaction Force: ${Math.round(grfN)} N (${grfBw.toFixed(2)}× bodyweight)`
      : "Peak Ground Reaction Force measured in multiples of character bodyweight";
  }

  if (dom.statDrag) {
    const dragN = aero?.peakDragNewtons;
    const liftN = aero?.peakLiftNewtons ?? 0;
    const magN = aero?.peakMagnusNewtons ?? 0;
    dom.statDrag.textContent = typeof dragN === "number" ? `${dragN.toFixed(1)} N` : "—";
    dom.statDrag.title = aero
      ? `AeroPro · Drag ${aero.peakDragNewtons.toFixed(1)} N · Lift ${liftN.toFixed(1)} N · Magnus ${magN.toFixed(1)} N · q ${(aero.peakDynamicPressurePa ?? 0).toFixed(1)} Pa · v_term ${(aero.terminalVelocityMs ?? 0).toFixed(1)} m/s`
      : "Peak aerodynamic drag force opposing motion";
  }

  dom.statSpeed.textContent =
    typeof rep?.momentum?.peakLinearSpeed === "number"
      ? `${rep.momentum.peakLinearSpeed.toFixed(1)} st/s`
      : "—";
  dom.statSlide.textContent =
    typeof rep?.footSlideStuds?.maxStuds === "number"
      ? `${rep.footSlideStuds.maxStuds.toFixed(2)} st`
      : "—";
  dom.statSlide.title = "Maximum horizontal slip of a planted foot during grounded contact frames";

  const airFrames = rep?.momentum?.airborneFrames ?? 0;
  const hangSec = aero?.hangTimeSec;
  dom.statAir.textContent = typeof hangSec === "number" && hangSec > 0
    ? `${airFrames} (${hangSec.toFixed(2)}s)`
    : String(airFrames);
  dom.statAir.title = aero
    ? `Airborne frames · peak altitude ${aero.peakAltitudeStuds.toFixed(2)} studs · spin speedup ${aero.peakSpinRatio.toFixed(2)}×`
    : "Frames spent airborne";

  syncAutoPhysicsSliders(rep?.options);

  // Subtle pulse on physics telemetry strip to confirm live re-solve
  const strip = document.querySelector(".physics-strip");
  if (strip) {
    strip.classList.remove("metric-flash");
    void strip.offsetWidth;
    strip.classList.add("metric-flash");
  }

  // Toggle Approval vs Export panel
  dom.approvalCard.classList.toggle("hidden", state.savedForCurrent);
  dom.exportCard.classList.toggle("hidden", !state.savedForCurrent);

  updateTransportUI();
  renderSidebar();
}

let lastTimeLabel = "";
function updateTransportUI() {
  const anim = getActiveAnimation();
  if (!anim) return;
  const label = state.currentTime.toFixed(2);
  if (label !== lastTimeLabel) {
    lastTimeLabel = label;
    dom.timeNow.textContent = label;
  }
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

  renderMoodPhysicsInfo(state.mood);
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

/* ==========================================================================
   8b. Interactive Pose Studio Controller (Keyframe Blocking -> AutoPhysics)
   ========================================================================== */

function getSelectedStudioPose() {
  if (!state.studioPoses.length) state.studioPoses.push(makeNeutralStudioPose(0, "Pose 1"));
  state.studioSelectedPoseIdx = Math.max(0, Math.min(state.studioPoses.length - 1, state.studioSelectedPoseIdx));
  return state.studioPoses[state.studioSelectedPoseIdx];
}

function getJointEntry(poseObj, jointName) {
  let entry = poseObj.poses.find((p) => p.joint === jointName);
  if (!entry) {
    entry = { joint: jointName, position: [0, 0, 0], rotationDeg: [0, 0, 0] };
    poseObj.poses.push(entry);
  }
  return entry;
}

function getStudioDuration() {
  const maxT = state.studioPoses.reduce((m, p) => Math.max(m, Number(p.time) || 0), 0.25);
  return Math.max(0.25, Math.min(10, Math.round(maxT * 100) / 100));
}

function renderStudioPoseList() {
  if (!dom.studioPoseList) return;
  dom.studioPoseCount.textContent = `${state.studioPoses.length} poses`;
  dom.studioDurationMeta.textContent = `${getStudioDuration().toFixed(2)}s`;
  dom.studioPoseList.innerHTML = state.studioPoses
    .map((p, idx) => {
      const active = idx === state.studioSelectedPoseIdx ? " active" : "";
      const tag = p.airborne ? `<span class="pose-air-tag">Airborne</span>` : `<span>Grounded</span>`;
      return `
        <button type="button" class="pose-card${active}" data-studio-pose="${idx}" role="option" aria-selected="${idx === state.studioSelectedPoseIdx}">
          <strong>${escapeHtml(p.name || `Pose ${idx + 1}`)}</strong>
          <span class="tabular">${Number(p.time || 0).toFixed(2)}s · ${tag}</span>
        </button>
      `;
    })
    .join("");
}

function syncStudioInspector() {
  const pose = getSelectedStudioPose();
  const jointName = dom.studioJointSelect?.value || state.studioSelectedJoint || "LowerTorso";
  state.studioSelectedJoint = jointName;
  const entry = getJointEntry(pose, jointName);

  dom.studioActivePoseLabel.textContent = pose.name || `Pose ${state.studioSelectedPoseIdx + 1}`;
  dom.studioPoseTime.value = String(Number(pose.time || 0).toFixed(2));
  dom.studioPoseAirborne.checked = Boolean(pose.airborne);
  dom.studioPoseLFoot.checked = !pose.airborne && pose.contacts?.LeftFoot !== false;
  dom.studioPoseRFoot.checked = !pose.airborne && pose.contacts?.RightFoot !== false;

  const [rx, ry, rz] = entry.rotationDeg || [0, 0, 0];
  dom.studioRx.value = String(Math.round(rx));
  dom.studioRxVal.textContent = `${Math.round(rx)}°`;
  dom.studioRy.value = String(Math.round(ry));
  dom.studioRyVal.textContent = `${Math.round(ry)}°`;
  dom.studioRz.value = String(Math.round(rz));
  dom.studioRzVal.textContent = `${Math.round(rz)}°`;

  const isRoot = jointName === "LowerTorso";
  dom.studioPosControls.classList.toggle("hidden", !isRoot);
  if (isRoot) {
    const [px, py, pz] = entry.position || [0, 0, 0];
    dom.studioPx.value = String(px);
    dom.studioPxVal.textContent = Number(px).toFixed(2);
    dom.studioPy.value = String(py);
    dom.studioPyVal.textContent = Number(py).toFixed(2);
    dom.studioPz.value = String(pz);
    dom.studioPzVal.textContent = Number(pz).toFixed(2);
  }
}

function applySelectedStudioPoseToRig() {
  if (!rig) return;
  const pose = getSelectedStudioPose();
  const joints = {};
  for (const j of R15_PART_NAMES) {
    if (j === "HumanoidRootPart") {
      joints[j] = { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
      continue;
    }
    const e = pose.poses.find((p) => p.joint === j);
    joints[j] = {
      position: e?.position ? [...e.position] : [0, 0, 0],
      quaternion: e?.rotationDeg ? eulerDegToQuat(e.rotationDeg, "XYZ") : [0, 0, 0, 1],
    };
  }
  rig.applySampledPose({ joints, wrappedTime: pose.time || 0 });
}

function mutateSelectedJoint(field, value) {
  const pose = getSelectedStudioPose();
  const entry = getJointEntry(pose, state.studioSelectedJoint);
  const num = Number(value) || 0;
  if (field === "rx") {
    entry.rotationDeg[0] = num;
    dom.studioRxVal.textContent = `${Math.round(num)}°`;
  } else if (field === "ry") {
    entry.rotationDeg[1] = num;
    dom.studioRyVal.textContent = `${Math.round(num)}°`;
  } else if (field === "rz") {
    entry.rotationDeg[2] = num;
    dom.studioRzVal.textContent = `${Math.round(num)}°`;
  } else if (field === "px") {
    entry.position[0] = num;
    dom.studioPxVal.textContent = num.toFixed(2);
  } else if (field === "py") {
    entry.position[1] = num;
    dom.studioPyVal.textContent = num.toFixed(2);
  } else if (field === "pz") {
    entry.position[2] = num;
    dom.studioPzVal.textContent = num.toFixed(2);
  }
  applySelectedStudioPoseToRig();
}

function addStudioPose() {
  const last = state.studioPoses[state.studioPoses.length - 1];
  const nextTime = Math.min(10, Math.round(((last?.time || 0) + 0.4) * 100) / 100);
  const clone = last
    ? {
        time: nextTime,
        name: `Pose ${state.studioPoses.length + 1}`,
        airborne: Boolean(last.airborne),
        contacts: { ...(last.contacts || { LeftFoot: true, RightFoot: true }) },
        poses: last.poses.map((p) => ({
          joint: p.joint,
          position: [...p.position],
          rotationDeg: [...p.rotationDeg],
        })),
      }
    : makeNeutralStudioPose(nextTime, `Pose ${state.studioPoses.length + 1}`);
  state.studioPoses.push(clone);
  state.studioSelectedPoseIdx = state.studioPoses.length - 1;
  renderStudioPoseList();
  syncStudioInspector();
  applySelectedStudioPoseToRig();
}

function duplicateStudioPose() {
  const src = getSelectedStudioPose();
  const copy = {
    time: Math.min(10, Math.round(((src.time || 0) + 0.25) * 100) / 100),
    name: `${src.name || "Pose"} copy`.slice(0, 28),
    airborne: Boolean(src.airborne),
    contacts: { ...(src.contacts || { LeftFoot: true, RightFoot: true }) },
    poses: src.poses.map((p) => ({
      joint: p.joint,
      position: [...p.position],
      rotationDeg: [...p.rotationDeg],
    })),
  };
  state.studioPoses.splice(state.studioSelectedPoseIdx + 1, 0, copy);
  state.studioPoses.sort((a, b) => a.time - b.time);
  state.studioSelectedPoseIdx = state.studioPoses.indexOf(copy);
  renderStudioPoseList();
  syncStudioInspector();
  applySelectedStudioPoseToRig();
}

function deleteStudioPose() {
  if (state.studioPoses.length <= 2) {
    showNotice(dom.studioNotice, "Keep at least 2 key poses so the physics solver can build in-betweens.", "warn");
    return;
  }
  state.studioPoses.splice(state.studioSelectedPoseIdx, 1);
  state.studioSelectedPoseIdx = Math.max(0, state.studioSelectedPoseIdx - 1);
  renderStudioPoseList();
  syncStudioInspector();
  applySelectedStudioPoseToRig();
}

function mirrorStudioPose() {
  const pose = getSelectedStudioPose();
  const pairs = [
    ["LeftUpperArm", "RightUpperArm"],
    ["LeftLowerArm", "RightLowerArm"],
    ["LeftHand", "RightHand"],
    ["LeftUpperLeg", "RightUpperLeg"],
    ["LeftLowerLeg", "RightLowerLeg"],
    ["LeftFoot", "RightFoot"],
  ];
  for (const [lName, rName] of pairs) {
    const l = getJointEntry(pose, lName);
    const r = getJointEntry(pose, rName);
    const lRot = [...l.rotationDeg];
    const rRot = [...r.rotationDeg];
    l.rotationDeg = [rRot[0], -rRot[1], -rRot[2]];
    r.rotationDeg = [lRot[0], -lRot[1], -lRot[2]];
  }
  for (const core of ["LowerTorso", "UpperTorso", "Head"]) {
    const e = getJointEntry(pose, core);
    e.rotationDeg = [e.rotationDeg[0], -e.rotationDeg[1], -e.rotationDeg[2]];
    if (core === "LowerTorso") e.position[0] = -e.position[0];
  }
  const tmpFoot = pose.contacts.LeftFoot;
  pose.contacts.LeftFoot = pose.contacts.RightFoot;
  pose.contacts.RightFoot = tmpFoot;
  syncStudioInspector();
  applySelectedStudioPoseToRig();
  showToast("Mirrored pose left ↔ right");
}

function resetStudioJoint() {
  const pose = getSelectedStudioPose();
  const entry = getJointEntry(pose, state.studioSelectedJoint);
  entry.rotationDeg = [0, 0, 0];
  if (state.studioSelectedJoint === "LowerTorso") entry.position = [0, 0, 0];
  syncStudioInspector();
  applySelectedStudioPoseToRig();
}

function resetStudioPose() {
  const pose = getSelectedStudioPose();
  pose.airborne = false;
  pose.contacts = { LeftFoot: true, RightFoot: true };
  pose.poses = R15_PART_NAMES.filter((j) => j !== "HumanoidRootPart").map((joint) => ({
    joint,
    position: [0, 0, 0],
    rotationDeg: [0, 0, 0],
  }));
  renderStudioPoseList();
  syncStudioInspector();
  applySelectedStudioPoseToRig();
  showToast("Reset pose to neutral");
}

function validateStudioPoses() {
  const moodKey = dom.studioMood?.value || state.mood;
  const profile = MOOD_PROFILES[moodKey] || MOOD_PROFILES.general;
  const duration = getStudioDuration();
  const sorted = [...state.studioPoses].sort((a, b) => a.time - b.time);
  const report = executeValidateR15Poses({ blockingPoses: sorted }, duration, {
    ...DEFAULT_PHYSICS_OPTIONS,
    ...profile.physics,
  });
  dom.studioScoreMeta.textContent = `Score: ${report.score}/100`;
  if (!report.issues?.length) {
    showNotice(dom.studioNotice, `All ${sorted.length} poses look clean (${report.score}/100). Ready to solve physics in-betweens!`, "ok");
  } else {
    showNotice(dom.studioNotice, `Score ${report.score}/100 · ${report.issues.slice(0, 3).join(" | ")}`, "warn");
  }
}

function solveStudioInBetweens() {
  const moodKey = dom.studioMood?.value || state.mood;
  state.mood = moodKey;
  const fps = resolveFps(dom.studioFps, dom.studioFpsCustom);
  syncFpsControls(fps);
  const sorted = [...state.studioPoses].sort((a, b) => a.time - b.time);
  const duration = getStudioDuration();
  const sanitized = sanitizeBlockingPoses(sorted, duration);
  const profile = MOOD_PROFILES[moodKey] || MOOD_PROFILES.general;
  const repaired = repairBlockingPoses(sanitized, { ...DEFAULT_PHYSICS_OPTIONS, ...profile.physics });
  state.lastPoseScore = repaired.score;
  state.physicsOverrides = null;
  const title = dom.studioAnimName?.value?.trim() || "Custom Studio Motion";
  runPhysicsSolve({
    name: title,
    duration,
    loop: false,
    mood: moodKey,
    blockingPoses: repaired.poses,
    source: `Pose Studio + AutoPhysics V4.5 (${fps} FPS)`,
    fps,
  });
  renderMoodPhysicsInfo(moodKey);
  openPreviewView();
  const fixCount = Number(repaired.fixes) || 0;
  const fixNote = fixCount > 0 ? ` Auto-adjusted ${fixCount} limit(s).` : "";
  showNotice(dom.previewNotice, `Solved ${state.solvedAnimation.keyframes.length} AeroPro physics frames at ${fps} FPS.${fixNote}`, "ok");
}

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
  const fps = state.physicsReport?.fps || state.currentFps || 60;
  const fbxText = generateFbxAscii(anim, { name: anim.name, fps });
  const safeFile =
    anim.name.replace(/[^a-zA-Z0-9_-]+/g, "_").replace(/^_+|_+$/g, "") || "AnimAi_Animation";
  downloadBlob(`${safeFile}.fbx`, fbxText, "application/octet-stream");
  showToast(`Downloaded ${safeFile}.fbx (${fps} FPS)`);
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

  // Welcome screen -> Studio directly
  dom.btnGetStarted.addEventListener("click", () => {
    setScreen("studio");
    openComposeView();
  });

  // Model settings form
  dom.btnRefreshModels.addEventListener("click", refreshLiveModels);

  dom.apikeyForm.addEventListener("submit", (e) => {
    e.preventDefault();
    const model = dom.setupModelSelect.value || DEFAULT_MODEL;
    saveModel(model);
    setScreen("studio");
    openComposeView();
    showToast(`Model set to ${model}`);
  });

  dom.btnOpenLabWelcome?.addEventListener("click", () => {
    setScreen("studio");
    openLabView();
  });

  // Sidebar mode switch & actions
  dom.btnModeCompose?.addEventListener("click", () => {
    stopSpeech();
    openComposeView();
  });
  dom.btnModeStudio?.addEventListener("click", () => {
    stopSpeech();
    openStudioView();
  });
  dom.btnModeLab?.addEventListener("click", () => {
    stopSpeech();
    openLabView();
  });

  // Physics Lab sub-tabs & controls
  dom.labTabBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      switchLabTab(btn.dataset.labTab || "two_char");
    });
  });
  dom.btnCoordSolve?.addEventListener("click", solveAndLoadCoordinator);
  dom.btnCoordRecord?.addEventListener("click", async () => {
    if (labBusy) return;
    if (!lastBakedCoord) solveAndLoadCoordinator();
    const lab = ensurePhysicsLab();
    if (!lab || !lastBakedCoord) return;
    labBusy = true;
    try {
      setLabStatus("Recording Coordinator before/after comparison (.webm)…");
      const rec = await lab.recordBakedVideo(lastBakedCoord, (frac) => {
        setLabStatus(`Recording Coordinator comparison (${Math.round(frac * 100)}%)…`);
      });
      appendRecordedVideoCard(rec);
      setLabStatus("Finished recording Coordinator comparison video.");
      lab.playing = true;
      if (dom.btnLabPlay) dom.btnLabPlay.textContent = "Pause";
    } catch (err) {
      setLabStatus(`Recording failed: ${err?.message || err}`);
    } finally {
      labBusy = false;
    }
  });
  dom.btnCoordExport?.addEventListener("click", () => {
    if (!lastBakedCoord) solveAndLoadCoordinator();
    if (!lastBakedCoord) return;
    const blob = new Blob([JSON.stringify(lastBakedCoord, null, 2)], { type: "application/json" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `animai_two_char_${lastBakedCoord.config?.interaction || "interaction"}.json`;
    a.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  });
  dom.labScenarioSelect?.addEventListener("change", () => {
    const sc = getSelectedLabScenario();
    updateLabScenarioHeader(sc);
    const lab = ensurePhysicsLab();
    lab?.loadScenario(sc, labTab === "two_char");
    if (dom.btnLabPlay) dom.btnLabPlay.textContent = "Pause";
  });
  dom.labCamBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      dom.labCamBtns.forEach((b) => b.classList.toggle("active", b === btn));
      physicsLab?.setCameraMode(btn.dataset.labCam || "three_quarter");
    });
  });
  dom.btnLabPlay?.addEventListener("click", () => {
    const lab = ensurePhysicsLab();
    if (!lab) return;
    lab.playing = !lab.playing;
    lab.lastFrameMs = performance.now();
    dom.btnLabPlay.textContent = lab.playing ? "Pause" : "Play";
  });
  dom.btnLabRestart?.addEventListener("click", () => {
    const lab = ensurePhysicsLab();
    if (!lab) return;
    if (labTab === "coordinator" && lastBakedCoord) {
      lab.loadBakedInteraction(lastBakedCoord);
    } else {
      lab.loadScenario(getSelectedLabScenario(), labTab === "two_char");
    }
    if (dom.btnLabPlay) dom.btnLabPlay.textContent = "Pause";
  });
  dom.labSpeedSelect?.addEventListener("change", () => {
    if (physicsLab) physicsLab.speed = Number(dom.labSpeedSelect.value) || 1.0;
  });
  [
    [dom.labOvCom, "com"],
    [dom.labOvVel, "velocity"],
    [dom.labOvOmega, "omega"],
    [dom.labOvContacts, "contacts"],
    [dom.labOvImpulses, "impulses"],
    [dom.labOvCapsules, "capsules"],
    [dom.labOvGhost, "ghost"],
  ].forEach(([el, key]) => {
    el?.addEventListener("change", () => {
      if (physicsLab) physicsLab.overlays[key] = Boolean(el.checked);
    });
  });
  dom.btnLabRunTests?.addEventListener("click", () => {
    const isTwo = labTab !== "original";
    setLabStatus(isTwo
      ? "Running all 20 two-character scenarios + 30/60/120 Hz check…"
      : "Running all 30 deterministic scenarios + 30/60/120 Hz check…");
    setTimeout(() => {
      try {
        const report = isTwo ? runAllTwoCharScenarios() : runAllScenarios();
        renderLabAuditReport(report, isTwo);
        setLabStatus(`Audit complete: ${report.passed}/${report.total} passed.`);
      } catch (err) {
        setLabStatus(`Audit error: ${err?.message || err}`);
      }
    }, 20);
  });
  dom.btnLabRecordOne?.addEventListener("click", () => {
    if (labTab === "coordinator") {
      dom.btnCoordRecord?.click();
      return;
    }
    runLabVideoBatch([getSelectedLabScenario()], labTab === "two_char");
  });
  dom.btnLabRecordBatch?.addEventListener("click", () => {
    if (labTab === "original") {
      const featuredIds = [6, 10, 11, 17, 19, 25];
      const batch = featuredIds.map((id) => TEST_SCENARIOS.find((s) => s.id === id)).filter(Boolean);
      runLabVideoBatch(batch, false);
    } else {
      const featuredIds = [3, 4, 5, 7, 14, 16];
      const batch = featuredIds.map((id) => TWO_CHAR_SCENARIOS.find((s) => s.id === id)).filter(Boolean);
      runLabVideoBatch(batch, true);
    }
  });
  dom.btnLabExportReport?.addEventListener("click", () => {
    const isTwo = lastLabAuditReport ? lastLabAuditIsTwoChar : labTab !== "original";
    const report = lastLabAuditReport || (isTwo ? runAllTwoCharScenarios() : runAllScenarios());
    if (!lastLabAuditReport) renderLabAuditReport(report, isTwo);
    const blob = new Blob([JSON.stringify(report, null, 2)], { type: "application/json" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = isTwo ? "animai_two_char_audit_report.json" : "animai_physics_audit_report.json";
    a.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  });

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

  // Mood selectors update active real-world physics immediately
  dom.moodBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      state.mood = btn.dataset.mood;
      state.physicsOverrides = null;
      dom.moodBtns.forEach((b) => b.classList.toggle("active", b === btn));
      renderMoodPhysicsInfo(state.mood);
    });
  });

  dom.refineMoodBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      state.refineMood = btn.dataset.refineMood;
      dom.refineMoodBtns.forEach((b) => b.classList.toggle("active", b === btn));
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

  // FPS selectors (Compose & Pose Studio — supports 30, 60, 120, 240, or custom 12-240)
  dom.composeFps?.addEventListener("change", () => {
    state.currentFps = resolveFps(dom.composeFps, dom.composeFpsCustom);
  });
  dom.composeFpsCustom?.addEventListener("input", () => {
    state.currentFps = resolveFps(dom.composeFps, dom.composeFpsCustom);
  });
  dom.studioFps?.addEventListener("change", () => {
    state.currentFps = resolveFps(dom.studioFps, dom.studioFpsCustom);
  });
  dom.studioFpsCustom?.addEventListener("input", () => {
    state.currentFps = resolveFps(dom.studioFps, dom.studioFpsCustom);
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

  dom.btnEditInStudio?.addEventListener("click", () => {
    const srcPoses = state.blockingPoses?.length >= 2 ? state.blockingPoses : null;
    if (dom.studioAnimName && state.solvedAnimation?.name) {
      dom.studioAnimName.value = state.solvedAnimation.name;
    }
    openStudioView(srcPoses);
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

  // AutoPhysics V4.5 real-time tuning drawer
  dom.btnPhysicsDrawer.addEventListener("click", () => {
    const isHidden = dom.autophysicsDrawer.classList.toggle("hidden");
    dom.btnPhysicsDrawer.setAttribute("aria-expanded", String(!isHidden));
    if (!isHidden) triggerViewEnter(dom.autophysicsDrawer);
  });

  const updateApLabels = () => {
    dom.apMassVal.textContent = `${dom.apMass.value} kg`;
    dom.apGravityVal.textContent = `${dom.apGravity.value} st/s²`;
    dom.apDragVal.textContent = Number(dom.apDrag.value).toFixed(2);
    dom.apAerialVal.textContent = `${dom.apAerial.value}%`;
    dom.apBalanceVal.textContent = `${dom.apBalance.value}%`;
    dom.apFootlockVal.textContent = `${dom.apFootlock.value}%`;
    dom.apCushionVal.textContent = `${dom.apCushion.value}%`;
    dom.apSpringVal.textContent = dom.apSpring.value;
    if (dom.apLiftVal) dom.apLiftVal.textContent = Number(dom.apLift.value).toFixed(2);
    if (dom.apWindVal) dom.apWindVal.textContent = `${dom.apWind.value} st/s`;
  };
  [dom.apMass, dom.apGravity, dom.apDrag, dom.apAerial, dom.apBalance, dom.apFootlock, dom.apCushion, dom.apSpring, dom.apLift, dom.apWind]
    .filter(Boolean)
    .forEach((el) => el.addEventListener("input", updateApLabels));

  dom.btnApReset.addEventListener("click", () => {
    state.physicsOverrides = null;
    const profile = MOOD_PROFILES[state.mood] || MOOD_PROFILES.general;
    syncAutoPhysicsSliders({ ...DEFAULT_PHYSICS_OPTIONS, ...profile.physics });
    renderMoodPhysicsInfo(state.mood);
    showToast("Reset physics tuning to mood defaults");
  });

  dom.btnApResolve.addEventListener("click", () => {
    if (!state.blockingPoses || !state.solvedAnimation) return;
    const overrides = readAutoPhysicsFromDrawer();
    state.physicsOverrides = overrides;
    runPhysicsSolve({
      name: state.solvedAnimation.name,
      duration: state.solvedAnimation.duration,
      loop: state.loop,
      mood: state.mood,
      blockingPoses: state.blockingPoses,
      source: state.solvedAnimation.source || "AutoPhysics V4.5 AeroPro",
      customPhysics: overrides,
      fps: state.currentFps,
    });
    renderMoodPhysicsInfo(state.mood);
    syncPreviewUI();
    showToast(`Re-solved AeroPro physics (${state.currentFps} FPS)`);
  });

  // Pose Studio Mode bindings
  dom.studioPoseList?.addEventListener("click", (e) => {
    const card = e.target.closest("[data-studio-pose]");
    if (!card) return;
    state.studioSelectedPoseIdx = Number(card.dataset.studioPose) || 0;
    renderStudioPoseList();
    syncStudioInspector();
    applySelectedStudioPoseToRig();
  });
  dom.btnStudioAddPose?.addEventListener("click", addStudioPose);
  dom.btnStudioDupPose?.addEventListener("click", duplicateStudioPose);
  dom.btnStudioDelPose?.addEventListener("click", deleteStudioPose);
  dom.btnStudioMirror?.addEventListener("click", mirrorStudioPose);
  dom.btnStudioResetJoint?.addEventListener("click", resetStudioJoint);
  dom.btnStudioResetPose?.addEventListener("click", resetStudioPose);
  dom.btnStudioValidate?.addEventListener("click", validateStudioPoses);
  dom.btnStudioSolve?.addEventListener("click", solveStudioInBetweens);

  dom.studioPoseTime?.addEventListener("input", () => {
    const pose = getSelectedStudioPose();
    pose.time = Math.max(0, Math.min(10, Number(dom.studioPoseTime.value) || 0));
    renderStudioPoseList();
  });
  dom.studioPoseAirborne?.addEventListener("change", () => {
    const pose = getSelectedStudioPose();
    pose.airborne = Boolean(dom.studioPoseAirborne.checked);
    if (pose.airborne) {
      pose.contacts = { LeftFoot: false, RightFoot: false };
      dom.studioPoseLFoot.checked = false;
      dom.studioPoseRFoot.checked = false;
    }
    renderStudioPoseList();
  });
  dom.studioPoseLFoot?.addEventListener("change", () => {
    const pose = getSelectedStudioPose();
    pose.contacts.LeftFoot = Boolean(dom.studioPoseLFoot.checked);
    if (pose.contacts.LeftFoot) {
      pose.airborne = false;
      dom.studioPoseAirborne.checked = false;
    }
    renderStudioPoseList();
  });
  dom.studioPoseRFoot?.addEventListener("change", () => {
    const pose = getSelectedStudioPose();
    pose.contacts.RightFoot = Boolean(dom.studioPoseRFoot.checked);
    if (pose.contacts.RightFoot) {
      pose.airborne = false;
      dom.studioPoseAirborne.checked = false;
    }
    renderStudioPoseList();
  });
  dom.studioJointSelect?.addEventListener("change", () => {
    state.studioSelectedJoint = dom.studioJointSelect.value;
    syncStudioInspector();
  });
  dom.studioRx?.addEventListener("input", () => mutateSelectedJoint("rx", dom.studioRx.value));
  dom.studioRy?.addEventListener("input", () => mutateSelectedJoint("ry", dom.studioRy.value));
  dom.studioRz?.addEventListener("input", () => mutateSelectedJoint("rz", dom.studioRz.value));
  dom.studioPx?.addEventListener("input", () => mutateSelectedJoint("px", dom.studioPx.value));
  dom.studioPy?.addEventListener("input", () => mutateSelectedJoint("py", dom.studioPy.value));
  dom.studioPz?.addEventListener("input", () => mutateSelectedJoint("pz", dom.studioPz.value));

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

  // Keyboard shortcuts in preview (Space play/pause, Left/Right frame step, 1-5 camera presets)
  window.addEventListener("keydown", (e) => {
    if (["INPUT", "TEXTAREA", "SELECT", "BUTTON"].includes(document.activeElement?.tagName || "")) return;
    if (state.screen === "studio" && state.studioView === "preview") {
      if (e.key === " ") {
        e.preventDefault();
        dom.btnPlayPause.click();
      } else if (e.key === "ArrowLeft" || e.key === "ArrowRight") {
        const anim = getActiveAnimation();
        if (!anim) return;
        e.preventDefault();
        state.playing = false;
        const step = 1 / Math.max(12, state.physicsReport?.fps || state.currentFps || 60);
        state.currentTime = Math.max(0, Math.min(anim.duration, state.currentTime + (e.key === "ArrowRight" ? step : -step)));
        updateTransportUI();
      } else if (["1", "2", "3", "4", "5"].includes(e.key)) {
        const presets = ["three_quarter", "front", "side", "back", "top"];
        const chosen = presets[Number(e.key) - 1];
        if (chosen && camera && controls) {
          state.cameraPreset = chosen;
          dom.camBtns.forEach((b) => b.classList.toggle("active", b.dataset.cam === chosen));
          applyCameraPreset(camera, controls, chosen);
        }
      }
    }
  });
}

/* ==========================================================================
   11. Real-Time Three.js Render Loop
   ========================================================================== */

function animate(now) {
  requestAnimationFrame(animate);

  if (state.screen === "studio" && state.studioView === "lab") {
    physicsLab?.tick(now);
    state.lastFrameMs = now;
    return;
  }

  if (state.screen !== "studio" || (state.studioView !== "preview" && state.studioView !== "studio") || !renderer) {
    state.lastFrameMs = now;
    return;
  }

  const dt = Math.min(0.1, (now - state.lastFrameMs) / 1000);
  state.lastFrameMs = now;

  if (state.studioView === "preview") {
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

      const sampled = samplePoseFast(anim, state.currentTime);
      rig.applySampledPose(sampled);

      if (state.showGuides && state.physicsReport && state.viewMode === "physics") {
        physicsOverlay.update(state.physicsReport, sampled.wrappedTime, rig);
      } else {
        physicsOverlay.setVisible(false);
      }
    }
  } else if (state.studioView === "studio") {
    physicsOverlay?.setVisible(false);
  }

  controls.update();
  renderer.render(scene, camera);
}

/* ==========================================================================
   12. Bootstrap
   ========================================================================== */

applyTheme(state.theme);
bindEvents();
updateKeyBadges();
updateDurationPreview();
renderMoodPhysicsInfo(state.mood);
setScreen("welcome");

requestAnimationFrame(animate);

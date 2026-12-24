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
  createEventBurstFX,
  createPhysicsOverlay,
  createR15Rig,
  createStudioEnvironment,
  createSummonedProp,
  normalizePropKind,
} from "./engine/r15-rig.js";
import {
  eulerDegToQuat,
  normalizeAnimation,
  quatToEulerDeg,
  R15_PART_NAMES,
  samplePoseFast,
  wrapTimestamp,
} from "./engine/easing.js";
import {
  analyzeAnimationPhysics,
  computeR15Kinematics,
  DEFAULT_PHYSICS_OPTIONS,
  solvePhysicsAnimation,
  solveTwoCharacterPhysicsAnimation,
} from "./engine/physics-solver.js";
import {
  executeValidateR15Poses,
  repairBlockingPoses,
} from "./engine/pose-tools.js";
import {
  autoDirectDirect,
  DEFAULT_FRONTEND_MODEL,
  draftPosesDirect,
  draftPosesOffline,
  isAllowedModelId,
  listModelsDirect,
} from "./engine/gemini-client.js";
import { generateFbxAscii } from "./engine/fbx-exporter.js";

/* ==========================================================================
   1. Storage Keys, Mood Profiles & Constants
   ========================================================================== */

const API_KEY_STORAGE = "animai_gemini_api_key";
const MODEL_STORAGE = "animai_gemini_model";
const THEME_STORAGE = "animai_theme";
const SESSIONS_STORAGE = "animai_saved_sessions_v1";
const MCP_URL_STORAGE = "cascauder_mcp_server_url";
const MCP_AUTO_STORAGE = "cascauder_mcp_auto_connect";
const DEFAULT_MODEL = DEFAULT_FRONTEND_MODEL;

function isLocalHostname() {
  const h = window.location.hostname;
  return h === "localhost" || h === "127.0.0.1" || h === "[::1]";
}

function getDefaultMcpServerUrl() {
  return isLocalHostname() ? window.location.origin : "http://localhost:8501";
}

function loadMcpServerUrl() {
  try {
    const saved = (localStorage.getItem(MCP_URL_STORAGE) || "").trim();
    if (saved) return saved.replace(/\/+$/, "");
  } catch {
    // ignore storage errors
  }
  return getDefaultMcpServerUrl();
}

function loadMcpAutoConnect() {
  try {
    const saved = localStorage.getItem(MCP_AUTO_STORAGE);
    if (saved === "true") return true;
    if (saved === "false") return false;
  } catch {
    // ignore storage errors
  }
  return isLocalHostname();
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
  autoMode: false,
  lastAutoSummary: "",
  currentFps: 60,
  lastPoseScore: null,
  lastToolCalls: [],

  // Active animation data (full real 16-bone R15 SyncedAnimation + optional target char & markers)
  activeSessionId: null,
  solvedAnimation: null,
  rawAnimation: null,
  physicsReport: null,
  blockingPoses: null,
  targetSolvedAnimation: null,
  targetRawAnimation: null,
  targetPhysicsReport: null,
  targetBlockingPoses: null,
  markers: [],
  viewMode: "physics", // physics | raw
  savedForCurrent: false,

  // Pose Studio blocking & live AutoSolve data
  studioPoses: [
    makeNeutralStudioPose(0, "Pose 1"),
    makeNeutralStudioPose(1.2, "Pose 2"),
  ],
  studioSelectedPoseIdx: 0,
  studioSelectedJoint: "LowerTorso",
  studioPlaying: false,
  studioLoop: true,
  studioSpeed: 1.0,
  studioLastNonSlowSpeed: 1.0,
  studioTime: 0,
  studioAutoSolve: true,
  studioViewMode: "solved", // solved | raw
  studioSolvedAnim: null,
  studioRawAnim: null,
  studioPhysicsReport: null,
  studioUndoStack: [],
  studioRedoStack: [],
  studioCopiedPose: null,

  // Saved sessions in localStorage
  savedSessions: loadSessions(),

  // Playback
  playing: true,
  loop: true,
  speed: 1.0,
  lastNonSlowSpeed: 1.0,
  currentTime: 0,
  cameraPreset: "three_quarter",
  showGuides: true,
  lastFrameMs: performance.now(),
  physicsOverrides: null,

  // Speech recognition
  recognition: null,
  listeningTarget: null, // "compose" | "refine" | null
  busy: false,

  // MCP Bridge & JSON Hub
  mcpServerUrl: loadMcpServerUrl(),
  mcpAutoConnect: loadMcpAutoConnect(),
  mcpStatus: "offline", // offline | connecting | online | error
  mcpSessions: 0,
  mcpClientTab: "antigravity",
  mcpEventSource: null,
  mcpActivityLog: [],
  mcpLastAnimSignature: "",
  mcpIgnoreNextEchoAt: 0,
};

/* ==========================================================================
   3. DOM References
   ========================================================================== */

const $ = (id) => document.getElementById(id);

const dom = {
  html: document.documentElement,
  brandLink: $("brand-link"),
  btnSidebarToggle: $("btn-sidebar-toggle"),
  navBtnCompose: $("nav-btn-compose"),
  navBtnStudio: $("nav-btn-studio"),
  navBtnMcp: $("nav-btn-mcp"),
  navBtnSettings: $("nav-btn-settings"),
  mcpStatusDot: $("mcp-status-dot"),
  sidebar: $("sidebar"),
  sidebarBackdrop: $("sidebar-backdrop"),
  btnThemeToggle: $("btn-theme-toggle"),
  iconMoon: $("icon-moon"),
  iconSun: $("icon-sun"),
  themeLabel: $("theme-label"),

  // Screens
  screenWelcome: $("screen-welcome"),
  screenApiKey: $("screen-apikey"),
  screenMcp: $("screen-mcp"),
  screenStudio: $("screen-studio"),

  // Welcome
  btnGetStarted: $("btn-get-started"),
  btnWelcomePoseStudio: $("btn-welcome-pose-studio"),
  btnWelcomeApiKey: $("btn-welcome-apikey"),
  btnWelcomeMcp: $("btn-welcome-mcp"),

  // MCP Hub
  mcpConnBadge: $("mcp-conn-badge"),
  mcpConnBadgeText: $("mcp-conn-badge-text"),
  mcpServerUrl: $("mcp-server-url"),
  btnMcpConnect: $("btn-mcp-connect"),
  mcpAutoConnect: $("mcp-auto-connect"),
  mcpSessionCount: $("mcp-session-count"),
  btnMcpPull: $("btn-mcp-pull"),
  btnMcpPush: $("btn-mcp-push"),
  btnMcpOpenStudio: $("btn-mcp-open-studio"),
  mcpConnNotice: $("mcp-conn-notice"),
  mcpStartCmd: $("mcp-start-cmd"),
  btnMcpCopyCmd: $("btn-mcp-copy-cmd"),
  mcpClientTabs: Array.from(document.querySelectorAll("[data-mcp-client]")),
  mcpConfigPath: $("mcp-config-path"),
  mcpConfigCode: $("mcp-config-code"),
  btnMcpCopyConfig: $("btn-mcp-copy-config"),
  btnMcpDownloadConfig: $("btn-mcp-download-config"),
  mcpJsonInput: $("mcp-json-input"),
  btnMcpImportJson: $("btn-mcp-import-json"),
  btnMcpImportStudio: $("btn-mcp-import-studio"),
  btnMcpLoadExample: $("btn-mcp-load-example"),
  mcpJsonFile: $("mcp-json-file"),
  mcpImportNotice: $("mcp-import-notice"),
  mcpActivityLog: $("mcp-activity-log"),
  btnMcpClearLog: $("btn-mcp-clear-log"),
  btnSidebarMcp: $("btn-sidebar-mcp"),
  sidebarMcpState: $("sidebar-mcp-state"),

  // Model & BYOK Settings
  apikeyForm: $("apikey-form"),
  setupApiKeyInput: $("setup-apikey-input"),
  btnToggleKeyVis: $("btn-toggle-key-vis"),
  setupModelSelect: $("setup-model-select"),
  btnRefreshModels: $("btn-refresh-models"),
  apikeyError: $("apikey-error"),
  btnSaveApiKey: $("btn-save-apikey"),
  btnSkipApiKey: $("btn-skip-apikey"),
  btnApiKeyToMcp: $("btn-apikey-to-mcp"),
  btnClearApiKey: $("btn-clear-apikey"),

  // Sidebar
  btnModeCompose: $("btn-mode-compose"),
  btnModeStudio: $("btn-mode-studio"),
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

  // Compose
  promptTextarea: $("prompt-textarea"),
  speechStatus: $("speech-status"),
  speechStatusText: $("speech-status-text"),
  moodBtns: Array.from(document.querySelectorAll("[data-mood]")),
  moodPhysicsText: $("mood-physics-text"),
  composeEngineMode: $("compose-engine-mode"),
  btnComposeConnectKey: $("btn-compose-connect-key"),
  composeDuration: $("compose-duration"),
  durationParsed: $("duration-parsed"),
  composeFps: $("compose-fps"),
  composeFpsCustom: $("compose-fps-custom"),
  btnAuto: $("btn-auto"),
  autoLabel: $("auto-label"),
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
  btnStepPrev: $("btn-step-prev"),
  btnPlayPause: $("btn-play-pause"),
  btnStepNext: $("btn-step-next"),
  iconPause: $("icon-pause"),
  iconPlay: $("icon-play"),
  playLabel: $("play-label"),
  btnLoop: $("btn-loop"),
  timeNow: $("time-now"),
  timeMax: $("time-max"),
  frameReadout: $("frame-readout"),
  btnSlowmo: $("btn-slowmo"),
  speedSegBtns: Array.from(document.querySelectorAll(".speed-seg-btn")),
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
  statTorque: $("stat-torque"),

  // AutoPhysics V5 tuning drawer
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
  apFriction: $("ap-friction"),
  apFrictionVal: $("ap-friction-val"),
  apMomentum: $("ap-momentum"),
  btnApReset: $("btn-ap-reset"),
  btnApResolve: $("btn-ap-resolve"),

  // Live Pose Studio Mode
  studioAnimName: $("studio-anim-name"),
  studioPoseCount: $("studio-pose-count"),
  studioDurationMeta: $("studio-duration-meta"),
  studioScoreMeta: $("studio-score-meta"),
  studioAutosolveStatus: $("studio-autosolve-status"),
  studioFps: $("studio-fps"),
  studioFpsCustom: $("studio-fps-custom"),
  btnStudioUndo: $("btn-studio-undo"),
  btnStudioRedo: $("btn-studio-redo"),
  btnStudioAiEnhance: $("btn-studio-ai-enhance"),
  btnStudioValidate: $("btn-studio-validate"),
  btnStudioExportFbx: $("btn-studio-export-fbx"),
  btnStudioSolve: $("btn-studio-solve"),
  studioViewport: $("studio-viewport"),
  btnStudioPrev: $("btn-studio-prev"),
  btnStudioPlay: $("btn-studio-play"),
  studioIconPause: $("studio-icon-pause"),
  studioIconPlay: $("studio-icon-play"),
  studioPlayLabel: $("studio-play-label"),
  btnStudioNext: $("btn-studio-next"),
  btnStudioLoop: $("btn-studio-loop"),
  studioTimeNow: $("studio-time-now"),
  studioTimeMax: $("studio-time-max"),
  studioFrameReadout: $("studio-frame-readout"),
  btnStudioSlowmo: $("btn-studio-slowmo"),
  studioSpeed: $("studio-speed"),
  studioAutosolve: $("studio-autosolve"),
  btnStudioViewMode: $("btn-studio-view-mode"),
  studioViewModeLabel: $("studio-view-mode-label"),
  btnStudioGuides: $("btn-studio-guides"),
  studioScrubber: $("studio-scrubber"),
  studioScrubberMarkers: $("studio-scrubber-markers"),
  btnStudioAddPose: $("btn-studio-add-pose"),
  btnStudioDupPose: $("btn-studio-dup-pose"),
  btnStudioCopyPose: $("btn-studio-copy-pose"),
  btnStudioPastePose: $("btn-studio-paste-pose"),
  btnStudioDelPose: $("btn-studio-del-pose"),
  studioPoseList: $("studio-pose-list"),
  studioNotice: $("studio-notice"),
  studioActivePoseLabel: $("studio-active-pose-label"),
  studioPoseName: $("studio-pose-name"),
  studioPoseTime: $("studio-pose-time"),
  studioPoseEasing: $("studio-pose-easing"),
  studioMood: $("studio-mood"),
  studioPoseAirborne: $("studio-pose-airborne"),
  studioPoseLFoot: $("studio-pose-lfoot"),
  studioPoseRFoot: $("studio-pose-rfoot"),
  studioPoseLHand: $("studio-pose-lhand"),
  studioPoseRHand: $("studio-pose-rhand"),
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
  btnStudioGround: $("btn-studio-ground"),
  btnStudioSmartFix: $("btn-studio-smart-fix"),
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
  btnExportTargetFbx: $("btn-export-target-fbx"),
  btnExportJson: $("btn-export-json"),
  previewNotice: $("preview-notice"),

  toast: $("toast"),
};

/* ==========================================================================
   4. Storage Helpers & Theme Management
   ========================================================================== */

function getApiKey() {
  try {
    return (localStorage.getItem(API_KEY_STORAGE) || "").trim();
  } catch {
    return "";
  }
}

function saveApiKey(key) {
  const clean = String(key || "").trim();
  try {
    if (clean) localStorage.setItem(API_KEY_STORAGE, clean);
    else localStorage.removeItem(API_KEY_STORAGE);
  } catch {
    // Ignore storage errors in restricted environments
  }
  updateKeyBadges();
}

function clearApiKey() {
  saveApiKey("");
  if (dom.setupApiKeyInput) dom.setupApiKeyInput.value = "";
}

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
  const candidateKey = (dom.setupApiKeyInput?.value || getApiKey()).trim();
  if (!candidateKey) {
    showNotice(dom.apikeyError, "Enter your Gemini API key above first so the browser can query your live model list.", "warn");
    dom.setupApiKeyInput?.focus();
    return;
  }

  dom.btnRefreshModels.disabled = true;
  dom.btnRefreshModels.textContent = "Loading…";
  showNotice(dom.apikeyError, "", "");

  try {
    const usable = await listModelsDirect(candidateKey);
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
    showNotice(dom.apikeyError, `Loaded ${usable.length} live Gemini & Gemma models directly in your browser.`, "ok");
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
  const model = getModel();
  if (dom.sidebarKeyState) {
    dom.sidebarKeyState.textContent = hasKey ? model : "Built-in";
  }
  if (dom.composeEngineMode) {
    dom.composeEngineMode.textContent = hasKey
      ? `Gemini Direct · ${model}`
      : "Built-in Engine (No API key)";
  }
  if (dom.btnComposeConnectKey) {
    dom.btnComposeConnectKey.textContent = hasKey ? "Change key & model" : "Configure Gemini Key";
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
let targetRig = null;
let physicsOverlay = null;
let targetPhysicsOverlay = null;
let eventBurstFX = null;
let envHandle = null;
const summonedPropCache = new Map();

function ensureThreeScene() {
  if (renderer) return;

  scene = new THREE.Scene();
  envHandle = createStudioEnvironment(scene, state.theme === "dark");

  rig = createR15Rig("classic");
  scene.add(rig.root);

  targetRig = createR15Rig("emerald");
  targetRig.root.visible = false;
  scene.add(targetRig.root);

  physicsOverlay = createPhysicsOverlay();
  scene.add(physicsOverlay.group);

  targetPhysicsOverlay = createPhysicsOverlay();
  scene.add(targetPhysicsOverlay.group);

  eventBurstFX = createEventBurstFX(scene);

  const host = dom.threeCanvas.parentElement || dom.threeViewport;
  const w = Math.max(300, host.clientWidth || 800);
  const h = Math.max(260, host.clientHeight || 440);

  camera = new THREE.PerspectiveCamera(42, w / h, 0.1, 140);
  // Detect software WebGL rasterizers (e.g. SwiftShader) to adapt render cost without changing scene visuals
  let isSoftwareGl = false;
  try {
    const probeCanvas = document.createElement("canvas");
    const probeGl = probeCanvas.getContext("webgl2") || probeCanvas.getContext("webgl");
    const dbg = probeGl?.getExtension("WEBGL_debug_renderer_info");
    const rName = dbg ? String(probeGl.getParameter(dbg.UNMASKED_RENDERER_WEBGL) || "") : "";
    isSoftwareGl = /SwiftShader|llvmpipe|Software Rasterizer/i.test(rName);
  } catch {
    isSoftwareGl = false;
  }

  renderer = new THREE.WebGLRenderer({
    canvas: dom.threeCanvas,
    antialias: !isSoftwareGl,
    powerPreference: "high-performance",
  });
  renderer.setPixelRatio(isSoftwareGl ? 1 : Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(w, h, false);
  renderer.shadowMap.enabled = !isSoftwareGl;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.05;

  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.minDistance = 4.2;
  controls.maxDistance = 42;
  controls.maxPolarAngle = Math.PI * 0.49;

  applyCameraPreset(camera, controls, state.cameraPreset);

  const resizeObserver = new ResizeObserver(() => resizeThreeViewport());
  resizeObserver.observe(dom.threeViewport);
  if (dom.studioViewport) resizeObserver.observe(dom.studioViewport);

  // Direct 3D limb picking inside Live Pose Studio (ignore orbit drags > 5px)
  const raycaster = new THREE.Raycaster();
  const pointerNdc = new THREE.Vector2();
  let downX = 0;
  let downY = 0;
  renderer.domElement.addEventListener("pointerdown", (ev) => {
    downX = ev.clientX;
    downY = ev.clientY;
  });
  renderer.domElement.addEventListener("pointerup", (ev) => {
    if (state.studioView !== "studio" || !rig?.pickableMeshes?.length) return;
    if (Math.hypot(ev.clientX - downX, ev.clientY - downY) > 5) return;
    const rect = renderer.domElement.getBoundingClientRect();
    if (!rect.width || !rect.height) return;
    pointerNdc.x = ((ev.clientX - rect.left) / rect.width) * 2 - 1;
    pointerNdc.y = -((ev.clientY - rect.top) / rect.height) * 2 + 1;
    raycaster.setFromCamera(pointerNdc, camera);
    const hits = raycaster.intersectObjects(rig.pickableMeshes, false);
    const hitJoint = hits.find((h) => h.object?.userData?.jointName)?.object?.userData?.jointName;
    if (hitJoint && R15_PART_NAMES.includes(hitJoint)) {
      state.studioSelectedJoint = hitJoint;
      if (dom.studioJointSelect) dom.studioJointSelect.value = hitJoint;
      rig.setHighlightedJoint?.(hitJoint);
      syncStudioInspector();
      showToast(`Selected ${hitJoint}`);
    }
  });
}

function clearSummonedProps() {
  for (const entry of summonedPropCache.values()) {
    entry.mesh.parent?.remove(entry.mesh);
  }
  summonedPropCache.clear();
}

function updateSummonedProps(time) {
  if (!rig || !targetRig) return;
  const markers = Array.isArray(state.markers) ? state.markers : [];
  const activeProps = new Map();

  for (const m of markers) {
    if (!m?.prop) continue;
    const owner = m.character === "target" && targetRig.root.visible ? "target" : "primary";
    const hand = m.hand === "LeftHand" ? "LeftHand" : "RightHand";
    const kind = normalizePropKind(m.prop);
    const key = `${owner}:${hand}:${kind}`;
    if (time >= m.time) {
      const prev = activeProps.get(key);
      if (!prev || m.time >= prev.time) {
        activeProps.set(key, { owner, hand, kind, time: m.time });
      }
    }
  }

  for (const [key, entry] of summonedPropCache.entries()) {
    entry.mesh.visible = false;
  }

  for (const [key, info] of activeProps.entries()) {
    let entry = summonedPropCache.get(key);
    if (!entry) {
      const ownerRig = info.owner === "target" ? targetRig : rig;
      const joint = ownerRig.joints?.[info.hand] || ownerRig.joints?.RightHand;
      if (!joint) continue;
      const mesh = createSummonedProp(info.kind);
      // Offset cleanly into the palm socket pointing outward from hand
      mesh.position.set(0, -0.24, -0.1);
      joint.add(mesh);
      entry = { mesh };
      summonedPropCache.set(key, entry);
    }
    const elapsed = Math.max(0, time - info.time);
    const p = Math.min(1, elapsed / 0.18);
    // Crisp pop-in scale with slight heroic overshoot
    const s = p < 1 ? 1 + 0.22 * Math.sin(p * Math.PI) * p : 1;
    const scale = Math.max(0.05, p * s);
    entry.mesh.scale.setScalar(scale);
    entry.mesh.visible = true;
  }
}

function getCameraOptsForCurrentScene() {
  const primAnim = state.solvedAnimation;
  const targetAnim = state.targetSolvedAnimation;
  if (!primAnim && !targetAnim) return null;

  let minX = 0, maxX = 0, minZ = 0, maxZ = 0;
  let minY = 0, maxY = 4.8;

  const scanTrack = (kfs) => {
    if (!Array.isArray(kfs) || kfs.length === 0) return;
    for (let i = 0; i < kfs.length; i++) {
      const lt = kfs[i].poses?.find((p) => p.joint === "LowerTorso");
      if (lt?.position) {
        minX = Math.min(minX, lt.position[0]);
        maxX = Math.max(maxX, lt.position[0]);
        minZ = Math.min(minZ, lt.position[2]);
        maxZ = Math.max(maxZ, lt.position[2]);
        minY = Math.min(minY, Math.max(0, lt.position[1]));
        maxY = Math.max(maxY, 2.25 + lt.position[1] + 2.8);
      }
    }
  };
  scanTrack(primAnim?.keyframes);
  scanTrack(targetAnim?.keyframes);

  const spanX = maxX - minX + 3.2;
  const spanZ = maxZ - minZ + 3.2;
  const maxSpread = Math.max(spanX, spanZ);
  if (!targetAnim && maxY <= 5.2 && maxSpread <= 5.6) return null;

  const cx = (minX + maxX) * 0.5;
  const cz = (minZ + maxZ) * 0.5;
  const heightNeeded = Math.max(4.8, maxY - minY);
  const centerY = Math.max(2.3, minY + heightNeeded * 0.45);
  const heightScale = (heightNeeded * 1.48) / 11.5;
  const distScale = Math.max(1.25, Math.min(3.5, Math.max(maxSpread / 5.4, heightScale)));
  return { target: [cx, centerY, cz], distanceScale: distScale };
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

function getActiveTargetAnimation() {
  if (state.viewMode === "raw" && state.targetRawAnimation) return state.targetRawAnimation;
  return state.targetSolvedAnimation;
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
                    clampNum(p.position[0], -10, 10),
                    clampNum(p.position[1], -3, 10),
                    clampNum(p.position[2], -10, 10),
                  ]
                : undefined;
              const easingStyle = typeof p.easingStyle === "string" && p.easingStyle.trim()
                ? p.easingStyle.trim()
                : typeof kf?.easingStyle === "string" && kf.easingStyle.trim()
                  ? kf.easingStyle.trim()
                  : "CubicV2";
              const easingDirection = typeof p.easingDirection === "string" && p.easingDirection.trim()
                ? p.easingDirection.trim()
                : typeof kf?.easingDirection === "string" && kf.easingDirection.trim()
                  ? kf.easingDirection.trim()
                  : "InOut";
              return {
                joint: p.joint,
                rotationDeg: rot,
                ...(pos ? { position: pos } : {}),
                easingStyle,
                easingDirection,
              };
            })
        : [];

      const contacts = {};
      if (kf?.contacts && typeof kf.contacts === "object") {
        if (typeof kf.contacts.LeftFoot === "boolean") contacts.LeftFoot = kf.contacts.LeftFoot;
        if (typeof kf.contacts.RightFoot === "boolean") contacts.RightFoot = kf.contacts.RightFoot;
        if (typeof kf.contacts.LeftHand === "boolean") contacts.LeftHand = kf.contacts.LeftHand;
        if (typeof kf.contacts.RightHand === "boolean") contacts.RightHand = kf.contacts.RightHand;
      }

      return {
        time: Math.round(t * 1000) / 1000,
        name: typeof kf?.name === "string" ? kf.name.slice(0, 32) : `Pose_${idx + 1}`,
        ...(Object.keys(contacts).length ? { contacts } : {}),
        ...(typeof kf?.airborne === "boolean" ? { airborne: kf.airborne } : {}),
        ...(kf?.teleport === true ? { teleport: true } : {}),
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

function sanitizeMarkers(rawMarkers, duration) {
  if (!Array.isArray(rawMarkers)) return [];
  const validEffects = new Set(["summon", "teleport", "impact", "launch", "none"]);
  return rawMarkers
    .filter((m) => m && Number.isFinite(Number(m.time)))
    .slice(0, 24)
    .map((m, idx) => {
      const time = Math.max(0, Math.min(duration, Number(m.time)));
      const name = typeof m.name === "string" && m.name.trim()
        ? m.name.trim().slice(0, 48)
        : `Marker_${idx + 1}`;
      const character = m.character === "target" ? "target" : "primary";
      const prop = typeof m.prop === "string" && m.prop.trim()
        ? normalizePropKind(m.prop.trim())
        : null;
      const hand = m.hand === "LeftHand" ? "LeftHand" : "RightHand";
      const lowerEff = String(m.effect || "").toLowerCase();
      let effect = validEffects.has(lowerEff) ? lowerEff : "none";
      if (effect === "none") {
        if (/teleport|blink|vanish|dash/.test(name.toLowerCase())) effect = "teleport";
        else if (/summon|dagger|sword|blade|weapon|conjure/.test(name.toLowerCase()) || prop) effect = "summon";
        else if (/launch|uppercut|lift/.test(name.toLowerCase())) effect = "launch";
        else if (/strike|impact|hit|slash|finish/.test(name.toLowerCase())) effect = "impact";
      }
      return {
        time: Math.round(time * 1000) / 1000,
        name,
        character,
        ...(prop ? { prop, hand } : {}),
        effect,
      };
    })
    .sort((a, b) => a.time - b.time);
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

async function draftPosesWithGemini({
  prompt,
  mood,
  duration,
  existingPoses,
  existingTargetPoses,
  existingMarkers,
  onToolStatus,
}) {
  const apiKey = getApiKey();
  const model = getModel();
  const profile = MOOD_PROFILES[mood] || MOOD_PROFILES.general;

  const result = await draftPosesDirect({
    apiKey,
    prompt,
    moodLabel: profile.label,
    moodHint: profile.promptHint,
    duration,
    model,
    existingPoses: existingPoses || null,
    existingTargetPoses: existingTargetPoses || null,
    existingMarkers: existingMarkers?.length ? existingMarkers : null,
    physicsOptions: { ...DEFAULT_PHYSICS_OPTIONS, ...profile.physics },
    onToolStatus,
  });

  const rawText = String(result.rawJsonText || "").trim();
  if (!rawText) throw new Error("Empty response from choreography engine.");

  const stripped = rawText
    .replace(/^```json\s*/i, "")
    .replace(/^```\s*/i, "")
    .replace(/\s*```$/, "");

  const jsonStart = stripped.indexOf("{");
  const jsonEnd = stripped.lastIndexOf("}");
  const jsonCandidate =
    jsonStart >= 0 && jsonEnd > jsonStart ? stripped.slice(jsonStart, jsonEnd + 1) : stripped;

  const parsed = JSON.parse(jsonCandidate);
  const rawTargetPoses =
    parsed.targetBlockingPoses ||
    parsed.secondaryPoses ||
    parsed.targetPoses ||
    parsed.target?.blockingPoses ||
    (Array.isArray(parsed.characters) && parsed.characters[1]?.blockingPoses) ||
    null;
  const hasTwoChars = Array.isArray(rawTargetPoses) && rawTargetPoses.length >= 2;
  const repairOpts = {
    ...DEFAULT_PHYSICS_OPTIONS,
    ...profile.physics,
    ...(state.physicsOverrides || {}),
    ...(hasTwoChars ? { maxAirHeight: 9.0 } : {}),
  };

  const sanitized = sanitizeBlockingPoses(parsed.blockingPoses, duration);
  const repaired = repairBlockingPoses(sanitized, repairOpts);

  let targetBlockingPoses = null;
  let totalFixes = repaired.fixes || 0;
  if (hasTwoChars) {
    try {
      const sanitizedTarget = sanitizeBlockingPoses(rawTargetPoses, duration);
      const repairedTarget = repairBlockingPoses(sanitizedTarget, repairOpts);
      targetBlockingPoses = repairedTarget.poses;
      totalFixes += repairedTarget.fixes || 0;
    } catch {
      targetBlockingPoses = null;
    }
  }

  const rawMarkers = parsed.markers || parsed.animationMarkers || parsed.events || [];
  const markers = sanitizeMarkers(rawMarkers, duration);

  return {
    name: typeof parsed.name === "string" && parsed.name.trim() ? parsed.name.trim().slice(0, 64) : "AI Motion",
    loop: typeof parsed.loop === "boolean" ? parsed.loop : false,
    blockingPoses: repaired.poses,
    targetBlockingPoses,
    markers,
    model: result.model || model,
    offline: Boolean(result.offline),
    poseScore: repaired.score,
    poseFixes: totalFixes,
    toolCallsUsed: result.toolCallsUsed || [],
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

function runPhysicsSolve({
  name,
  duration,
  loop,
  mood,
  blockingPoses,
  targetBlockingPoses = null,
  markers = [],
  source,
  customPhysics = null,
  fps = null,
}) {
  const profile = MOOD_PROFILES[mood] || MOOD_PROFILES.general;
  const safeFps = Math.max(12, Math.min(240, Math.round(Number(fps ?? state.currentFps) || 60)));
  state.currentFps = safeFps;
  const mergedPhysics = {
    ...DEFAULT_PHYSICS_OPTIONS,
    ...profile.physics,
    ...(customPhysics || state.physicsOverrides || {}),
  };
  const priority = mood === "stealth" || (mood === "general" && loop) ? "Movement" : "Action";
  const hasTarget = Array.isArray(targetBlockingPoses) && targetBlockingPoses.length >= 2;
  const result = hasTarget
    ? solveTwoCharacterPhysicsAnimation({
        name,
        duration,
        loop,
        priority,
        source,
        fps: safeFps,
        bakeMode: "dense",
        blockingPoses,
        targetBlockingPoses,
        markers: Array.isArray(markers) ? markers : [],
        physics: mergedPhysics,
      })
    : solvePhysicsAnimation({
        name,
        duration,
        loop,
        priority,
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

  if (hasTarget) {
    state.targetSolvedAnimation = result.targetSolvedAnimation;
    state.targetRawAnimation = result.targetRawAnimation;
    state.targetPhysicsReport = result.targetPhysicsReport;
    state.targetBlockingPoses = targetBlockingPoses;
  } else {
    state.targetSolvedAnimation = null;
    state.targetRawAnimation = null;
    state.targetPhysicsReport = null;
    state.targetBlockingPoses = null;
  }

  state.markers = Array.isArray(markers) ? markers : [];
  clearSummonedProps();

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
  if (dom.apFriction) {
    const mu = Number(p.frictionMu ?? 0.8);
    dom.apFriction.value = mu.toFixed(2);
    dom.apFrictionVal.textContent = mu.toFixed(2);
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
    frictionMu: dom.apFriction ? Number(dom.apFriction.value) : 0.8,
    aerialControl: (Number(dom.apAerial.value) || 0) / 100,
    balanceStrength: (Number(dom.apBalance.value) || 0) / 100,
    footLockStrength: (Number(dom.apFootlock.value) || 0) / 100,
    landingCushion: (Number(dom.apCushion.value) || 0) / 100,
    secondaryStiffness: Number(dom.apSpring.value) || 190,
    conserveAngularMomentum: Boolean(dom.apMomentum.checked),
  };
}

function syncAutoModeUI() {
  if (!dom.btnAuto) return;
  dom.btnAuto.setAttribute("aria-pressed", String(state.autoMode));
  dom.btnAuto.classList.toggle("active", state.autoMode);
}

async function autoDirectWithGemini(prompt) {
  const res = await autoDirectDirect({
    apiKey: getApiKey(),
    prompt,
    model: getModel(),
  });
  return {
    ...res.config,
    model: res.model,
    offline: Boolean(res.offline),
  };
}

function applyAutoDirectConfig(config) {
  const chosenMood = MOOD_PROFILES[config.mood] ? config.mood : "general";
  state.mood = chosenMood;
  dom.moodBtns.forEach((b) => b.classList.toggle("active", b.dataset.mood === chosenMood));
  if (dom.composeDuration && typeof config.duration === "number") {
    dom.composeDuration.value = `${config.duration.toFixed(2)}s`;
    updateDurationPreview();
  }
  if (typeof config.fps === "number") {
    state.currentFps = config.fps;
    syncFpsControls(config.fps);
  }
  const profile = MOOD_PROFILES[chosenMood] || MOOD_PROFILES.general;
  const overrides = {
    ...profile.physics,
    ...(config.physics || {}),
  };
  state.physicsOverrides = overrides;
  syncAutoPhysicsSliders({ ...DEFAULT_PHYSICS_OPTIONS, ...overrides });
  renderMoodPhysicsInfo(chosenMood);
  const massKg = Math.round(overrides.massKg ?? 72);
  const mu = Number(overrides.frictionMu ?? 0.8).toFixed(2);
  state.lastAutoSummary = `Auto: ${profile.label} · ${Number(config.duration).toFixed(2)}s · ${config.fps} FPS · ${massKg} kg · μ ${mu}`;
  return { mood: chosenMood, duration: config.duration, fps: config.fps, loop: Boolean(config.loop), overrides, reasoning: config.reasoning || "" };
}

async function handleAutoAction() {
  stopSpeech();
  const trimmed = (dom.promptTextarea.value || "").trim();
  if (!trimmed) {
    state.autoMode = !state.autoMode;
    syncAutoModeUI();
    showNotice(
      dom.composeStatus,
      state.autoMode
        ? "Auto mode ON — enter a prompt and Generate will automatically choose mood, FPS, duration, and physics."
        : "Auto mode OFF — using your manual mood, FPS, and duration controls.",
      state.autoMode ? "ok" : ""
    );
    return;
  }

  state.autoMode = true;
  syncAutoModeUI();
  state.busy = true;
  if (dom.btnAuto) dom.btnAuto.disabled = true;
  if (dom.btnGenerate) dom.btnGenerate.disabled = true;
  if (dom.autoLabel) dom.autoLabel.textContent = "Auto…";
  showNotice(dom.composeStatus, "Auto is analyzing your prompt for mood, FPS, duration, and physics…", "");

  try {
    const config = await autoDirectWithGemini(trimmed);
    const applied = applyAutoDirectConfig(config);
    const reasonSuffix = applied.reasoning ? ` — ${applied.reasoning}` : "";
    showNotice(dom.composeStatus, `${state.lastAutoSummary}${reasonSuffix}`, "ok");
    state.busy = false;
    await handleGenerate(trimmed, applied.mood, applied.duration, false, {
      preserveOverrides: true,
      loopOverride: applied.loop,
      autoSummary: state.lastAutoSummary,
    });
  } catch (err) {
    showNotice(dom.composeStatus, `Auto setup failed: ${err.message}.`, "error");
  } finally {
    state.busy = false;
    if (dom.btnAuto) dom.btnAuto.disabled = false;
    if (dom.btnGenerate) dom.btnGenerate.disabled = false;
    if (dom.autoLabel) dom.autoLabel.textContent = "Auto";
  }
}

async function handleGenerate(prompt, mood, duration, isRefine = false, opts = {}) {
  const trimmed = (prompt || "").trim();
  if (!trimmed) {
    showNotice(dom.composeStatus, "Please describe the animation you want to create.", "warn");
    dom.promptTextarea.focus();
    return;
  }

  const preserveOverrides = Boolean(opts.preserveOverrides);
  const autoSummary = opts.autoSummary || "";
  const loopOverride = typeof opts.loopOverride === "boolean" ? opts.loopOverride : null;
  const targetFps = resolveFps(dom.composeFps, dom.composeFpsCustom);
  syncFpsControls(targetFps);

  state.busy = true;
  dom.btnGenerate.disabled = true;
  if (dom.btnAuto) dom.btnAuto.disabled = true;
  dom.btnApplyRefine.disabled = true;
  dom.generateLabel.textContent = "Drafting…";
  if (!autoSummary) showNotice(dom.composeStatus, "", "");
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
      existingTargetPoses: isRefine ? state.targetBlockingPoses : null,
      existingMarkers: isRefine ? state.markers : null,
      onToolStatus: (msg) => {
        dom.generateLabel.textContent = "Tool check…";
        if (isRefine) dom.solvingLabel.textContent = msg;
        else showNotice(dom.composeStatus, msg, "");
      },
    });

    state.lastPoseScore = draft.poseScore ?? null;
    state.lastToolCalls = draft.toolCallsUsed || [];

    // Always run real-world Cascadeur + OpenSim V5 physics on the drafted poses
    dom.solvingLabel.textContent = `Solving ${MOOD_PROFILES[mood]?.label || ""} V5 physics @ ${targetFps} FPS…`;
    await new Promise((r) => setTimeout(r, 12));

    const toolNote = draft.toolCallsUsed?.length ? ` · ${draft.toolCallsUsed.length} tools` : "";
    const autoNote = autoSummary ? " · Auto" : "";
    const engineTag = draft.offline ? "Built-in Engine" : `Gemini (${draft.model})`;
    const sourceLabel = `${engineTag}${toolNote}${autoNote} + AutoPhysics V5 (${targetFps} FPS)`;

    if (!isRefine && !preserveOverrides) state.physicsOverrides = null;
    runPhysicsSolve({
      name: isRefine ? state.solvedAnimation?.name || draft.name : draft.name,
      duration,
      loop: loopOverride !== null ? loopOverride : draft.loop,
      mood,
      blockingPoses: draft.blockingPoses,
      targetBlockingPoses: draft.targetBlockingPoses,
      markers: draft.markers,
      source: sourceLabel,
      fps: targetFps,
    });

    state.mood = mood;
    renderMoodPhysicsInfo(mood);
    openPreviewView();

    const fixCount = Number(draft.poseFixes) || 0;
    const fixNote = fixCount > 0 ? ` Auto-repaired ${fixCount} joint/floor issue(s).` : "";
    const dualNote = draft.targetBlockingPoses ? " Two characters synced." : "";
    const markNote = draft.markers?.length ? ` ${draft.markers.length} marker(s) added.` : "";
    const intentSummary = state.physicsReport?.poseIntent?.summary ? ` Phases: ${state.physicsReport.poseIntent.summary}.` : "";
    if (isRefine) {
      showNotice(dom.previewNotice, `Updated poses and re-solved V5 physics at ${targetFps} FPS.${dualNote}${markNote}${fixNote}`, "ok");
    } else if (autoSummary || fixNote || dualNote || markNote || intentSummary) {
      showNotice(dom.previewNotice, `${autoSummary ? `${autoSummary} · ` : ""}Pose score ${draft.poseScore}/100.${dualNote}${markNote}${fixNote}${intentSummary}`, "ok");
    }

    dom.refineCard.classList.add("hidden");
  } catch (err) {
    const target = isRefine ? dom.previewNotice : dom.composeStatus;
    showNotice(
      target,
      `Could not generate poses: ${err.message}`,
      "error"
    );
  } finally {
    state.busy = false;
    dom.btnGenerate.disabled = false;
    if (dom.btnAuto) dom.btnAuto.disabled = false;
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
  const isStudioView = state.studioView === "studio";
  const isComposeOrPreview = !isStudioView;
  dom.btnModeCompose?.classList.toggle("active", isComposeOrPreview);
  dom.btnModeCompose?.setAttribute("aria-selected", String(isComposeOrPreview));
  dom.btnModeStudio?.classList.toggle("active", isStudioView);
  dom.btnModeStudio?.setAttribute("aria-selected", String(isStudioView));

  const onStudioScreen = state.screen === "studio";
  dom.navBtnCompose?.classList.toggle("active", onStudioScreen && isComposeOrPreview);
  dom.navBtnStudio?.classList.toggle("active", onStudioScreen && isStudioView);
  dom.navBtnMcp?.classList.toggle("active", state.screen === "mcp");
  dom.navBtnSettings?.classList.toggle("active", state.screen === "apikey");
}

function setScreen(screen, { animate = true } = {}) {
  state.screen = screen;
  dom.screenWelcome.classList.toggle("hidden", screen !== "welcome");
  dom.screenApiKey.classList.toggle("hidden", screen !== "apikey");
  dom.screenMcp?.classList.toggle("hidden", screen !== "mcp");
  dom.screenStudio.classList.toggle("hidden", screen !== "studio");
  dom.btnSidebarToggle.classList.toggle("hidden", screen !== "studio");

  syncModeTabs();
  if (typeof window.scrollTo === "function") {
    window.scrollTo(0, 0);
  }

  if (screen === "welcome" && animate) triggerViewEnter(dom.screenWelcome);
  if (screen === "apikey") {
    ensureModelOption(getModel());
    if (dom.setupApiKeyInput) dom.setupApiKeyInput.value = getApiKey();
    dom.apikeyError.classList.add("hidden");
    updateKeyBadges();
    triggerViewEnter(dom.screenApiKey);
  }
  if (screen === "mcp") {
    if (dom.mcpServerUrl) dom.mcpServerUrl.value = state.mcpServerUrl;
    if (dom.mcpAutoConnect) dom.mcpAutoConnect.checked = state.mcpAutoConnect;
    renderMcpConfigPanel();
    updateMcpStatusUI();
    renderMcpActivityLog();
    if (animate) triggerViewEnter(dom.screenMcp);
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
  state.studioPlaying = false;
  rig?.setHighlightedJoint?.(null);
  dom.viewCompose.classList.remove("hidden");
  dom.viewPreview.classList.add("hidden");
  dom.viewStudio?.classList.add("hidden");
  dom.refineCard.classList.add("hidden");
  showNotice(dom.composeStatus, "", "");
  syncModeTabs();
  triggerViewEnter(dom.viewCompose);
  closeMobileSidebar();
}

function openPreviewView() {
  state.studioView = "preview";
  state.studioPlaying = false;
  rig?.setHighlightedJoint?.(null);
  dom.viewCompose.classList.add("hidden");
  dom.viewStudio?.classList.add("hidden");
  dom.viewPreview.classList.remove("hidden");
  ensureThreeScene();
  mountCanvasIn(dom.threeViewport);
  applyCameraPreset(camera, controls, state.cameraPreset, getCameraOptsForCurrentScene());
  syncModeTabs();
  syncPreviewUI();
  triggerViewEnter(dom.viewPreview);
  closeMobileSidebar();
}

function cloneStudioPosesList(list) {
  return (list || []).map((kf, idx) => ({
    time: Math.round(Number(kf.time || 0) * 100) / 100,
    name: kf.name || `Pose ${idx + 1}`,
    airborne: Boolean(kf.airborne),
    easingStyle: kf.easingStyle || kf.poses?.[0]?.easingStyle || "CubicV2",
    easingDirection: kf.easingDirection || kf.poses?.[0]?.easingDirection || "InOut",
    contacts: {
      LeftFoot: kf.contacts?.LeftFoot !== false && !kf.airborne,
      RightFoot: kf.contacts?.RightFoot !== false && !kf.airborne,
      LeftHand: Boolean(kf.contacts?.LeftHand),
      RightHand: Boolean(kf.contacts?.RightHand),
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
}

function openStudioView(posesToLoad = null) {
  state.studioView = "studio";
  if (Array.isArray(posesToLoad) && posesToLoad.length >= 2) {
    state.studioPoses = cloneStudioPosesList(posesToLoad);
    state.studioSelectedPoseIdx = 0;
    state.studioUndoStack = [];
    state.studioRedoStack = [];
    state.studioTime = 0;
  }
  state.studioPlaying = false;
  if (dom.studioMood) dom.studioMood.value = state.mood;
  if (dom.studioAutosolve) dom.studioAutosolve.checked = state.studioAutoSolve;
  syncFpsControls(state.currentFps);
  dom.viewCompose.classList.add("hidden");
  dom.viewPreview.classList.add("hidden");
  dom.viewStudio?.classList.remove("hidden");
  ensureThreeScene();
  mountCanvasIn(dom.studioViewport);
  if (targetRig) targetRig.root.visible = false;
  targetPhysicsOverlay?.setVisible(false);
  eventBurstFX?.hideAll();
  applyCameraPreset(camera, controls, state.cameraPreset);
  rig?.setHighlightedJoint?.(state.studioSelectedJoint);
  syncModeTabs();
  syncStudioUndoRedoUI();
  renderStudioPoseList();
  syncStudioInspector();
  scheduleStudioAutoSolve(true);
  updateStudioTransportUI();
  applySelectedStudioPoseToRig();
  triggerViewEnter(dom.viewStudio);
  closeMobileSidebar();
}

function syncPreviewUI() {
  const anim = getActiveAnimation();
  if (!anim) return;

  const moodLabel = MOOD_PROFILES[state.mood]?.label || "General";
  const fpsUsed = state.physicsReport?.fps || state.currentFps;
  const hasTarget = Boolean(state.targetSolvedAnimation);
  const markerCount = state.markers?.length || 0;
  dom.animTitleInput.value = anim.name;
  dom.metaMood.textContent = hasTarget ? `${moodLabel} · 2 Characters` : moodLabel;
  dom.metaDuration.textContent = `${anim.duration.toFixed(2)}s`;
  dom.metaFrames.textContent = markerCount
    ? `${anim.keyframes.length} frames · ${fpsUsed} FPS · ${markerCount} markers`
    : `${anim.keyframes.length} frames · ${fpsUsed} FPS`;
  const scoreSuffix = typeof state.lastPoseScore === "number" ? ` · Pose ${state.lastPoseScore}/100` : "";
  dom.metaSource.textContent = `${anim.source || "AutoPhysics V5"}${scoreSuffix}`;

  dom.timeMax.textContent = anim.duration.toFixed(2);
  dom.scrubber.max = String(anim.duration);
  dom.viewModeLabel.textContent = state.viewMode === "raw" ? "Base poses" : "Physics-solved";
  dom.btnModeToggle.classList.toggle("hidden", !state.rawAnimation);
  dom.btnExportTargetFbx?.classList.toggle("hidden", !hasTarget);

  // Scrubber keyframe diamonds + named event markers (teleport, summon, impact, launch)
  const markerKfs = state.rawAnimation?.keyframes || anim.keyframes;
  const maxMarkers = 14;
  const picked =
    markerKfs.length <= maxMarkers
      ? markerKfs
      : markerKfs.filter((_, i) => i % Math.ceil(markerKfs.length / maxMarkers) === 0);
  const kfDotsHtml = picked
    .map((kf) => {
      const pct = Math.max(0, Math.min(100, (kf.time / Math.max(0.01, anim.duration)) * 100));
      return `<span class="kf-dot" style="left:${pct.toFixed(2)}%"></span>`;
    })
    .join("");
  const evDotsHtml = (state.markers || [])
    .map((m) => {
      const pct = Math.max(0, Math.min(100, (m.time / Math.max(0.01, anim.duration)) * 100));
      const cls = `ev-dot ev-${escapeHtml(m.effect || "summon")}`;
      const label = `${m.name} (${m.time.toFixed(2)}s)`;
      return `<span class="${cls}" style="left:${pct.toFixed(2)}%" title="${escapeHtml(label)}"></span>`;
    })
    .join("");
  dom.scrubberMarkers.innerHTML = kfDotsHtml + evDotsHtml;

  // Real physics report metrics (AnimAi-AutoPhysics-V5-Cascadeur-OpenSim)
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
    const inter = rep?.interaction;
    dom.statImpact.textContent = typeof grfBw === "number" ? `${grfBw.toFixed(2)}× BW` : "—";
    const baseTip = typeof grfN === "number"
      ? `Peak Ground Reaction Force: ${Math.round(grfN)} N (${grfBw.toFixed(2)}× bodyweight)`
      : "Peak Ground Reaction Force measured in multiples of character bodyweight";
    dom.statImpact.title = inter?.coupled && inter.peakImpulseNs > 0
      ? `${baseTip} · Coupled collision impulse: ${inter.peakImpulseNs.toFixed(1)} N·s (${inter.contactFrames} frames, max overlap ${inter.maxPenetrationAfterStuds.toFixed(3)} st)`
      : baseTip;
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

  if (dom.statTorque) {
    const bio = rep?.biomechanics;
    const tNm = bio?.peakJointTorqueNm;
    dom.statTorque.textContent = typeof tNm === "number" ? `${Math.round(tNm)} Nm` : "—";
    dom.statTorque.title = bio
      ? `OpenSim V5 · Peak net torque ${tNm.toFixed(1)} Nm · Mean muscle activation ${Math.round((bio.meanMuscleActivation ?? 0) * 100)}% · Friction μ ${bio.frictionMu.toFixed(2)} (peak util ${(bio.peakFrictionUtil ?? 0).toFixed(2)}, ${bio.frictionSlipFrames ?? 0} slip frames)`
      : "Estimated peak net joint torque (inverse dynamics)";
  }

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
function setPlaybackSpeed(newSpeed) {
  const spd = Math.max(0.1, Math.min(2.0, Number(newSpeed) || 1.0));
  if (spd > 0.5) state.lastNonSlowSpeed = spd;
  state.speed = spd;
  if (dom.speedSelect) {
    const valStr = spd === 1 ? "1" : spd === 2 ? "2" : String(spd);
    dom.speedSelect.value = valStr;
  }
  dom.speedSegBtns?.forEach((btn) => {
    btn.classList.toggle("active", Math.abs(Number(btn.dataset.speed) - spd) < 0.01);
  });
  const isSlow = spd <= 0.5;
  if (dom.btnSlowmo) {
    dom.btnSlowmo.setAttribute("aria-pressed", String(isSlow));
    dom.btnSlowmo.textContent = isSlow ? `Slow-Mo ${spd}×` : "Slow-Mo";
  }
}

function updateTransportUI() {
  const anim = getActiveAnimation();
  if (!anim) return;
  const label = state.currentTime.toFixed(2);
  if (label !== lastTimeLabel) {
    lastTimeLabel = label;
    dom.timeNow.textContent = label;
  }
  if (dom.frameReadout) {
    const fps = Math.max(12, state.physicsReport?.fps || state.currentFps || 60);
    const totalF = Math.max(1, anim.keyframes?.length || Math.round(anim.duration * fps) + 1);
    const curF = Math.min(totalF, Math.max(1, Math.floor(state.currentTime * fps) + 1));
    dom.frameReadout.textContent = `F${curF}/${totalF}`;
  }
  dom.scrubber.value = String(Math.max(0, Math.min(anim.duration, state.currentTime)));
  dom.playLabel.textContent = state.playing ? "Pause" : "Play";
  dom.iconPause.classList.toggle("hidden", !state.playing);
  dom.iconPlay.classList.toggle("hidden", state.playing);
  dom.btnLoop.classList.toggle("active-icon", state.loop);
  dom.btnLoop.setAttribute("aria-pressed", String(state.loop));
  const isSlow = state.speed <= 0.5;
  if (dom.btnSlowmo) {
    dom.btnSlowmo.setAttribute("aria-pressed", String(isSlow));
    dom.btnSlowmo.textContent = isSlow ? `Slow-Mo ${state.speed}×` : "Slow-Mo";
  }
  dom.speedSegBtns?.forEach((btn) => {
    btn.classList.toggle("active", Math.abs(Number(btn.dataset.speed) - state.speed) < 0.01);
  });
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
   8b. Live Interactive Pose Studio (Playback + Slow-Mo + AutoSolve)
   ========================================================================== */

let studioAutoSolveTimer = null;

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

function getActiveStudioAnimation() {
  if (state.studioViewMode === "raw" && state.studioRawAnim) return state.studioRawAnim;
  return state.studioSolvedAnim || state.studioRawAnim;
}

function syncStudioUndoRedoUI() {
  if (dom.btnStudioUndo) dom.btnStudioUndo.disabled = state.studioUndoStack.length === 0;
  if (dom.btnStudioRedo) dom.btnStudioRedo.disabled = state.studioRedoStack.length === 0;
  if (dom.btnStudioPastePose) dom.btnStudioPastePose.disabled = !state.studioCopiedPose;
}

function pushStudioUndo() {
  const snapshot = {
    poses: cloneStudioPosesList(state.studioPoses),
    selectedIdx: state.studioSelectedPoseIdx,
  };
  state.studioUndoStack.push(snapshot);
  if (state.studioUndoStack.length > 30) state.studioUndoStack.shift();
  state.studioRedoStack = [];
  syncStudioUndoRedoUI();
}

function undoStudio() {
  if (!state.studioUndoStack.length) return;
  state.studioRedoStack.push({
    poses: cloneStudioPosesList(state.studioPoses),
    selectedIdx: state.studioSelectedPoseIdx,
  });
  const prev = state.studioUndoStack.pop();
  state.studioPoses = prev.poses;
  state.studioSelectedPoseIdx = Math.max(0, Math.min(state.studioPoses.length - 1, prev.selectedIdx));
  syncStudioUndoRedoUI();
  renderStudioPoseList();
  syncStudioInspector();
  applySelectedStudioPoseToRig();
  scheduleStudioAutoSolve();
  showToast("Undid pose edit");
}

function redoStudio() {
  if (!state.studioRedoStack.length) return;
  state.studioUndoStack.push({
    poses: cloneStudioPosesList(state.studioPoses),
    selectedIdx: state.studioSelectedPoseIdx,
  });
  const next = state.studioRedoStack.pop();
  state.studioPoses = next.poses;
  state.studioSelectedPoseIdx = Math.max(0, Math.min(state.studioPoses.length - 1, next.selectedIdx));
  syncStudioUndoRedoUI();
  renderStudioPoseList();
  syncStudioInspector();
  applySelectedStudioPoseToRig();
  scheduleStudioAutoSolve();
  showToast("Redid pose edit");
}

function setStudioPlaybackSpeed(newSpeed) {
  const spd = Math.max(0.1, Math.min(2.0, Number(newSpeed) || 1.0));
  if (spd > 0.5) state.studioLastNonSlowSpeed = spd;
  state.studioSpeed = spd;
  if (dom.studioSpeed) {
    dom.studioSpeed.value = spd === 1 ? "1" : spd === 2 ? "2" : String(spd);
  }
  const isSlow = spd <= 0.5;
  if (dom.btnStudioSlowmo) {
    dom.btnStudioSlowmo.setAttribute("aria-pressed", String(isSlow));
    dom.btnStudioSlowmo.textContent = isSlow ? `Slow-Mo ${spd}×` : "Slow-Mo";
  }
}

function updateStudioTransportUI() {
  const anim = getActiveStudioAnimation();
  const duration = anim?.duration || getStudioDuration();
  if (dom.studioTimeMax) dom.studioTimeMax.textContent = duration.toFixed(2);
  if (dom.studioTimeNow) dom.studioTimeNow.textContent = state.studioTime.toFixed(2);
  if (dom.studioScrubber) {
    dom.studioScrubber.max = String(duration);
    dom.studioScrubber.value = String(Math.max(0, Math.min(duration, state.studioTime)));
  }
  if (dom.studioFrameReadout) {
    const fps = Math.max(12, state.studioPhysicsReport?.fps || state.currentFps || 60);
    const totalF = Math.max(1, anim?.keyframes?.length || Math.round(duration * fps) + 1);
    const curF = Math.min(totalF, Math.max(1, Math.floor(state.studioTime * fps) + 1));
    dom.studioFrameReadout.textContent = `F${curF}/${totalF}`;
  }
  if (dom.studioPlayLabel) dom.studioPlayLabel.textContent = state.studioPlaying ? "Pause" : "Play";
  dom.studioIconPause?.classList.toggle("hidden", !state.studioPlaying);
  dom.studioIconPlay?.classList.toggle("hidden", state.studioPlaying);
  dom.btnStudioLoop?.classList.toggle("active-icon", state.studioLoop);
  dom.btnStudioLoop?.setAttribute("aria-pressed", String(state.studioLoop));
  if (dom.studioViewModeLabel) {
    dom.studioViewModeLabel.textContent = state.studioViewMode === "raw" ? "Raw" : "Solved";
  }
  if (dom.btnStudioGuides) {
    dom.btnStudioGuides.setAttribute("aria-pressed", String(state.showGuides));
    dom.btnStudioGuides.textContent = state.showGuides ? "Guides On" : "Guides";
  }
  if (dom.studioScrubberMarkers) {
    dom.studioScrubberMarkers.innerHTML = state.studioPoses
      .map((kf) => {
        const pct = Math.max(0, Math.min(100, ((Number(kf.time) || 0) / Math.max(0.01, duration)) * 100));
        return `<span class="kf-dot" style="left:${pct.toFixed(2)}%" title="${escapeHtml(kf.name || "Pose")} (${Number(kf.time || 0).toFixed(2)}s)"></span>`;
      })
      .join("");
  }
}

function runStudioAutoSolveNow() {
  if (state.studioPoses.length < 2) return;
  const moodKey = dom.studioMood?.value || state.mood;
  const profile = MOOD_PROFILES[moodKey] || MOOD_PROFILES.general;
  const fps = resolveFps(dom.studioFps, dom.studioFpsCustom);
  const duration = getStudioDuration();
  const sorted = [...state.studioPoses].sort((a, b) => a.time - b.time);

  try {
    const sanitized = sanitizeBlockingPoses(sorted, duration);
    const mergedPhysics = {
      ...DEFAULT_PHYSICS_OPTIONS,
      ...profile.physics,
      ...(state.physicsOverrides || {}),
    };
    const repaired = repairBlockingPoses(sanitized, mergedPhysics);
    const result = solvePhysicsAnimation({
      name: dom.studioAnimName?.value?.trim() || "Custom Studio Motion",
      duration,
      loop: state.studioLoop,
      priority: moodKey === "stealth" ? "Movement" : "Action",
      source: `Pose Studio + AutoPhysics V5 (${fps} FPS)`,
      fps,
      bakeMode: "dense",
      blockingPoses: repaired.poses,
      physics: mergedPhysics,
    });
    state.studioSolvedAnim = result.solvedAnimation;
    state.studioRawAnim = result.rawAnimation;
    state.studioPhysicsReport = result.physicsReport;
    state.lastPoseScore = repaired.score;
    if (dom.studioScoreMeta) dom.studioScoreMeta.textContent = `Score: ${repaired.score}/100`;
    if (dom.studioAutosolveStatus) {
      dom.studioAutosolveStatus.textContent = `AutoSolve · ${result.solvedAnimation.keyframes.length}f @ ${fps} FPS`;
    }
    if (state.studioTime > duration) state.studioTime = duration;
    updateStudioTransportUI();
  } catch (err) {
    if (dom.studioAutosolveStatus) dom.studioAutosolveStatus.textContent = "AutoSolve paused";
    console.warn("Studio AutoSolve error:", err);
  }
}

function scheduleStudioAutoSolve(immediate = false) {
  if (!state.studioAutoSolve && !immediate) {
    if (dom.studioAutosolveStatus) dom.studioAutosolveStatus.textContent = "AutoSolve Off";
    return;
  }
  clearTimeout(studioAutoSolveTimer);
  if (immediate) {
    runStudioAutoSolveNow();
    return;
  }
  if (dom.studioAutosolveStatus) dom.studioAutosolveStatus.textContent = "Solving…";
  studioAutoSolveTimer = setTimeout(() => {
    runStudioAutoSolveNow();
  }, 140);
}

function renderStudioPoseList() {
  if (!dom.studioPoseList) return;
  dom.studioPoseCount.textContent = `${state.studioPoses.length} poses`;
  dom.studioDurationMeta.textContent = `${getStudioDuration().toFixed(2)}s`;
  dom.studioPoseList.innerHTML = state.studioPoses
    .map((p, idx) => {
      const active = idx === state.studioSelectedPoseIdx ? " active" : "";
      const tag = p.airborne
        ? `<span class="pose-air-tag">Air</span>`
        : p.contacts?.LeftHand || p.contacts?.RightHand
          ? `<span>Hand IK</span>`
          : `<span>Ground</span>`;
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
  if (dom.studioPoseName) dom.studioPoseName.value = pose.name || `Pose ${state.studioSelectedPoseIdx + 1}`;
  dom.studioPoseTime.value = String(Number(pose.time || 0).toFixed(2));
  if (dom.studioPoseEasing) {
    const easing = pose.easingStyle || "CubicV2";
    const hasOpt = Array.from(dom.studioPoseEasing.options).some((o) => o.value === easing);
    if (!hasOpt) {
      const opt = document.createElement("option");
      opt.value = easing;
      opt.textContent = easing;
      dom.studioPoseEasing.appendChild(opt);
    }
    dom.studioPoseEasing.value = easing;
  }
  dom.studioPoseAirborne.checked = Boolean(pose.airborne);
  dom.studioPoseLFoot.checked = !pose.airborne && pose.contacts?.LeftFoot !== false;
  dom.studioPoseRFoot.checked = !pose.airborne && pose.contacts?.RightFoot !== false;
  if (dom.studioPoseLHand) dom.studioPoseLHand.checked = Boolean(pose.contacts?.LeftHand);
  if (dom.studioPoseRHand) dom.studioPoseRHand.checked = Boolean(pose.contacts?.RightHand);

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
  rig.setHighlightedJoint?.(state.studioSelectedJoint);
}

function mutateSelectedJoint(field, value) {
  state.studioPlaying = false;
  updateStudioTransportUI();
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
  scheduleStudioAutoSolve();
}

function addStudioPoseAtPlayhead() {
  pushStudioUndo();
  const anim = getActiveStudioAnimation();
  const last = state.studioPoses[state.studioPoses.length - 1];
  const atCurrent = state.studioTime > 0.02 && anim && Math.abs(state.studioTime - (last?.time || 0)) > 0.05;
  const nextTime = atCurrent
    ? Math.round(Math.min(10, state.studioTime) * 100) / 100
    : Math.min(10, Math.round(((last?.time || 0) + 0.4) * 100) / 100);

  let newPose;
  if (atCurrent && anim) {
    const sampled = samplePoseFast(anim, nextTime);
    const joints = R15_PART_NAMES.filter((j) => j !== "HumanoidRootPart").map((joint) => {
      const sj = sampled.joints?.[joint];
      return {
        joint,
        position: sj?.position ? [...sj.position].map((v) => Math.round(v * 100) / 100) : [0, 0, 0],
        rotationDeg: sj?.quaternion ? quatToEulerDeg(sj.quaternion).map((v) => Math.round(v * 10) / 10) : [0, 0, 0],
      };
    });
    const ltY = joints.find((j) => j.joint === "LowerTorso")?.position?.[1] ?? 0;
    const isAir = ltY > 0.85;
    newPose = {
      time: nextTime,
      name: `Pose ${state.studioPoses.length + 1}`,
      airborne: isAir,
      easingStyle: "CubicV2",
      easingDirection: "InOut",
      contacts: { LeftFoot: !isAir, RightFoot: !isAir, LeftHand: false, RightHand: false },
      poses: joints,
    };
  } else {
    newPose = last
      ? {
          ...cloneStudioPosesList([last])[0],
          time: nextTime,
          name: `Pose ${state.studioPoses.length + 1}`,
        }
      : makeNeutralStudioPose(nextTime, `Pose ${state.studioPoses.length + 1}`);
  }

  state.studioPoses.push(newPose);
  state.studioPoses.sort((a, b) => a.time - b.time);
  state.studioSelectedPoseIdx = state.studioPoses.indexOf(newPose);
  state.studioTime = newPose.time;
  state.studioPlaying = false;
  renderStudioPoseList();
  syncStudioInspector();
  updateStudioTransportUI();
  applySelectedStudioPoseToRig();
  scheduleStudioAutoSolve();
  showToast(`Added key pose at ${newPose.time.toFixed(2)}s`);
}

function duplicateStudioPose() {
  pushStudioUndo();
  const src = getSelectedStudioPose();
  const copy = {
    ...cloneStudioPosesList([src])[0],
    time: Math.min(10, Math.round(((src.time || 0) + 0.25) * 100) / 100),
    name: `${src.name || "Pose"} copy`.slice(0, 28),
  };
  state.studioPoses.splice(state.studioSelectedPoseIdx + 1, 0, copy);
  state.studioPoses.sort((a, b) => a.time - b.time);
  state.studioSelectedPoseIdx = state.studioPoses.indexOf(copy);
  state.studioTime = copy.time;
  renderStudioPoseList();
  syncStudioInspector();
  updateStudioTransportUI();
  applySelectedStudioPoseToRig();
  scheduleStudioAutoSolve();
}

function copyStudioPose() {
  const src = getSelectedStudioPose();
  state.studioCopiedPose = cloneStudioPosesList([src])[0];
  syncStudioUndoRedoUI();
  showToast(`Copied "${src.name || "Pose"}"`);
}

function pasteStudioPose() {
  if (!state.studioCopiedPose) return;
  pushStudioUndo();
  const dst = getSelectedStudioPose();
  const keepTime = dst.time;
  const pasted = cloneStudioPosesList([state.studioCopiedPose])[0];
  dst.name = pasted.name;
  dst.airborne = pasted.airborne;
  dst.easingStyle = pasted.easingStyle;
  dst.contacts = pasted.contacts;
  dst.poses = pasted.poses;
  dst.time = keepTime;
  renderStudioPoseList();
  syncStudioInspector();
  applySelectedStudioPoseToRig();
  scheduleStudioAutoSolve();
  showToast(`Pasted pose onto ${keepTime.toFixed(2)}s`);
}

function deleteStudioPose() {
  if (state.studioPoses.length <= 2) {
    showNotice(dom.studioNotice, "Keep at least 2 key poses so the physics solver can build in-betweens.", "warn");
    return;
  }
  pushStudioUndo();
  state.studioPoses.splice(state.studioSelectedPoseIdx, 1);
  state.studioSelectedPoseIdx = Math.max(0, state.studioSelectedPoseIdx - 1);
  renderStudioPoseList();
  syncStudioInspector();
  applySelectedStudioPoseToRig();
  scheduleStudioAutoSolve();
}

function groundSelectedStudioPose() {
  pushStudioUndo();
  const pose = getSelectedStudioPose();
  const kin = computeR15Kinematics(pose.poses);
  const lY = kin.worldPos?.LeftFoot?.[1] ?? 0;
  const rY = kin.worldPos?.RightFoot?.[1] ?? 0;
  const minFootY = Math.min(lY, rY) - 0.1; // account for half foot thickness
  const lt = getJointEntry(pose, "LowerTorso");
  lt.position[1] = Math.round((lt.position[1] - minFootY) * 100) / 100;
  pose.airborne = false;
  pose.contacts.LeftFoot = true;
  pose.contacts.RightFoot = true;
  state.studioPlaying = false;
  renderStudioPoseList();
  syncStudioInspector();
  applySelectedStudioPoseToRig();
  scheduleStudioAutoSolve();
  showToast("Seated feet flush on the ground");
}

function smartFixStudioPoses() {
  pushStudioUndo();
  const moodKey = dom.studioMood?.value || state.mood;
  const profile = MOOD_PROFILES[moodKey] || MOOD_PROFILES.general;
  const duration = getStudioDuration();
  const sorted = [...state.studioPoses].sort((a, b) => a.time - b.time);
  const sanitized = sanitizeBlockingPoses(sorted, duration);
  const repaired = repairBlockingPoses(sanitized, { ...DEFAULT_PHYSICS_OPTIONS, ...profile.physics });
  state.studioPoses = cloneStudioPosesList(repaired.poses);
  state.studioSelectedPoseIdx = Math.min(state.studioSelectedPoseIdx, state.studioPoses.length - 1);
  renderStudioPoseList();
  syncStudioInspector();
  applySelectedStudioPoseToRig();
  scheduleStudioAutoSolve(true);
  showNotice(
    dom.studioNotice,
    `Smart fix complete (${repaired.score}/100) · Adjusted ${repaired.fixes || 0} joint/floor limit(s).`,
    "ok"
  );
}

function mirrorStudioPose() {
  pushStudioUndo();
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
  const tmpHand = pose.contacts.LeftHand;
  pose.contacts.LeftHand = pose.contacts.RightHand;
  pose.contacts.RightHand = tmpHand;
  syncStudioInspector();
  applySelectedStudioPoseToRig();
  scheduleStudioAutoSolve();
  showToast("Mirrored pose left ↔ right");
}

function resetStudioJoint() {
  pushStudioUndo();
  const pose = getSelectedStudioPose();
  const entry = getJointEntry(pose, state.studioSelectedJoint);
  entry.rotationDeg = [0, 0, 0];
  if (state.studioSelectedJoint === "LowerTorso") entry.position = [0, 0, 0];
  syncStudioInspector();
  applySelectedStudioPoseToRig();
  scheduleStudioAutoSolve();
}

function resetStudioPose() {
  pushStudioUndo();
  const pose = getSelectedStudioPose();
  pose.airborne = false;
  pose.contacts = { LeftFoot: true, RightFoot: true, LeftHand: false, RightHand: false };
  pose.poses = R15_PART_NAMES.filter((j) => j !== "HumanoidRootPart").map((joint) => ({
    joint,
    position: [0, 0, 0],
    rotationDeg: [0, 0, 0],
  }));
  renderStudioPoseList();
  syncStudioInspector();
  applySelectedStudioPoseToRig();
  scheduleStudioAutoSolve();
  showToast("Reset pose to neutral");
}

async function enhanceStudioWithAI() {
  if (state.busy) return;
  const moodKey = dom.studioMood?.value || state.mood;
  const duration = getStudioDuration();
  const title = dom.studioAnimName?.value?.trim() || "Custom Studio Motion";
  state.busy = true;
  if (dom.btnStudioAiEnhance) {
    dom.btnStudioAiEnhance.disabled = true;
    dom.btnStudioAiEnhance.textContent = "Enhancing…";
  }
  showNotice(dom.studioNotice, "Gemini is refining your key poses, arcs, and silhouettes…", "");
  try {
    pushStudioUndo();
    const sorted = [...state.studioPoses].sort((a, b) => a.time - b.time);
    const draft = await draftPosesWithGemini({
      prompt: `Polish and upgrade this ${duration.toFixed(2)}s "${title}" animation. Keep the user's pose sequence and timing intact while improving anticipation, weight shift, torso twist, follow-through, and clean ground contacts.`,
      mood: moodKey,
      duration,
      existingPoses: sorted,
      onToolStatus: (msg) => showNotice(dom.studioNotice, msg, ""),
    });
    state.studioPoses = cloneStudioPosesList(draft.blockingPoses);
    state.studioSelectedPoseIdx = 0;
    renderStudioPoseList();
    syncStudioInspector();
    applySelectedStudioPoseToRig();
    scheduleStudioAutoSolve(true);
    showNotice(dom.studioNotice, `Enhanced with ${draft.model} (${draft.poseScore}/100). Live physics updated!`, "ok");
  } catch (err) {
    showNotice(dom.studioNotice, `AI Enhance failed: ${err.message}`, "error");
  } finally {
    state.busy = false;
    if (dom.btnStudioAiEnhance) {
      dom.btnStudioAiEnhance.disabled = false;
      dom.btnStudioAiEnhance.textContent = "AI Enhance";
    }
  }
}

function exportStudioFbx() {
  runStudioAutoSolveNow();
  const anim = state.studioSolvedAnim;
  if (!anim) return;
  const fps = state.studioPhysicsReport?.fps || state.currentFps || 60;
  const fbxText = generateFbxAscii(anim, { name: anim.name, fps });
  const safeFile =
    anim.name.replace(/[^a-zA-Z0-9_-]+/g, "_").replace(/^_+|_+$/g, "") || "AnimAi_Studio";
  downloadBlob(`${safeFile}.fbx`, fbxText, "application/octet-stream");
  showToast(`Downloaded ${safeFile}.fbx (${fps} FPS)`);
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
  const phaseNote = report.poseIntent?.summary ? ` · Phases: ${report.poseIntent.summary}` : "";
  if (!report.issues?.length) {
    showNotice(dom.studioNotice, `All ${sorted.length} poses look clean (${report.score}/100)${phaseNote}. Ready to export!`, "ok");
  } else {
    const issueSummary = report.issues.slice(0, 2).map((i) => `${i.pose}: ${i.problems[0]}`).join(" | ");
    showNotice(dom.studioNotice, `Score ${report.score}/100${phaseNote} · ${issueSummary}`, "warn");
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
    loop: state.studioLoop,
    mood: moodKey,
    blockingPoses: repaired.poses,
    source: `Pose Studio + AutoPhysics V5 (${fps} FPS)`,
    fps,
  });
  renderMoodPhysicsInfo(moodKey);
  openPreviewView();
  const fixCount = Number(repaired.fixes) || 0;
  const fixNote = fixCount > 0 ? ` Auto-adjusted ${fixCount} limit(s).` : "";
  const intentNote = state.physicsReport?.poseIntent?.summary ? ` Phases: ${state.physicsReport.poseIntent.summary}.` : "";
  showNotice(dom.previewNotice, `Solved ${state.solvedAnimation.keyframes.length} Cascadeur/OpenSim V5 frames at ${fps} FPS.${fixNote}${intentNote}`, "ok");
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
    targetSolvedAnimation: state.targetSolvedAnimation || null,
    targetRawAnimation: state.targetRawAnimation || null,
    targetPhysicsReport: state.targetPhysicsReport || null,
    targetBlockingPoses: state.targetBlockingPoses || null,
    markers: state.markers || [],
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

function exportTargetFbx() {
  const anim = state.targetSolvedAnimation;
  if (!anim) return;
  const fps = state.targetPhysicsReport?.fps || state.currentFps || 60;
  const fbxText = generateFbxAscii(anim, { name: anim.name, fps });
  const safeFile =
    (state.solvedAnimation?.name || "AnimAi_Animation")
      .replace(/[^a-zA-Z0-9_-]+/g, "_")
      .replace(/^_+|_+$/g, "") + "_Target";
  downloadBlob(`${safeFile}.fbx`, fbxText, "application/octet-stream");
  showToast(`Downloaded ${safeFile}.fbx (${fps} FPS)`);
}

function exportCurrentJson() {
  const anim = state.solvedAnimation;
  if (!anim) return;
  const safeFile =
    anim.name.replace(/[^a-zA-Z0-9_-]+/g, "_").replace(/^_+|_+$/g, "") || "AnimAi_Animation";
  const payload =
    state.targetSolvedAnimation || state.markers?.length
      ? {
          ...anim,
          markers: state.markers || [],
          ...(state.targetSolvedAnimation ? { target: state.targetSolvedAnimation } : {}),
        }
      : anim;
  downloadBlob(`${safeFile}.json`, JSON.stringify(payload, null, 2), "application/json");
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

  // Brand click returns to Welcome showcase or Compose view
  dom.brandLink.addEventListener("click", (e) => {
    e.preventDefault();
    stopSpeech();
    if (state.screen === "studio" && state.studioView === "compose") {
      setScreen("welcome");
    } else if (state.screen === "studio") {
      openComposeView();
    } else {
      setScreen("welcome");
    }
  });

  // Topbar workspace links
  dom.navBtnCompose?.addEventListener("click", () => {
    stopSpeech();
    setScreen("studio");
    openComposeView();
  });
  dom.navBtnStudio?.addEventListener("click", () => {
    stopSpeech();
    setScreen("studio");
    openStudioView();
  });
  dom.navBtnMcp?.addEventListener("click", () => {
    stopSpeech();
    closeMobileSidebar();
    setScreen("mcp");
  });
  dom.navBtnSettings?.addEventListener("click", () => {
    stopSpeech();
    closeMobileSidebar();
    setScreen("apikey");
  });

  // Mobile sidebar
  dom.btnSidebarToggle.addEventListener("click", () => {
    if (dom.sidebar.classList.contains("open")) closeMobileSidebar();
    else openMobileSidebar();
  });
  dom.sidebarBackdrop.addEventListener("click", closeMobileSidebar);

  // Welcome screen -> Studio, Pose Studio, Gemini Key & Instant 3D Demos
  dom.btnGetStarted.addEventListener("click", () => {
    setScreen("studio");
    openComposeView();
  });
  dom.btnWelcomePoseStudio?.addEventListener("click", () => {
    setScreen("studio");
    openStudioView();
  });
  dom.btnWelcomeApiKey?.addEventListener("click", () => {
    setScreen("apikey");
  });
  dom.btnWelcomeMcp?.addEventListener("click", () => {
    setScreen("mcp");
  });
  dom.btnApiKeyToMcp?.addEventListener("click", () => {
    setScreen("mcp");
  });

  // MCP Hub bindings
  dom.btnSidebarMcp?.addEventListener("click", () => {
    closeMobileSidebar();
    setScreen("mcp");
  });
  dom.btnMcpOpenStudio?.addEventListener("click", () => {
    setScreen("studio");
    if (state.solvedAnimation) openPreviewView();
    else openComposeView();
  });
  dom.mcpServerUrl?.addEventListener("input", () => {
    const cleaned = (dom.mcpServerUrl.value || "").trim().replace(/\/+$/, "");
    state.mcpServerUrl = cleaned || getDefaultMcpServerUrl();
    renderMcpConfigPanel();
  });
  dom.mcpServerUrl?.addEventListener("change", () => {
    saveMcpServerUrl(dom.mcpServerUrl.value);
    renderMcpConfigPanel();
  });
  dom.mcpAutoConnect?.addEventListener("change", () => {
    state.mcpAutoConnect = Boolean(dom.mcpAutoConnect.checked);
    try {
      localStorage.setItem(MCP_AUTO_STORAGE, String(state.mcpAutoConnect));
    } catch {
      // ignore storage errors
    }
  });
  dom.btnMcpConnect?.addEventListener("click", () => {
    if (state.mcpStatus === "online" || state.mcpStatus === "connecting") {
      disconnectMcpBridge(false);
    } else {
      saveMcpServerUrl(dom.mcpServerUrl?.value || state.mcpServerUrl);
      connectMcpBridge({ silent: false });
    }
  });
  dom.btnMcpPull?.addEventListener("click", pullLatestFromMcp);
  dom.btnMcpPush?.addEventListener("click", pushCurrentAnimationToMcp);
  dom.btnMcpCopyCmd?.addEventListener("click", async () => {
    const ok = await copyTextSafe(dom.mcpStartCmd?.textContent || "");
    showToast(ok ? "Copied server start command" : "Copy failed — select and copy manually");
  });
  dom.mcpClientTabs.forEach((btn) => {
    btn.addEventListener("click", () => {
      state.mcpClientTab = btn.dataset.mcpClient || "antigravity";
      renderMcpConfigPanel();
    });
  });
  dom.btnMcpCopyConfig?.addEventListener("click", async () => {
    const ok = await copyTextSafe(dom.mcpConfigCode?.textContent || "");
    showToast(ok ? "Copied MCP JSON config" : "Copy failed — select and copy manually");
  });
  dom.btnMcpDownloadConfig?.addEventListener("click", () => {
    const content = dom.mcpConfigCode?.textContent || "{}";
    const filename =
      state.mcpClientTab === "antigravity"
        ? "mcp_config.json"
        : state.mcpClientTab === "copilot"
          ? "vscode-mcp.json"
          : "mcp.json";
    downloadBlob(filename, content + "\n", "application/json");
    showToast(`Downloaded ${filename}`);
  });
  dom.btnMcpLoadExample?.addEventListener("click", () => {
    if (dom.mcpJsonInput) {
      dom.mcpJsonInput.value = JSON.stringify(EXAMPLE_AGENT_JSON, null, 2);
      showNotice(dom.mcpImportNotice, "Loaded example 4-pose jump slash JSON. Click 'Load into 3D Preview' or 'Edit in Pose Studio'.", "ok");
    }
  });
  dom.btnMcpImportJson?.addEventListener("click", () => {
    importAgentJson(dom.mcpJsonInput?.value || "", "preview");
  });
  dom.btnMcpImportStudio?.addEventListener("click", () => {
    importAgentJson(dom.mcpJsonInput?.value || "", "studio");
  });
  dom.mcpJsonFile?.addEventListener("change", async (e) => {
    const file = e.target.files?.[0];
    if (!file) return;
    try {
      const text = await file.text();
      if (dom.mcpJsonInput) dom.mcpJsonInput.value = text;
      importAgentJson(text, "preview");
    } catch (err) {
      showNotice(dom.mcpImportNotice, `Failed to read file: ${err.message}`, "error");
    } finally {
      e.target.value = "";
    }
  });
  dom.btnMcpClearLog?.addEventListener("click", () => {
    state.mcpActivityLog = [];
    renderMcpActivityLog();
  });

  // BYOK Gemini API key & Model settings form
  dom.btnRefreshModels.addEventListener("click", refreshLiveModels);
  dom.btnToggleKeyVis?.addEventListener("click", () => {
    if (!dom.setupApiKeyInput) return;
    const isHidden = dom.setupApiKeyInput.type === "password";
    dom.setupApiKeyInput.type = isHidden ? "text" : "password";
    dom.btnToggleKeyVis.textContent = isHidden ? "Hide" : "Show";
  });
  dom.btnSkipApiKey?.addEventListener("click", () => {
    setScreen("studio");
    openComposeView();
  });
  dom.btnClearApiKey?.addEventListener("click", () => {
    clearApiKey();
    showNotice(dom.apikeyError, "Cleared saved API key. Using Built-in Engine.", "ok");
  });

  dom.apikeyForm.addEventListener("submit", (e) => {
    e.preventDefault();
    const rawKey = (dom.setupApiKeyInput?.value || "").trim();
    const model = dom.setupModelSelect.value || DEFAULT_MODEL;
    saveApiKey(rawKey);
    saveModel(model);
    setScreen("studio");
    openComposeView();
    showToast(rawKey ? `Connected ${model} in browser` : "Saved preferences (Built-in Engine)");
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

  dom.btnNewSession.addEventListener("click", () => {
    stopSpeech();
    openComposeView();
    dom.promptTextarea.focus();
  });

  dom.btnManageKey.addEventListener("click", () => {
    closeMobileSidebar();
    setScreen("apikey");
  });

  dom.btnComposeConnectKey?.addEventListener("click", () => {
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
    state.targetSolvedAnimation = session.targetSolvedAnimation || null;
    state.targetRawAnimation = session.targetRawAnimation || null;
    state.targetPhysicsReport = session.targetPhysicsReport || null;
    state.targetBlockingPoses = session.targetBlockingPoses || null;
    state.markers = Array.isArray(session.markers) ? session.markers : [];
    clearSummonedProps();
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

  // Auto button & Speech dictation
  dom.btnAuto?.addEventListener("click", handleAutoAction);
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

  // Generate (if Auto mode is toggled ON, auto-direct mood/FPS/duration/physics first)
  dom.btnGenerate.addEventListener("click", () => {
    stopSpeech();
    if (state.autoMode && (dom.promptTextarea.value || "").trim()) {
      handleAutoAction();
      return;
    }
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
      if (camera && controls) applyCameraPreset(camera, controls, state.cameraPreset, getCameraOptsForCurrentScene());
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

  // AutoPhysics V5 real-time tuning drawer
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
    if (dom.apFrictionVal && dom.apFriction) dom.apFrictionVal.textContent = Number(dom.apFriction.value).toFixed(2);
  };
  [dom.apMass, dom.apGravity, dom.apDrag, dom.apAerial, dom.apBalance, dom.apFootlock, dom.apCushion, dom.apSpring, dom.apLift, dom.apWind, dom.apFriction]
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
      targetBlockingPoses: state.targetBlockingPoses,
      markers: state.markers,
      source: state.solvedAnimation.source || "AutoPhysics V5 (Cascadeur + OpenSim)",
      customPhysics: overrides,
      fps: state.currentFps,
    });
    renderMoodPhysicsInfo(state.mood);
    syncPreviewUI();
    if (camera && controls) applyCameraPreset(camera, controls, state.cameraPreset, getCameraOptsForCurrentScene());
    showToast(`Re-solved V5 physics (${state.currentFps} FPS)`);
  });

  dom.studioFps?.addEventListener("change", () => {
    state.currentFps = resolveFps(dom.studioFps, dom.studioFpsCustom);
    if (state.studioView === "studio") scheduleStudioAutoSolve();
  });
  dom.studioFpsCustom?.addEventListener("input", () => {
    state.currentFps = resolveFps(dom.studioFps, dom.studioFpsCustom);
    if (state.studioView === "studio") scheduleStudioAutoSolve();
  });

  // Live Pose Studio bindings
  dom.studioPoseList?.addEventListener("click", (e) => {
    const card = e.target.closest("[data-studio-pose]");
    if (!card) return;
    state.studioSelectedPoseIdx = Number(card.dataset.studioPose) || 0;
    const pose = getSelectedStudioPose();
    state.studioPlaying = false;
    state.studioTime = Number(pose.time) || 0;
    renderStudioPoseList();
    syncStudioInspector();
    updateStudioTransportUI();
    applySelectedStudioPoseToRig();
  });
  dom.btnStudioUndo?.addEventListener("click", undoStudio);
  dom.btnStudioRedo?.addEventListener("click", redoStudio);
  dom.btnStudioAiEnhance?.addEventListener("click", enhanceStudioWithAI);
  dom.btnStudioExportFbx?.addEventListener("click", exportStudioFbx);
  dom.btnStudioAddPose?.addEventListener("click", addStudioPoseAtPlayhead);
  dom.btnStudioDupPose?.addEventListener("click", duplicateStudioPose);
  dom.btnStudioCopyPose?.addEventListener("click", copyStudioPose);
  dom.btnStudioPastePose?.addEventListener("click", pasteStudioPose);
  dom.btnStudioDelPose?.addEventListener("click", deleteStudioPose);
  dom.btnStudioGround?.addEventListener("click", groundSelectedStudioPose);
  dom.btnStudioSmartFix?.addEventListener("click", smartFixStudioPoses);
  dom.btnStudioMirror?.addEventListener("click", mirrorStudioPose);
  dom.btnStudioResetJoint?.addEventListener("click", resetStudioJoint);
  dom.btnStudioResetPose?.addEventListener("click", resetStudioPose);
  dom.btnStudioValidate?.addEventListener("click", validateStudioPoses);
  dom.btnStudioSolve?.addEventListener("click", solveStudioInBetweens);

  // Studio Transport (Live Playback + Slow Motion + AutoSolve + Guides)
  dom.btnStudioPlay?.addEventListener("click", () => {
    if (!state.studioSolvedAnim && !state.studioRawAnim) runStudioAutoSolveNow();
    const anim = getActiveStudioAnimation();
    state.studioPlaying = !state.studioPlaying;
    if (state.studioPlaying && anim && state.studioTime >= anim.duration && !state.studioLoop) {
      state.studioTime = 0;
    }
    state.lastFrameMs = performance.now();
    updateStudioTransportUI();
  });
  dom.btnStudioPrev?.addEventListener("click", () => {
    const anim = getActiveStudioAnimation();
    const dur = anim?.duration || getStudioDuration();
    state.studioPlaying = false;
    const step = 1 / Math.max(12, state.studioPhysicsReport?.fps || state.currentFps || 60);
    state.studioTime = Math.max(0, Math.min(dur, state.studioTime - step));
    updateStudioTransportUI();
    if (anim && rig) rig.applySampledPose(samplePoseFast(anim, state.studioTime));
  });
  dom.btnStudioNext?.addEventListener("click", () => {
    const anim = getActiveStudioAnimation();
    const dur = anim?.duration || getStudioDuration();
    state.studioPlaying = false;
    const step = 1 / Math.max(12, state.studioPhysicsReport?.fps || state.currentFps || 60);
    state.studioTime = Math.max(0, Math.min(dur, state.studioTime + step));
    updateStudioTransportUI();
    if (anim && rig) rig.applySampledPose(samplePoseFast(anim, state.studioTime));
  });
  dom.btnStudioLoop?.addEventListener("click", () => {
    state.studioLoop = !state.studioLoop;
    updateStudioTransportUI();
  });
  dom.btnStudioSlowmo?.addEventListener("click", () => {
    setStudioPlaybackSpeed(state.studioSpeed <= 0.5 ? state.studioLastNonSlowSpeed || 1.0 : 0.25);
  });
  dom.studioSpeed?.addEventListener("change", () => {
    setStudioPlaybackSpeed(Number(dom.studioSpeed.value) || 1.0);
  });
  dom.studioAutosolve?.addEventListener("change", () => {
    state.studioAutoSolve = Boolean(dom.studioAutosolve.checked);
    if (state.studioAutoSolve) scheduleStudioAutoSolve(true);
    else if (dom.studioAutosolveStatus) dom.studioAutosolveStatus.textContent = "AutoSolve Off";
  });
  dom.btnStudioViewMode?.addEventListener("click", () => {
    state.studioViewMode = state.studioViewMode === "solved" ? "raw" : "solved";
    updateStudioTransportUI();
    const anim = getActiveStudioAnimation();
    if (anim && rig) rig.applySampledPose(samplePoseFast(anim, state.studioTime));
  });
  dom.btnStudioGuides?.addEventListener("click", () => {
    state.showGuides = !state.showGuides;
    updateStudioTransportUI();
    renderSidebar();
  });
  dom.studioScrubber?.addEventListener("input", () => {
    state.studioPlaying = false;
    state.studioTime = Number(dom.studioScrubber.value) || 0;
    const anim = getActiveStudioAnimation();
    if (anim && rig) rig.applySampledPose(samplePoseFast(anim, state.studioTime));
    updateStudioTransportUI();
  });

  // Studio Inspector bindings
  dom.studioPoseName?.addEventListener("input", () => {
    const pose = getSelectedStudioPose();
    pose.name = dom.studioPoseName.value.slice(0, 32) || `Pose ${state.studioSelectedPoseIdx + 1}`;
    dom.studioActivePoseLabel.textContent = pose.name;
    renderStudioPoseList();
  });
  dom.studioPoseTime?.addEventListener("input", () => {
    const pose = getSelectedStudioPose();
    pose.time = Math.max(0, Math.min(10, Number(dom.studioPoseTime.value) || 0));
    renderStudioPoseList();
    updateStudioTransportUI();
    scheduleStudioAutoSolve();
  });
  dom.studioPoseEasing?.addEventListener("change", () => {
    pushStudioUndo();
    const pose = getSelectedStudioPose();
    pose.easingStyle = dom.studioPoseEasing.value || "CubicV2";
    scheduleStudioAutoSolve();
  });
  dom.studioMood?.addEventListener("change", () => {
    state.mood = dom.studioMood.value || "general";
    renderMoodPhysicsInfo(state.mood);
    scheduleStudioAutoSolve(true);
  });
  dom.studioPoseAirborne?.addEventListener("change", () => {
    pushStudioUndo();
    const pose = getSelectedStudioPose();
    pose.airborne = Boolean(dom.studioPoseAirborne.checked);
    if (pose.airborne) {
      pose.contacts.LeftFoot = false;
      pose.contacts.RightFoot = false;
      dom.studioPoseLFoot.checked = false;
      dom.studioPoseRFoot.checked = false;
    }
    renderStudioPoseList();
    scheduleStudioAutoSolve();
  });
  dom.studioPoseLFoot?.addEventListener("change", () => {
    pushStudioUndo();
    const pose = getSelectedStudioPose();
    pose.contacts.LeftFoot = Boolean(dom.studioPoseLFoot.checked);
    if (pose.contacts.LeftFoot) {
      pose.airborne = false;
      dom.studioPoseAirborne.checked = false;
    }
    renderStudioPoseList();
    scheduleStudioAutoSolve();
  });
  dom.studioPoseRFoot?.addEventListener("change", () => {
    pushStudioUndo();
    const pose = getSelectedStudioPose();
    pose.contacts.RightFoot = Boolean(dom.studioPoseRFoot.checked);
    if (pose.contacts.RightFoot) {
      pose.airborne = false;
      dom.studioPoseAirborne.checked = false;
    }
    renderStudioPoseList();
    scheduleStudioAutoSolve();
  });
  dom.studioPoseLHand?.addEventListener("change", () => {
    pushStudioUndo();
    const pose = getSelectedStudioPose();
    pose.contacts.LeftHand = Boolean(dom.studioPoseLHand.checked);
    renderStudioPoseList();
    scheduleStudioAutoSolve();
  });
  dom.studioPoseRHand?.addEventListener("change", () => {
    pushStudioUndo();
    const pose = getSelectedStudioPose();
    pose.contacts.RightHand = Boolean(dom.studioPoseRHand.checked);
    renderStudioPoseList();
    scheduleStudioAutoSolve();
  });
  dom.studioJointSelect?.addEventListener("change", () => {
    state.studioSelectedJoint = dom.studioJointSelect.value;
    rig?.setHighlightedJoint?.(state.studioSelectedJoint);
    syncStudioInspector();
  });
  [dom.studioRx, dom.studioRy, dom.studioRz, dom.studioPx, dom.studioPy, dom.studioPz]
    .filter(Boolean)
    .forEach((el) => el.addEventListener("pointerdown", () => pushStudioUndo()));
  dom.studioRx?.addEventListener("input", () => mutateSelectedJoint("rx", dom.studioRx.value));
  dom.studioRy?.addEventListener("input", () => mutateSelectedJoint("ry", dom.studioRy.value));
  dom.studioRz?.addEventListener("input", () => mutateSelectedJoint("rz", dom.studioRz.value));
  dom.studioPx?.addEventListener("input", () => mutateSelectedJoint("px", dom.studioPx.value));
  dom.studioPy?.addEventListener("input", () => mutateSelectedJoint("py", dom.studioPy.value));
  dom.studioPz?.addEventListener("input", () => mutateSelectedJoint("pz", dom.studioPz.value));

  // Preview Slow-Motion & Transport Controls
  dom.btnStepPrev?.addEventListener("click", () => {
    const anim = getActiveAnimation();
    if (!anim) return;
    state.playing = false;
    const step = 1 / Math.max(12, state.physicsReport?.fps || state.currentFps || 60);
    state.currentTime = Math.max(0, Math.min(anim.duration, state.currentTime - step));
    updateTransportUI();
  });
  dom.btnStepNext?.addEventListener("click", () => {
    const anim = getActiveAnimation();
    if (!anim) return;
    state.playing = false;
    const step = 1 / Math.max(12, state.physicsReport?.fps || state.currentFps || 60);
    state.currentTime = Math.max(0, Math.min(anim.duration, state.currentTime + step));
    updateTransportUI();
  });
  dom.btnSlowmo?.addEventListener("click", () => {
    setPlaybackSpeed(state.speed <= 0.5 ? state.lastNonSlowSpeed || 1.0 : 0.25);
  });
  dom.speedSegBtns?.forEach((btn) => {
    btn.addEventListener("click", () => setPlaybackSpeed(Number(btn.dataset.speed) || 1.0));
  });
  dom.speedSelect.addEventListener("change", () => {
    setPlaybackSpeed(Number(dom.speedSelect.value) || 1.0);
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
  dom.btnExportTargetFbx?.addEventListener("click", exportTargetFbx);
  dom.btnExportJson.addEventListener("click", exportCurrentJson);

  // Keyboard shortcuts (Space play/pause, S slow-mo, Left/Right step, Ctrl+Z/Shift+Z undo/redo, 1-5 cams)
  window.addEventListener("keydown", (e) => {
    if (["INPUT", "TEXTAREA", "SELECT", "BUTTON"].includes(document.activeElement?.tagName || "")) return;
    if (state.screen !== "studio") return;

    if (state.studioView === "preview") {
      if (e.key === " ") {
        e.preventDefault();
        dom.btnPlayPause.click();
      } else if (e.key === "s" || e.key === "S") {
        e.preventDefault();
        setPlaybackSpeed(state.speed <= 0.5 ? state.lastNonSlowSpeed || 1.0 : 0.25);
        showToast(state.speed <= 0.5 ? `Slow-Mo ${state.speed}×` : `Speed ${state.speed}×`);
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
          applyCameraPreset(camera, controls, chosen, getCameraOptsForCurrentScene());
        }
      }
    } else if (state.studioView === "studio") {
      if ((e.metaKey || e.ctrlKey) && (e.key === "z" || e.key === "Z")) {
        e.preventDefault();
        if (e.shiftKey) redoStudio();
        else undoStudio();
      } else if ((e.metaKey || e.ctrlKey) && (e.key === "y" || e.key === "Y")) {
        e.preventDefault();
        redoStudio();
      } else if (e.key === " ") {
        e.preventDefault();
        dom.btnStudioPlay?.click();
      } else if (e.key === "s" || e.key === "S") {
        e.preventDefault();
        setStudioPlaybackSpeed(state.studioSpeed <= 0.5 ? state.studioLastNonSlowSpeed || 1.0 : 0.25);
        showToast(state.studioSpeed <= 0.5 ? `Slow-Mo ${state.studioSpeed}×` : `Speed ${state.studioSpeed}×`);
      } else if (e.key === "ArrowLeft" || e.key === "ArrowRight") {
        e.preventDefault();
        (e.key === "ArrowRight" ? dom.btnStudioNext : dom.btnStudioPrev)?.click();
      } else if (["1", "2", "3", "4", "5"].includes(e.key)) {
        const presets = ["three_quarter", "front", "side", "back", "top"];
        const chosen = presets[Number(e.key) - 1];
        if (chosen && camera && controls) {
          state.cameraPreset = chosen;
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

      const targetAnim = getActiveTargetAnimation();
      if (targetRig && targetAnim) {
        targetRig.root.visible = true;
        const targetSampled = samplePoseFast(targetAnim, state.currentTime);
        targetRig.applySampledPose(targetSampled);
        if (state.showGuides && state.targetPhysicsReport && state.viewMode === "physics") {
          targetPhysicsOverlay?.update(state.targetPhysicsReport, targetSampled.wrappedTime, targetRig);
        } else {
          targetPhysicsOverlay?.setVisible(false);
        }
      } else if (targetRig) {
        targetRig.root.visible = false;
        targetPhysicsOverlay?.setVisible(false);
      }

      updateSummonedProps(sampled.wrappedTime);
      eventBurstFX?.update(state.markers, sampled.wrappedTime, rig, targetRig);

      if (state.showGuides && state.physicsReport && state.viewMode === "physics") {
        physicsOverlay.update(state.physicsReport, sampled.wrappedTime, rig);
      } else {
        physicsOverlay.setVisible(false);
      }
    }
  } else if (state.studioView === "studio") {
    if (targetRig) targetRig.root.visible = false;
    targetPhysicsOverlay?.setVisible(false);
    eventBurstFX?.hideAll();

    const anim = getActiveStudioAnimation();
    if (state.studioPlaying && anim && anim.duration > 0) {
      state.studioTime += dt * state.studioSpeed;
      if (state.studioTime >= anim.duration) {
        if (state.studioLoop) {
          state.studioTime = wrapTimestamp(state.studioTime, anim.duration, true);
        } else {
          state.studioTime = anim.duration;
          state.studioPlaying = false;
        }
      }
      const sampled = samplePoseFast(anim, state.studioTime);
      rig.applySampledPose(sampled);
      updateStudioTransportUI();
      if (state.showGuides && state.studioPhysicsReport && state.studioViewMode === "solved") {
        physicsOverlay?.update(state.studioPhysicsReport, sampled.wrappedTime, rig);
      } else {
        physicsOverlay?.setVisible(false);
      }
    } else if (state.showGuides && state.studioPhysicsReport && state.studioViewMode === "solved") {
      physicsOverlay?.update(state.studioPhysicsReport, state.studioTime, rig);
    } else {
      physicsOverlay?.setVisible(false);
    }
  }

  controls.update();
  renderer.render(scene, camera);
}

/* ==========================================================================
   11b. MCP Live Bridge, Config Generator & Offline Agent JSON Import
   ========================================================================== */

const EXAMPLE_AGENT_JSON = {
  name: "Agent Leap Slash",
  duration: 1.4,
  loop: false,
  priority: "Action",
  fps: 60,
  blockingPoses: [
    {
      time: 0.0,
      name: "Coil Wind-Up",
      airborne: false,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [
        { joint: "LowerTorso", position: [0, -0.45, 0.3], rotationDeg: [18, -32, 0] },
        { joint: "UpperTorso", rotationDeg: [16, -24, 0] },
        { joint: "Head", rotationDeg: [-14, 42, 0] },
        { joint: "RightUpperArm", rotationDeg: [35, 18, 42] },
        { joint: "RightLowerArm", rotationDeg: [48, 0, 0] },
        { joint: "LeftUpperArm", rotationDeg: [-22, -12, -26] },
        { joint: "LeftLowerArm", rotationDeg: [30, 0, 0] },
        { joint: "RightUpperLeg", rotationDeg: [36, 0, 6] },
        { joint: "RightLowerLeg", rotationDeg: [-58, 0, 0] },
        { joint: "LeftUpperLeg", rotationDeg: [24, 0, -6] },
        { joint: "LeftLowerLeg", rotationDeg: [-44, 0, 0] },
      ],
    },
    {
      time: 0.48,
      name: "Airborne Apex",
      airborne: true,
      contacts: { LeftFoot: false, RightFoot: false },
      poses: [
        { joint: "LowerTorso", position: [0, 1.85, -0.7], rotationDeg: [-14, -40, -10] },
        { joint: "UpperTorso", rotationDeg: [-18, -30, 0] },
        { joint: "Head", rotationDeg: [18, 48, 0] },
        { joint: "RightUpperArm", rotationDeg: [-135, 12, 32] },
        { joint: "RightLowerArm", rotationDeg: [28, 0, 0] },
        { joint: "LeftUpperArm", rotationDeg: [-38, 10, -28] },
        { joint: "LeftLowerArm", rotationDeg: [42, 0, 0] },
        { joint: "RightUpperLeg", rotationDeg: [48, 0, 8] },
        { joint: "RightLowerLeg", rotationDeg: [-72, 0, 0] },
        { joint: "LeftUpperLeg", rotationDeg: [-18, 0, -6] },
        { joint: "LeftLowerLeg", rotationDeg: [-48, 0, 0] },
      ],
    },
    {
      time: 0.88,
      name: "Strike Slam",
      airborne: false,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [
        { joint: "LowerTorso", position: [0, -0.35, -1.6], rotationDeg: [26, 38, 6] },
        { joint: "UpperTorso", rotationDeg: [24, 28, -4] },
        { joint: "Head", rotationDeg: [-22, -46, 0] },
        { joint: "RightUpperArm", rotationDeg: [78, -34, -22] },
        { joint: "RightLowerArm", rotationDeg: [18, 0, 0] },
        { joint: "LeftUpperArm", rotationDeg: [-32, 18, -42] },
        { joint: "LeftLowerArm", rotationDeg: [34, 0, 0] },
        { joint: "RightUpperLeg", rotationDeg: [42, 0, 10] },
        { joint: "RightLowerLeg", rotationDeg: [-52, 0, 0] },
        { joint: "LeftUpperLeg", rotationDeg: [-28, 0, -8] },
        { joint: "LeftLowerLeg", rotationDeg: [-32, 0, 0] },
      ],
    },
    {
      time: 1.4,
      name: "Guard Recovery",
      airborne: false,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [
        { joint: "LowerTorso", position: [0, -0.05, -1.55], rotationDeg: [4, 12, 0] },
        { joint: "UpperTorso", rotationDeg: [4, 8, 0] },
        { joint: "Head", rotationDeg: [-4, -18, 0] },
        { joint: "RightUpperArm", rotationDeg: [24, -10, 18] },
        { joint: "RightLowerArm", rotationDeg: [42, 0, 0] },
        { joint: "LeftUpperArm", rotationDeg: [18, 8, -16] },
        { joint: "LeftLowerArm", rotationDeg: [36, 0, 0] },
        { joint: "RightUpperLeg", rotationDeg: [10, 0, 4] },
        { joint: "RightLowerLeg", rotationDeg: [-16, 0, 0] },
        { joint: "LeftUpperLeg", rotationDeg: [-8, 0, -4] },
        { joint: "LeftLowerLeg", rotationDeg: [-12, 0, 0] },
      ],
    },
  ],
};

function saveMcpServerUrl(url) {
  const cleaned = (url || "").trim().replace(/\/+$/, "") || getDefaultMcpServerUrl();
  state.mcpServerUrl = cleaned;
  try {
    localStorage.setItem(MCP_URL_STORAGE, cleaned);
  } catch {
    // ignore storage errors
  }
  return cleaned;
}

function logMcpEvent(message, tone = "") {
  const time = new Date().toLocaleTimeString([], { hour12: false });
  state.mcpActivityLog.unshift({ time, message, tone });
  state.mcpActivityLog = state.mcpActivityLog.slice(0, 25);
  renderMcpActivityLog();
}

function renderMcpActivityLog() {
  if (!dom.mcpActivityLog) return;
  if (!state.mcpActivityLog.length) {
    dom.mcpActivityLog.innerHTML = `<li class="mcp-log-empty">No MCP events yet. Connect to a local server or import JSON.</li>`;
    return;
  }
  dom.mcpActivityLog.innerHTML = state.mcpActivityLog
    .map((entry) => {
      const cls = entry.tone === "ok" ? "mcp-log-ok" : entry.tone === "err" ? "mcp-log-err" : "";
      return `<li class="${cls}">[${escapeHtml(entry.time)}] ${escapeHtml(entry.message)}</li>`;
    })
    .join("");
}

async function copyTextSafe(text) {
  try {
    if (navigator.clipboard?.writeText) {
      await navigator.clipboard.writeText(text);
      return true;
    }
  } catch {
    // fallback below
  }
  try {
    const ta = document.createElement("textarea");
    ta.value = text;
    ta.style.position = "fixed";
    ta.style.opacity = "0";
    document.body.appendChild(ta);
    ta.select();
    const ok = document.execCommand("copy");
    document.body.removeChild(ta);
    return ok;
  } catch {
    return false;
  }
}

function buildMcpClientConfig(baseUrl, clientTab = state.mcpClientTab) {
  const clean = (baseUrl || getDefaultMcpServerUrl()).replace(/\/+$/, "");
  if (clientTab === "http") {
    return {
      path: "~/.agents/mcp.json (or project .mcp.json)",
      config: {
        mcpServers: {
          cascauder: {
            type: "http",
            url: `${clean}/mcp/freebuff`,
          },
        },
      },
    };
  }
  if (clientTab === "copilot") {
    return {
      path: ".vscode/mcp.json (or VS Code User mcp.json)",
      config: {
        servers: {
          cascauder: {
            type: "http",
            url: `${clean}/mcp/copilot`,
          },
        },
      },
    };
  }
  if (clientTab === "stdio") {
    return {
      path: "Stdio bridge config (requires built dist/src/stdio-bridge.js)",
      config: {
        mcpServers: {
          cascauder: {
            command: "node",
            args: [
              "<PATH_TO_CASCAUDER>/dist/src/stdio-bridge.js",
              "--url",
              `${clean}/mcp`,
              "--agent",
              "antigravity",
            ],
          },
        },
      },
    };
  }
  return {
    path: "~/.gemini/config/mcp_config.json",
    config: {
      mcpServers: {
        cascauder: {
          url: `${clean}/mcp/antigravity`,
        },
      },
    },
  };
}

function renderMcpConfigPanel() {
  const { path, config } = buildMcpClientConfig(state.mcpServerUrl, state.mcpClientTab);
  dom.mcpClientTabs.forEach((btn) => {
    const active = (btn.dataset.mcpClient || "antigravity") === state.mcpClientTab;
    btn.classList.toggle("active", active);
    btn.setAttribute("aria-selected", String(active));
  });
  if (dom.mcpConfigPath) dom.mcpConfigPath.textContent = path;
  if (dom.mcpConfigCode) dom.mcpConfigCode.textContent = JSON.stringify(config, null, 2);
}

function updateMcpStatusUI() {
  const s = state.mcpStatus;
  if (dom.mcpStatusDot) {
    dom.mcpStatusDot.className = `mcp-dot ${s === "online" ? "online" : s === "connecting" ? "connecting" : s === "error" ? "error" : ""}`;
  }
  if (dom.mcpConnBadge) {
    dom.mcpConnBadge.className = `mcp-badge mcp-badge-${s}`;
    const badgeDot = dom.mcpConnBadge.querySelector(".mcp-dot");
    if (badgeDot) {
      badgeDot.className = `mcp-dot ${s === "online" ? "online" : s === "connecting" ? "connecting" : s === "error" ? "error" : ""}`;
    }
  }
  if (dom.mcpConnBadgeText) {
    dom.mcpConnBadgeText.textContent =
      s === "online"
        ? state.mcpSessions > 0
          ? `Connected · ${state.mcpSessions} agent${state.mcpSessions === 1 ? "" : "s"}`
          : "Connected · Ready"
        : s === "connecting"
          ? "Connecting…"
          : s === "error"
            ? "Connection failed"
            : "Disconnected";
  }
  if (dom.btnMcpConnect) {
    dom.btnMcpConnect.textContent = s === "online" || s === "connecting" ? "Disconnect" : "Connect";
    dom.btnMcpConnect.classList.toggle("btn-secondary", s === "online");
    dom.btnMcpConnect.classList.toggle("btn-primary", s !== "online");
  }
  if (dom.mcpSessionCount) {
    dom.mcpSessionCount.textContent = `${state.mcpSessions} active agent session${state.mcpSessions === 1 ? "" : "s"}`;
  }
  if (dom.sidebarMcpState) {
    dom.sidebarMcpState.textContent =
      s === "online" ? (state.mcpSessions > 0 ? `${state.mcpSessions} Live` : "Live") : s === "connecting" ? "…" : "Offline";
  }
}

function applyRemoteMcpState(payload, reason = "state", { forceOpenPreview = false } = {}) {
  if (!payload || typeof payload !== "object") return;
  if (typeof payload.status?.mcpServer?.activeSessions === "number") {
    state.mcpSessions = payload.status.mcpServer.activeSessions;
  }
  updateMcpStatusUI();

  if (reason === "playback_updated" && payload.playback) {
    const pb = payload.playback;
    if (typeof pb.playing === "boolean") state.playing = pb.playing;
    if (typeof pb.currentTime === "number") state.currentTime = pb.currentTime;
    if (typeof pb.speed === "number") setPlaybackSpeed(pb.speed);
    if (pb.cameraPreset) {
      state.cameraPreset = pb.cameraPreset;
      dom.camBtns.forEach((b) => b.classList.toggle("active", b.dataset.cam === pb.cameraPreset));
      if (camera && controls) applyCameraPreset(camera, controls, pb.cameraPreset, getCameraOptsForCurrentScene());
    }
    if (state.screen === "studio" && state.studioView === "preview") {
      updateTransportUI();
    }
    logMcpEvent(`Playback updated (${pb.playing ? "playing" : "paused"} @ ${(pb.currentTime ?? 0).toFixed(2)}s, ${pb.cameraPreset || state.cameraPreset})`);
    return;
  }

  const shouldLoadAnim =
    forceOpenPreview ||
    reason === "animation_synced" ||
    reason === "physics_solved" ||
    reason === "view_mode_changed";

  if (!shouldLoadAnim || !payload.animation) return;

  // Avoid echoing our own browser -> server push
  if (reason === "animation_synced" && Date.now() - state.mcpIgnoreNextEchoAt < 2500) {
    state.mcpIgnoreNextEchoAt = 0;
    return;
  }

  try {
    const anim = normalizeAnimation({
      ...payload.animation,
      keyframes: payload.animation.keyframes || [],
    });
    const rawAnim = payload.rawAnimation
      ? normalizeAnimation({
          ...payload.rawAnimation,
          keyframes: payload.rawAnimation.keyframes || [],
        })
      : null;

    state.solvedAnimation = anim;
    state.rawAnimation = rawAnim;
    state.physicsReport =
      payload.physicsReport ||
      analyzeAnimationPhysics(anim, payload.physicsParams?.fps || 30);
    state.blockingPoses = rawAnim?.keyframes?.length >= 2 ? cloneStudioPosesList(rawAnim.keyframes) : null;
    state.targetSolvedAnimation = null;
    state.targetRawAnimation = null;
    state.targetPhysicsReport = null;
    state.targetBlockingPoses = null;
    state.markers = [];
    clearSummonedProps();
    state.viewMode = payload.activeViewMode === "raw" && rawAnim ? "raw" : "physics";
    state.loop = Boolean(anim.loop);
    state.currentTime = typeof payload.playback?.currentTime === "number" ? payload.playback.currentTime : 0;
    state.playing = payload.playback?.playing !== false;
    state.savedForCurrent = false;
    state.activeSessionId = null;

    if (forceOpenPreview || state.screen === "studio" || reason === "physics_solved" || reason === "animation_synced") {
      setScreen("studio");
      openPreviewView();
    } else if (state.studioView === "preview") {
      syncPreviewUI();
    }

    const msg = `Synced "${anim.name}" (${anim.keyframes.length}f, ${anim.duration.toFixed(2)}s)`;
    logMcpEvent(msg, "ok");
    showToast(`MCP: ${msg}`);
  } catch (err) {
    logMcpEvent(`Failed to apply animation: ${err.message}`, "err");
  }
}

function disconnectMcpBridge(silent = false) {
  if (state.mcpEventSource) {
    try {
      state.mcpEventSource.close();
    } catch {
      // ignore
    }
    state.mcpEventSource = null;
  }
  state.mcpStatus = "offline";
  state.mcpSessions = 0;
  updateMcpStatusUI();
  if (!silent) {
    showNotice(dom.mcpConnNotice, "Disconnected from MCP bridge.", "");
    logMcpEvent("Disconnected from bridge");
  }
}

async function connectMcpBridge({ silent = false } = {}) {
  disconnectMcpBridge(true);
  const baseUrl = state.mcpServerUrl.replace(/\/+$/, "");
  state.mcpStatus = "connecting";
  updateMcpStatusUI();
  if (!silent) {
    showNotice(dom.mcpConnNotice, `Checking ${baseUrl}/api/health…`, "");
  }

  try {
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), 4000);
    const res = await fetch(`${baseUrl}/api/health`, { signal: controller.signal });
    clearTimeout(timer);
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    const health = await res.json();

    const es = new EventSource(`${baseUrl}/api/events?client=interactive`);
    state.mcpEventSource = es;

    es.addEventListener("state", (evt) => {
      try {
        const data = JSON.parse(evt.data);
        state.mcpStatus = "online";
        state.mcpSessions = data.status?.mcpServer?.activeSessions ?? health.status?.mcpServer?.activeSessions ?? 0;
        updateMcpStatusUI();
        logMcpEvent(`Connected to ${baseUrl} (${state.mcpSessions} active agent session${state.mcpSessions === 1 ? "" : "s"})`, "ok");
        if (!silent) {
          showNotice(dom.mcpConnNotice, `Connected live to ${baseUrl}. AI agents can push animations here via ${baseUrl}/mcp/antigravity.`, "ok");
        }
      } catch (err) {
        logMcpEvent(`Invalid SSE state payload: ${err.message}`, "err");
      }
    });

    es.addEventListener("update", (evt) => {
      try {
        const packet = JSON.parse(evt.data);
        applyRemoteMcpState(packet.state, packet.reason);
      } catch (err) {
        logMcpEvent(`Invalid SSE update payload: ${err.message}`, "err");
      }
    });

    es.onerror = () => {
      if (state.mcpEventSource !== es) return;
      state.mcpStatus = "error";
      updateMcpStatusUI();
      if (!silent) {
        showNotice(dom.mcpConnNotice, `Lost connection to ${baseUrl}. Make sure the local server is running (npm start).`, "warn");
      }
    };
  } catch (err) {
    state.mcpStatus = "error";
    state.mcpSessions = 0;
    updateMcpStatusUI();
    if (!silent) {
      showNotice(
        dom.mcpConnNotice,
        `Could not reach ${baseUrl} (${err.name === "AbortError" ? "timeout" : err.message}). Run "npm start" locally, or use Offline Agent JSON Import below.`,
        "warn"
      );
      logMcpEvent(`Connect failed for ${baseUrl}: ${err.message}`, "err");
    }
  }
}

async function pullLatestFromMcp() {
  const baseUrl = state.mcpServerUrl.replace(/\/+$/, "");
  try {
    const res = await fetch(`${baseUrl}/api/state`);
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    const data = await res.json();
    state.mcpStatus = "online";
    applyRemoteMcpState(data, "manual_pull", { forceOpenPreview: true });
    showNotice(dom.mcpConnNotice, `Pulled "${data.animation?.name || "animation"}" from ${baseUrl}.`, "ok");
  } catch (err) {
    showNotice(dom.mcpConnNotice, `Could not pull from ${baseUrl}: ${err.message}`, "error");
    logMcpEvent(`Pull failed: ${err.message}`, "err");
  }
}

async function pushCurrentAnimationToMcp() {
  const anim = state.solvedAnimation || state.studioSolvedAnim;
  if (!anim) {
    showNotice(dom.mcpConnNotice, "Create or load an animation first before pushing to MCP.", "warn");
    return;
  }
  const baseUrl = state.mcpServerUrl.replace(/\/+$/, "");
  try {
    state.mcpIgnoreNextEchoAt = Date.now();
    const res = await fetch(`${baseUrl}/api/studio-sync`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        name: anim.name,
        duration: anim.duration,
        loop: anim.loop,
        priority: anim.priority || "Action",
        source: anim.source || "Cascauder Web Studio",
        origin: "studio",
        keyframes: anim.keyframes,
      }),
    });
    const out = await res.json();
    if (!res.ok || !out.ok) throw new Error(out.error || `HTTP ${res.status}`);
    showNotice(dom.mcpConnNotice, `Pushed "${anim.name}" (${anim.keyframes.length}f) to ${baseUrl}. Agents can inspect it with get_contact_sheet / pause_and_inspect.`, "ok");
    logMcpEvent(`Pushed "${anim.name}" to MCP server`, "ok");
    showToast("Pushed animation to MCP server");
  } catch (err) {
    state.mcpIgnoreNextEchoAt = 0;
    showNotice(dom.mcpConnNotice, `Push failed (${baseUrl}): ${err.message}`, "error");
    logMcpEvent(`Push failed: ${err.message}`, "err");
  }
}

function importAgentJson(rawText, destination = "preview") {
  const trimmed = (rawText || "").trim();
  if (!trimmed) {
    showNotice(dom.mcpImportNotice, "Paste an animation JSON payload or click 'Load example JSON' first.", "warn");
    return;
  }
  let parsed;
  try {
    parsed = JSON.parse(trimmed);
  } catch (err) {
    showNotice(dom.mcpImportNotice, `Invalid JSON: ${err.message}`, "error");
    return;
  }

  const name = String(parsed.name || "Agent Animation").slice(0, 64);
  const rawList = Array.isArray(parsed.blockingPoses)
    ? parsed.blockingPoses
    : Array.isArray(parsed.blocking_poses)
      ? parsed.blocking_poses
      : null;
  const kfList = Array.isArray(parsed.keyframes) ? parsed.keyframes : null;

  try {
    if (rawList && rawList.length >= 2) {
      const maxT = rawList.reduce((m, k) => Math.max(m, Number(k.time) || 0), 0.5);
      const duration = Math.max(0.25, Math.min(10, Number(parsed.duration) || maxT));
      const sanitized = sanitizeBlockingPoses(rawList, duration);
      if (destination === "studio") {
        if (dom.studioAnimName) dom.studioAnimName.value = name;
        setScreen("studio");
        openStudioView(sanitized);
        logMcpEvent(`Imported "${name}" (${sanitized.length} blocking poses) into Pose Studio`, "ok");
        showToast(`Loaded "${name}" in Pose Studio`);
        return;
      }
      runPhysicsSolve({
        name,
        duration,
        loop: Boolean(parsed.loop),
        mood: MOOD_PROFILES[parsed.mood] ? parsed.mood : state.mood,
        blockingPoses: sanitized,
        markers: Array.isArray(parsed.markers) ? sanitizeMarkers(parsed.markers, duration) : [],
        source: parsed.source || "MCP Agent JSON + AutoPhysics V5",
        fps: Number(parsed.fps) || state.currentFps || 60,
      });
      setScreen("studio");
      openPreviewView();
      logMcpEvent(`Imported & solved "${name}" (${sanitized.length} blocking poses)`, "ok");
      showNotice(dom.mcpImportNotice, `Imported and solved "${name}"!`, "ok");
      showToast(`Loaded "${name}" in 3D Preview`);
      return;
    }

    if (kfList && kfList.length >= 1) {
      const anim = normalizeAnimation({
        id: `agent-json-${Date.now()}`,
        name,
        duration: Number(parsed.duration) || undefined,
        loop: Boolean(parsed.loop),
        priority: parsed.priority || "Action",
        source: parsed.source || "MCP Agent JSON",
        keyframes: kfList,
      });
      if (destination === "studio" && kfList.length >= 2) {
        if (dom.studioAnimName) dom.studioAnimName.value = name;
        setScreen("studio");
        openStudioView(anim.keyframes);
        logMcpEvent(`Imported "${name}" (${anim.keyframes.length} keyframes) into Pose Studio`, "ok");
        showToast(`Loaded "${name}" in Pose Studio`);
        return;
      }
      state.solvedAnimation = anim;
      state.rawAnimation = null;
      state.physicsReport = analyzeAnimationPhysics(anim, Number(parsed.fps) || 60);
      state.blockingPoses = anim.keyframes.length >= 2 ? cloneStudioPosesList(anim.keyframes) : null;
      state.targetSolvedAnimation = null;
      state.targetRawAnimation = null;
      state.targetPhysicsReport = null;
      state.targetBlockingPoses = null;
      state.markers = Array.isArray(parsed.markers) ? sanitizeMarkers(parsed.markers, anim.duration) : [];
      clearSummonedProps();
      state.viewMode = "physics";
      state.currentTime = 0;
      state.playing = true;
      state.loop = Boolean(anim.loop);
      state.savedForCurrent = false;
      state.activeSessionId = null;
      setScreen("studio");
      openPreviewView();
      logMcpEvent(`Imported "${name}" (${anim.keyframes.length} keyframes)`, "ok");
      showNotice(dom.mcpImportNotice, `Imported "${name}" into 3D Preview!`, "ok");
      showToast(`Loaded "${name}" in 3D Preview`);
      return;
    }

    showNotice(dom.mcpImportNotice, "JSON must include either 'blockingPoses' (2+ poses) or 'keyframes' (1+ keyframes).", "warn");
  } catch (err) {
    showNotice(dom.mcpImportNotice, `Failed to import animation JSON: ${err.message}`, "error");
    logMcpEvent(`JSON import error: ${err.message}`, "err");
  }
}

/* ==========================================================================
   12. Bootstrap
   ========================================================================== */

applyTheme(state.theme);
bindEvents();
updateKeyBadges();
updateDurationPreview();
renderMoodPhysicsInfo(state.mood);
renderMcpConfigPanel();
updateMcpStatusUI();
renderMcpActivityLog();
setScreen("welcome", { animate: false });

if (state.mcpAutoConnect) {
  connectMcpBridge({ silent: true });
}

requestAnimationFrame(animate);

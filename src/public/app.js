import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import {
  applyCameraPreset,
  createPhysicsOverlay,
  createR15Rig,
  createStudioEnvironment,
} from "/r15-rig.js";
import { sampleAnimationAtTime, wrapTimestamp } from "/shared/easing.js";

const $ = (id) => document.getElementById(id);

const state = {
  animation: null,
  physicsReport: null,
  rawAnimation: null,
  viewMode: "physics",
  blockingPoses: [],
  blockingSourceKey: null,
  activeTab: "physics",
  bakeMode: "dense",
  exportBakeMode: "dense",
  overlayInfo: null,
  playback: {
    playing: true,
    currentTime: 0,
    speed: 1,
    pausedBy: null,
    highlightedTimestamp: null,
    cameraPreset: "three_quarter",
  },
  status: null,
  connections: null,
  activeAgentTab: "antigravity",
  includeStudioMcp: true,
  scrubbing: false,
  lastFrameMs: performance.now(),
};

function escapeHtml(v) {
  return String(v ?? "")
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;")
    .replace(/'/g, "&#39;");
}

function showToast(msg) {
  const el = $("toast");
  el.textContent = msg;
  el.classList.remove("hidden");
  clearTimeout(showToast._t);
  showToast._t = setTimeout(() => el.classList.add("hidden"), 2400);
}

async function copyText(text, label) {
  try {
    await navigator.clipboard.writeText(text);
    showToast(`Copied ${label}`);
  } catch {
    const ta = document.createElement("textarea");
    ta.value = text;
    document.body.appendChild(ta);
    ta.select();
    document.execCommand("copy");
    ta.remove();
    showToast(`Copied ${label}`);
  }
}

async function api(path, opts = {}) {
  const res = await fetch(path, {
    headers: { "Content-Type": "application/json", ...(opts.headers || {}) },
    ...opts,
  });
  const data = await res.json().catch(() => ({}));
  if (!res.ok) {
    throw new Error(data.error || `HTTP ${res.status}`);
  }
  return data;
}

// --- Three.js Live 3D Viewport Setup ---
const canvas = $("viewport-canvas");
const canvasWrap = $("canvas-wrap");
const scene = new THREE.Scene();
createStudioEnvironment(scene);
const rig = createR15Rig();
scene.add(rig.root);
const physicsOverlay = createPhysicsOverlay();
scene.add(physicsOverlay.group);

const camera = new THREE.PerspectiveCamera(
  42,
  Math.max(1, canvasWrap.clientWidth) / Math.max(1, canvasWrap.clientHeight),
  0.1,
  120
);
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.setSize(canvasWrap.clientWidth, canvasWrap.clientHeight, false);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.outputColorSpace = THREE.SRGBColorSpace;

const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
applyCameraPreset(camera, controls, "three_quarter");

function handleResize() {
  const w = Math.max(1, canvasWrap.clientWidth);
  const h = Math.max(1, canvasWrap.clientHeight);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h, false);
  drawTelemetry();
}
window.addEventListener("resize", handleResize);
if (typeof ResizeObserver !== "undefined") {
  new ResizeObserver(() => handleResize()).observe(canvasWrap);
}

// --- Timeline helpers ---
function renderKeyframeMarkers() {
  const anim = state.animation;
  const container = $("keyframe-markers");
  if (!anim || !anim.keyframes.length) {
    container.innerHTML = "";
    return;
  }
  const dur = Math.max(0.05, anim.duration);
  const hl = state.playback.highlightedTimestamp;

  container.innerHTML = anim.keyframes
    .map((kf) => {
      const pct = Math.max(2, Math.min(98, (kf.time / dur) * 100));
      const isHighlighted = hl !== null && Math.abs(kf.time - hl) <= 0.02;
      return `<button class="kf-marker ${isHighlighted ? "active" : ""}" style="left:${pct}%" data-seek="${kf.time}" type="button" title="${escapeHtml(kf.name)} (${kf.time}s)">${kf.time.toFixed(2)}s</button>`;
    })
    .join("");
}

function sideDotClass(jointName) {
  if (jointName.startsWith("Left")) return "dot-left";
  if (jointName.startsWith("Right")) return "dot-right";
  return "dot-visor";
}

// --- Tab 2: Pose & Easing Inspector ---
function renderInspector(sampled) {
  if (!sampled) return;
  $("inspector-time-pill").textContent = `t = ${sampled.wrappedTime.toFixed(3)}s`;
  const filterText = $("joint-filter").value.trim().toLowerCase();
  const onlyAnimated = $("only-animated-toggle").checked;

  const entries = Object.values(sampled.joints).filter((j) => {
    if (filterText && !j.joint.toLowerCase().includes(filterText)) return false;
    if (onlyAnimated && !j.activeSegment) return true;
    return true;
  });

  if (entries.length === 0) {
    $("inspector-list").innerHTML = `<div class="muted-text" style="padding:14px;text-align:center;">No matching joints.</div>`;
    return;
  }

  $("inspector-list").innerHTML = entries
    .map((j) => {
      const seg = j.activeSegment;
      const degStr = j.rotationDeg.map((v) => `${v.toFixed(1)}°`).join(", ");
      const highVel = j.angularVelocityDegPerSec > 450;

      let segHtml = `<div class="segment-row"><span>Static hold</span></div>`;
      if (seg) {
        const isQuirk = seg.easingStyle === "Cubic";
        segHtml = `
          <div class="segment-row">
            <span>${escapeHtml(seg.prevKeyframeName)} (${seg.prevKeyframeTime.toFixed(2)}s) → ${escapeHtml(seg.nextKeyframeName)} (${seg.nextKeyframeTime.toFixed(2)}s)</span>
            <span class="easing-badge ${isQuirk ? "easing-quirk" : ""}">${escapeHtml(seg.easingStyle)} · ${escapeHtml(seg.easingDirection)}</span>
          </div>
          <div class="alpha-bar" title="raw ${(seg.rawAlpha * 100).toFixed(0)}% / eased ${(seg.easedAlpha * 100).toFixed(0)}%">
            <div class="alpha-fill" style="width:${Math.max(0, Math.min(100, seg.easedAlpha * 100))}%"></div>
          </div>
        `;
      }

      return `
        <div class="joint-card">
          <div class="joint-head">
            <span class="joint-name"><i class="dot ${sideDotClass(j.joint)}"></i>${escapeHtml(j.joint)}</span>
            <span class="vel-badge ${highVel ? "vel-high" : ""}">${j.angularVelocityDegPerSec.toFixed(0)} °/s</span>
          </div>
          <div class="rot-row">Rot: [${degStr}]</div>
          ${segHtml}
        </div>
      `;
    })
    .join("");
}

// --- Telemetry strip / timeline curve ---
function drawTelemetry() {
  const canvasEl = $("telemetry-canvas");
  if (!canvasEl) return;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = canvasEl.clientWidth;
  const h = canvasEl.clientHeight;
  if (!w || !h) return;
  const targetW = Math.round(w * dpr);
  const targetH = Math.round(h * dpr);
  if (canvasEl.width !== targetW || canvasEl.height !== targetH) {
    canvasEl.width = targetW;
    canvasEl.height = targetH;
  }
  const ctx = canvasEl.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);

  const report = state.physicsReport;
  const frames = report?.frames;
  if (!Array.isArray(frames) || frames.length < 2) {
    ctx.fillStyle = "#8ea2c4";
    ctx.font = "10px ui-monospace, Menlo, monospace";
    ctx.fillText("No physics telemetry available", 8, h / 2 + 3);
    return;
  }
  if (state.viewMode === "raw") {
    ctx.fillStyle = "#8ea2c4";
    ctx.font = "10px ui-monospace, Menlo, monospace";
    ctx.fillText("Raw blocking poses — switch to Physics-Solved to view CoM / ZMP telemetry", 8, h / 2 + 3);
    return;
  }

  const duration = Math.max(0.05, frames[frames.length - 1].time || state.animation?.duration || 1);
  const frameX = (t) => 1 + (Math.min(duration, Math.max(0, t)) / duration) * (w - 2);

  // Grounded vs airborne spans
  for (let i = 0; i < frames.length - 1; i++) {
    const a = frames[i];
    const b = frames[i + 1];
    ctx.fillStyle = a.grounded
      ? "rgba(34, 197, 94, 0.16)"
      : "rgba(56, 189, 248, 0.14)";
    const x0 = frameX(a.time);
    const x1 = frameX(b.time);
    ctx.fillRect(x0, 1, Math.max(1, x1 - x0), h - 2);
  }

  // CoM speed curve (from comVelocity, or finite difference fallback)
  const speeds = frames.map((f, i) => {
    if (Array.isArray(f.comVelocity)) {
      return Math.hypot(f.comVelocity[0], f.comVelocity[1], f.comVelocity[2]);
    }
    const prev = frames[Math.max(0, i - 1)];
    const next = frames[Math.min(frames.length - 1, i + 1)];
    const dt = Math.max(1e-3, (next.time ?? 0) - (prev.time ?? 0));
    if (!Array.isArray(prev.com) || !Array.isArray(next.com)) return 0;
    return (
      Math.hypot(
        next.com[0] - prev.com[0],
        next.com[1] - prev.com[1],
        next.com[2] - prev.com[2]
      ) / dt
    );
  });
  const maxV = Math.max(0.5, ...speeds);
  const padTop = 7;
  const padBot = 5;
  const speedY = (v) => h - padBot - (v / maxV) * (h - padTop - padBot);

  ctx.beginPath();
  frames.forEach((f, i) => {
    const x = frameX(f.time);
    const y = speedY(speeds[i]);
    if (i === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  });
  ctx.strokeStyle = "#facc15";
  ctx.lineWidth = 1.6;
  ctx.stroke();
  ctx.lineTo(frameX(frames[frames.length - 1].time), h - 1);
  ctx.lineTo(frameX(frames[0].time), h - 1);
  ctx.closePath();
  ctx.fillStyle = "rgba(250, 204, 21, 0.1)";
  ctx.fill();

  // Tipping markers (grounded but ZMP outside support hull)
  for (const f of frames) {
    if (f.grounded && f.inSupportPolygon === false) {
      const x = frameX(f.time);
      ctx.fillStyle = "#f59e0b";
      ctx.fillRect(x - 1.5, h - 6, 3, 5);
    }
  }

  // Playhead
  const px = frameX(state.playback.currentTime);
  ctx.strokeStyle = "#38bdf8";
  ctx.lineWidth = 1.4;
  ctx.beginPath();
  ctx.moveTo(px, 0);
  ctx.lineTo(px, h);
  ctx.stroke();
  ctx.fillStyle = "#38bdf8";
  ctx.beginPath();
  ctx.arc(px, 5, 2.6, 0, Math.PI * 2);
  ctx.fill();

  // Tiny labels
  ctx.font = "9px ui-monospace, Menlo, monospace";
  ctx.fillStyle = "rgba(253, 230, 138, 0.95)";
  ctx.fillText(`CoM speed (max ${maxV.toFixed(1)})`, 5, 10);
  ctx.textAlign = "right";
  ctx.fillStyle = "rgba(134, 239, 172, 0.95)";
  ctx.fillText("grounded", w - 5, 10);
  ctx.fillStyle = "rgba(125, 211, 252, 0.95)";
  ctx.fillText("airborne", w - 62, 10);
  ctx.textAlign = "left";
}

function updateHudAndTelemetry(info) {
  const balanceEl = $("hud-balance");
  const speedEl = $("hud-speed");
  const groundEl = $("hud-ground");
  const tsContact = $("ts-contact");
  const tsZmp = $("ts-zmp");
  const tsCom = $("ts-com");
  const tsSlide = $("ts-slide");

  if (
    !info ||
    state.viewMode === "raw" ||
    !state.physicsReport
  ) {
    $("physics-hud").classList.add("hidden");
    tsContact.textContent = state.viewMode === "raw" ? "Raw Blocking" : "Grounded —";
    tsContact.className = "tbadge tbadge-ground";
    tsZmp.textContent = "ZMP: —";
    tsZmp.className = "tbadge tbadge-zmp tbadge-warn";
    tsCom.textContent = "CoM v —";
    tsSlide.textContent = "Slide —";
    return;
  }

  $("physics-hud").classList.remove("hidden");
  const f = info.frame || {};
  const speed = Number.isFinite(info.speed) ? info.speed : 0;

  if (!info.grounded) {
    balanceEl.className = "hud-chip hud-neutral";
    balanceEl.textContent = "✈ AIRBORNE";
    groundEl.className = "hud-chip hud-neutral";
    groundEl.textContent = "AIRBORNE";
    tsContact.textContent = "Airborne";
    tsContact.className = "tbadge tbadge-air";
    tsZmp.textContent = "ZMP: airborne";
    tsZmp.className = "tbadge tbadge-zmp tbadge-warn";
  } else if (info.balanced) {
    balanceEl.className = "hud-chip hud-ok";
    balanceEl.textContent = "● BALANCED";
    groundEl.className = "hud-chip hud-ok";
    groundEl.textContent = "GROUNDED";
    tsContact.textContent = "Grounded";
    tsContact.className = "tbadge tbadge-ground";
    tsZmp.textContent = "ZMP: inside hull";
    tsZmp.className = "tbadge tbadge-zmp";
  } else {
    balanceEl.className = "hud-chip hud-warn";
    balanceEl.textContent = "▲ TIPPING";
    groundEl.className = "hud-chip hud-warn";
    groundEl.textContent = "GROUNDED";
    tsContact.textContent = "Grounded";
    tsContact.className = "tbadge tbadge-ground";
    tsZmp.textContent = "ZMP: outside hull";
    tsZmp.className = "tbadge tbadge-zmp tbadge-warn";
  }

  speedEl.textContent = `CoM v ${speed.toFixed(1)}`;
  tsCom.textContent = `CoM v ${speed.toFixed(1)}`;
  const slide = Number(f.footSlideStuds ?? f.footPinError ?? 0);
  tsSlide.textContent = `Slide ${Number.isFinite(slide) ? slide.toFixed(2) : "0.00"}`;
}

// --- Blocking Pose List Editor ---
function cloneBlockingPose(kf) {
  const contacts = {};
  if (kf?.contacts) {
    for (const key of ["LeftFoot", "RightFoot", "LeftHand", "RightHand"]) {
      if (typeof kf.contacts[key] === "boolean") contacts[key] = kf.contacts[key];
    }
  }
  const poses = (kf?.poses || []).map((p) => {
    const out = { joint: p.joint };
    if (Array.isArray(p.position)) out.position = [...p.position];
    if (Array.isArray(p.rotationDeg)) out.rotationDeg = [...p.rotationDeg];
    if (Array.isArray(p.quaternion)) out.quaternion = [...p.quaternion];
    if (p.easingStyle) out.easingStyle = p.easingStyle;
    if (p.easingDirection) out.easingDirection = p.easingDirection;
    if (typeof p.weight === "number") out.weight = p.weight;
    return out;
  });
  const out = {
    time: Number(kf?.time ?? 0),
    name: kf?.name || "Pose",
    poses,
  };
  if (Object.keys(contacts).length) out.contacts = contacts;
  if (typeof kf?.airborne === "boolean") out.airborne = kf.airborne;
  return out;
}

function cleanBlockingPosesForSolve() {
  return [...state.blockingPoses]
    .map((kf) => cloneBlockingPose(kf))
    .sort((a, b) => a.time - b.time);
}

function syncBlockingFromState(fullState) {
  const src = fullState.rawAnimation || fullState.animation;
  if (!src || !Array.isArray(src.keyframes)) return;
  const key = `${fullState.rawAnimation ? "raw" : "anim"}|${src.id || ""}|${src.updatedAt || ""}|${src.keyframes.length}`;
  if (key === state.blockingSourceKey) return;
  state.blockingSourceKey = key;
  state.blockingPoses = src.keyframes.map((kf) => cloneBlockingPose(kf));
  renderBlockingEditor();
  syncBlockingJson();
}

function renderBlockingEditor() {
  const list = $("blocking-pose-list");
  if (!list) return;
  if (!state.blockingPoses.length) {
    list.innerHTML = `<div class="bp-empty">No blocking poses loaded. Pick a Sparse Blocking demo above.</div>`;
    return;
  }
  list.innerHTML = state.blockingPoses
    .map((kf, idx) => {
      const c = kf.contacts || {};
      const chip = (pin) =>
        `<button class="pin-chip ${c[pin] ? "active" : ""}" data-pin="${pin}" data-idx="${idx}" type="button">${pin}</button>`;
      return `
        <div class="bp-card" data-idx="${idx}">
          <div class="bp-card-head">
            <span class="bp-index">#${idx + 1}</span>
            <input class="text-input bp-name" data-field="name" data-idx="${idx}" value="${escapeHtml(kf.name || "")}" aria-label="Pose name" />
            <label class="bp-time">t<input type="number" step="0.01" min="0" data-field="time" data-idx="${idx}" value="${Number(kf.time).toFixed(2)}" /></label>
            <button class="bp-del" data-action="delete" data-idx="${idx}" type="button" title="Delete pose">✕</button>
          </div>
          <div class="bp-chips">
            ${chip("LeftFoot")}
            ${chip("RightFoot")}
            ${chip("LeftHand")}
            ${chip("RightHand")}
            <button class="pin-chip ${kf.airborne ? "active" : ""}" data-pin="Airborne" data-idx="${idx}" type="button">Airborne</button>
            <span class="bp-joints">${(kf.poses || []).length} joints</span>
          </div>
        </div>
      `;
    })
    .join("");
}

function syncBlockingJson() {
  const ta = $("bp-json-editor");
  if (!ta) return;
  ta.value = JSON.stringify(cleanBlockingPosesForSolve(), null, 2);
}

function setBpJsonMode(on) {
  const wrap = $("bp-json-wrap");
  const list = $("blocking-pose-list");
  const btn = $("btn-bp-json-mode");
  if (on) {
    syncBlockingJson();
    wrap.classList.remove("hidden");
    list.classList.add("hidden");
    btn.textContent = "List View";
    $("bp-json-error").classList.add("hidden");
  } else {
    wrap.classList.add("hidden");
    list.classList.remove("hidden");
    btn.textContent = "Edit JSON";
    renderBlockingEditor();
  }
}

function addBlockingPose() {
  if (!state.blockingPoses.length) return;
  const last = cloneBlockingPose(state.blockingPoses[state.blockingPoses.length - 1]);
  last.name = `Pose ${state.blockingPoses.length + 1}`;
  last.time = Math.round((Number(last.time) + 0.25) * 100) / 100;
  state.blockingPoses.push(last);
  renderBlockingEditor();
  syncBlockingJson();
}

// --- Header & Stats ---
function formatNum(n, digits = 1) {
  const v = Number(n);
  return Number.isFinite(v) ? v.toFixed(digits) : "—";
}

function updatePhysicsStats() {
  const el = $("physics-stats");
  if (!el) return;
  const report = state.physicsReport;
  if (!report || !Array.isArray(report.frames) || report.frames.length === 0) {
    el.textContent = "Physics report: not available for this animation";
    return;
  }
  const m = report.momentum || {};
  const groundedCount = report.frames.filter((f) => f.grounded).length;
  const slide = report.footSlideStuds || {};
  const slideMax = slide.maxStuds ?? m.maxFootSlideStuds;
  const slideAvg = slide.avgStuds ?? m.avgFootSlideStuds;
  const zmpPct = m.zmpStabilityPct;
  const rawTag = state.viewMode === "raw" ? "RAW BLOCKING · " : "";
  el.textContent = `${rawTag}${report.solver || "physics"} @${report.fps ?? 0}fps · bake=${report.bakeMode || state.bakeMode} · CoM v=${formatNum(m.peakLinearSpeed, 1)} · ω=${formatNum(m.peakAngularSpeed, 0)}°/s · grounded ${groundedCount}/${report.frames.length} · airborne ${m.airborneFrames ?? 0} · anti-clip ${m.floorPenetrationsPrevented ?? 0} · foot slide max ${formatNum(slideMax, 2)}/avg ${formatNum(slideAvg, 2)} studs · ZMP stable ${formatNum(zmpPct, 0)}% · CoM fix ${formatNum(m.comBalanceCorrectionAvgDeg, 1)}°`;
}

function updateUIHeaderAndControls() {
  const anim = state.animation;
  const pb = state.playback;
  const st = state.status;
  if (!anim) return;

  $("anim-title-label").textContent = anim.name;
  $("anim-source-label").textContent = `${anim.source} · ${anim.keyframes.length} keyframes`;

  const scrubber = $("scrubber");
  scrubber.max = String(anim.duration);
  if (!state.scrubbing) {
    scrubber.value = String(pb.currentTime);
  }
  $("time-readout").textContent = `${pb.currentTime.toFixed(3)}s / ${anim.duration.toFixed(3)}s`;
  $("btn-play-pause").textContent = pb.playing ? "⏸ Pause" : "▶ Play";
  $("speed-select").value = String(pb.speed);

  const pausedBanner = $("paused-banner");
  if (!pb.playing && pb.pausedBy) {
    pausedBanner.textContent = `⏸ Paused by ${pb.pausedBy} @ ${pb.currentTime.toFixed(3)}s`;
    pausedBanner.classList.remove("hidden");
  } else {
    pausedBanner.classList.add("hidden");
  }

  document.querySelectorAll("#camera-presets .chip-btn").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.angle === pb.cameraPreset);
  });

  document.querySelectorAll("#view-mode-toggle .seg-btn").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.mode === state.viewMode);
  });
  document.querySelectorAll("#bake-mode-toggle .seg-btn").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.bakeMode === state.bakeMode);
  });
  $("overlay-legend").classList.toggle(
    "hidden",
    state.viewMode === "raw" || !state.physicsReport
  );
  updatePhysicsStats();

  if (st) {
    const mcpCount = st.mcpServer.activeSessions;
    $("badge-mcp").textContent = `● MCP: Online (${mcpCount} session${mcpCount === 1 ? "" : "s"})`;
    $("badge-renderer").textContent = `● Renderer: ${st.browserRenderer.liveTabs} tab · Headless ${st.browserRenderer.headlessState}`;

    const studioBadge = $("badge-studio");
    if (st.studioSync.status === "studio_live") {
      studioBadge.className = "pill pill-ok";
      studioBadge.textContent = "● Studio: Live Synced";
    } else if (st.studioSync.status === "physics_solved") {
      studioBadge.className = "pill pill-info";
      studioBadge.textContent = "● Physics: Cascadeur Solved";
    } else if (st.studioSync.status === "agent_synced") {
      studioBadge.className = "pill pill-info";
      studioBadge.textContent = "● Studio: Agent Synced";
    } else {
      studioBadge.className = "pill pill-warn";
      studioBadge.textContent = "○ Studio: Seeded Demo";
    }
  }

  renderKeyframeMarkers();
}

function renderConnectionsModal() {
  if (!state.connections) return;
  const { status, agentConfigs, studioConfig, syncScript } = state.connections;

  $("modal-status-grid").innerHTML = `
    <div class="conn-status-box">
      <strong>MCP Server</strong>
      <div class="muted-text">Endpoint: <code>${escapeHtml(agentConfigs.baseUrl)}/mcp</code></div>
      <div class="muted-text">Active sessions: ${status.mcpServer.activeSessions} ${status.mcpServer.connectedAgents.length ? `(${escapeHtml(status.mcpServer.connectedAgents.join(", "))})` : ""}</div>
    </div>
    <div class="conn-status-box">
      <strong>Browser &amp; Headless Renderer</strong>
      <div class="muted-text">Live browser tabs: ${status.browserRenderer.liveTabs}</div>
      <div class="muted-text">Headless vision worker: ${escapeHtml(status.browserRenderer.headlessState)}</div>
    </div>
    <div class="conn-status-box">
      <strong>Roblox Studio Sync</strong>
      <div class="muted-text">Mode: ${escapeHtml(status.studioSync.status)}</div>
      <div class="muted-text">Config saved: ${status.studioSync.configSaved ? "Yes (persisted)" : "Default"}</div>
    </div>
  `;

  const client = agentConfigs.clients[state.activeAgentTab];
  if (client) {
    $("agent-config-path").textContent = client.configPath;
    const jsonObj = state.includeStudioMcp ? client.withStudio : client.withoutStudio;
    $("agent-config-json").textContent = JSON.stringify(jsonObj, null, 2);
  }

  $("studio-config-editor").value = JSON.stringify(studioConfig, null, 2);
  $("studio-luau-script").textContent = syncScript;
}

// --- Main Animation Loop ---
let lastInspectorUpdateMs = 0;
let lastTelemetryDrawMs = 0;

function tick(nowMs) {
  requestAnimationFrame(tick);
  const dt = Math.min(0.1, (nowMs - state.lastFrameMs) / 1000);
  state.lastFrameMs = nowMs;

  const anim = state.animation;
  const pb = state.playback;

  if (anim && pb.playing && !state.scrubbing) {
    pb.currentTime = wrapTimestamp(
      pb.currentTime + dt * pb.speed,
      anim.duration,
      anim.loop
    );
    $("scrubber").value = String(pb.currentTime);
    $("time-readout").textContent = `${pb.currentTime.toFixed(3)}s / ${anim.duration.toFixed(3)}s`;
  }

  if (anim) {
    const sampled = sampleAnimationAtTime(anim, pb.currentTime);
    rig.applySampledPose(sampled);
    let info = null;
    if (
      state.physicsReport &&
      state.viewMode !== "raw" &&
      $("overlay-toggle").checked
    ) {
      info = physicsOverlay.update(state.physicsReport, sampled.wrappedTime, rig);
    } else {
      physicsOverlay.setVisible(false);
    }
    state.overlayInfo = info;
    updateHudAndTelemetry(info);
    if (nowMs - lastTelemetryDrawMs > 40) {
      lastTelemetryDrawMs = nowMs;
      drawTelemetry();
    }
    if (state.activeTab === "pose" && nowMs - lastInspectorUpdateMs > 60) {
      lastInspectorUpdateMs = nowMs;
      renderInspector(sampled);
    }
  } else {
    physicsOverlay.setVisible(false);
  }

  controls.update();
  renderer.render(scene, camera);
}

// --- Events & Interactions ---
function bindEvents() {
  document.querySelectorAll("#camera-presets .chip-btn").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const angle = btn.dataset.angle;
      state.playback.cameraPreset = angle;
      applyCameraPreset(camera, controls, angle);
      updateUIHeaderAndControls();
      await api("/api/playback", {
        method: "PATCH",
        body: JSON.stringify({ cameraPreset: angle }),
      }).catch(() => {});
    });
  });

  $("btn-play-pause").addEventListener("click", async () => {
    const nextPlaying = !state.playback.playing;
    state.playback.playing = nextPlaying;
    if (nextPlaying) state.playback.pausedBy = null;
    updateUIHeaderAndControls();
    await api("/api/playback", {
      method: "PATCH",
      body: JSON.stringify({
        playing: nextPlaying,
        currentTime: state.playback.currentTime,
      }),
    });
  });

  $("speed-select").addEventListener("change", async () => {
    const speed = Number($("speed-select").value);
    state.playback.speed = speed;
    await api("/api/playback", {
      method: "PATCH",
      body: JSON.stringify({ speed }),
    });
  });

  $("scrubber").addEventListener("input", () => {
    state.scrubbing = true;
    state.playback.playing = false;
    state.playback.currentTime = Number($("scrubber").value);
    updateUIHeaderAndControls();
    if (state.animation) {
      renderInspector(sampleAnimationAtTime(state.animation, state.playback.currentTime));
    }
  });

  $("scrubber").addEventListener("change", async () => {
    state.scrubbing = false;
    await api("/api/playback", {
      method: "PATCH",
      body: JSON.stringify({
        playing: false,
        currentTime: state.playback.currentTime,
        pausedBy: "user-scrubber",
      }),
    });
  });

  $("telemetry-canvas").addEventListener("click", (e) => {
    const anim = state.animation;
    const report = state.physicsReport;
    if (!anim || !report?.frames?.length) return;
    const rect = e.currentTarget.getBoundingClientRect();
    const frac = Math.max(0, Math.min(1, (e.clientX - rect.left) / Math.max(1, rect.width)));
    const duration = report.frames[report.frames.length - 1].time || anim.duration;
    const t = Math.round(frac * duration * 1000) / 1000;
    state.playback.playing = false;
    state.playback.currentTime = t;
    state.playback.pausedBy = "telemetry-seek";
    updateUIHeaderAndControls();
    api("/api/playback", {
      method: "PATCH",
      body: JSON.stringify({
        playing: false,
        currentTime: t,
        pausedBy: "telemetry-seek",
      }),
    }).catch(() => {});
  });

  $("keyframe-markers").addEventListener("click", async (e) => {
    const btn = e.target.closest("[data-seek]");
    if (!btn) return;
    const t = Number(btn.dataset.seek);
    state.playback.playing = false;
    state.playback.currentTime = t;
    state.playback.highlightedTimestamp = t;
    updateUIHeaderAndControls();
    await api("/api/playback", {
      method: "PATCH",
      body: JSON.stringify({
        playing: false,
        currentTime: t,
        highlightedTimestamp: t,
        pausedBy: "keyframe-jump",
      }),
    });
  });

  $("preset-select").addEventListener("change", async () => {
    const val = $("preset-select").value;
    if (!val) return;
    await api(`/api/sample/${val}`, { method: "POST" });
    $("preset-select").value = "";
    applyServerState(await api("/api/state"), "blocking_loaded");
    showToast(`Loaded ${val.replace(/_/g, " ")} sample`);
  });

  $("joint-filter").addEventListener("input", () => {
    if (state.animation) {
      renderInspector(sampleAnimationAtTime(state.animation, state.playback.currentTime));
    }
  });
  $("only-animated-toggle").addEventListener("change", () => {
    if (state.animation) {
      renderInspector(sampleAnimationAtTime(state.animation, state.playback.currentTime));
    }
  });

  $("btn-inspect-now").addEventListener("click", async () => {
    const btn = $("btn-inspect-now");
    btn.disabled = true;
    btn.textContent = "Rendering Strip…";
    try {
      const res = await api("/api/vision/pause-inspect", {
        method: "POST",
        body: JSON.stringify({
          timestamp: state.playback.currentTime,
          frameDelta: 0.04,
          angle: state.playback.cameraPreset,
        }),
      });
      $("vision-modal-body").innerHTML = `
        <img src="data:image/png;base64,${res.pngBase64}" alt="Pause and inspect 3-frame strip" style="width:100%;border-radius:8px;border:1px solid var(--border);" />
        <pre class="code-block" style="max-height:220px;">${escapeHtml(JSON.stringify(res.sample, null, 2))}</pre>
      `;
      $("vision-modal").classList.remove("hidden");
    } catch (err) {
      showToast(`Render failed: ${err.message}`);
    } finally {
      btn.disabled = false;
      btn.textContent = "Pause & Render 3-Frame Strip";
    }
  });

  $("btn-close-vision").addEventListener("click", () => {
    $("vision-modal").classList.add("hidden");
  });

  // Connections & Configs Modal
  $("btn-connections").addEventListener("click", async () => {
    state.connections = await api("/api/connections");
    renderConnectionsModal();
    $("connections-modal").classList.remove("hidden");
  });

  $("btn-close-modal").addEventListener("click", () => {
    $("connections-modal").classList.add("hidden");
  });

  $("connections-modal").addEventListener("click", (e) => {
    if (e.target === $("connections-modal")) {
      $("connections-modal").classList.add("hidden");
    }
  });

  $("agent-tabs").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-agent]");
    if (!btn) return;
    state.activeAgentTab = btn.dataset.agent;
    $("agent-tabs").querySelectorAll(".chip-btn").forEach((b) =>
      b.classList.toggle("active", b === btn)
    );
    renderConnectionsModal();
  });

  $("include-studio-mcp").addEventListener("change", () => {
    state.includeStudioMcp = $("include-studio-mcp").checked;
    renderConnectionsModal();
  });

  $("btn-copy-agent-json").addEventListener("click", () => {
    copyText($("agent-config-json").textContent || "", `${state.activeAgentTab} MCP JSON`);
  });

  $("btn-copy-luau").addEventListener("click", () => {
    copyText($("studio-luau-script").textContent || "", "Roblox Studio Luau script");
  });

  // Tabs
  $("inspector-tabs").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-tab]");
    if (!btn) return;
    setTab(btn.dataset.tab);
  });

  // Physics & Blocking events
  $("view-mode-toggle").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-mode]");
    if (!btn) return;
    setViewMode(btn.dataset.mode);
  });

  $("bake-mode-toggle").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-bake-mode]");
    if (!btn) return;
    state.bakeMode = btn.dataset.bakeMode === "reduced" ? "reduced" : "dense";
    updateUIHeaderAndControls();
  });

  $("export-bake-toggle").addEventListener("click", (e) => {
    const btn = e.target.closest("[data-bake-mode]");
    if (!btn) return;
    state.exportBakeMode = btn.dataset.bakeMode === "reduced" ? "reduced" : "dense";
    $("export-bake-hint").textContent =
      state.exportBakeMode === "reduced"
        ? "Smart keyframe reduction with Roblox CubicV2 curves."
        : "Every baked frame exported as a Keyframe.";
    refreshExport();
  });

  const sliderOutputs = [
    ["phys-gravity", "phys-gravity-val", 0],
    ["phys-com-balance", "phys-com-balance-val", 2],
    ["phys-stiffness", "phys-stiffness-val", 0],
    ["phys-damping", "phys-damping-val", 0],
    ["phys-ground-pin", "phys-ground-pin-val", 2],
    ["phys-bake-fps", "phys-bake-fps-val", 0],
  ];
  for (const [inputId, outId, digits] of sliderOutputs) {
    const input = $(inputId);
    const out = $(outId);
    if (!input || !out) continue;
    const sync = () => {
      out.textContent = digits > 0 ? Number(input.value).toFixed(digits) : String(Number(input.value));
    };
    input.addEventListener("input", sync);
    sync();
  }

  $("btn-solve-physics").addEventListener("click", solvePhysics);
  $("btn-load-blocking-demo").addEventListener("click", loadBlockingDemo);
  $("blocking-preset-select").addEventListener("change", () => {
    if ($("blocking-preset-select").value) loadBlockingDemo();
  });

  // Blocking pose list editor
  $("blocking-pose-list").addEventListener("click", (e) => {
    const pinBtn = e.target.closest("[data-pin]");
    if (pinBtn) {
      const idx = Number(pinBtn.dataset.idx);
      const pin = pinBtn.dataset.pin;
      const kf = state.blockingPoses[idx];
      if (!kf) return;
      if (pin === "Airborne") {
        kf.airborne = !kf.airborne;
      } else {
        kf.contacts = kf.contacts || {};
        kf.contacts[pin] = !kf.contacts[pin];
        if (kf.contacts[pin]) kf.airborne = false;
      }
      renderBlockingEditor();
      syncBlockingJson();
      return;
    }
    const delBtn = e.target.closest("[data-action='delete']");
    if (delBtn) {
      const idx = Number(delBtn.dataset.idx);
      if (state.blockingPoses.length <= 2) {
        showToast("At least 2 blocking poses are required");
        return;
      }
      state.blockingPoses.splice(idx, 1);
      renderBlockingEditor();
      syncBlockingJson();
    }
  });

  $("blocking-pose-list").addEventListener("change", (e) => {
    const input = e.target.closest("[data-field]");
    if (!input) return;
    const idx = Number(input.dataset.idx);
    const kf = state.blockingPoses[idx];
    if (!kf) return;
    if (input.dataset.field === "name") {
      kf.name = input.value.trim() || `Pose ${idx + 1}`;
    } else if (input.dataset.field === "time") {
      const t = Number(input.value);
      if (Number.isFinite(t) && t >= 0) kf.time = Math.round(t * 1000) / 1000;
    }
    syncBlockingJson();
  });

  $("btn-add-pose").addEventListener("click", addBlockingPose);

  $("btn-bp-json-mode").addEventListener("click", () => {
    const wrap = $("bp-json-wrap");
    setBpJsonMode(wrap.classList.contains("hidden"));
  });

  $("btn-apply-json").addEventListener("click", () => {
    const errEl = $("bp-json-error");
    errEl.classList.add("hidden");
    try {
      const parsed = JSON.parse($("bp-json-editor").value);
      if (!Array.isArray(parsed) || parsed.length < 2) {
        throw new Error("JSON must be an array of at least 2 blocking poses.");
      }
      const cleaned = parsed.map((kf, i) => {
        if (typeof kf.time !== "number" || !Array.isArray(kf.poses)) {
          throw new Error(`Pose #${i + 1} needs numeric "time" and an array "poses".`);
        }
        return cloneBlockingPose(kf);
      });
      state.blockingPoses = cleaned.sort((a, b) => a.time - b.time);
      renderBlockingEditor();
      syncBlockingJson();
      setBpJsonMode(false);
      showToast("JSON applied — click Apply Blocking Poses to solve");
    } catch (err) {
      errEl.textContent = err.message;
      errEl.classList.remove("hidden");
    }
  });

  $("btn-apply-blocking").addEventListener("click", applyBlockingAndSolve);

  // Export to Roblox Studio modal
  $("btn-export-studio").addEventListener("click", openExportModal);
  $("btn-close-export").addEventListener("click", () => {
    $("export-modal").classList.add("hidden");
  });
  $("export-modal").addEventListener("click", (e) => {
    if (e.target === $("export-modal")) {
      $("export-modal").classList.add("hidden");
    }
  });
  $("btn-refresh-export").addEventListener("click", refreshExport);
  $("btn-copy-export-luau").addEventListener("click", () => {
    copyText($("export-luau-code").textContent || "", "Luau KeyframeSequence script");
  });
  $("btn-download-rbxmx").addEventListener("click", downloadRbxmx);

  $("btn-save-studio-config").addEventListener("click", async () => {
    const errEl = $("studio-config-error");
    errEl.classList.add("hidden");
    try {
      const parsed = JSON.parse($("studio-config-editor").value);
      await api("/api/studio-config", {
        method: "PUT",
        body: JSON.stringify(parsed),
      });
      state.connections = await api("/api/connections");
      renderConnectionsModal();
      showToast("Saved Roblox Studio config & updated sync script");
    } catch (err) {
      errEl.textContent = err.message;
      errEl.classList.remove("hidden");
    }
  });
}

function setTab(tab) {
  const next = tab === "pose" ? "pose" : "physics";
  state.activeTab = next;
  document.querySelectorAll("#inspector-tabs .tab-btn").forEach((btn) => {
    const active = btn.dataset.tab === next;
    btn.classList.toggle("active", active);
    btn.setAttribute("aria-selected", active ? "true" : "false");
  });
  document.querySelectorAll(".tab-pane").forEach((pane) => {
    pane.classList.toggle("hidden", pane.dataset.pane !== next);
  });
  if (next === "pose" && state.animation) {
    renderInspector(sampleAnimationAtTime(state.animation, state.playback.currentTime));
  }
}

// --- Cascadeur Physics Helper ---
function syncBlockingPresetOptions(presets) {
  if (!Array.isArray(presets) || presets.length === 0) return;
  const sel = $("blocking-preset-select");
  if (sel) {
    const current = sel.value;
    sel.innerHTML =
      `<option value="">Choose Blocking Demo…</option>` +
      presets
        .map(
          (p) =>
            `<option value="${escapeHtml(p.id)}">${escapeHtml(p.name)} (${p.poseCount ?? "?"} poses)</option>`
        )
        .join("");
    if (presets.some((p) => p.id === current)) sel.value = current;
  }
  const headerSel = $("preset-select");
  if (headerSel) {
    for (const p of presets) {
      if (!headerSel.querySelector(`option[value="${p.id}"]`)) {
        const opt = document.createElement("option");
        opt.value = p.id;
        opt.textContent = p.name;
        headerSel.appendChild(opt);
      }
    }
  }
}

function readPhysicsParams() {
  const gravity = Number($("phys-gravity").value);
  const balance = Number($("phys-com-balance").value);
  const stiffness = Number($("phys-stiffness").value);
  const damping = Number($("phys-damping").value);
  const groundPin = Number($("phys-ground-pin").value);
  const fps = Number($("phys-bake-fps").value);
  const pinOn = groundPin >= 0.5;
  return {
    fps,
    bakeMode: state.bakeMode,
    physics: {
      gravity,
      autoBalanceCoM: balance > 0,
      comAutoBalance: balance > 0,
      balanceStrength: balance,
      secondaryStiffness: stiffness,
      secondaryDamping: damping,
      groundSnap: pinOn,
      groundPin,
      footIK: pinOn,
      pinFeetHorizontal: pinOn,
    },
  };
}

function baseAnimationName() {
  const raw = state.rawAnimation?.name || state.animation?.name || "PhysicsAnimation";
  return raw
    .replace(/\s*\[Physics-Solved\]\s*$/i, "")
    .replace(/\s*\(CubicV2[^)]*\)\s*$/i, "")
    .trim() || "PhysicsAnimation";
}

async function setViewMode(mode) {
  const nextMode = mode === "raw" ? "raw" : "physics";
  if (state.viewMode === nextMode) return;
  state.viewMode = nextMode;
  updateUIHeaderAndControls();
  try {
    await api("/api/view-mode", {
      method: "POST",
      body: JSON.stringify({ mode: nextMode }),
    });
    applyServerState(await api("/api/state"), "view_mode_changed");
  } catch (err) {
    showToast(`View mode change failed: ${err.message}`);
  }
}

async function solvePhysics() {
  const btn = $("btn-solve-physics");
  btn.disabled = true;
  btn.textContent = "Solving…";
  try {
    await api("/api/physics/solve", {
      method: "POST",
      body: JSON.stringify(readPhysicsParams()),
    });
    state.blockingSourceKey = null;
    applyServerState(await api("/api/state"), "physics_solved");
    showToast(`Physics solved (${state.bakeMode === "reduced" ? "smart CubicV2" : "dense"} bake)`);
  } catch (err) {
    showToast(`Solve failed: ${err.message}`);
  } finally {
    btn.disabled = false;
    btn.textContent = "⚡ Solve Physics";
  }
}

async function applyBlockingAndSolve() {
  const btn = $("btn-apply-blocking");
  if (state.blockingPoses.length < 2) {
    showToast("At least 2 blocking poses are required");
    return;
  }
  const poses = cleanBlockingPosesForSolve();
  const duration = Math.max(0.1, poses[poses.length - 1].time);
  btn.disabled = true;
  btn.textContent = "Solving Blocking Poses…";
  try {
    await api("/api/physics/solve", {
      method: "POST",
      body: JSON.stringify({
        ...readPhysicsParams(),
        name: baseAnimationName(),
        duration,
        loop: state.animation?.loop ?? false,
        priority: state.animation?.priority || "Action",
        blockingPoses: poses,
      }),
    });
    state.blockingSourceKey = null;
    applyServerState(await api("/api/state"), "physics_solved");
    showToast("Blocking poses applied & physics re-solved");
  } catch (err) {
    showToast(`Apply failed: ${err.message}`);
  } finally {
    btn.disabled = false;
    btn.textContent = "Apply Blocking Poses & Re-Solve";
  }
}

async function loadBlockingDemo() {
  const btn = $("btn-load-blocking-demo");
  const preset = $("blocking-preset-select").value || "blocking_leap_slash";
  btn.disabled = true;
  btn.textContent = "Loading…";
  try {
    await api(`/api/sample/${encodeURIComponent(preset)}`, { method: "POST" });
    state.blockingSourceKey = null;
    applyServerState(await api("/api/state"), "blocking_loaded");
    showToast(`Loaded ${preset.replace(/_/g, " ")} — physics solved`);
  } catch (err) {
    showToast(`Load failed: ${err.message}`);
  } finally {
    btn.disabled = false;
    btn.textContent = "Load Demo";
  }
}

let lastExport = null;

async function refreshExport() {
  const mode = state.viewMode === "raw" ? "raw" : "physics";
  const bakeMode = state.exportBakeMode === "reduced" ? "reduced" : "dense";
  document.querySelectorAll("#export-bake-toggle .seg-btn").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.bakeMode === bakeMode);
  });
  $("export-luau-code").textContent = "Loading Luau export…";
  try {
    const data = await api(`/api/export/luau?mode=${mode}&bakeMode=${bakeMode}`);
    lastExport = data;
    $("export-luau-code").textContent = data.luauScript || "";
    $("export-summary").textContent = `${data.animationName} — ${mode === "raw" ? "raw blocking poses" : "physics-solved"} R15 KeyframeSequence`;
    $("export-meta").textContent = `${data.keyframeCount} keyframes · ${(data.luauScript || "").length} chars · mode=${mode} · bake=${bakeMode}`;
  } catch (err) {
    $("export-luau-code").textContent = `Export failed: ${err.message}`;
    $("export-meta").textContent = "";
  }
}

async function openExportModal() {
  $("export-modal").classList.remove("hidden");
  await refreshExport();
}

function downloadRbxmx() {
  const mode = state.viewMode === "raw" ? "raw" : "physics";
  const bakeMode = state.exportBakeMode === "reduced" ? "reduced" : "dense";
  const a = document.createElement("a");
  a.href = `/api/export/rbxmx?mode=${mode}&bakeMode=${bakeMode}`;
  a.download = "";
  document.body.appendChild(a);
  a.click();
  a.remove();
  showToast(`Downloading .rbxmx (${bakeMode} bake)`);
}

function connectSSE() {
  const es = new EventSource("/api/events");
  es.addEventListener("state", (ev) => {
    applyServerState(JSON.parse(ev.data), "init");
  });
  es.addEventListener("update", (ev) => {
    const payload = JSON.parse(ev.data);
    applyServerState(payload.state, payload.reason);
  });
}

function applyServerState(fullState, reason = "") {
  const prevPreset = state.playback.cameraPreset;
  state.animation = fullState.animation;
  state.physicsReport = fullState.physicsReport ?? null;
  state.rawAnimation = fullState.rawAnimation ?? null;
  state.viewMode = fullState.activeViewMode === "raw" ? "raw" : "physics";
  if (reason === "init" && (fullState.activeBakeMode === "reduced" || fullState.activeBakeMode === "dense")) {
    state.bakeMode = fullState.activeBakeMode;
  }
  state.playback = fullState.playback;
  state.status = fullState.status;
  syncBlockingPresetOptions(fullState.blockingPresets);
  syncBlockingFromState(fullState);

  if (reason === "playback_updated" && state.playback.cameraPreset !== prevPreset) {
    applyCameraPreset(camera, controls, state.playback.cameraPreset);
  }

  updateUIHeaderAndControls();
  if (state.animation) {
    renderInspector(sampleAnimationAtTime(state.animation, state.playback.currentTime));
  }
  if (!$("connections-modal").classList.contains("hidden")) {
    api("/api/connections")
      .then((c) => {
        state.connections = c;
        renderConnectionsModal();
      })
      .catch(() => {});
  }
}

async function init() {
  bindEvents();
  const initial = await api("/api/state");
  applyServerState(initial, "init");
  setTab("physics");
  connectSSE();
  requestAnimationFrame(tick);
}

init().catch((err) => {
  console.error(err);
  showToast(`Failed to initialize: ${err.message}`);
});

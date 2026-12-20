/**
 * AnimAi — 100% Frontend-Only Direct Gemini Client & Offline Choreographer
 * -------------------------------------------------------------------------
 * Zero backend required (GitHub Pages ready):
 * - Calls Google's Gemini REST API (`generativelanguage.googleapis.com/v1beta`)
 *   directly from the browser using the user's API key stored in localStorage.
 * - Executes the Neuro-Symbolic Beat Sheet + Pose Compiler + Prompt Critic +
 *   Biomechanical Safety Repair + Tool Calling loop completely client-side.
 * - When no API key is saved yet, provides a deterministic Built-in Physics
 *   Choreographer fallback so every user on GitHub Pages can generate, solve,
 *   preview, and export .fbx animations immediately without a server or key.
 */

import { planChoreographyWithBeats } from "./choreography-planner.js";
import {
  ARM_SUBPOSES,
  compileChoreographyToBlockingPoses,
  LEG_SUBPOSES,
  POSE_PRESET_NAMES,
} from "./pose-library.js";
import {
  dispatchGeminiPoseTool,
  GEMINI_POSE_TOOLS,
  repairBlockingPoses,
} from "./pose-tools.js";
import { auditAndPolishPosesForPrompt } from "./prompt-critic.js";

const GEMINI_API_BASE = "https://generativelanguage.googleapis.com/v1beta";
export const DEFAULT_FRONTEND_MODEL = "gemini-2.5-flash";

const RETIRED_OR_NON_TEXT_RE =
  /(gemini-1\.5|gemini-2\.0|gemini-pro$|embedding|imagen|veo|omni|lyria|tts|transcribe|live|audio|image|banana|genie|decision|robotics)/i;
const PAID_ONLY_IDS = new Set([
  "gemini-4-carbon",
  "gemini-4-neon",
  "gemini-4-argon",
]);

export function isAllowedModelId(modelId) {
  const clean = String(modelId || "").trim();
  if (!clean) return false;
  if (PAID_ONLY_IDS.has(clean)) return false;
  if (RETIRED_OR_NON_TEXT_RE.test(clean)) return false;
  return /^(gemini-|gemma-)/i.test(clean);
}

function clampNum(v, lo, hi, fallback) {
  const n = Number(v);
  if (!Number.isFinite(n)) return fallback;
  return Math.max(lo, Math.min(hi, n));
}

function stripJsonFences(raw) {
  return String(raw || "")
    .trim()
    .replace(/^```json\s*/i, "")
    .replace(/^```\s*/i, "")
    .replace(/\s*```$/, "")
    .trim();
}

function normalizeUpstreamError(status, payload, fallbackMsg) {
  const rawMsg =
    payload?.error?.message ||
    (typeof payload?.error === "string" ? payload.error : "") ||
    fallbackMsg ||
    `HTTP ${status}`;

  if (status === 400 && /API_KEY_INVALID|API key not valid/i.test(rawMsg)) {
    const err = new Error("Your Gemini API key appears invalid. Double-check it in Gemini Settings.");
    err.status = 401;
    return err;
  }
  if (status === 401 || status === 403) {
    const err = new Error(`${rawMsg} Check your Gemini API key permissions in Google AI Studio.`);
    err.status = status;
    return err;
  }
  if (status === 429 || /RESOURCE_EXHAUSTED|quota/i.test(rawMsg)) {
    const err = new Error(`${rawMsg} Rate limit or quota reached — wait a moment or try another Gemini model.`);
    err.status = 429;
    return err;
  }
  const err = new Error(rawMsg);
  err.status = status || 500;
  return err;
}

const AUTO_DIRECT_RESPONSE_SCHEMA = {
  type: "OBJECT",
  properties: {
    mood: {
      type: "STRING",
      enum: ["general", "fighting", "soft", "energetic", "stealth", "cinematic"],
    },
    duration: { type: "NUMBER" },
    fps: { type: "INTEGER" },
    loop: { type: "BOOLEAN" },
    reasoning: { type: "STRING" },
    physics: {
      type: "OBJECT",
      properties: {
        massKg: { type: "NUMBER" },
        gravity: { type: "NUMBER" },
        dragCoefficient: { type: "NUMBER" },
        liftCoefficient: { type: "NUMBER" },
        magnusScale: { type: "NUMBER" },
        aerialControl: { type: "NUMBER" },
        balanceStrength: { type: "NUMBER" },
        secondaryStiffness: { type: "NUMBER" },
        secondaryDamping: { type: "NUMBER" },
        anticipationAmount: { type: "NUMBER" },
        landingCushion: { type: "NUMBER" },
        footLockStrength: { type: "NUMBER" },
        headStabilization: { type: "NUMBER" },
        frictionMu: { type: "NUMBER" },
        conserveAngularMomentum: { type: "BOOLEAN" },
      },
      required: [
        "massKg",
        "gravity",
        "dragCoefficient",
        "liftCoefficient",
        "magnusScale",
        "aerialControl",
        "balanceStrength",
        "secondaryStiffness",
        "secondaryDamping",
        "anticipationAmount",
        "landingCushion",
        "footLockStrength",
        "headStabilization",
        "frictionMu",
        "conserveAngularMomentum",
      ],
    },
  },
  required: ["mood", "duration", "fps", "loop", "reasoning", "physics"],
};

function buildChoreographySchema(presetNames, armNames, legNames) {
  const beatItem = {
    type: "OBJECT",
    properties: {
      time: { type: "NUMBER" },
      name: { type: "STRING" },
      preset: { type: "STRING", enum: presetNames },
      armPose: { type: "STRING", enum: ["keep", ...armNames] },
      legPose: { type: "STRING", enum: ["keep", ...legNames] },
      stanceWidth: { type: "STRING", enum: ["narrow", "normal", "wide"] },
      airborne: { type: "BOOLEAN" },
      hipY: { type: "NUMBER" },
      facingDeg: { type: "NUMBER" },
      torsoLeanDeg: { type: "NUMBER" },
      torsoTwistDeg: { type: "NUMBER" },
      mirror: { type: "BOOLEAN" },
      intensity: { type: "NUMBER" },
      teleport: { type: "BOOLEAN" },
      offsetXZ: { type: "ARRAY", items: { type: "NUMBER" } },
    },
    required: ["time", "name", "preset", "airborne"],
  };

  return {
    type: "OBJECT",
    properties: {
      name: { type: "STRING" },
      loop: { type: "BOOLEAN" },
      beats: { type: "ARRAY", items: beatItem },
      targetBeats: { type: "ARRAY", items: beatItem },
      markers: {
        type: "ARRAY",
        items: {
          type: "OBJECT",
          properties: {
            time: { type: "NUMBER" },
            name: { type: "STRING" },
            character: { type: "STRING", enum: ["primary", "target"] },
            prop: { type: "STRING" },
            hand: { type: "STRING", enum: ["RightHand", "LeftHand"] },
            effect: {
              type: "STRING",
              enum: ["summon", "teleport", "impact", "launch", "none"],
            },
          },
          required: ["time", "name", "character", "effect"],
        },
      },
    },
    required: ["name", "loop", "beats"],
  };
}

function buildChoreographySystemPrompt(presetNames, armNames, legNames) {
  return [
    "You are an elite fighting-game & cinematic Roblox R15 animation choreographer.",
    "Instead of guessing raw 3D Euler joint angles, you author a crisp, readable semantic beat sheet (`beats`).",
    "Our deterministic AutoPhysics V5 kinematic compiler converts each beat into exact, anatomically grounded 100/100 R15 blocking poses with FK floor seating.",
    "",
    "AVAILABLE `preset` VALUES (pick the exact archetype that best matches each phase's silhouette):",
    presetNames.join(", "),
    "",
    "OPTIONAL `armPose` OVERRIDES: keep, " + armNames.join(", "),
    "OPTIONAL `legPose` OVERRIDES: keep, " + legNames.join(", "),
    "OPTIONAL `stanceWidth`: narrow, normal, wide (use `wide` for wide-legged landings and heavy ground slams).",
    "",
    "STRICT CHOREOGRAPHY & TIMING RULES:",
    "1. DECOMPOSE EVERY TIME WINDOW: Break the prompt into 6 to 10 beats covering 0.0s to target duration with zero skipped phrases.",
    "2. GROUNDED ANTICIPATION & LANDINGS MUST STAY GROUNDED: Always set `airborne: false` during crouches, coils, wind-ups, ground slams, landing shock absorption, and final recovery stances. Never float early!",
    "   - Wait until AFTER the takeoff timestamp (e.g., after 0.5s) before setting `airborne: true`.",
    "   - Set `hipY` explicitly on aerial beats: launch/takeoff ~1.5-1.9, high-flying apex ~2.8-3.5, descending plummet ~1.7-2.3.",
    "   - Omit `hipY` (or keep it negative like -0.22 to -0.92) on grounded beats so FK seats both feet cleanly at y=0.",
    "3. EXPRESSIVE ACTION ARCS:",
    "   - For spinning/twisting moves, progress `facingDeg` or `torsoTwistDeg` clearly across takeoff -> apex (e.g., takeoff `facingDeg: 25`, apex `facingDeg: 145, torsoTwistDeg: 45`).",
    "   - For overhead/clasped-fist moves in mid-air, use `preset: \"airborne_overhead_clasp\"` or `armPose: \"overhead_clasped\"` at apex and dive.",
    "   - For ground fist slams, use `preset: \"ground_fist_slam_wide\"`, `stanceWidth: \"wide\"`, `airborne: false`. For one-hand superhero landings, use `preset: \"superhero_landing\"`.",
    "   - For parkour/acrobatics use `parkour_vault`, `dodge_roll_tuck`, `double_kick_air`, `backflip_tuck`, or `frontflip_tuck`.",
    "   - For expressive/locomotion scenes use `wave_hello`, `bow_respect`, `cast_spell`, `taunt_flex`, `sit_chair`, `kneel_one_knee`, `walk_stride_left`/`walk_stride_right`, or `run_stride_left`/`run_stride_right`.",
    "   - Finish cleanly on a grounded stance matching the prompt (e.g., `ready_fighting_stance` or `neutral`) at the exact end duration.",
    "   - Use `torsoLeanDeg` POSITIVE when leaning forward (our compiler maps positive torsoLeanDeg to exact R15 negative rx pitch).",
    "4. TWO-CHARACTER PROMPTS: If a second character/opponent/target/enemy is mentioned, ALSO include `targetBeats` on the exact same timeline! Place primary at `offsetXZ: [0, 1.8], facingDeg: 0` and target at `offsetXZ: [0, -2.2], facingDeg: 180`. On teleport-behind beats, set `teleport: true` and place primary right behind target.",
    "5. MARKERS: Include `markers` whenever the prompt mentions summoning a weapon/prop (earth_dagger, dagger, sword, blade, spear, hammer, staff), teleporting, launching, or heavy impact.",
    "",
    "COMPACT EXAMPLE (demonstrating timing discipline & expressive silhouettes for a 2.4s jump-kick slam):",
    '{"name":"Jump_Kick_Slam_Example","loop":false,"beats":[{"time":0.0,"name":"Ready_Guard","preset":"ready_fighting_stance","airborne":false},{"time":0.45,"name":"Coil_Crouch","preset":"deep_crouch_coil","armPose":"pulled_back","airborne":false},{"time":0.75,"name":"Launch_Up","preset":"launch_leap","airborne":true,"hipY":1.8,"facingDeg":20},{"time":1.05,"name":"Spin_Kick_Apex","preset":"aerial_side_kick","airborne":true,"hipY":3.0,"facingDeg":110,"torsoTwistDeg":40},{"time":1.45,"name":"Overhead_Dive","preset":"airborne_dive_plummet","armPose":"overhead_clasped","airborne":true,"hipY":2.05,"facingDeg":0},{"time":1.8,"name":"Ground_Slam","preset":"ground_fist_slam_wide","stanceWidth":"wide","airborne":false},{"time":2.4,"name":"Recover_Guard","preset":"ready_fighting_stance","airborne":false}],"markers":[{"time":1.8,"name":"Ground_Impact","character":"primary","effect":"impact"}]}',
    "",
    "Respond ONLY with valid JSON matching the schema.",
  ].join("\n");
}

function buildRefinementSystemPrompt() {
  return [
    "You are a senior Roblox R15 animation director preparing sparse blocking poses for the AnimAi AutoPhysics V5 (Cascadeur + OpenSim) solver.",
    "You have pose engineering tools available:",
    "- Call `get_pose_archetype_guide` when authoring jumps, backflips, flying kicks, parkour vaults, superhero landings, sword combos, or sprints.",
    "- Call `compute_aerial_arc` to verify realistic drag-shifted jump apex and hang time.",
    "- Call `validate_r15_poses` on your candidate blocking poses before responding to catch hyperextended knees/elbows or floor clipping.",
    "Valid joints: LowerTorso, UpperTorso, Head, LeftUpperArm, LeftLowerArm, LeftHand, RightUpperArm, RightLowerArm, RightHand, LeftUpperLeg, LeftLowerLeg, LeftFoot, RightUpperLeg, RightLowerLeg, RightFoot.",
    "Roblox R15 right-hand-rule coordinate conventions (character faces -Z at ry = 0):",
    "- rotationDeg: [rx, ry, rz] in degrees.",
    "- Up-pointing joints (LowerTorso, UpperTorso, Head): NEGATIVE rx leans FORWARD (-Z); POSITIVE rx arches BACK (+Z).",
    "- Down-pointing joints (UpperArm, LowerArm, UpperLeg, LowerLeg): POSITIVE UpperArm/UpperLeg rx swings FORWARD (-Z); NEGATIVE UpperArm/UpperLeg rx swings BACK (+Z); NEGATIVE LowerLeg (knee) rx bends backward (NEVER positive knee rx); POSITIVE LowerArm (elbow) rx bends forward (NEVER negative elbow rx).",
    "- LowerTorso position: [x, y, z] offset in studs relative to neutral standing hips. Positive y lifts hips off floor (jump/launch).",
    "- Set contacts: { LeftFoot: bool, RightFoot: bool, LeftHand?: bool, RightHand?: bool } and airborne: true during mid-air poses.",
    "Respond ONLY with raw valid JSON matching this schema:",
    '{"name": string, "loop": boolean, "blockingPoses": [{"time": number, "name": string, "airborne": boolean, "teleport": boolean, "contacts": {"LeftFoot": boolean, "RightFoot": boolean, "LeftHand": boolean, "RightHand": boolean}, "poses": [{"joint": string, "position": [number,number,number], "rotationDeg": [number,number,number]}]}], "targetBlockingPoses": [], "markers": [{"time": number, "name": string, "character": "primary"|"target", "prop": string, "hand": "RightHand"|"LeftHand", "effect": "summon"|"teleport"|"impact"|"launch"|"none"}]}',
  ].join("\n");
}

function extractPartsFromCandidate(candidate) {
  const parts = candidate?.content?.parts;
  return Array.isArray(parts) ? parts : [];
}

function extractTextFromGenerateContent(data) {
  const cand = data?.candidates?.[0];
  const parts = extractPartsFromCandidate(cand);
  return parts
    .filter((p) => typeof p.text === "string" && p.text.trim())
    .map((p) => p.text)
    .join("\n")
    .trim();
}

async function callGenerateContent(apiKey, model, body) {
  const url = `${GEMINI_API_BASE}/models/${encodeURIComponent(model)}:generateContent?key=${encodeURIComponent(apiKey)}`;
  const res = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  const payload = await res.json().catch(() => ({}));
  if (!res.ok) {
    throw normalizeUpstreamError(res.status, payload);
  }
  return payload;
}

export async function listModelsDirect(apiKey) {
  const key = String(apiKey || "").trim();
  if (!key) throw new Error("Enter your Gemini API key first.");
  const url = `${GEMINI_API_BASE}/models?pageSize=100&key=${encodeURIComponent(key)}`;
  const res = await fetch(url);
  const payload = await res.json().catch(() => ({}));
  if (!res.ok) {
    throw normalizeUpstreamError(res.status, payload);
  }
  const rawModels = Array.isArray(payload.models) ? payload.models : [];
  const usable = [];
  for (const m of rawModels) {
    const methods = Array.isArray(m.supportedGenerationMethods)
      ? m.supportedGenerationMethods
      : [];
    if (methods.length > 0 && !methods.includes("generateContent")) continue;
    const id = String(m.name || "").replace(/^models\//, "");
    if (!isAllowedModelId(id)) continue;
    const label = String(m.displayName || id).replace(/^models\//, "");
    usable.push({ id, label });
  }
  if (!usable.length) {
    throw new Error("No compatible Gemini or Gemma text models were returned for this API key.");
  }
  return usable;
}

export function autoDirectOffline(prompt) {
  const s = String(prompt || "").toLowerCase();
  const explicitTimeMatches = [...s.matchAll(/(\d+(?:\.\d+)?)\s*s\b/g)].map((m) => parseFloat(m[1]));
  const maxTimestamp = explicitTimeMatches.length ? Math.max(...explicitTimeMatches) : 0;

  let mood = "general";
  let duration = maxTimestamp >= 0.5 && maxTimestamp <= 10 ? maxTimestamp : 1.8;
  let fps = 60;
  let loop = false;
  let reasoning = "Configured automatically by AnimAi built-in biomechanics director.";
  let physics = {
    massKg: 72,
    gravity: 35,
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
    frictionMu: 0.85,
    conserveAngularMomentum: true,
  };

  if (/\b(martial|fight|combo|punch|kick|knee|slash|sword|slam|uppercut|parry|combat)\b/.test(s)) {
    mood = "fighting";
    fps = 120;
    duration = maxTimestamp >= 0.5 ? maxTimestamp : 2.6;
    physics = {
      ...physics,
      massKg: 84,
      gravity: 42,
      dragCoefficient: 0.82,
      aerialControl: 0.78,
      balanceStrength: 0.86,
      secondaryStiffness: 290,
      secondaryDamping: 20,
      anticipationAmount: 0.46,
      landingCushion: 0.95,
      footLockStrength: 1.0,
      frictionMu: 0.95,
    };
    reasoning = "Selected high-impulse Fighting physics at 120 FPS for crisp impact and aerial timing.";
  } else if (/\b(superhero|cinematic|dramatic|epic|slow|cape|heroic)\b/.test(s)) {
    mood = "cinematic";
    fps = 120;
    duration = maxTimestamp >= 0.5 ? maxTimestamp : 2.4;
    physics = {
      ...physics,
      massKg: 82,
      gravity: 27,
      dragCoefficient: 1.18,
      liftCoefficient: 0.52,
      aerialControl: 0.82,
      secondaryStiffness: 155,
      secondaryDamping: 15,
      anticipationAmount: 0.48,
      landingCushion: 1.05,
    };
    reasoning = "Selected Cinematic weighted hang-time physics at 120 FPS for dramatic silhouettes.";
  } else if (/\b(parkour|flip|backflip|frontflip|vault|sprint|jump|acrobat|dance)\b/.test(s)) {
    mood = "energetic";
    fps = 120;
    duration = maxTimestamp >= 0.5 ? maxTimestamp : 2.0;
    loop = /\b(sprint|run|walk|cycle|loop)\b/.test(s);
    physics = {
      ...physics,
      massKg: 62,
      gravity: 30,
      dragCoefficient: 1.05,
      liftCoefficient: 0.42,
      magnusScale: 0.58,
      aerialControl: 0.88,
      secondaryStiffness: 235,
      secondaryDamping: 14,
      anticipationAmount: 0.42,
    };
    reasoning = "Selected agile Energetic aerodynamics at 120 FPS for high parabolic arcs and spin.";
  } else if (/\b(stealth|sneak|crouch|stalk|creep|assassin)\b/.test(s)) {
    mood = "stealth";
    fps = 60;
    duration = maxTimestamp >= 0.5 ? maxTimestamp : 1.8;
    loop = /\b(walk|sneak|stalk|cycle)\b/.test(s);
    physics = {
      ...physics,
      massKg: 76,
      gravity: 40,
      balanceStrength: 0.94,
      secondaryStiffness: 260,
      secondaryDamping: 30,
      landingCushion: 1.15,
      headStabilization: 0.94,
      footLockStrength: 1.0,
    };
    reasoning = "Selected overdamped Stealth control for silent grounded footwork and steady head tracking.";
  } else if (/\b(walk|run|stride|wave|bow|sit|kneel|taunt|cast|spell)\b/.test(s)) {
    mood = /\b(wave|bow|sit|soft|gentle|calm)\b/.test(s) ? "soft" : "general";
    loop = /\b(walk|run|stride|cycle)\b/.test(s);
    fps = 60;
    duration = maxTimestamp >= 0.5 ? maxTimestamp : loop ? 1.2 : 1.8;
    reasoning = loop
      ? "Selected 60 FPS loop locomotion tuning for continuous stride continuity."
      : "Selected smooth 60 FPS baseline physics for expressive character timing.";
  }

  return { mood, duration, fps, loop, reasoning, physics };
}

export async function autoDirectDirect({ apiKey, prompt, model }) {
  const key = String(apiKey || "").trim();
  if (!key) {
    return {
      model: "built-in-engine",
      config: autoDirectOffline(prompt),
      offline: true,
    };
  }

  const chosenModel = isAllowedModelId(model) ? model.trim() : DEFAULT_FRONTEND_MODEL;
  const isLegacyGemma = /^gemma-3/i.test(chosenModel);

  const sysPrompt = [
    "You are an animation director and biomechanics engineer configuring AnimAi AutoPhysics V5 (Cascadeur + OpenSim) parameters from a user's animation prompt.",
    "Choose the best mood, duration (seconds, 0.4-10.0), target bake FPS (pick 30, 60, 120, or 240 — use 120 or 240 for fast combat/flips/impacts, 60 for general/athletic/stealth, 30 for slow calm loops), loop (true only for repeatable walk/run/idle/dance cycles), and realistic physics tuning.",
    "Keep reasoning to one short, plain sentence.",
  ].join("\n");

  const body = {
    contents: [
      {
        role: "user",
        parts: [
          {
            text: isLegacyGemma
              ? `${sysPrompt}\n\nPrompt: "${prompt}"\nRespond ONLY with raw valid JSON matching mood, duration, fps, loop, reasoning, physics.`
              : `Prompt: "${prompt}"`,
          },
        ],
      },
    ],
    ...(!isLegacyGemma
      ? {
          systemInstruction: { parts: [{ text: sysPrompt }] },
          generationConfig: {
            responseMimeType: "application/json",
            responseSchema: AUTO_DIRECT_RESPONSE_SCHEMA,
          },
        }
      : {}),
  };

  const rawResp = await callGenerateContent(key, chosenModel, body);
  const rawText = extractTextFromGenerateContent(rawResp);
  if (!rawText) throw new Error("Empty response from Gemini.");

  const parsed = JSON.parse(stripJsonFences(rawText));
  const validMoods = new Set(["general", "fighting", "soft", "energetic", "stealth", "cinematic"]);
  const mood = validMoods.has(String(parsed.mood)) ? String(parsed.mood) : "general";
  const duration = Math.round(clampNum(parsed.duration, 0.4, 10.0, 1.8) * 20) / 20;
  const rawFps = Math.round(clampNum(parsed.fps, 24, 240, 60));
  const fps = [30, 60, 120, 240].reduce(
    (best, cand) => (Math.abs(cand - rawFps) < Math.abs(best - rawFps) ? cand : best),
    60
  );
  const pRaw = parsed.physics && typeof parsed.physics === "object" ? parsed.physics : {};

  return {
    model: chosenModel,
    offline: false,
    config: {
      mood,
      duration,
      fps,
      loop: Boolean(parsed.loop),
      reasoning: typeof parsed.reasoning === "string" ? parsed.reasoning.trim().slice(0, 220) : "",
      physics: {
        massKg: Math.round(clampNum(pRaw.massKg, 35, 140, 72)),
        gravity: Math.round(clampNum(pRaw.gravity, 10, 60, 35)),
        dragCoefficient: Math.round(clampNum(pRaw.dragCoefficient, 0, 1.8, 0.95) * 20) / 20,
        liftCoefficient: Math.round(clampNum(pRaw.liftCoefficient, 0, 0.85, 0.34) * 50) / 50,
        magnusScale: Math.round(clampNum(pRaw.magnusScale, 0, 1, 0.42) * 50) / 50,
        aerialControl: Math.round(clampNum(pRaw.aerialControl, 0, 1, 0.6) * 100) / 100,
        balanceStrength: Math.round(clampNum(pRaw.balanceStrength, 0, 1, 0.78) * 100) / 100,
        secondaryStiffness: Math.round(clampNum(pRaw.secondaryStiffness, 80, 320, 190) / 10) * 10,
        secondaryDamping: Math.round(clampNum(pRaw.secondaryDamping, 10, 34, 17)),
        anticipationAmount: Math.round(clampNum(pRaw.anticipationAmount, 0, 0.75, 0.28) * 100) / 100,
        landingCushion: Math.round(clampNum(pRaw.landingCushion, 0, 1.2, 0.78) * 100) / 100,
        footLockStrength: Math.round(clampNum(pRaw.footLockStrength, 0, 1, 0.96) * 100) / 100,
        headStabilization: Math.round(clampNum(pRaw.headStabilization, 0, 1, 0.7) * 100) / 100,
        frictionMu: Math.round(clampNum(pRaw.frictionMu, 0.2, 1.4, 0.8) * 20) / 20,
        conserveAngularMomentum: pRaw.conserveAngularMomentum !== false,
      },
    },
  };
}

function compileAndAuditDraft(parsed, { prompt, duration, physicsOptions, isRefinement, toolCallsUsed, onToolStatus }) {
  const name =
    typeof parsed.name === "string" && parsed.name.trim()
      ? parsed.name.trim().slice(0, 64)
      : "AnimAi_Motion";
  const loop = Boolean(parsed.loop);
  let markers = Array.isArray(parsed.markers) ? [...parsed.markers] : [];
  const pOpts = physicsOptions || {};

  let blockingPoses = [];
  let targetBlockingPoses;
  let compiledFromBeats = false;

  if (Array.isArray(parsed.beats)) {
    let plannedBeats = parsed.beats;
    if (!isRefinement) {
      toolCallsUsed.push("choreography_planner");
      onToolStatus?.("Using tool: choreography planner…");
      const planned = planChoreographyWithBeats(plannedBeats, prompt, duration);
      plannedBeats = planned.beats;
      if (markers.length === 0 && planned.autoMarkers.length > 0) {
        markers = planned.autoMarkers;
      }
    }

    toolCallsUsed.push("choreography_compiler");
    onToolStatus?.("Using tool: choreography compiler…");
    blockingPoses = compileChoreographyToBlockingPoses(plannedBeats, duration, pOpts);
    compiledFromBeats = true;

    if (Array.isArray(parsed.targetBeats) && parsed.targetBeats.length > 0) {
      targetBlockingPoses = compileChoreographyToBlockingPoses(parsed.targetBeats, duration, pOpts);
    }
  } else if (Array.isArray(parsed.blockingPoses)) {
    blockingPoses = parsed.blockingPoses;
    if (Array.isArray(parsed.targetBlockingPoses) && parsed.targetBlockingPoses.length > 0) {
      targetBlockingPoses = parsed.targetBlockingPoses;
    }
  }

  if (!isRefinement && blockingPoses.length > 0) {
    toolCallsUsed.push("prompt_critic");
    onToolStatus?.("Using tool: prompt critic…");
    const critiqued = auditAndPolishPosesForPrompt(blockingPoses, prompt, duration, pOpts);
    if (critiqued.poses.length > 0) {
      blockingPoses = critiqued.poses;
    }
  }

  if (blockingPoses.length > 0) {
    toolCallsUsed.push("validate_r15_poses");
    onToolStatus?.("Using tool: validate R15 poses…");
    const repaired = repairBlockingPoses(blockingPoses, pOpts);
    blockingPoses = repaired.poses;
  }
  if (targetBlockingPoses && targetBlockingPoses.length > 0) {
    targetBlockingPoses = repairBlockingPoses(targetBlockingPoses, pOpts).poses;
  }

  return {
    name,
    loop,
    blockingPoses,
    ...(targetBlockingPoses && targetBlockingPoses.length > 0 ? { targetBlockingPoses } : {}),
    markers,
    compiledFromBeats,
  };
}

export function draftPosesOffline({ prompt, duration = 1.8, physicsOptions = {}, onToolStatus }) {
  const toolCallsUsed = [];
  const planned = planChoreographyWithBeats([], prompt, duration);
  const safeName =
    String(prompt || "Custom Motion")
      .replace(/[^a-zA-Z0-9\s]/g, " ")
      .trim()
      .split(/\s+/)
      .slice(0, 4)
      .join("_") || "BuiltIn_Choreography";
  const isLoop = /\b(walk|run|stride|cycle|loop)\b/i.test(prompt);

  const compiled = compileAndAuditDraft(
    {
      name: safeName,
      loop: isLoop,
      beats: planned.beats,
      markers: planned.autoMarkers,
    },
    {
      prompt,
      duration,
      physicsOptions,
      isRefinement: false,
      toolCallsUsed,
      onToolStatus,
    }
  );

  return {
    rawJsonText: JSON.stringify(compiled),
    model: "built-in-engine",
    toolCallsUsed,
    compiledFromBeats: true,
    offline: true,
  };
}

export async function draftPosesDirect({
  apiKey,
  prompt,
  moodLabel,
  moodHint,
  duration,
  model,
  existingPoses,
  existingTargetPoses,
  existingMarkers,
  physicsOptions,
  onToolStatus,
}) {
  const key = String(apiKey || "").trim();
  const isRefinement = Boolean(existingPoses);

  if (!key) {
    if (isRefinement) {
      throw new Error("Add your Gemini API key in Gemini Settings to run conversational AI refinements or AI Enhance.");
    }
    return draftPosesOffline({ prompt, duration, physicsOptions, onToolStatus });
  }

  const chosenModel = isAllowedModelId(model) ? model.trim() : DEFAULT_FRONTEND_MODEL;
  const isLegacyGemma = /^gemma-3/i.test(chosenModel);
  const toolCallsUsed = [];

  let finalRawText = "";

  if (!isRefinement) {
    const presetNames = POSE_PRESET_NAMES;
    const armNames = Object.keys(ARM_SUBPOSES);
    const legNames = Object.keys(LEG_SUBPOSES);
    const choreoSysPrompt = buildChoreographySystemPrompt(presetNames, armNames, legNames);
    const choreoSchema = buildChoreographySchema(presetNames, armNames, legNames);
    const userText = [
      `Animation description: "${prompt}"`,
      `Mood & feel: ${moodLabel}${moodHint ? ` (${moodHint})` : ""}`,
      `Target duration: ${duration} seconds (end your final beat at time: ${duration})`,
      "Author 6 to 10 crisp semantic beats matching every phrase and timestamp in the description.",
    ].join("\n\n");

    const callChoreo = async (withSchema) => {
      const body = {
        contents: [
          {
            role: "user",
            parts: [{ text: isLegacyGemma ? `${choreoSysPrompt}\n\n${userText}` : userText }],
          },
        ],
        ...(!isLegacyGemma
          ? {
              systemInstruction: { parts: [{ text: choreoSysPrompt }] },
              generationConfig: withSchema
                ? {
                    responseMimeType: "application/json",
                    responseSchema: choreoSchema,
                  }
                : { responseMimeType: "application/json" },
            }
          : {}),
      };
      return callGenerateContent(key, chosenModel, body);
    };

    let resp;
    try {
      resp = await callChoreo(!isLegacyGemma);
    } catch (err) {
      if (!isLegacyGemma && err.status === 400 && /schema|responseSchema|mime|enum|json/i.test(err.message)) {
        resp = await callChoreo(false);
      } else {
        throw err;
      }
    }
    finalRawText = extractTextFromGenerateContent(resp);
  } else {
    const sysPrompt = buildRefinementSystemPrompt();
    const userText = [
      `Animation description: "${prompt}"`,
      `Mood & feel: ${moodLabel}${moodHint ? ` (${moodHint})` : ""}`,
      `Target duration: ${duration} seconds`,
      `Refine these existing primary character blocking poses according to the feedback:\n${JSON.stringify(existingPoses)}`,
      existingTargetPoses
        ? `Also keep and refine this second character (target) blocking pose track:\n${JSON.stringify(existingTargetPoses)}`
        : "",
      existingMarkers?.length
        ? `Also keep and refine these existing animation markers:\n${JSON.stringify(existingMarkers)}`
        : "",
    ]
      .filter(Boolean)
      .join("\n\n");

    const contents = [
      {
        role: "user",
        parts: [{ text: isLegacyGemma ? `${sysPrompt}\n\n${userText}` : userText }],
      },
    ];

    let useTools = !isLegacyGemma && Boolean(GEMINI_POSE_TOOLS?.[0]?.functionDeclarations?.length);

    for (let round = 0; round < 5; round++) {
      const callRound = async (withTools) => {
        const body = {
          contents,
          ...(!isLegacyGemma
            ? {
                systemInstruction: { parts: [{ text: sysPrompt }] },
                ...(withTools
                  ? { tools: GEMINI_POSE_TOOLS }
                  : { generationConfig: { responseMimeType: "application/json" } }),
              }
            : {}),
        };
        return callGenerateContent(key, chosenModel, body);
      };

      let resp;
      try {
        resp = await callRound(useTools);
      } catch (err) {
        if (useTools && err.status === 400 && /tool|function/i.test(err.message)) {
          useTools = false;
          resp = await callRound(false);
        } else {
          throw err;
        }
      }

      const cand = resp?.candidates?.[0];
      const parts = extractPartsFromCandidate(cand);
      const fnCalls = parts.filter((p) => p?.functionCall?.name);

      if (!fnCalls.length || !useTools) {
        finalRawText = extractTextFromGenerateContent(resp);
        break;
      }

      contents.push({ role: "model", parts });
      const responseParts = [];
      for (const part of fnCalls) {
        const callName = part.functionCall.name;
        const callArgs = part.functionCall.args || {};
        toolCallsUsed.push(callName);
        onToolStatus?.(`Using tool: ${String(callName).replace(/_/g, " ")}…`);
        const output = dispatchGeminiPoseTool(callName, callArgs, {
          duration,
          physicsOptions: physicsOptions || {},
        });
        responseParts.push({
          functionResponse: {
            name: callName,
            response: { result: output },
          },
        });
      }
      contents.push({ role: "user", parts: responseParts });
    }
  }

  if (!finalRawText) {
    throw new Error("Empty response from Gemini.");
  }

  let outputText = finalRawText;
  let compiledFromBeats = false;
  try {
    const parsedDraft = JSON.parse(stripJsonFences(finalRawText));
    if (parsedDraft && (Array.isArray(parsedDraft.beats) || Array.isArray(parsedDraft.blockingPoses))) {
      const compiled = compileAndAuditDraft(parsedDraft, {
        prompt,
        duration,
        physicsOptions,
        isRefinement,
        toolCallsUsed,
        onToolStatus,
      });
      compiledFromBeats = Boolean(compiled.compiledFromBeats);
      outputText = JSON.stringify(compiled);
    }
  } catch {
    // Leave raw string so caller handles JSON error cleanly
  }

  return {
    rawJsonText: outputText,
    model: chosenModel,
    toolCallsUsed,
    compiledFromBeats,
    offline: false,
  };
}

import { existsSync } from "node:fs";
import { dirname, resolve } from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";
import { GoogleGenAI } from "@google/genai";
import { Router, type Request, type Response } from "express";
import { z } from "zod";

const __dirname = dirname(fileURLToPath(import.meta.url));

const DEFAULT_MODEL = "gemini-helium";
const RETIRED_OR_NON_TEXT_RE =
  /(gemini-1\.5|gemini-2\.0|gemini-pro$|embedding|imagen|veo|omni|lyria|tts|transcribe|live|audio|image|banana|genie|decision|robotics)/i;
const PAID_MODELS = new Set([
  "gemini-4-carbon",
  "gemini-4-neon",
  "gemini-4-argon",
]);

function resolveProjectRoot(): string {
  if (existsSync(resolve(__dirname, "..", "package.json"))) {
    return resolve(__dirname, "..");
  }
  return resolve(__dirname, "..", "..");
}

function isAllowedModelId(modelId: string): boolean {
  const clean = String(modelId || "").trim();
  if (!clean) return false;
  if (RETIRED_OR_NON_TEXT_RE.test(clean)) return false;
  if (PAID_MODELS.has(clean)) return false;
  return /^(gemini-|gemma-)/i.test(clean);
}

function getGeminiClient(): GoogleGenAI {
  const apiKey = (process.env.GEMINI_API_KEY || "").trim();
  if (!apiKey) {
    const err = new Error(
      "GEMINI_API_KEY is not configured on the server. Add it in Settings > Secrets."
    ) as Error & { status?: number };
    err.status = 500;
    throw err;
  }
  return new GoogleGenAI({
    apiKey,
    httpOptions: { headers: { "User-Agent": "aistudio-build" } },
  });
}

type JsonSchemaNode = Record<string, unknown>;

function lowercaseSchemaTypes(node: unknown): unknown {
  if (Array.isArray(node)) {
    return node.map(lowercaseSchemaTypes);
  }
  if (!node || typeof node !== "object") return node;
  const out: JsonSchemaNode = {};
  for (const [k, v] of Object.entries(node as JsonSchemaNode)) {
    if (k === "type" && typeof v === "string") {
      out[k] = v.toLowerCase();
    } else {
      out[k] = lowercaseSchemaTypes(v);
    }
  }
  return out;
}

interface PoseToolsModule {
  GEMINI_POSE_TOOLS: Array<{
    functionDeclarations?: Array<{
      name: string;
      description: string;
      parameters: JsonSchemaNode;
    }>;
  }>;
  dispatchGeminiPoseTool: (
    name: string,
    args: Record<string, unknown>,
    ctx?: { duration?: number; physicsOptions?: Record<string, unknown> }
  ) => unknown;
  repairBlockingPoses: (
    blockingPoses: Array<Record<string, unknown>>,
    physicsOpts?: Record<string, unknown>
  ) => {
    poses: Array<Record<string, unknown>>;
    fixes: number;
    score: number;
    issues: string[];
    poseIntent?: unknown;
  };
}

interface PoseLibraryModule {
  POSE_PRESET_NAMES: string[];
  ARM_SUBPOSES: Record<string, unknown>;
  LEG_SUBPOSES: Record<string, unknown>;
  compileChoreographyToBlockingPoses: (
    beats: Array<Record<string, unknown>>,
    duration: number,
    physicsOpts?: Record<string, unknown>
  ) => Array<Record<string, unknown>>;
}

interface PromptCriticModule {
  auditAndPolishPosesForPrompt: (
    blockingPoses: Array<Record<string, unknown>>,
    prompt: string,
    duration: number,
    physicsOpts?: Record<string, unknown>
  ) => {
    poses: Array<Record<string, unknown>>;
    auditNotes: string[];
    correctionsApplied: number;
    windows: Array<{ start: number; end: number; text: string }>;
  };
}

interface ChoreographyPlannerModule {
  planChoreographyWithBeats: (
    llmBeats: Array<Record<string, unknown>>,
    prompt: string,
    duration?: number
  ) => {
    beats: Array<Record<string, unknown>>;
    autoMarkers: Array<Record<string, unknown>>;
    rescuedFromPrompt: boolean;
    promptBeatCount: number;
    modelBeatCount: number;
  };
}

interface LoadedEngineModules {
  poseTools: PoseToolsModule;
  poseLibrary: PoseLibraryModule;
  promptCritic: PromptCriticModule;
  choreographyPlanner: ChoreographyPlannerModule;
}

let cachedEngine: LoadedEngineModules | null = null;

async function loadEngineModules(): Promise<LoadedEngineModules> {
  if (cachedEngine) return cachedEngine;
  const engineDir = resolve(resolveProjectRoot(), "docs", "engine");
  const [poseTools, poseLibrary, promptCritic, choreographyPlanner] = await Promise.all([
    import(pathToFileURL(resolve(engineDir, "pose-tools.js")).href) as Promise<PoseToolsModule>,
    import(pathToFileURL(resolve(engineDir, "pose-library.js")).href) as Promise<PoseLibraryModule>,
    import(pathToFileURL(resolve(engineDir, "prompt-critic.js")).href) as Promise<PromptCriticModule>,
    import(pathToFileURL(resolve(engineDir, "choreography-planner.js")).href) as Promise<ChoreographyPlannerModule>,
  ]);
  cachedEngine = { poseTools, poseLibrary, promptCritic, choreographyPlanner };
  return cachedEngine;
}

function stripJsonFences(raw: string): string {
  return String(raw || "")
    .trim()
    .replace(/^```json\s*/i, "")
    .replace(/^```\s*/i, "")
    .replace(/\s*```$/, "")
    .trim();
}

function buildChoreographySchema(
  presetNames: string[],
  armNames: string[],
  legNames: string[]
): JsonSchemaNode {
  const beatItem: JsonSchemaNode = {
    type: "object",
    properties: {
      time: { type: "number" },
      name: { type: "string" },
      preset: { type: "string", enum: presetNames },
      armPose: { type: "string", enum: ["keep", ...armNames] },
      legPose: { type: "string", enum: ["keep", ...legNames] },
      stanceWidth: { type: "string", enum: ["narrow", "normal", "wide"] },
      airborne: { type: "boolean" },
      hipY: { type: "number" },
      facingDeg: { type: "number" },
      torsoLeanDeg: { type: "number" },
      torsoTwistDeg: { type: "number" },
      mirror: { type: "boolean" },
      intensity: { type: "number" },
      teleport: { type: "boolean" },
      offsetXZ: { type: "array", items: { type: "number" } },
    },
    required: ["time", "name", "preset", "airborne"],
  };

  return {
    type: "object",
    properties: {
      name: { type: "string" },
      loop: { type: "boolean" },
      beats: { type: "array", items: beatItem },
      targetBeats: { type: "array", items: beatItem },
      markers: {
        type: "array",
        items: {
          type: "object",
          properties: {
            time: { type: "number" },
            name: { type: "string" },
            character: { type: "string", enum: ["primary", "target"] },
            prop: { type: "string" },
            hand: { type: "string", enum: ["RightHand", "LeftHand"] },
            effect: {
              type: "string",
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

function buildChoreographySystemPrompt(
  presetNames: string[],
  armNames: string[],
  legNames: string[]
): string {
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
    "   - Set `hipY` explicitly on aerial beats: launch/takeoff ~1.5–1.9, high-flying apex ~2.8–3.5, descending plummet ~1.7–2.3.",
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

const DraftPosesSchema = z.object({
  prompt: z.string().trim().min(1, "Please describe the animation.").max(4000),
  mood: z.string().trim().max(64).default("general"),
  moodLabel: z.string().trim().max(64).default("General"),
  moodHint: z.string().trim().max(400).default(""),
  duration: z.number().finite().min(0.4).max(20).default(1.8),
  model: z.string().trim().max(128).optional(),
  existingPoses: z.unknown().nullable().optional(),
  existingTargetPoses: z.unknown().nullable().optional(),
  existingMarkers: z.unknown().nullable().optional(),
  physicsOptions: z.record(z.unknown()).optional(),
  stream: z.boolean().optional(),
});

const AutoDirectSchema = z.object({
  prompt: z.string().trim().min(1, "Please describe the animation first.").max(4000),
  model: z.string().trim().max(128).optional(),
});

const AUTO_DIRECT_RESPONSE_SCHEMA = {
  type: "object",
  properties: {
    mood: {
      type: "string",
      enum: ["general", "fighting", "soft", "energetic", "stealth", "cinematic"],
    },
    duration: { type: "number" },
    fps: { type: "integer" },
    loop: { type: "boolean" },
    reasoning: { type: "string" },
    physics: {
      type: "object",
      properties: {
        massKg: { type: "number" },
        gravity: { type: "number" },
        dragCoefficient: { type: "number" },
        liftCoefficient: { type: "number" },
        magnusScale: { type: "number" },
        aerialControl: { type: "number" },
        balanceStrength: { type: "number" },
        secondaryStiffness: { type: "number" },
        secondaryDamping: { type: "number" },
        anticipationAmount: { type: "number" },
        landingCushion: { type: "number" },
        footLockStrength: { type: "number" },
        headStabilization: { type: "number" },
        frictionMu: { type: "number" },
        conserveAngularMomentum: { type: "boolean" },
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

function clampNum(v: unknown, lo: number, hi: number, fallback: number): number {
  const n = Number(v);
  if (!Number.isFinite(n)) return fallback;
  return Math.max(lo, Math.min(hi, n));
}

function buildSystemPrompt(): string {
  return [
    "You are a senior Roblox R15 animation director preparing sparse blocking poses for the AnimAi AutoPhysics V5 (Cascadeur + OpenSim) solver (real character mass, OpenSim asymmetric muscle activation dynamics, static/dynamic ground friction cone, inverse-dynamics torque limits, anisotropic drag, airfoil lift, Magnus spin, 3-axis angular momentum L=I·ω, semantic pose-intent detection, grounded counter-twist, and Foot Pin IK).",
    "You have pose engineering tools available:",
    "- Call `get_pose_archetype_guide` when authoring jumps, backflips, flying kicks, parkour vaults, sword combos, or sprints for clean anatomical angles.",
    "- Call `compute_aerial_arc` to verify realistic drag-shifted jump apex and hang time.",
    "- Call `validate_r15_poses` on your candidate blocking poses before responding to catch hyperextended knees/elbows or floor clipping.",
    "Author 5 to 9 clean, expressive sparse blocking poses in pure JSON.",
    "Valid joints: LowerTorso, UpperTorso, Head, LeftUpperArm, LeftLowerArm, LeftHand, RightUpperArm, RightLowerArm, RightHand, LeftUpperLeg, LeftLowerLeg, LeftFoot, RightUpperLeg, RightLowerLeg, RightFoot.",
    "Roblox R15 right-hand-rule coordinate conventions (character faces -Z at ry = 0):",
    "- rotationDeg: [rx, ry, rz] in degrees.",
    "- Up-pointing joints (LowerTorso, UpperTorso, Head): NEGATIVE rx leans FORWARD (-Z); POSITIVE rx arches BACK (+Z).",
    "- Down-pointing joints (UpperArm, LowerArm, UpperLeg, LowerLeg): POSITIVE UpperArm/UpperLeg rx swings FORWARD (-Z) (+155 arm = overhead, +88 leg = knee raised); NEGATIVE UpperArm/UpperLeg rx swings BACK (+Z); NEGATIVE LowerLeg (knee) rx bends backward (NEVER positive knee rx); POSITIVE LowerArm (elbow) rx bends forward (NEVER negative elbow rx).",
    "- LowerTorso position: [x, y, z] offset in studs relative to neutral standing hips (range x: -10..10, y: -1.5..9, z: -10..10). Positive y lifts hips off floor (jump/launch). Facing +Z uses LowerTorso ry: 180.",
    "- Set contacts: { LeftFoot: bool, RightFoot: bool, LeftHand?: bool, RightHand?: bool } and airborne: true during jumps, launches, leaps, flips, descents, and mid-air strikes. Set LeftHand/RightHand: true on ground fist slams so Hand-Ground IK locks fists cleanly onto the floor.",
    "- MID-AIR MOVES: Whenever the prompt describes jumping, leaping, flipping, spinning, vaulting, flying, dodging, or aerial strikes, include at least 2 airborne poses (takeoff launch + distinct mid-air apex pose) followed by a grounded landing crouch pose. For single-character longer combos (3s+), keep grounded strikes between short realistic jumps (0.5–1.2s airborne).",
    "- TWO-CHARACTER SEQUENCES: Whenever the prompt mentions a second character, target, opponent, enemy, duo, boss, parry, launch, or 'both characters', you MUST include BOTH `blockingPoses` (Character 1 / Attacker) AND `targetBlockingPoses` (Character 2 / Target) synchronized on the EXACT same timeline (0..duration) in shared world space:",
    "  * Position Character 1 around z = +1.8 facing -Z (ry = 0) and Character 2 around z = -2.2 facing +Z (ry = 180) so they clearly face each other at the start.",
    "  * For a LAUNCH: Attacker strikes upward; Target lifts to LowerTorso position[1] = 4.5..7.2 with airborne: true and arms/legs recoiling.",
    "  * For a TELEPORT BEHIND the target: On the teleport keyframe of Character 1, set `teleport: true` and place Character 1 directly behind Target's exact world position (e.g., if Target is at z = -2.2 facing +Z, behind Target is z = -4.6 with Character 1 facing +Z / ry = 180, at matching y height!).",
    "  * For BOTH DESCENDING: Lower both characters together over synchronized timestamps (same time values, matching spacing so they stay close in frame).",
    "  * For a FINISHING STRIKE: Attacker swings cleanly into Target's position at impact time; Target snaps backward/downward into knockback/landing.",
    "- ANIMATION MARKERS & SUMMONED PROPS: Whenever the prompt mentions summoning a weapon/prop (dagger, earth dagger, sword, blade, spear, hammer, staff), teleporting, launching, or a finishing strike/impact, ALWAYS include a `markers` array with exact timestamps (0..duration):",
    '  * Marker schema: {"time": number, "name": string, "character": "primary"|"target", "prop": "earth_dagger"|"dagger"|"sword"|"blade"|"spear"|"hammer"|"staff", "hand": "RightHand"|"LeftHand", "effect": "summon"|"teleport"|"impact"|"launch"|"none"}',
    '  * Only set `prop` and `hand` on summon markers (or when equipping a weapon). Example: {"time": 2.4, "name": "Summon_Earth_Dagger", "character": "primary", "prop": "earth_dagger", "hand": "RightHand", "effect": "summon"}.',
    "Respond ONLY with raw valid JSON matching this schema:",
    '{"name": string, "loop": boolean, "blockingPoses": [{"time": number, "name": string, "airborne": boolean, "teleport": boolean, "contacts": {"LeftFoot": boolean, "RightFoot": boolean}, "poses": [{"joint": string, "position": [number,number,number], "rotationDeg": [number,number,number]}]}], "targetBlockingPoses": [/* optional, same pose format — REQUIRED for two-character prompts */], "markers": [{"time": number, "name": string, "character": "primary"|"target", "prop": string, "hand": "RightHand"|"LeftHand", "effect": "summon"|"teleport"|"impact"|"launch"|"none"}]}',
  ].join("\n");
}

function extractUpstreamError(err: unknown): { status: number; message: string } {
  const e = err as { status?: number; code?: number; message?: string };
  const rawMsg = e?.message || "Unexpected Gemini API error.";
  let status = typeof e?.status === "number" && e.status >= 400 ? e.status : 500;
  if (typeof e?.code === "number" && e.code >= 400 && e.code <= 599) {
    status = e.code;
  }
  if (/API_KEY_INVALID|invalid api key/i.test(rawMsg)) {
    return {
      status: 401,
      message: `${rawMsg} Check GEMINI_API_KEY in Settings > Secrets.`,
    };
  }
  if (/PERMISSION_DENIED/i.test(rawMsg)) {
    return {
      status: 403,
      message: `${rawMsg} Verify GEMINI_API_KEY in Settings > Secrets.`,
    };
  }
  if (/RESOURCE_EXHAUSTED|quota|429/i.test(rawMsg)) {
    return {
      status: 429,
      message: `${rawMsg} Your Gemini API key quota was reached; try again later or select a billing-enabled key in Settings > Secrets.`,
    };
  }
  if (/NOT_FOUND|404/i.test(rawMsg)) {
    return { status: 404, message: rawMsg };
  }
  return { status, message: rawMsg };
}

function extractTextFromInteraction(interaction: {
  output_text?: string;
  steps?: Array<{
    type?: string;
    content?: Array<{ type?: string; text?: string }>;
  }>;
}): string {
  if (typeof interaction.output_text === "string" && interaction.output_text.trim()) {
    return interaction.output_text.trim();
  }
  const pieces: string[] = [];
  for (const step of interaction.steps ?? []) {
    if (step.type === "model_output" && Array.isArray(step.content)) {
      for (const block of step.content) {
        if (block?.type === "text" && typeof block.text === "string") {
          pieces.push(block.text);
        }
      }
    }
  }
  return pieces.join("\n").trim();
}

export function createGeminiRouter(): Router {
  const router = Router();

  router.get("/api/gemini/status", (_req: Request, res: Response) => {
    const configured = Boolean((process.env.GEMINI_API_KEY || "").trim());
    res.json({
      ok: true,
      configured,
      defaultModel: DEFAULT_MODEL,
    });
  });

  router.get("/api/gemini/models", async (_req: Request, res: Response) => {
    try {
      const ai = getGeminiClient();
      const pager = await ai.models.list({ config: { pageSize: 100 } });
      const usable: Array<{ id: string; label: string }> = [];
      for await (const m of pager) {
        const methods = Array.isArray(m.supportedActions)
          ? m.supportedActions
          : [];
        const supportsText =
          methods.length === 0 ||
          methods.includes("generateContent") ||
          methods.includes("createInteraction");
        if (!supportsText) continue;
        const id = String(m.name || "").replace(/^models\//, "");
        if (!isAllowedModelId(id)) continue;
        const label = String(m.displayName || id).replace(/^models\//, "");
        usable.push({ id, label });
      }
      if (usable.length === 0) {
        res.status(502).json({
          ok: false,
          error: "No compatible text models were returned by the Gemini API.",
        });
        return;
      }
      res.json({ ok: true, models: usable });
    } catch (err) {
      const { status, message } = extractUpstreamError(err);
      res.status(status).json({ ok: false, error: message });
    }
  });

  router.post("/api/gemini/auto-direct", async (req: Request, res: Response) => {
    const parsedBody = AutoDirectSchema.safeParse(req.body ?? {});
    if (!parsedBody.success) {
      res.status(400).json({
        ok: false,
        error: parsedBody.error.issues[0]?.message || "Invalid request payload.",
      });
      return;
    }

    const { prompt } = parsedBody.data;
    const requestedModel = (parsedBody.data.model || DEFAULT_MODEL).trim();
    const model = isAllowedModelId(requestedModel) ? requestedModel : DEFAULT_MODEL;

    try {
      const ai = getGeminiClient();
      const sysPrompt = [
        "You are an animation director and biomechanics engineer configuring AnimAi AutoPhysics V5 (Cascadeur + OpenSim) parameters from a user's animation prompt.",
        "Choose the best mood, duration (seconds, 0.4–10.0), target bake FPS (pick 30, 60, 120, or 240 — use 120 or 240 for fast combat/flips/impacts, 60 for general/athletic/stealth, 30 for slow calm loops), loop (true only for repeatable walk/run/idle/dance cycles), and realistic physics tuning.",
        "Guidelines:",
        "- massKg (35–140): heavy warrior/mech 90–130, agile ninja/acrobat 55–68, standard human 70–78.",
        "- gravity (10–60 studs/s²): Earth ~35, snappy combat 40–48, floaty/cinematic/slow-mo 20–28.",
        "- dragCoefficient (0–1.8), liftCoefficient (0–0.85), magnusScale (0–1.0): tune for flips/glides/cloaks.",
        "- aerialControl (0–1.0): acrobatic/martial artists 0.72–0.92; heavy/casual 0.35–0.65.",
        "- balanceStrength (0–1.0), footLockStrength (0–1.0), headStabilization (0–1.0).",
        "- secondaryStiffness (80–320), secondaryDamping (10–34): crisp fighting high stiffness, soft floaty low stiffness, stealth high damping.",
        "- anticipationAmount (0–0.75), landingCushion (0–1.25).",
        "- frictionMu (0.2–1.4): icy/sliding 0.25–0.45, normal shoes 0.75–0.9, gripping sneakers/combat boots 0.9–1.2.",
        "- conserveAngularMomentum: true for flips, spins, jumps, combat.",
        "Keep reasoning to one short, plain sentence.",
      ].join("\n");

      const interaction = (await ai.interactions.create({
        model,
        system_instruction: sysPrompt,
        input: `Prompt: "${prompt}"`,
        store: false,
        response_format: {
          type: "text",
          mime_type: "application/json",
          schema: AUTO_DIRECT_RESPONSE_SCHEMA,
        },
      } as Parameters<typeof ai.interactions.create>[0])) as unknown as {
        output_text?: string;
        steps?: Array<{
          type?: string;
          content?: Array<{ type?: string; text?: string }>;
        }>;
      };

      const rawText = extractTextFromInteraction(interaction);
      if (!rawText) {
        res.status(502).json({ ok: false, error: "Empty response from Gemini." });
        return;
      }

      const stripped = rawText
        .replace(/^```json\s*/i, "")
        .replace(/^```\s*/i, "")
        .replace(/\s*```$/, "");
      const parsed = JSON.parse(stripped) as Record<string, unknown>;
      const validMoods = new Set([
        "general",
        "fighting",
        "soft",
        "energetic",
        "stealth",
        "cinematic",
      ]);
      const mood = validMoods.has(String(parsed.mood)) ? String(parsed.mood) : "general";
      const duration = Math.round(clampNum(parsed.duration, 0.4, 10.0, 1.5) * 20) / 20;
      const rawFps = Math.round(clampNum(parsed.fps, 24, 240, 60));
      const fps = [30, 60, 120, 240].reduce((best, cand) =>
        Math.abs(cand - rawFps) < Math.abs(best - rawFps) ? cand : best
      , 60);
      const pRaw = (parsed.physics && typeof parsed.physics === "object"
        ? parsed.physics
        : {}) as Record<string, unknown>;

      const config = {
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
      };

      res.json({ ok: true, model, config });
    } catch (err) {
      const { status, message } = extractUpstreamError(err);
      res.status(status).json({ ok: false, error: message });
    }
  });

  router.post("/api/gemini/draft-poses", async (req: Request, res: Response) => {
    const parsedBody = DraftPosesSchema.safeParse(req.body ?? {});
    if (!parsedBody.success) {
      res.status(400).json({
        ok: false,
        error: parsedBody.error.issues[0]?.message || "Invalid request payload.",
      });
      return;
    }

    const {
      prompt,
      moodLabel,
      moodHint,
      duration,
      existingPoses,
      existingTargetPoses,
      existingMarkers,
      physicsOptions,
    } = parsedBody.data;
    const requestedModel = (parsedBody.data.model || DEFAULT_MODEL).trim();
    const model = isAllowedModelId(requestedModel)
      ? requestedModel
      : DEFAULT_MODEL;
    const wantSse =
      parsedBody.data.stream === true ||
      Boolean(req.headers.accept?.includes("text/event-stream"));

    const sendEvent = (payload: Record<string, unknown>) => {
      if (wantSse && !res.writableEnded) {
        res.write(`data: ${JSON.stringify(payload)}\n\n`);
      }
    };

    if (wantSse) {
      res.setHeader("Content-Type", "text/event-stream");
      res.setHeader("Cache-Control", "no-cache");
      res.setHeader("Connection", "keep-alive");
      res.flushHeaders?.();
    }

    try {
      const ai = getGeminiClient();
      const { poseTools, poseLibrary, promptCritic, choreographyPlanner } = await loadEngineModules();
      const isLegacyGemma = /^gemma-3/i.test(model);
      const isRefinement = Boolean(existingPoses);
      const toolCallsUsed: string[] = [];

      type InteractionLike = {
        output_text?: string;
        steps?: Array<Record<string, unknown>>;
      };

      const compileAndAuditDraft = (parsed: Record<string, unknown>): Record<string, unknown> => {
        const name =
          typeof parsed.name === "string" && parsed.name.trim()
            ? parsed.name.trim().slice(0, 64)
            : "AI_Animation";
        const loop = Boolean(parsed.loop);
        let markers = Array.isArray(parsed.markers) ? [...parsed.markers] : [];
        const pOpts = (physicsOptions || {}) as Record<string, unknown>;

        let blockingPoses: Array<Record<string, unknown>> = [];
        let targetBlockingPoses: Array<Record<string, unknown>> | undefined;
        let compiledFromBeats = false;

        if (Array.isArray(parsed.beats)) {
          let plannedBeats = parsed.beats as Array<Record<string, unknown>>;
          if (!isRefinement) {
            toolCallsUsed.push("choreography_planner");
            sendEvent({ type: "tool", name: "choreography_planner" });
            const planned = choreographyPlanner.planChoreographyWithBeats(
              plannedBeats,
              prompt,
              duration
            );
            plannedBeats = planned.beats;
            if (markers.length === 0 && planned.autoMarkers.length > 0) {
              markers = planned.autoMarkers;
            }
          }

          toolCallsUsed.push("choreography_compiler");
          sendEvent({ type: "tool", name: "choreography_compiler" });
          blockingPoses = poseLibrary.compileChoreographyToBlockingPoses(
            plannedBeats,
            duration,
            pOpts
          );
          compiledFromBeats = true;

          if (Array.isArray(parsed.targetBeats) && parsed.targetBeats.length > 0) {
            targetBlockingPoses = poseLibrary.compileChoreographyToBlockingPoses(
              parsed.targetBeats as Array<Record<string, unknown>>,
              duration,
              pOpts
            );
          }
        } else if (Array.isArray(parsed.blockingPoses)) {
          blockingPoses = parsed.blockingPoses as Array<Record<string, unknown>>;
          if (Array.isArray(parsed.targetBlockingPoses) && parsed.targetBlockingPoses.length > 0) {
            targetBlockingPoses = parsed.targetBlockingPoses as Array<Record<string, unknown>>;
          }
        }

        // Run prompt-aware semantic critic & auto-polisher on new generations
        if (!isRefinement && blockingPoses.length > 0) {
          toolCallsUsed.push("prompt_critic");
          sendEvent({ type: "tool", name: "prompt_critic" });
          const critiqued = promptCritic.auditAndPolishPosesForPrompt(
            blockingPoses,
            prompt,
            duration,
            pOpts
          );
          if (critiqued.poses.length > 0) {
            blockingPoses = critiqued.poses;
          }
        }

        // Always run deterministic biomechanical safety pass + FK seating + pose-intent enrichment
        if (blockingPoses.length > 0) {
          toolCallsUsed.push("validate_r15_poses");
          sendEvent({ type: "tool", name: "validate_r15_poses" });
          const repaired = poseTools.repairBlockingPoses(blockingPoses, pOpts);
          blockingPoses = repaired.poses;
        }
        if (targetBlockingPoses && targetBlockingPoses.length > 0) {
          targetBlockingPoses = poseTools.repairBlockingPoses(
            targetBlockingPoses,
            pOpts
          ).poses;
        }

        return {
          name,
          loop,
          blockingPoses,
          ...(targetBlockingPoses && targetBlockingPoses.length > 0
            ? { targetBlockingPoses }
            : {}),
          markers,
          ...(compiledFromBeats ? { compiledFromBeats: true } : {}),
        };
      };

      let finalRawText = "";

      if (!isRefinement) {
        // Neuro-symbolic single-shot choreography generation:
        // Small/weak models (gemini-3.1-flash-lite, gemma, 3B) author clean semantic beats
        // which compile deterministically into 100/100 R15 poses.
        const presetNames = poseLibrary.POSE_PRESET_NAMES;
        const armNames = Object.keys(poseLibrary.ARM_SUBPOSES);
        const legNames = Object.keys(poseLibrary.LEG_SUBPOSES);
        const choreoSysPrompt = buildChoreographySystemPrompt(
          presetNames,
          armNames,
          legNames
        );
        const choreoSchema = buildChoreographySchema(
          presetNames,
          armNames,
          legNames
        );
        const userParts = [
          `Animation description: "${prompt}"`,
          `Mood & feel: ${moodLabel}${moodHint ? ` (${moodHint})` : ""}`,
          `Target duration: ${duration} seconds (end your final beat at time: ${duration})`,
          "Author 6 to 10 crisp semantic beats matching every phrase and timestamp in the description.",
        ].join("\n\n");

        const callChoreo = async (withSchema: boolean): Promise<InteractionLike> => {
          const params: Record<string, unknown> = {
            model,
            input: isLegacyGemma ? `${choreoSysPrompt}\n\n${userParts}` : userParts,
            store: false,
          };
          if (!isLegacyGemma) {
            params.system_instruction = choreoSysPrompt;
            params.response_format = withSchema
              ? {
                  type: "text",
                  mime_type: "application/json",
                  schema: choreoSchema,
                }
              : {
                  type: "text",
                  mime_type: "application/json",
                };
          }
          return (await ai.interactions.create(
            params as Parameters<typeof ai.interactions.create>[0]
          )) as unknown as InteractionLike;
        };

        let interaction: InteractionLike;
        try {
          interaction = await callChoreo(!isLegacyGemma);
        } catch (err) {
          const info = extractUpstreamError(err);
          if (
            !isLegacyGemma &&
            info.status === 400 &&
            /schema|response_format|json|enum/i.test(info.message)
          ) {
            interaction = await callChoreo(false);
          } else {
            throw err;
          }
        }
        finalRawText = extractTextFromInteraction(interaction);
      } else {
        // Refinement mode: keep raw pose editing + Gemini tool calling so targeted tweaks stay surgical
        const declarations =
          poseTools.GEMINI_POSE_TOOLS?.[0]?.functionDeclarations ?? [];
        const interactionTools = declarations.map((fn) => ({
          type: "function" as const,
          name: fn.name,
          description: fn.description,
          parameters: lowercaseSchemaTypes(fn.parameters) as Record<
            string,
            unknown
          >,
        }));
        const sysPrompt = buildSystemPrompt();
        const userParts = [
          `Animation description: "${prompt}"`,
          `Mood & feel: ${moodLabel}${moodHint ? ` (${moodHint})` : ""}`,
          `Target duration: ${duration} seconds`,
          `Refine these existing primary character blocking poses according to the feedback:\n${JSON.stringify(existingPoses)}`,
          existingTargetPoses
            ? `Also keep and refine this second character (target) blocking pose track:\n${JSON.stringify(existingTargetPoses)}`
            : "",
          existingMarkers
            ? `Also keep and refine these existing animation markers:\n${JSON.stringify(existingMarkers)}`
            : "",
        ]
          .filter(Boolean)
          .join("\n\n");

        let useTools = !isLegacyGemma && interactionTools.length > 0;
        const historySteps: Array<Record<string, unknown>> = [
          {
            type: "user_input",
            content: [
              {
                type: "text",
                text: isLegacyGemma ? `${sysPrompt}\n\n${userParts}` : userParts,
              },
            ],
          },
        ];

        const callInteraction = async (
          withTools: boolean
        ): Promise<InteractionLike> => {
          const inputPayload =
            historySteps.length === 1
              ? ((historySteps[0].content as Array<{ text: string }>)[0].text)
              : historySteps;

          const params: Record<string, unknown> = {
            model,
            input: inputPayload,
            store: false,
          };
          if (!isLegacyGemma) {
            params.system_instruction = sysPrompt;
            if (withTools) {
              params.tools = interactionTools;
            } else {
              params.response_format = {
                type: "text",
                mime_type: "application/json",
              };
            }
          }
          return (await ai.interactions.create(
            params as Parameters<typeof ai.interactions.create>[0]
          )) as unknown as InteractionLike;
        };

        let finalInteraction: InteractionLike | null = null;
        for (let round = 0; round < 5; round++) {
          try {
            finalInteraction = await callInteraction(useTools);
          } catch (err) {
            const info = extractUpstreamError(err);
            if (
              useTools &&
              info.status === 400 &&
              /tool|function/i.test(info.message)
            ) {
              useTools = false;
              finalInteraction = await callInteraction(false);
            } else {
              throw err;
            }
          }

          const steps = Array.isArray(finalInteraction.steps)
            ? finalInteraction.steps
            : [];
          const fnCalls = steps.filter(
            (s) => s && s.type === "function_call" && typeof s.name === "string"
          );
          if (!fnCalls.length || !useTools) break;

          historySteps.push(...steps);
          for (const call of fnCalls) {
            const callName = String(call.name);
            const callId = String(call.id || "");
            const callArgs =
              call.arguments && typeof call.arguments === "object"
                ? (call.arguments as Record<string, unknown>)
                : {};
            toolCallsUsed.push(callName);
            sendEvent({ type: "tool", name: callName });

            const output = poseTools.dispatchGeminiPoseTool(callName, callArgs, {
              duration,
              physicsOptions: physicsOptions || {},
            });
            historySteps.push({
              type: "function_result",
              call_id: callId,
              name: callName,
              result: JSON.stringify(output),
            });
          }
        }
        finalRawText = finalInteraction
          ? extractTextFromInteraction(finalInteraction)
          : "";
      }

      if (!finalRawText) {
        const emptyMsg = "Empty response from Gemini.";
        if (wantSse) {
          sendEvent({ type: "error", status: 502, error: emptyMsg });
          res.end();
        } else {
          res.status(502).json({ ok: false, error: emptyMsg });
        }
        return;
      }

      // Compile semantic beats (when present), audit against prompt cues, and repair anatomy/floor seating
      let outputText = finalRawText;
      let compiledFromBeats = false;
      try {
        const parsedDraft = JSON.parse(stripJsonFences(finalRawText)) as Record<
          string,
          unknown
        >;
        if (
          parsedDraft &&
          (Array.isArray(parsedDraft.beats) ||
            Array.isArray(parsedDraft.blockingPoses))
        ) {
          const compiled = compileAndAuditDraft(parsedDraft);
          compiledFromBeats = Boolean(compiled.compiledFromBeats);
          outputText = JSON.stringify(compiled);
        }
      } catch {
        // Leave outputText untouched so client surfaces its JSON parse error verbatim
      }

      if (wantSse) {
        sendEvent({
          type: "done",
          ok: true,
          text: outputText,
          model,
          toolCallsUsed,
          compiledFromBeats,
        });
        res.end();
      } else {
        res.json({
          ok: true,
          text: outputText,
          model,
          toolCallsUsed,
          compiledFromBeats,
        });
      }
    } catch (err) {
      const { status, message } = extractUpstreamError(err);
      if (wantSse) {
        sendEvent({ type: "error", status, error: message });
        res.end();
      } else {
        res.status(status).json({ ok: false, error: message });
      }
    }
  });

  return router;
}

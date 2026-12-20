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
}

let cachedPoseTools: PoseToolsModule | null = null;

async function loadPoseTools(): Promise<PoseToolsModule> {
  if (cachedPoseTools) return cachedPoseTools;
  const poseToolsPath = resolve(
    resolveProjectRoot(),
    "docs",
    "engine",
    "pose-tools.js"
  );
  const mod = (await import(
    pathToFileURL(poseToolsPath).href
  )) as PoseToolsModule;
  cachedPoseTools = mod;
  return mod;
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

function buildSystemPrompt(): string {
  return [
    "You are a senior Roblox R15 animation director preparing sparse blocking poses for the AnimAi AutoPhysics V4.5 (AeroPro) solver (real character mass, anisotropic drag, airfoil lift, Magnus spin, 3-axis angular momentum L=I·ω, anatomical joint clamping, grounded counter-twist, and Foot Pin IK).",
    "You have pose engineering tools available:",
    "- Call `get_pose_archetype_guide` when authoring jumps, backflips, flying kicks, parkour vaults, sword combos, or sprints for clean anatomical angles.",
    "- Call `compute_aerial_arc` to verify realistic drag-shifted jump apex and hang time.",
    "- Call `validate_r15_poses` on your candidate blocking poses before responding to catch hyperextended knees/elbows or floor clipping.",
    "Author 5 to 9 clean, expressive sparse blocking poses in pure JSON.",
    "Valid joints: LowerTorso, UpperTorso, Head, LeftUpperArm, LeftLowerArm, LeftHand, RightUpperArm, RightLowerArm, RightHand, LeftUpperLeg, LeftLowerLeg, LeftFoot, RightUpperLeg, RightLowerLeg, RightFoot.",
    "Roblox coordinate conventions (character faces -Z at ry = 0):",
    "- rotationDeg: [rx, ry, rz] in degrees. Positive arm rx lifts arm forward/up; negative knee rx bends leg backward (NEVER positive knee rx); positive elbow rx bends arm forward (NEVER negative elbow rx); positive LowerTorso position[1] lifts hips off floor (jump/launch).",
    "- LowerTorso position: [x, y, z] offset in studs relative to neutral standing hips (range x: -10..10, y: -1.5..9, z: -10..10). Facing +Z uses LowerTorso ry: 180.",
    "- Set contacts: { LeftFoot: bool, RightFoot: bool } and airborne: true during jumps, launches, leaps, flips, descents, and mid-air strikes.",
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
      const poseTools = await loadPoseTools();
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
        existingPoses
          ? `Refine these existing primary character blocking poses according to the feedback:\n${JSON.stringify(existingPoses)}`
          : "",
        existingTargetPoses
          ? `Also keep and refine this second character (target) blocking pose track:\n${JSON.stringify(existingTargetPoses)}`
          : "",
        existingMarkers
          ? `Also keep and refine these existing animation markers:\n${JSON.stringify(existingMarkers)}`
          : "",
      ]
        .filter(Boolean)
        .join("\n\n");

      const isLegacyGemma = /^gemma-3/i.test(model);
      let useTools = !isLegacyGemma && interactionTools.length > 0;
      const toolCallsUsed: string[] = [];

      // Keep full stateless turn history (store: false) so thought signatures & tool steps stay intact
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

      type InteractionLike = {
        output_text?: string;
        steps?: Array<Record<string, unknown>>;
      };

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

      const rawText = finalInteraction
        ? extractTextFromInteraction(finalInteraction)
        : "";
      if (!rawText) {
        const emptyMsg = "Empty response from Gemini.";
        if (wantSse) {
          sendEvent({ type: "error", status: 502, error: emptyMsg });
          res.end();
        } else {
          res.status(502).json({ ok: false, error: emptyMsg });
        }
        return;
      }

      if (wantSse) {
        sendEvent({
          type: "done",
          ok: true,
          text: rawText,
          model,
          toolCallsUsed,
        });
        res.end();
      } else {
        res.json({
          ok: true,
          text: rawText,
          model,
          toolCallsUsed,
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

import { randomUUID } from "node:crypto";
import express, { type Request, type Response, type Router } from "express";
import { McpServer } from "@modelcontextprotocol/sdk/server/mcp.js";
import { StreamableHTTPServerTransport } from "@modelcontextprotocol/sdk/server/streamableHttp.js";
import { isInitializeRequest } from "@modelcontextprotocol/sdk/types.js";
import { z } from "zod";
import { wrapTimestamp } from "./shared/easing.js";
import { analyzeAnimationPhysics } from "./shared/physics-solver.js";
import {
  generateLuauKeyframeSequenceScript,
  generateRbxmxXml,
} from "./studio-export.js";
import type { PreviewerStore } from "./store.js";
import {
  BakeModeSchema,
  CameraAngleSchema,
  KeyframeInputSchema,
  PhysicsOptionsSchema,
} from "./types.js";
import type { VisionRenderer } from "./vision-renderer.js";

function jsonText(data: unknown, isError = false) {
  return {
    isError,
    content: [
      {
        type: "text" as const,
        text: JSON.stringify(data, null, 2),
      },
    ],
  };
}

function defaultContactTimestamps(duration: number, keyframeTimes: number[]): number[] {
  const uniqueKfs = Array.from(new Set(keyframeTimes.map((t) => Math.round(t * 1000) / 1000))).sort(
    (a, b) => a - b
  );
  if (uniqueKfs.length >= 2 && uniqueKfs.length <= 5) {
    return uniqueKfs;
  }
  const samples = [0, 0.25, 0.5, 0.78].map(
    (f) => Math.round(duration * f * 1000) / 1000
  );
  return Array.from(new Set(samples));
}

export function createVisionMcpServer(
  store: PreviewerStore,
  vision: VisionRenderer,
  defaultAgentId?: string
): McpServer {
  const server = new McpServer({
    name: "roblox-anim-vision-mcp",
    version: "1.0.0",
  });

  server.registerTool(
    "get_animation_state",
    {
      title: "Get Current Synced Animation State",
      description:
        "Inspect the currently synced Roblox R15 animation metadata (name, duration, loop, priority, keyframe timestamps, joint list), current playback state, and saved Roblox Studio config.",
      inputSchema: {
        include_keyframes: z
          .boolean()
          .optional()
          .describe("Include full keyframe/pose list (default false for compact summary)."),
      },
    },
    async ({ include_keyframes }) => {
      const anim = store.getAnimation();
      const playback = store.getPlayback();
      const studioConfig = store.getStudioConfig();
      const status = store.getStatus();
      const animatedJoints = Array.from(
        new Set(anim.keyframes.flatMap((kf) => kf.poses.map((p) => p.joint)))
      );

      return jsonText({
        animation: {
          id: anim.id,
          name: anim.name,
          duration: anim.duration,
          loop: anim.loop,
          priority: anim.priority,
          source: anim.source,
          updatedAt: anim.updatedAt,
          keyframeCount: anim.keyframes.length,
          keyframeTimestamps: anim.keyframes.map((k) => ({
            time: k.time,
            name: k.name,
            jointCount: k.poses.length,
          })),
          animatedJoints,
          ...(include_keyframes ? { keyframes: anim.keyframes } : {}),
        },
        playback,
        studioConfig,
        status,
      });
    }
  );

  server.registerTool(
    "sync_animation",
    {
      title: "Sync R15 Animation to Live Previewer",
      description:
        "Push an R15 animation (from Roblox Studio or edited keyframe data) directly into the localhost:8501 live 3D viewer, or switch to a built-in seeded sample ('sword_slash' or 'walk_cycle'). Updates all open browser tabs immediately.",
      inputSchema: {
        sample_preset: z
          .enum(["sword_slash", "walk_cycle"])
          .optional()
          .describe("Optional built-in sample animation to load instead of custom keyframes."),
        name: z.string().optional(),
        duration: z.number().positive().optional(),
        loop: z.boolean().optional(),
        priority: z
          .enum(["Core", "Idle", "Movement", "Action", "Action2", "Action3", "Action4"])
          .optional(),
        source: z.string().optional(),
        keyframes: z.array(KeyframeInputSchema).optional(),
      },
    },
    async (args) => {
      try {
        if (args.sample_preset) {
          const anim = store.loadSeedAnimation(args.sample_preset);
          return jsonText({
            ok: true,
            message: `Loaded seeded sample '${args.sample_preset}'`,
            animation: {
              id: anim.id,
              name: anim.name,
              duration: anim.duration,
              loop: anim.loop,
              keyframeCount: anim.keyframes.length,
            },
          });
        }
        if (!args.name || !args.keyframes || args.keyframes.length === 0) {
          return jsonText(
            {
              ok: false,
              error:
                "Provide either 'sample_preset' or both 'name' and non-empty 'keyframes'.",
            },
            true
          );
        }
        const anim = store.syncAnimation(
          {
            name: args.name,
            duration: args.duration,
            loop: args.loop,
            priority: args.priority,
            source:
              args.source ??
              (defaultAgentId ? `MCP (${defaultAgentId})` : "MCP Agent Sync"),
            keyframes: args.keyframes,
          },
          "agent"
        );
        return jsonText({
          ok: true,
          animation: {
            id: anim.id,
            name: anim.name,
            duration: anim.duration,
            loop: anim.loop,
            priority: anim.priority,
            source: anim.source,
            keyframeCount: anim.keyframes.length,
          },
        });
      } catch (err) {
        return jsonText({ ok: false, error: (err as Error).message }, true);
      }
    }
  );

  server.registerTool(
    "get_contact_sheet",
    {
      title: "Render Multi-Angle Animation Contact Sheet (Quota-Friendly Vision)",
      description:
        "Render ONE single stitched PNG contact sheet showing key timestamps of the synced R15 animation from multiple camera angles (default: front, side, three_quarter) with clear timestamp and angle labels baked onto the image. This is the eyes of the pose quality loop: call it right after solve_physics_animation and again after every pose fix (solve, look, fix the worst pose, repeat 2-3 passes).",
      inputSchema: {
        timestamps: z
          .array(z.number().min(0))
          .min(1)
          .max(6)
          .optional()
          .describe("Optional array of timestamps in seconds (defaults to 4 key moments across the animation)."),
        angles: z
          .array(CameraAngleSchema)
          .min(1)
          .max(5)
          .optional()
          .describe("Camera angles (default ['front', 'side', 'three_quarter'])."),
      },
    },
    async (args) => {
      try {
        const anim = store.getAnimation();
        const rawTimes =
          args.timestamps && args.timestamps.length > 0
            ? args.timestamps
            : defaultContactTimestamps(
                anim.duration,
                anim.keyframes.map((k) => k.time)
              );
        const timestamps = rawTimes.map((t) =>
          wrapTimestamp(t, anim.duration, anim.loop)
        );
        const angles =
          args.angles && args.angles.length > 0
            ? args.angles
            : (["front", "side", "three_quarter"] as const);

        const rendered = await vision.renderContactSheet({
          animation: anim,
          timestamps,
          angles: [...angles],
        });

        return {
          content: [
            {
              type: "image" as const,
              data: rendered.pngBase64,
              mimeType: rendered.mimeType,
            },
            {
              type: "text" as const,
              text: JSON.stringify(
                {
                  animationName: anim.name,
                  duration: anim.duration,
                  loop: anim.loop,
                  timestamps,
                  angles,
                  imageSize: { width: rendered.width, height: rendered.height },
                  legend:
                    "Blue arm/leg = Left side; Orange/Amber arm/leg = Right side; Cyan visor = Forward (-Z) facing direction; Yellow floor arrow = Facing vector; ★ = Keyframe moment.",
                },
                null,
                2
              ),
            },
          ],
        };
      } catch (err) {
        return jsonText({ ok: false, error: (err as Error).message }, true);
      }
    }
  );

  server.registerTool(
    "pause_and_inspect",
    {
      title: "Surgical Pause-and-Inspect at Timestamp",
      description:
        "Pause the live 3D viewer at an exact timestamp, highlight it in the UI, and return a close-up 3-frame comparison image (BEFORE, PAUSED TARGET, AFTER) alongside the exact active keyframes, easing styles/directions, alpha, angular velocities, and 3D joint rotations. Use it on the worst frame found in a contact sheet to read exact joint rotations, fix that blocking pose, then re-run solve_physics_animation.",
      inputSchema: {
        timestamp: z
          .number()
          .min(0)
          .describe("Target timestamp in seconds to freeze and inspect."),
        frame_delta: z
          .number()
          .min(0.008)
          .max(0.25)
          .optional()
          .describe("Seconds before/after the paused frame to show motion flow (default 0.04s)."),
        angle: CameraAngleSchema.optional().describe(
          "Primary camera angle (default 'three_quarter')."
        ),
        secondary_angle: CameraAngleSchema.optional().describe(
          "Optional second row camera angle (e.g. 'side' or 'front') for simultaneous dual-angle inspection."
        ),
        joints: z
          .array(z.string())
          .optional()
          .describe("Optional list of joint names to filter in the returned joint metadata."),
      },
    },
    async (args) => {
      try {
        const anim = store.getAnimation();
        const angle = args.angle ?? "three_quarter";
        const frameDelta = args.frame_delta ?? 0.04;
        const actor = defaultAgentId ? `mcp:${defaultAgentId}` : "mcp-agent";

        const sampled = store.pauseAtTimestamp(args.timestamp, actor, angle);
        const rendered = await vision.renderPauseInspect({
          animation: anim,
          timestamp: sampled.wrappedTime,
          frameDelta,
          angle,
          secondaryAngle: args.secondary_angle,
        });

        const jointEntries = Object.entries(sampled.joints);
        const filteredJoints =
          args.joints && args.joints.length > 0
            ? Object.fromEntries(
                jointEntries.filter(([name]) =>
                  args.joints!.some(
                    (f) => f.trim().toLowerCase() === name.toLowerCase()
                  )
                )
              )
            : sampled.joints;

        const tBefore = wrapTimestamp(
          sampled.wrappedTime - frameDelta,
          anim.duration,
          anim.loop
        );
        const tAfter = wrapTimestamp(
          sampled.wrappedTime + frameDelta,
          anim.duration,
          anim.loop
        );

        return {
          content: [
            {
              type: "image" as const,
              data: rendered.pngBase64,
              mimeType: rendered.mimeType,
            },
            {
              type: "text" as const,
              text: JSON.stringify(
                {
                  paused: true,
                  animationName: anim.name,
                  duration: anim.duration,
                  timestamp: sampled.wrappedTime,
                  comparisonFrames: {
                    before: tBefore,
                    paused: sampled.wrappedTime,
                    after: tAfter,
                    frameDelta,
                  },
                  cameraAngle: angle,
                  secondaryAngle: args.secondary_angle ?? null,
                  activeKeyframeTimes: sampled.activeKeyframeTimes,
                  joints: filteredJoints,
                },
                null,
                2
              ),
            },
          ],
        };
      } catch (err) {
        return jsonText({ ok: false, error: (err as Error).message }, true);
      }
    }
  );

  server.registerTool(
    "set_playback",
    {
      title: "Control Live Viewer Playback",
      description:
        "Play, pause, scrub to a timestamp, change playback speed, or switch camera preset in the live localhost:8501 3D viewport.",
      inputSchema: {
        playing: z.boolean().optional(),
        timestamp: z.number().min(0).optional(),
        speed: z.number().min(0.05).max(4).optional(),
        camera_preset: CameraAngleSchema.optional(),
      },
    },
    async (args) => {
      const playback = store.setPlayback({
        playing: args.playing,
        currentTime: args.timestamp,
        speed: args.speed,
        pausedBy:
          args.playing === true
            ? null
            : args.playing === false
              ? defaultAgentId ?? "mcp-agent"
              : undefined,
        highlightedTimestamp: args.playing === true ? null : args.timestamp,
        cameraPreset: args.camera_preset,
      });
      return jsonText({ ok: true, playback });
    }
  );

  server.registerTool(
    "get_pose_at_timestamp",
    {
      title: "Sample Exact Joint Rotations & Easings at Timestamp",
      description:
        "Compute exact Roblox-interpolated 3D joint rotations, active keyframes, easing styles/directions, and angular velocity at a given timestamp without rendering an image.",
      inputSchema: {
        timestamp: z.number().min(0),
      },
    },
    async ({ timestamp }) => {
      return jsonText(store.sampleAt(timestamp));
    }
  );

  server.registerTool(
    "get_studio_config",
    {
      title: "Get Roblox Studio Sync Config",
      description:
        "Read the saved Roblox Studio target project, rigPath, animationPath, and sync settings.",
      inputSchema: {},
    },
    async () => {
      return jsonText({ studioConfig: store.getStudioConfig() });
    }
  );

  server.registerTool(
    "update_studio_config",
    {
      title: "Update Roblox Studio Sync Config",
      description:
        "Update the saved Roblox Studio target rigPath, animationPath, or sync settings.",
      inputSchema: {
        projectName: z.string().min(1).optional(),
        placeId: z.string().optional(),
        rigPath: z.string().min(1).optional(),
        animationPath: z.string().min(1).optional(),
        pollIntervalMs: z.number().int().min(100).max(10000).optional(),
        autoSync: z.boolean().optional(),
        includeSecondaryParts: z.boolean().optional(),
      },
    },
    async (args) => {
      try {
        const current = store.getStudioConfig();
        const updated = store.updateStudioConfig({
          ...current,
          ...args,
        });
        return jsonText({ ok: true, studioConfig: updated });
      } catch (err) {
        return jsonText({ ok: false, error: (err as Error).message }, true);
      }
    }
  );

  // Cascadeur-Style Physics Integration & Roblox Studio Export MCP Tools
  server.registerTool(
    "solve_physics_animation",
    {
      title: "Solve Real-World Physics Between Basic R15 Poses (Cascadeur Helper)",
      description:
        "Provide sparse basic R15 blocking poses (2-6 poses) or a blocking preset ('blocking_leap_slash', 'blocking_vault_jump', 'blocking_walk_stride'). The physics math engine computes R15 Center of Mass (CoM), ZMP balance, parabolic ballistic gravity arcs, airborne angular momentum conservation (L=Iw), 240Hz rotational spring-damper secondary dynamics, world-target 2-bone Foot Pin IK, vestibular head stabilization, and optional CubicV2 smart keyframe reduction. POSE QUALITY LOOP (required for every non-preset solve): after solving, call get_contact_sheet and look at the posed frames. If a pose looks wrong (limbs inside the body, floating or sliding feet, broken silhouette, or an off-balance frame), call pause_and_inspect on that timestamp, fix the worst blocking pose joint rotations, and solve again. Do at least 2 and at most 3 review passes before calling export_to_roblox_studio. Never export a pose set you have not looked at.",
      inputSchema: {
        blocking_preset: z
          .enum([
            "blocking_leap_slash",
            "blocking_vault_jump",
            "blocking_walk_stride",
          ])
          .optional()
          .describe("Optional built-in sparse blocking pose preset to physics-solve."),
        name: z.string().optional(),
        duration: z.number().positive().optional(),
        loop: z.boolean().optional(),
        priority: z
          .enum(["Core", "Idle", "Movement", "Action", "Action2", "Action3", "Action4"])
          .optional(),
        fps: z.number().int().min(12).max(60).optional(),
        bake_mode: BakeModeSchema.optional().describe("Keyframe bake mode: 'dense' (default) or 'reduced' (smart CubicV2)."),
        bakeMode: BakeModeSchema.optional().describe("Alias for bake_mode."),
        pin_feet_horizontal: z.boolean().optional().describe("Lock planted feet horizontally via 2-bone leg IK (default true)."),
        conserve_angular_momentum: z.boolean().optional().describe("Conserve airborne L = I*w spin rate across limb tucks (default true)."),
        head_stabilization: z.number().min(0).max(1).optional().describe("Vestibular head horizon stabilization 0..1 (default 0.6)."),
        blocking_poses: z.array(KeyframeInputSchema).optional(),
        physics: PhysicsOptionsSchema.partial().optional(),
      },
    },
    async (args) => {
      try {
        const effectiveBakeMode = args.bake_mode ?? args.bakeMode ?? "dense";
        const mergedPhysics = {
          ...(args.physics ?? {}),
          ...(args.pin_feet_horizontal !== undefined
            ? { pinFeetHorizontal: args.pin_feet_horizontal }
            : {}),
          ...(args.conserve_angular_momentum !== undefined
            ? { conserveAngularMomentum: args.conserve_angular_momentum }
            : {}),
          ...(args.head_stabilization !== undefined
            ? { headStabilization: args.head_stabilization }
            : {}),
        };

        if (args.blocking_preset) {
          const anim = store.loadSeedAnimation(args.blocking_preset, {
            fps: args.fps,
            bakeMode: effectiveBakeMode,
            physics: mergedPhysics,
          });
          return jsonText({
            ok: true,
            activeBakeMode: store.getActiveBakeMode(),
            physicsParams: store.getPhysicsParams(),
            animation: {
              id: anim.id,
              name: anim.name,
              duration: anim.duration,
              loop: anim.loop,
              keyframeCount: anim.keyframes.length,
            },
            physicsReport: store.getPhysicsReport(),
          });
        }
        if (!args.name || !args.blocking_poses || args.blocking_poses.length < 2) {
          return jsonText(
            {
              ok: false,
              error:
                "Provide either 'blocking_preset' or 'name' + at least 2 'blocking_poses'.",
            },
            true
          );
        }
        const actor = defaultAgentId ? `mcp:${defaultAgentId}` : "mcp-agent";
        const result = store.solvePhysics(
          {
            name: args.name,
            duration: args.duration,
            loop: args.loop,
            priority: args.priority,
            fps: args.fps ?? 30,
            bakeMode: effectiveBakeMode,
            blockingPoses: args.blocking_poses,
            physics: mergedPhysics,
          },
          actor
        );
        return jsonText({
          ok: true,
          activeBakeMode: store.getActiveBakeMode(),
          physicsParams: store.getPhysicsParams(),
          animation: {
            id: result.animation.id,
            name: result.animation.name,
            duration: result.animation.duration,
            loop: result.animation.loop,
            keyframeCount: result.animation.keyframes.length,
          },
          physicsReport: result.physicsReport,
        });
      } catch (err) {
        return jsonText({ ok: false, error: (err as Error).message }, true);
      }
    }
  );

  server.registerTool(
    "analyze_animation_physics",
    {
      title: "Analyze CoM, ZMP & Momentum of Current R15 Animation",
      description:
        "Inspect real-world Center of Mass trajectory, velocity, ZMP support polygons, foot sliding, contacts, airborne frames, and peak linear/angular velocities on the active animation.",
      inputSchema: {
        fps: z.number().int().min(12).max(60).optional(),
        gravity: z.number().min(0).max(300).optional(),
      },
    },
    async (args) => {
      const anim = store.getAnimation();
      const report = analyzeAnimationPhysics(anim, args.fps ?? 30, {
        ...(args.gravity !== undefined ? { gravity: args.gravity } : {}),
      });
      return jsonText({
        animationName: anim.name,
        duration: anim.duration,
        physicsReport: report,
      });
    }
  );

  server.registerTool(
    "export_to_roblox_studio",
    {
      title: "Export Physics-Solved R15 Animation to Roblox Studio",
      description:
        "Generate an exact Roblox Studio KeyframeSequence (nested R15 Pose Motor6D hierarchy) as an executable Luau builder script (ready for Roblox_Studio MCP execute_luau or Command Bar) and/or .rbxmx XML. Supports dense or smart reduced CubicV2 export.",
      inputSchema: {
        format: z.enum(["luau", "rbxmx", "both"]).optional().describe("Default 'luau'."),
        mode: z.enum(["physics", "raw"]).optional().describe("Default 'physics'."),
        bake_mode: BakeModeSchema.optional().describe("Export density: 'dense' (all baked frames) or 'reduced' (smart CubicV2 reduction)."),
        bakeMode: BakeModeSchema.optional().describe("Alias for bake_mode."),
      },
    },
    async (args) => {
      const format = args.format ?? "luau";
      const mode = args.mode === "raw" ? "raw" : "physics";
      const bakeMode = args.bake_mode ?? args.bakeMode ?? store.getActiveBakeMode();
      const anim = store.getExportAnimation(mode, bakeMode);
      const cfg = store.getStudioConfig();
      return jsonText({
        ok: true,
        mode,
        bakeMode,
        animationName: anim.name,
        duration: anim.duration,
        loop: anim.loop,
        priority: anim.priority,
        keyframeCount: anim.keyframes.length,
        ...(format === "luau" || format === "both"
          ? { luauScript: generateLuauKeyframeSequenceScript(anim, cfg) }
          : {}),
        ...(format === "rbxmx" || format === "both"
          ? { rbxmxXml: generateRbxmxXml(anim) }
          : {}),
      });
    }
  );

  // Resource for direct animation inspection
  server.registerResource(
    "current-animation",
    "anim://current",
    {
      title: "Current Synced R15 Animation",
      description: "Full JSON of the active R15 animation, playback state, and Studio config.",
      mimeType: "application/json",
    },
    async () => ({
      contents: [
        {
          uri: "anim://current",
          mimeType: "application/json",
          text: JSON.stringify(store.getFullState(), null, 2),
        },
      ],
    })
  );

  return server;
}

interface SessionEntry {
  sessionId: string;
  transport: StreamableHTTPServerTransport;
  server: McpServer;
}

export function createVisionMcpRouter(
  store: PreviewerStore,
  vision: VisionRenderer
): {
  router: Router;
  closeAllSessions: () => Promise<void>;
} {
  const router = express.Router();
  const sessions = new Map<string, SessionEntry>();

  const handleMcp = async (req: Request, res: Response) => {
    const rawAgent = req.params.agentId;
    const defaultAgent =
      typeof rawAgent === "string" && rawAgent.trim()
        ? rawAgent.trim().toLowerCase()
        : req.header("x-agent-id")?.trim().toLowerCase();

    const sessionHeader = req.headers["mcp-session-id"];
    const sessionId = Array.isArray(sessionHeader)
      ? sessionHeader[0]
      : sessionHeader;

    try {
      if (req.method === "POST") {
        if (sessionId) {
          const existing = sessions.get(sessionId);
          if (!existing) {
            res.status(404).json({
              jsonrpc: "2.0",
              error: {
                code: -32001,
                message: "MCP session not found; please re-initialize.",
              },
              id: req.body?.id ?? null,
            });
            return;
          }
          await existing.transport.handleRequest(req, res, req.body);
          return;
        }

        if (!isInitializeRequest(req.body)) {
          res.status(400).json({
            jsonrpc: "2.0",
            error: {
              code: -32000,
              message: "Bad Request: missing mcp-session-id.",
            },
            id: req.body?.id ?? null,
          });
          return;
        }

        const mcpServer = createVisionMcpServer(store, vision, defaultAgent);
        let transport!: StreamableHTTPServerTransport;
        transport = new StreamableHTTPServerTransport({
          sessionIdGenerator: () => randomUUID(),
          onsessioninitialized: (sid) => {
            sessions.set(sid, { sessionId: sid, transport, server: mcpServer });
            store.registerMcpSession(sid, defaultAgent ?? "mcp-client");
          },
        });

        transport.onclose = () => {
          const sid = transport.sessionId;
          if (sid) {
            sessions.delete(sid);
            store.unregisterMcpSession(sid);
          }
        };

        await mcpServer.connect(transport);
        await transport.handleRequest(req, res, req.body);
        return;
      }

      if (req.method === "GET" || req.method === "DELETE") {
        if (!sessionId) {
          res.status(400).json({ error: "Missing mcp-session-id" });
          return;
        }
        const existing = sessions.get(sessionId);
        if (!existing) {
          res.status(404).json({ error: "Session not found" });
          return;
        }
        await existing.transport.handleRequest(req, res);
        return;
      }

      res.status(405).json({ error: "Method not allowed" });
    } catch (err) {
      if (!res.headersSent) {
        res.status(500).json({
          jsonrpc: "2.0",
          error: {
            code: -32603,
            message: (err as Error).message || "Internal MCP error",
          },
          id: req.body?.id ?? null,
        });
      }
    }
  };

  router.all("/mcp", handleMcp);
  router.all("/mcp/:agentId", handleMcp);

  const closeAllSessions = async () => {
    const all = Array.from(sessions.values());
    sessions.clear();
    await Promise.allSettled(
      all.map(async (s) => {
        await s.transport.close();
        await s.server.close();
      })
    );
  };

  return { router, closeAllSessions };
}

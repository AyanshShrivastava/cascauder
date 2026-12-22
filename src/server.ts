import { existsSync } from "node:fs";
import http from "node:http";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import express, { type Request, type Response } from "express";
import { createGeminiRouter } from "./gemini.js";
import { createVisionMcpRouter } from "./mcp.js";
import { PreviewerStore } from "./store.js";
import {
  generateLuauKeyframeSequenceScript,
  generateRbxmxXml,
} from "./studio-export.js";
import {
  buildAgentMcpConfigs,
  buildRobloxStudioSyncScript,
} from "./studio-sync-script.js";
import { type BakeMode, CameraAngleSchema, type CameraAngle } from "./types.js";
import { VisionRenderer } from "./vision-renderer.js";

const __dirname = dirname(fileURLToPath(import.meta.url));

function resolveProjectRoot(): string {
  if (existsSync(resolve(__dirname, "..", "package.json"))) {
    return resolve(__dirname, "..");
  }
  return resolve(__dirname, "..", "..");
}

function resolvePublicDir(): string {
  const docsDir = resolve(resolveProjectRoot(), "docs");
  if (existsSync(join(docsDir, "index.html"))) return docsDir;
  const distPublic = join(__dirname, "public");
  if (existsSync(distPublic)) return distPublic;
  return resolve(resolveProjectRoot(), "src", "public");
}

function resolveFallbackPublicDir(): string | null {
  const distPublic = join(__dirname, "public");
  if (existsSync(distPublic)) return distPublic;
  const srcPublic = resolve(resolveProjectRoot(), "src", "public");
  if (existsSync(srcPublic)) return srcPublic;
  return null;
}

function resolveSharedDir(): string {
  const distShared = join(__dirname, "shared");
  if (existsSync(distShared)) return distShared;
  return resolve(resolveProjectRoot(), "dist", "src", "shared");
}

function isLoopbackAddress(addr?: string): boolean {
  if (!addr) return true;
  return (
    addr === "127.0.0.1" ||
    addr === "::1" ||
    addr === "::ffff:127.0.0.1"
  );
}

export interface PreviewerServerOptions {
  port?: number;
  host?: string;
  dataDir?: string;
}

export interface RunningPreviewerServer {
  app: express.Express;
  server: http.Server;
  store: PreviewerStore;
  vision: VisionRenderer;
  port: number;
  baseUrl: string;
  close: () => Promise<void>;
}

export async function startPreviewerServer(
  options: PreviewerServerOptions = {}
): Promise<RunningPreviewerServer> {
  const projectRoot = resolveProjectRoot();
  const requestedPort =
    options.port ?? Number(process.env.ANIM_PREVIEWER_PORT ?? process.env.PORT ?? 8501);
  const host = options.host ?? process.env.ANIM_PREVIEWER_HOST ?? "0.0.0.0";
  const dataDir =
    options.dataDir ??
    process.env.ANIM_PREVIEWER_DATA ??
    resolve(projectRoot, "data");

  let activeBaseUrl = `http://localhost:${requestedPort || 8501}`;
  const getBaseUrl = () => activeBaseUrl;
  const store = new PreviewerStore(dataDir, activeBaseUrl);
  const vision = new VisionRenderer(store, getBaseUrl);

  const app = express();
  app.use(express.json({ limit: "8mb" }));

  // Optional strict local-only mode (disabled by default for proxied cloud preview environments)
  const localOnly = process.env.ANIM_PREVIEWER_LOCAL_ONLY === "true";
  app.use((req, res, next) => {
    if (localOnly && !isLoopbackAddress(req.socket.remoteAddress)) {
      res.status(403).json({ error: "Local-only service: loopback access required" });
      return;
    }
    res.setHeader("Access-Control-Allow-Origin", "*");
    res.setHeader("Access-Control-Allow-Private-Network", "true");
    res.setHeader(
      "Access-Control-Allow-Methods",
      "GET, POST, PUT, PATCH, DELETE, OPTIONS"
    );
    res.setHeader(
      "Access-Control-Allow-Headers",
      "Content-Type, Authorization, mcp-session-id, X-Agent-Id"
    );
    res.setHeader("Access-Control-Expose-Headers", "mcp-session-id");
    if (req.method === "OPTIONS") {
      res.status(204).end();
      return;
    }
    next();
  });

  // Serve local Three.js & compiled shared easing module offline (zero CDN dependencies)
  const threeDir = resolve(projectRoot, "node_modules", "three");
  app.use("/vendor/three", express.static(threeDir));
  app.use("/shared", express.static(resolveSharedDir()));
  app.use(createGeminiRouter());

  app.get("/api/health", (_req, res) => {
    res.json({
      ok: true,
      service: "cascauder",
      legacyService: "roblox-anim-previewer",
      baseUrl: getBaseUrl(),
      mcpEndpoint: `${getBaseUrl()}/mcp`,
      status: store.getStatus(),
    });
  });

  app.get("/api/state", (_req, res) => {
    res.json(store.getFullState());
  });

  app.get("/api/events", (req: Request, res: Response) => {
    res.setHeader("Content-Type", "text/event-stream");
    res.setHeader("Cache-Control", "no-cache");
    res.setHeader("Connection", "keep-alive");
    res.flushHeaders?.();

    const isInteractiveTab = req.query.client !== "headless";
    if (isInteractiveTab) {
      store.adjustLiveTabs(1);
    }

    const sendPacket = (eventName: string, data: unknown) => {
      res.write(`event: ${eventName}\n`);
      res.write(`data: ${JSON.stringify(data)}\n\n`);
    };

    sendPacket("state", store.getFullState());

    const onChange = (payload: { reason: string; state: unknown }) => {
      sendPacket("update", payload);
    };
    store.events.on("change", onChange);

    const keepalive = setInterval(() => {
      res.write(": keepalive\n\n");
    }, 20000);

    req.on("close", () => {
      clearInterval(keepalive);
      store.events.off("change", onChange);
      if (isInteractiveTab) {
        store.adjustLiveTabs(-1);
      }
    });
  });

  // Roblox Studio live animation sync endpoint
  app.post("/api/studio-sync", (req, res) => {
    try {
      const origin =
        req.body?.origin === "agent" ? "agent" : "studio";
      const animation = store.syncAnimation(req.body, origin);
      res.json({
        ok: true,
        animation: {
          id: animation.id,
          name: animation.name,
          duration: animation.duration,
          loop: animation.loop,
          keyframeCount: animation.keyframes.length,
        },
      });
    } catch (err) {
      res.status(400).json({ ok: false, error: (err as Error).message });
    }
  });

  app.post("/api/sample/:preset", (req, res) => {
    const preset = req.params.preset;
    const validPresets = new Set([
      "sword_slash",
      "walk_cycle",
      "blocking_leap_slash",
      "blocking_vault_jump",
      "blocking_walk_stride",
    ]);
    if (!validPresets.has(preset)) {
      res.status(400).json({ ok: false, error: "Unknown preset" });
      return;
    }
    const animation = store.loadSeedAnimation(
      preset as
        | "sword_slash"
        | "walk_cycle"
        | "blocking_leap_slash"
        | "blocking_vault_jump"
        | "blocking_walk_stride"
    );
    res.json({
      ok: true,
      animation,
      rawAnimation: store.getRawAnimation(),
      physicsReport: store.getPhysicsReport(),
      activeViewMode: "physics",
      activeBakeMode: store.getActiveBakeMode(),
      physicsParams: store.getPhysicsParams(),
    });
  });

  // Cascadeur-style Real-World Physics Solver API
  app.post("/api/physics/solve", (req, res) => {
    try {
      const body = req.body ?? {};
      const currentRaw = store.getRawAnimation();
      const currentAnim = store.getAnimation();
      const fallbackPoses = (currentRaw ?? currentAnim).keyframes.map((kf) => ({
        time: kf.time,
        name: kf.name,
        ...(kf.contacts ? { contacts: kf.contacts } : {}),
        ...(kf.airborne !== undefined ? { airborne: kf.airborne } : {}),
        poses: kf.poses.map((p) => ({
          joint: p.joint,
          position: p.position,
          rotationDeg: p.rotationDeg,
          quaternion: p.quaternion,
          easingStyle: p.easingStyle,
          easingDirection: p.easingDirection,
          weight: p.weight,
        })),
      }));

      const rawPhysics = body.physics ?? body;
      const requestedBake =
        body.bakeMode ?? body.bake_mode ?? rawPhysics.bakeMode ?? rawPhysics.bake_mode;
      const bakeMode: BakeMode = requestedBake === "reduced" ? "reduced" : "dense";

      const normalizedPayload = {
        name:
          body.name ??
          (currentRaw?.name || currentAnim.name.replace(/\s*\[Physics-Solved\]$/, "")),
        duration: body.duration ?? (currentRaw?.duration || currentAnim.duration),
        loop: body.loop ?? (currentRaw?.loop ?? currentAnim.loop),
        priority: body.priority ?? (currentRaw?.priority || currentAnim.priority),
        source: body.source,
        fps: body.fps ?? body.bakeFps ?? rawPhysics.bakeFps ?? 30,
        bakeMode,
        blockingPoses:
          Array.isArray(body.blockingPoses) && body.blockingPoses.length >= 2
            ? body.blockingPoses
            : fallbackPoses,
        physics: {
          ...(rawPhysics.gravity !== undefined ? { gravity: Number(rawPhysics.gravity) } : {}),
          ...(rawPhysics.autoBalanceCoM !== undefined || rawPhysics.comAutoBalance !== undefined
            ? {
                autoBalanceCoM:
                  typeof (rawPhysics.autoBalanceCoM ?? rawPhysics.comAutoBalance) === "number"
                    ? Number(rawPhysics.autoBalanceCoM ?? rawPhysics.comAutoBalance) > 0
                    : Boolean(rawPhysics.autoBalanceCoM ?? rawPhysics.comAutoBalance),
              }
            : {}),
          ...(rawPhysics.balanceStrength !== undefined ||
          typeof rawPhysics.comAutoBalance === "number"
            ? {
                balanceStrength: Number(
                  rawPhysics.balanceStrength ?? rawPhysics.comAutoBalance
                ),
              }
            : {}),
          ...(rawPhysics.secondaryStiffness !== undefined || rawPhysics.stiffness !== undefined
            ? { secondaryStiffness: Number(rawPhysics.secondaryStiffness ?? rawPhysics.stiffness) }
            : {}),
          ...(rawPhysics.secondaryDamping !== undefined || rawPhysics.damping !== undefined
            ? { secondaryDamping: Number(rawPhysics.secondaryDamping ?? rawPhysics.damping) }
            : {}),
          ...(rawPhysics.anticipationAmount !== undefined
            ? { anticipationAmount: Number(rawPhysics.anticipationAmount) }
            : {}),
          ...(rawPhysics.groundSnap !== undefined || rawPhysics.groundPin !== undefined
            ? {
                groundSnap:
                  typeof (rawPhysics.groundSnap ?? rawPhysics.groundPin) === "number"
                    ? Number(rawPhysics.groundSnap ?? rawPhysics.groundPin) > 0
                    : Boolean(rawPhysics.groundSnap ?? rawPhysics.groundPin),
              }
            : {}),
          ...(rawPhysics.footIK !== undefined ? { footIK: Boolean(rawPhysics.footIK) } : {}),
          ...(rawPhysics.ballisticArcs !== undefined
            ? { ballisticArcs: Boolean(rawPhysics.ballisticArcs) }
            : {}),
          ...(rawPhysics.pinFeetHorizontal !== undefined ||
          rawPhysics.pin_feet_horizontal !== undefined
            ? {
                pinFeetHorizontal: Boolean(
                  rawPhysics.pinFeetHorizontal ?? rawPhysics.pin_feet_horizontal
                ),
              }
            : {}),
          ...(rawPhysics.conserveAngularMomentum !== undefined ||
          rawPhysics.conserve_angular_momentum !== undefined
            ? {
                conserveAngularMomentum: Boolean(
                  rawPhysics.conserveAngularMomentum ?? rawPhysics.conserve_angular_momentum
                ),
              }
            : {}),
          ...(rawPhysics.headStabilization !== undefined ||
          rawPhysics.head_stabilization !== undefined
            ? {
                headStabilization: Number(
                  rawPhysics.headStabilization ?? rawPhysics.head_stabilization
                ),
              }
            : {}),
        },
      };

      const result = store.solvePhysics(normalizedPayload, "ui-helper");
      res.json({
        ok: true,
        animation: result.animation,
        rawAnimation: result.rawAnimation,
        physicsReport: result.physicsReport,
        activeViewMode: "physics",
        activeBakeMode: store.getActiveBakeMode(),
        physicsParams: store.getPhysicsParams(),
      });
    } catch (err) {
      res.status(400).json({ ok: false, error: (err as Error).message });
    }
  });

  app.post("/api/view-mode", (req, res) => {
    const mode = req.body?.mode === "raw" ? "raw" : "physics";
    const animation = store.setViewMode(mode);
    res.json({
      ok: true,
      activeViewMode: mode,
      animation,
    });
  });

  // Roblox Studio R15 Export APIs (Luau generator script + .rbxmx XML)
  app.get("/api/export/luau", (req, res) => {
    const mode = req.query.mode === "raw" ? "raw" : "physics";
    const qBake = req.query.bakeMode ?? req.query.bake_mode;
    const bakeMode: BakeMode =
      qBake === "reduced"
        ? "reduced"
        : qBake === "dense"
          ? "dense"
          : store.getActiveBakeMode();
    const anim = store.getExportAnimation(mode, bakeMode);
    const luauScript = generateLuauKeyframeSequenceScript(
      anim,
      store.getStudioConfig()
    );
    res.json({
      ok: true,
      mode,
      bakeMode,
      animationName: anim.name,
      keyframeCount: anim.keyframes.length,
      luauScript,
    });
  });

  app.get("/api/export/rbxmx", (req, res) => {
    const mode = req.query.mode === "raw" ? "raw" : "physics";
    const qBake = req.query.bakeMode ?? req.query.bake_mode;
    const bakeMode: BakeMode =
      qBake === "reduced"
        ? "reduced"
        : qBake === "dense"
          ? "dense"
          : store.getActiveBakeMode();
    const anim = store.getExportAnimation(mode, bakeMode);
    const xml = generateRbxmxXml(anim);
    const safeFile =
      anim.name.replace(/[^a-zA-Z0-9_-]+/g, "_").replace(/^_+|_+$/g, "") ||
      "PhysicsAnimation";
    res.setHeader("Content-Type", "application/xml; charset=utf-8");
    res.setHeader(
      "Content-Disposition",
      `attachment; filename="${safeFile}.rbxmx"`
    );
    res.send(xml);
  });

  app.patch("/api/playback", (req, res) => {
    const body = req.body ?? {};
    const playback = store.setPlayback({
      playing: typeof body.playing === "boolean" ? body.playing : undefined,
      currentTime:
        typeof body.currentTime === "number" ? body.currentTime : undefined,
      speed: typeof body.speed === "number" ? body.speed : undefined,
      pausedBy:
        body.pausedBy !== undefined
          ? body.pausedBy
          : body.playing === true
            ? null
            : undefined,
      highlightedTimestamp:
        body.highlightedTimestamp !== undefined
          ? body.highlightedTimestamp
          : body.playing === true
            ? null
            : undefined,
      cameraPreset: body.cameraPreset
        ? CameraAngleSchema.parse(body.cameraPreset)
        : undefined,
    });
    res.json({ ok: true, playback, sampleFrame: store.sampleAt(playback.currentTime) });
  });

  app.get("/api/pose", (req, res) => {
    const t = Number(req.query.t ?? store.getPlayback().currentTime);
    const sample = store.sampleAt(Number.isFinite(t) ? t : 0);
    res.json(sample);
  });

  // Studio Config & Connections Hub API
  app.get("/api/studio-config", (_req, res) => {
    const config = store.getStudioConfig();
    res.json({
      config,
      syncScript: buildRobloxStudioSyncScript(
        config,
        `${getBaseUrl()}/api/studio-sync`
      ),
    });
  });

  app.put("/api/studio-config", (req, res) => {
    try {
      const config = store.updateStudioConfig(req.body);
      res.json({
        ok: true,
        config,
        syncScript: buildRobloxStudioSyncScript(
          config,
          `${getBaseUrl()}/api/studio-sync`
        ),
      });
    } catch (err) {
      res.status(400).json({ ok: false, error: (err as Error).message });
    }
  });

  app.get("/api/connections", (_req, res) => {
    const studioConfig = store.getStudioConfig();
    res.json({
      status: store.getStatus(),
      agentConfigs: buildAgentMcpConfigs(getBaseUrl()),
      studioConfig,
      syncScript: buildRobloxStudioSyncScript(
        studioConfig,
        `${getBaseUrl()}/api/studio-sync`
      ),
    });
  });

  // HTTP wrappers for manual testing/verification of vision endpoints
  app.post("/api/vision/contact-sheet", async (req, res) => {
    try {
      const anim = store.getAnimation();
      const timestamps = Array.isArray(req.body?.timestamps)
        ? req.body.timestamps.map(Number)
        : [0, anim.duration * 0.28, anim.duration * 0.5, anim.duration * 0.78].map(
            (n) => Math.round(n * 1000) / 1000
          );
      const angles: CameraAngle[] = Array.isArray(req.body?.angles)
        ? req.body.angles
        : ["front", "side", "three_quarter"];
      const rendered = await vision.renderContactSheet({
        animation: anim,
        timestamps,
        angles,
      });
      res.json({ ok: true, ...rendered });
    } catch (err) {
      res.status(500).json({ ok: false, error: (err as Error).message });
    }
  });

  app.post("/api/vision/pause-inspect", async (req, res) => {
    try {
      const anim = store.getAnimation();
      const timestamp = Number(req.body?.timestamp ?? store.getPlayback().currentTime);
      const frameDelta = Number(req.body?.frameDelta ?? 0.04);
      const angle: CameraAngle = req.body?.angle ?? "three_quarter";
      const secondaryAngle: CameraAngle | undefined = req.body?.secondaryAngle;
      const sample = store.pauseAtTimestamp(timestamp, "ui-inspector", angle);
      const rendered = await vision.renderPauseInspect({
        animation: anim,
        timestamp: sample.wrappedTime,
        frameDelta,
        angle,
        secondaryAngle,
      });
      res.json({ ok: true, sample, ...rendered });
    } catch (err) {
      res.status(500).json({ ok: false, error: (err as Error).message });
    }
  });

  // MCP Streamable HTTP Endpoints
  const mcp = createVisionMcpRouter(store, vision);
  app.use(mcp.router);

  // Static Frontend UI
  const publicDir = resolvePublicDir();
  app.use(express.static(publicDir));
  const fallbackPublicDir = resolveFallbackPublicDir();
  if (fallbackPublicDir && fallbackPublicDir !== publicDir) {
    app.use(express.static(fallbackPublicDir, { index: false }));
  }
  app.get("/", (_req, res) => {
    res.sendFile(join(publicDir, "index.html"));
  });

  const server = http.createServer(app);
  await new Promise<void>((resolvePromise, rejectPromise) => {
    server.once("error", rejectPromise);
    const onListen = () => {
      server.off("error", rejectPromise);
      resolvePromise();
    };
    if (host) {
      server.listen(requestedPort, host, onListen);
    } else {
      server.listen(requestedPort, onListen);
    }
  });

  const addr = server.address();
  const actualPort =
    addr && typeof addr === "object" ? addr.port : requestedPort;
  activeBaseUrl = `http://localhost:${actualPort}`;

  // Ensure default studio config syncEndpoint reflects actual bound port if still on default 8501
  const currentCfg = store.getStudioConfig();
  if (!currentCfg.syncEndpoint) {
    store.updateStudioConfig({
      ...currentCfg,
      syncEndpoint: `${activeBaseUrl}/api/studio-sync`,
    });
  }

  const close = async () => {
    await mcp.closeAllSessions();
    await vision.close();
    await new Promise<void>((resolveClose) => {
      server.close(() => resolveClose());
    });
  };

  return {
    app,
    server,
    store,
    vision,
    port: actualPort,
    baseUrl: activeBaseUrl,
    close,
  };
}

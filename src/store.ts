import { EventEmitter } from "node:events";
import { existsSync, mkdirSync, readFileSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import {
  buildBlockingPresets,
  buildSeedAnimations,
  type BlockingPreset,
} from "./seed-animations.js";
import {
  normalizeAnimation,
  sampleAnimationAtTime,
  wrapTimestamp,
} from "./shared/easing.js";
import {
  analyzeAnimationPhysics,
  DEFAULT_PHYSICS_OPTIONS,
  solvePhysicsAnimation,
} from "./shared/physics-solver.js";
import {
  generateLuauKeyframeSequenceScript,
  generateRbxmxXml,
  prepareExportAnimation,
} from "./studio-export.js";
import {
  AnimationInputSchema,
  type BakeMode,
  type CameraAngle,
  type PhysicsOptions,
  type PhysicsReport,
  PhysicsSolveInputSchema,
  type PlaybackState,
  type SampledFrameData,
  type StudioConfig,
  StudioConfigSchema,
  type SyncedAnimation,
} from "./types.js";

export interface PreviewerStatus {
  mcpServer: {
    online: boolean;
    activeSessions: number;
    connectedAgents: string[];
  };
  browserRenderer: {
    liveTabs: number;
    headlessState: "standby" | "ready" | "rendering" | "error";
    headlessError: string | null;
  };
  studioSync: {
    status: "seeded" | "agent_synced" | "studio_live" | "physics_solved";
    lastSyncAt: string | null;
    source: string;
    configSaved: boolean;
  };
}

export class PreviewerStore {
  readonly events = new EventEmitter();
  private dataDir: string;
  private stateFile: string;
  private studioConfigFile: string;
  private seeds = buildSeedAnimations();
  private blockingPresets = buildBlockingPresets();

  private animation: SyncedAnimation;
  private solvedAnimation: SyncedAnimation | null = null;
  private rawAnimation: SyncedAnimation | null = null;
  private physicsReport: PhysicsReport;
  private activeViewMode: "physics" | "raw" = "physics";
  private activeBakeMode: BakeMode = "dense";
  private physicsParams: PhysicsOptions & { fps: number; bakeMode: BakeMode } = {
    ...DEFAULT_PHYSICS_OPTIONS,
    fps: 30,
    bakeMode: "dense",
  };

  private playback: PlaybackState;
  private studioConfig: StudioConfig;
  private status: PreviewerStatus;
  private mcpSessions = new Map<string, string>();

  constructor(dataDir: string, baseUrl = "http://localhost:8501") {
    this.dataDir = dataDir;
    mkdirSync(this.dataDir, { recursive: true });
    this.stateFile = join(this.dataDir, "previewer-state.json");
    this.studioConfigFile = join(this.dataDir, "studio-config.json");
    this.events.setMaxListeners(100);

    this.animation = this.seeds.sword_slash;
    this.physicsReport = analyzeAnimationPhysics(this.animation, 30);
    this.playback = {
      playing: true,
      currentTime: 0,
      speed: 1,
      pausedBy: null,
      highlightedTimestamp: null,
      cameraPreset: "three_quarter",
    };

    this.studioConfig = {
      projectName: "Roblox R15 Animation Workspace",
      placeId: "local-studio",
      rigPath: "game.Workspace.Rig",
      animationPath: "game.ReplicatedStorage.AnimSaves.ActiveAnimation",
      syncEndpoint: `${baseUrl.replace(/\/+$/, "")}/api/studio-sync`,
      pollIntervalMs: 350,
      autoSync: true,
      includeSecondaryParts: true,
    };

    this.status = {
      mcpServer: {
        online: true,
        activeSessions: 0,
        connectedAgents: [],
      },
      browserRenderer: {
        liveTabs: 0,
        headlessState: "standby",
        headlessError: null,
      },
      studioSync: {
        status: "seeded",
        lastSyncAt: null,
        source: this.animation.source,
        configSaved: existsSync(this.studioConfigFile),
      },
    };

    this.loadPersisted();
  }

  private loadPersisted(): void {
    if (existsSync(this.studioConfigFile)) {
      try {
        const raw = JSON.parse(readFileSync(this.studioConfigFile, "utf8"));
        const parsed = StudioConfigSchema.safeParse(raw);
        if (parsed.success) {
          this.studioConfig = parsed.data;
          this.status.studioSync.configSaved = true;
        }
      } catch {
        // Keep defaults
      }
    }

    if (existsSync(this.stateFile)) {
      try {
        const raw = JSON.parse(readFileSync(this.stateFile, "utf8")) as {
          animation?: SyncedAnimation;
          solvedAnimation?: SyncedAnimation | null;
          rawAnimation?: SyncedAnimation | null;
          physicsReport?: PhysicsReport;
          activeViewMode?: "physics" | "raw";
          activeBakeMode?: BakeMode;
          physicsParams?: PhysicsOptions & { fps: number; bakeMode: BakeMode };
          playback?: PlaybackState;
          studioSync?: PreviewerStatus["studioSync"];
        };
        if (raw.animation && Array.isArray(raw.animation.keyframes) && raw.animation.keyframes.length > 0) {
          this.animation = raw.animation;
        }
        if (raw.solvedAnimation) this.solvedAnimation = raw.solvedAnimation;
        if (raw.rawAnimation) this.rawAnimation = raw.rawAnimation;
        if (raw.activeViewMode) this.activeViewMode = raw.activeViewMode;
        if (raw.activeBakeMode) this.activeBakeMode = raw.activeBakeMode;
        const hasV2Report =
          raw.physicsReport &&
          typeof raw.physicsReport.momentum?.zmpStabilityPct === "number" &&
          Boolean(raw.physicsReport.footSlideStuds) &&
          Array.isArray(raw.physicsReport.frames?.[0]?.comVelocity);
        if (hasV2Report && raw.physicsReport) {
          this.physicsReport = raw.physicsReport;
        } else {
          this.physicsReport = analyzeAnimationPhysics(
            this.solvedAnimation ?? this.animation,
            raw.physicsParams?.fps ?? 30,
            raw.physicsReport?.options
          );
        }
        this.physicsParams = {
          ...DEFAULT_PHYSICS_OPTIONS,
          ...(this.physicsReport.options ?? {}),
          fps: this.physicsReport.fps ?? 30,
          bakeMode: this.activeBakeMode,
        };
        if (raw.playback) {
          this.playback = { ...this.playback, ...raw.playback };
        }
        if (raw.studioSync) {
          this.status.studioSync = {
            ...this.status.studioSync,
            ...raw.studioSync,
            configSaved: existsSync(this.studioConfigFile),
          };
        }
      } catch {
        // Keep defaults
      }
    }
  }

  private persistState(): void {
    writeFileSync(
      this.stateFile,
      JSON.stringify(
        {
          animation: this.animation,
          solvedAnimation: this.solvedAnimation,
          rawAnimation: this.rawAnimation,
          physicsReport: this.physicsReport,
          activeViewMode: this.activeViewMode,
          activeBakeMode: this.activeBakeMode,
          physicsParams: this.physicsParams,
          playback: this.playback,
          studioSync: this.status.studioSync,
        },
        null,
        2
      )
    );
  }

  getAnimation(): SyncedAnimation {
    return this.animation;
  }

  getRawAnimation(): SyncedAnimation | null {
    return this.rawAnimation;
  }

  getSolvedOrCurrentAnimation(): SyncedAnimation {
    return this.solvedAnimation ?? this.animation;
  }

  getExportAnimation(mode: "physics" | "raw" = "physics", bakeMode?: BakeMode): SyncedAnimation {
    const targetBakeMode = bakeMode ?? this.activeBakeMode;
    if (mode === "raw") {
      return this.rawAnimation ?? this.animation;
    }
    const base = this.getSolvedOrCurrentAnimation();
    if (targetBakeMode === "dense" && base.id.endsWith("-reduced") && this.rawAnimation) {
      const rebuilt = solvePhysicsAnimation({
        name: this.rawAnimation.name,
        blockingPoses: this.rawAnimation.keyframes.map((kf) => ({
          time: kf.time,
          name: kf.name,
          ...(kf.contacts ? { contacts: kf.contacts } : {}),
          ...(kf.airborne !== undefined ? { airborne: kf.airborne } : {}),
          poses: kf.poses,
        })),
        duration: this.rawAnimation.duration,
        loop: this.rawAnimation.loop,
        priority: this.rawAnimation.priority,
        source: this.rawAnimation.source,
        fps: this.physicsParams.fps,
        bakeMode: "dense",
        physics: this.physicsParams,
      });
      return rebuilt.solvedAnimation;
    }
    return prepareExportAnimation(base, targetBakeMode);
  }

  getPhysicsReport(): PhysicsReport {
    return this.physicsReport;
  }

  getActiveBakeMode(): BakeMode {
    return this.activeBakeMode;
  }

  getPhysicsParams(): PhysicsOptions & { fps: number; bakeMode: BakeMode } {
    return this.physicsParams;
  }

  getPlayback(): PlaybackState {
    return this.playback;
  }

  getStudioConfig(): StudioConfig {
    return this.studioConfig;
  }

  getStatus(): PreviewerStatus {
    return this.status;
  }

  getBlockingPresets(): Array<{
    id: BlockingPreset["id"];
    name: string;
    duration: number;
    loop: boolean;
    description: string;
    poseCount: number;
  }> {
    return Object.values(this.blockingPresets).map((p) => ({
      id: p.id,
      name: p.name,
      duration: p.duration,
      loop: p.loop,
      description: p.description,
      poseCount: p.blockingPoses.length,
    }));
  }

  getFullState() {
    return {
      animation: this.animation,
      rawAnimation: this.rawAnimation,
      physicsReport: this.physicsReport,
      activeViewMode: this.activeViewMode,
      activeBakeMode: this.activeBakeMode,
      physicsParams: this.physicsParams,
      blockingPresets: this.getBlockingPresets(),
      playback: this.playback,
      studioConfig: this.studioConfig,
      status: this.status,
      sampleFrame: this.sampleAt(this.playback.currentTime),
    };
  }

  sampleAt(timestamp: number): SampledFrameData {
    return sampleAnimationAtTime(this.animation, timestamp);
  }

  syncAnimation(
    input: unknown,
    origin: "studio" | "agent" | "seed" = "agent"
  ): SyncedAnimation {
    const parsed = AnimationInputSchema.parse(input);
    const next = normalizeAnimation({
      id: `anim-${Date.now()}`,
      name: parsed.name,
      duration: parsed.duration,
      loop: parsed.loop,
      priority: parsed.priority,
      source:
        parsed.source ??
        (origin === "studio" ? "Roblox Studio Live" : "MCP Agent Sync"),
      keyframes: parsed.keyframes,
    });

    this.animation = next;
    this.solvedAnimation = next;
    this.rawAnimation = null;
    this.activeViewMode = "physics";
    this.activeBakeMode = "dense";
    this.physicsReport = analyzeAnimationPhysics(next, 30);
    this.physicsParams = {
      ...this.physicsReport.options,
      fps: this.physicsReport.fps,
      bakeMode: "dense",
    };

    this.playback = {
      ...this.playback,
      currentTime: wrapTimestamp(
        this.playback.currentTime,
        next.duration,
        next.loop
      ),
      highlightedTimestamp: null,
    };

    this.status.studioSync = {
      ...this.status.studioSync,
      status:
        origin === "studio"
          ? "studio_live"
          : origin === "seed"
            ? "seeded"
            : "agent_synced",
      lastSyncAt: new Date().toISOString(),
      source: next.source,
    };

    this.persistState();
    this.emitChange("animation_synced");
    return next;
  }

  solvePhysics(
    input: unknown,
    actor = "cascadeur-solver"
  ): {
    animation: SyncedAnimation;
    rawAnimation: SyncedAnimation;
    physicsReport: PhysicsReport;
  } {
    const parsed = PhysicsSolveInputSchema.parse(input);
    const solved = solvePhysicsAnimation({
      name: parsed.name,
      blockingPoses: parsed.blockingPoses,
      duration: parsed.duration,
      loop: parsed.loop,
      priority: parsed.priority,
      source: parsed.source ?? `Cascadeur Physics (${actor})`,
      fps: parsed.fps,
      bakeMode: parsed.bakeMode,
      physics: parsed.physics,
    });

    this.rawAnimation = solved.rawAnimation;
    this.solvedAnimation = solved.solvedAnimation;
    this.animation = solved.solvedAnimation;
    this.physicsReport = solved.physicsReport;
    this.activeViewMode = "physics";
    this.activeBakeMode = solved.physicsReport.bakeMode;
    this.physicsParams = {
      ...solved.physicsReport.options,
      fps: solved.physicsReport.fps,
      bakeMode: solved.physicsReport.bakeMode,
    };

    this.playback = {
      ...this.playback,
      currentTime: 0,
      highlightedTimestamp: null,
    };

    this.status.studioSync = {
      ...this.status.studioSync,
      status: "physics_solved",
      lastSyncAt: new Date().toISOString(),
      source: solved.solvedAnimation.source,
    };

    this.persistState();
    this.emitChange("physics_solved");
    return {
      animation: solved.solvedAnimation,
      rawAnimation: solved.rawAnimation,
      physicsReport: solved.physicsReport,
    };
  }

  setViewMode(mode: "physics" | "raw"): SyncedAnimation {
    if (mode === "raw" && this.rawAnimation) {
      this.activeViewMode = "raw";
      this.animation = this.rawAnimation;
    } else {
      this.activeViewMode = "physics";
      this.animation = this.solvedAnimation ?? this.animation;
    }
    this.playback = {
      ...this.playback,
      currentTime: wrapTimestamp(
        this.playback.currentTime,
        this.animation.duration,
        this.animation.loop
      ),
    };
    this.persistState();
    this.emitChange("view_mode_changed");
    return this.animation;
  }

  loadSeedAnimation(
    key: "sword_slash" | "walk_cycle" | BlockingPreset["id"],
    solveOverrides?: {
      fps?: number;
      bakeMode?: BakeMode;
      physics?: Partial<PhysicsOptions>;
    }
  ): SyncedAnimation {
    if (key in this.blockingPresets) {
      const preset = this.blockingPresets[key as BlockingPreset["id"]];
      const result = this.solvePhysics(
        {
          name: preset.name,
          duration: preset.duration,
          loop: preset.loop,
          priority: preset.priority,
          source: "Seeded Blocking Preset (Physics-Solved)",
          fps: solveOverrides?.fps ?? 30,
          bakeMode: solveOverrides?.bakeMode ?? "dense",
          physics: solveOverrides?.physics,
          blockingPoses: preset.blockingPoses,
        },
        "seeded-blocking"
      );
      this.status.studioSync.status = "seeded";
      this.persistState();
      return result.animation;
    }

    const seed = this.seeds[key as "sword_slash" | "walk_cycle"];
    this.animation = seed;
    this.solvedAnimation = seed;
    this.rawAnimation = null;
    this.activeViewMode = "physics";
    this.activeBakeMode = "dense";
    this.physicsReport = analyzeAnimationPhysics(seed, 30);
    this.physicsParams = {
      ...this.physicsReport.options,
      fps: this.physicsReport.fps,
      bakeMode: "dense",
    };

    this.playback = {
      ...this.playback,
      currentTime: 0,
      playing: true,
      pausedBy: null,
      highlightedTimestamp: null,
    };
    this.status.studioSync = {
      ...this.status.studioSync,
      status: "seeded",
      lastSyncAt: new Date().toISOString(),
      source: seed.source,
    };
    this.persistState();
    this.emitChange("animation_synced");
    return seed;
  }

  setPlayback(patch: {
    playing?: boolean;
    currentTime?: number;
    speed?: number;
    pausedBy?: string | null;
    highlightedTimestamp?: number | null;
    cameraPreset?: CameraAngle;
  }): PlaybackState {
    const nextTime =
      patch.currentTime !== undefined
        ? wrapTimestamp(
            patch.currentTime,
            this.animation.duration,
            this.animation.loop
          )
        : this.playback.currentTime;

    this.playback = {
      playing: patch.playing ?? this.playback.playing,
      currentTime: nextTime,
      speed:
        patch.speed !== undefined
          ? Math.max(0.05, Math.min(4, patch.speed))
          : this.playback.speed,
      pausedBy:
        patch.pausedBy !== undefined ? patch.pausedBy : this.playback.pausedBy,
      highlightedTimestamp:
        patch.highlightedTimestamp !== undefined
          ? patch.highlightedTimestamp
          : this.playback.highlightedTimestamp,
      cameraPreset: patch.cameraPreset ?? this.playback.cameraPreset,
    };

    this.persistState();
    this.emitChange("playback_updated");
    return this.playback;
  }

  pauseAtTimestamp(
    timestamp: number,
    actor = "mcp-agent",
    angle?: CameraAngle
  ): SampledFrameData {
    const wrapped = wrapTimestamp(
      timestamp,
      this.animation.duration,
      this.animation.loop
    );
    this.setPlayback({
      playing: false,
      currentTime: wrapped,
      pausedBy: actor,
      highlightedTimestamp: wrapped,
      ...(angle ? { cameraPreset: angle } : {}),
    });
    return this.sampleAt(wrapped);
  }

  updateStudioConfig(raw: unknown): StudioConfig {
    const parsed = StudioConfigSchema.parse(raw);
    this.studioConfig = parsed;
    writeFileSync(
      this.studioConfigFile,
      JSON.stringify(this.studioConfig, null, 2)
    );
    this.status.studioSync.configSaved = true;
    this.persistState();
    this.emitChange("studio_config_updated");
    return this.studioConfig;
  }

  registerMcpSession(sessionId: string, agentId?: string): void {
    this.mcpSessions.set(sessionId, agentId || "unknown");
    this.refreshMcpStatus();
  }

  unregisterMcpSession(sessionId: string): void {
    if (this.mcpSessions.delete(sessionId)) {
      this.refreshMcpStatus();
    }
  }

  private refreshMcpStatus(): void {
    this.status.mcpServer.activeSessions = this.mcpSessions.size;
    this.status.mcpServer.connectedAgents = Array.from(
      new Set(this.mcpSessions.values())
    );
    this.emitChange("status_updated");
  }

  adjustLiveTabs(delta: number): void {
    this.status.browserRenderer.liveTabs = Math.max(
      0,
      this.status.browserRenderer.liveTabs + delta
    );
    this.emitChange("status_updated");
  }

  setHeadlessState(
    state: PreviewerStatus["browserRenderer"]["headlessState"],
    error: string | null = null
  ): void {
    this.status.browserRenderer.headlessState = state;
    this.status.browserRenderer.headlessError = error;
    this.emitChange("status_updated");
  }

  private emitChange(reason: string): void {
    this.events.emit("change", {
      reason,
      state: this.getFullState(),
    });
  }
}

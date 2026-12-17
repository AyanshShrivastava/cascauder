import test from "node:test";
import assert from "node:assert/strict";
import { mkdtempSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { Client } from "@modelcontextprotocol/sdk/client/index.js";
import { StreamableHTTPClientTransport } from "@modelcontextprotocol/sdk/client/streamableHttp.js";
import {
  evalRobloxEasing,
  normalizeAnimation,
  sampleAnimationAtTime,
} from "../src/shared/easing.js";
import { startPreviewerServer } from "../src/server.js";

function assertPngBase64(b64: string, label: string) {
  const buf = Buffer.from(b64, "base64");
  assert.ok(buf.length > 5000, `${label} PNG buffer must be non-trivial (${buf.length} bytes)`);
  assert.deepEqual(
    [...buf.subarray(0, 8)],
    [0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a],
    `${label} must have valid PNG header`
  );
}

test("Roblox easing curves and per-joint track interpolation match Roblox Studio semantics", () => {
  // Constant holds 0 until alpha === 1
  assert.equal(evalRobloxEasing(0.0, "Constant", "Out"), 0);
  assert.equal(evalRobloxEasing(0.99, "Constant", "Out"), 0);
  assert.equal(evalRobloxEasing(1.0, "Constant", "Out"), 1);

  // CubicV2 In starts slow, Out starts fast
  assert.ok(evalRobloxEasing(0.25, "CubicV2", "In") < 0.05);
  assert.ok(evalRobloxEasing(0.25, "CubicV2", "Out") > 0.5);

  // Legacy Cubic swaps In/Out relative to CubicV2
  assert.equal(
    evalRobloxEasing(0.25, "Cubic", "In"),
    evalRobloxEasing(0.25, "CubicV2", "Out")
  );
  assert.equal(
    evalRobloxEasing(0.25, "Cubic", "Out"),
    evalRobloxEasing(0.25, "CubicV2", "In")
  );

  // Per-joint track sampling across sparse intermediate keyframe
  const anim = normalizeAnimation({
    id: "test-sparse",
    name: "SparseTrackTest",
    duration: 1.0,
    loop: false,
    keyframes: [
      {
        time: 0,
        name: "Start",
        poses: [
          { joint: "RightUpperArm", rotationDeg: [0, 0, 0], easingStyle: "Linear", easingDirection: "Out" },
          { joint: "Head", rotationDeg: [0, 0, 0] },
        ],
      },
      {
        time: 0.5,
        name: "MidHeadOnly",
        poses: [{ joint: "Head", rotationDeg: [0, 45, 0] }],
      },
      {
        time: 1.0,
        name: "End",
        poses: [{ joint: "RightUpperArm", rotationDeg: [90, 0, 0] }],
      },
    ],
  });

  const mid = sampleAnimationAtTime(anim, 0.5);
  assert.ok(Math.abs(mid.joints.RightUpperArm.rotationDeg[0] - 45) < 0.1);
  assert.equal(mid.joints.RightUpperArm.activeSegment?.prevKeyframeTime, 0);
  assert.equal(mid.joints.RightUpperArm.activeSegment?.nextKeyframeTime, 1);
  assert.ok(Math.abs(mid.joints.Head.rotationDeg[1] - 45) < 0.1);
});

test("Full MCP vision rendering, Studio sync, pause-and-inspect, and Studio config persistence", async () => {
  const dataDir = mkdtempSync(join(tmpdir(), "roblox-previewer-test-"));
  let server = await startPreviewerServer({ port: 0, dataDir });

  const clientA = new Client({ name: "antigravity-test", version: "1.0.0" });
  const clientF = new Client({ name: "freebuff-test", version: "1.0.0" });
  const clientC = new Client({ name: "copilot-test", version: "1.0.0" });

  try {
    await Promise.all([
      clientA.connect(new StreamableHTTPClientTransport(new URL(`${server.baseUrl}/mcp/antigravity`))),
      clientF.connect(new StreamableHTTPClientTransport(new URL(`${server.baseUrl}/mcp/freebuff`))),
      clientC.connect(new StreamableHTTPClientTransport(new URL(`${server.baseUrl}/mcp/copilot`))),
    ]);

    // 1. Check seeded animation state from Freebuff
    const stateRes = await clientF.callTool({
      name: "get_animation_state",
      arguments: {},
    });
    const stateJson = JSON.parse((stateRes.content as Array<{ text: string }>)[0].text);
    assert.match(stateJson.animation.name, /Sword Slash/);
    assert.ok(stateJson.status.mcpServer.activeSessions >= 3);

    // 2. Headless contact sheet render on seeded animation (no open browser tab required)
    const sheetRes = await clientA.callTool({
      name: "get_contact_sheet",
      arguments: {
        timestamps: [0.0, 0.28, 0.42, 0.68],
        angles: ["front", "side", "three_quarter"],
      },
    });
    const sheetContent = sheetRes.content as Array<{
      type: string;
      data?: string;
      mimeType?: string;
      text?: string;
    }>;
    const sheetImg = sheetContent.find((c) => c.type === "image");
    assert.ok(sheetImg?.data, "Contact sheet must return PNG image");
    assert.equal(sheetImg.mimeType, "image/png");
    assertPngBase64(sheetImg.data, "ContactSheet");

    // 3. Sync custom animation via Studio HTTP endpoint & verify Copilot sees it immediately
    const studioRes = await fetch(`${server.baseUrl}/api/studio-sync`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        name: "StudioSyncedHighKick",
        duration: 0.8,
        loop: true,
        priority: "Action",
        keyframes: [
          {
            time: 0,
            name: "Chamber",
            poses: [
              { joint: "RightHip", rotationDeg: [35, 0, 0], easingStyle: "CubicV2", easingDirection: "In" },
              { joint: "RightKnee", rotationDeg: [-70, 0, 0], easingStyle: "CubicV2", easingDirection: "In" },
            ],
          },
          {
            time: 0.4,
            name: "KickApex",
            poses: [
              { joint: "RightUpperLeg", rotationDeg: [105, 0, 0], easingStyle: "CubicV2", easingDirection: "Out" },
              { joint: "RightLowerLeg", rotationDeg: [-5, 0, 0], easingStyle: "CubicV2", easingDirection: "Out" },
            ],
          },
          {
            time: 0.8,
            name: "Return",
            poses: [
              { joint: "RightUpperLeg", rotationDeg: [35, 0, 0] },
              { joint: "RightLowerLeg", rotationDeg: [-70, 0, 0] },
            ],
          },
        ],
      }),
    });
    assert.equal(studioRes.status, 200);

    const afterSync = await clientC.callTool({
      name: "get_animation_state",
      arguments: {},
    });
    const afterSyncJson = JSON.parse((afterSync.content as Array<{ text: string }>)[0].text);
    assert.equal(afterSyncJson.animation.name, "StudioSyncedHighKick");
    assert.equal(afterSyncJson.status.studioSync.status, "studio_live");

    // 4. Surgical pause_and_inspect returns 3-frame PNG + active keyframes, easings, and 3D rotations
    const inspectRes = await clientC.callTool({
      name: "pause_and_inspect",
      arguments: {
        timestamp: 0.2,
        frame_delta: 0.04,
        angle: "side",
        secondary_angle: "three_quarter",
      },
    });
    const inspectContent = inspectRes.content as Array<{
      type: string;
      data?: string;
      mimeType?: string;
      text?: string;
    }>;
    const inspectImg = inspectContent.find((c) => c.type === "image");
    const inspectMeta = JSON.parse(inspectContent.find((c) => c.type === "text")!.text!);
    assert.ok(inspectImg?.data, "pause_and_inspect must return PNG image");
    assertPngBase64(inspectImg.data, "PauseInspect");
    assert.equal(inspectMeta.paused, true);
    assert.equal(inspectMeta.timestamp, 0.2);
    assert.equal(inspectMeta.joints.RightUpperLeg.activeSegment.easingStyle, "CubicV2");
    assert.equal(inspectMeta.joints.RightUpperLeg.activeSegment.easingDirection, "In");
    assert.ok(inspectMeta.joints.RightUpperLeg.angularVelocityDegPerSec > 0);

    // 5. Update Roblox Studio JSON config and verify Luau sync script & Connections configs
    const saveCfgRes = await fetch(`${server.baseUrl}/api/studio-config`, {
      method: "PUT",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        projectName: "SwordCombatDemo",
        rigPath: "game.Workspace.CombatRig",
        animationPath: "game.ReplicatedStorage.Animations.HighKick",
        pollIntervalMs: 250,
        autoSync: true,
        includeSecondaryParts: true,
      }),
    });
    assert.equal(saveCfgRes.status, 200);

    const connRes = await fetch(`${server.baseUrl}/api/connections`);
    const connJson = (await connRes.json()) as {
      syncScript: string;
      agentConfigs: {
        clients: {
          antigravity: { withStudio: { mcpServers: Record<string, unknown> } };
          freebuff: { withStudio: { mcpServers: Record<string, unknown> } };
          copilot: { withStudio: { servers: Record<string, unknown> } };
        };
      };
    };
    assert.match(connJson.syncScript, /game\.Workspace\.CombatRig/);
    assert.match(connJson.syncScript, /game\.ReplicatedStorage\.Animations\.HighKick/);
    assert.ok(connJson.agentConfigs.clients.antigravity.withStudio.mcpServers["roblox-anim-previewer"]);
    assert.ok(connJson.agentConfigs.clients.antigravity.withStudio.mcpServers["Roblox_Studio"]);
    assert.ok(connJson.agentConfigs.clients.freebuff.withStudio.mcpServers["roblox-anim-previewer"]);
    assert.ok(connJson.agentConfigs.clients.copilot.withStudio.servers["roblox-anim-previewer"]);

    // 6. Verify web UI assets serve locally with 200 OK
    const htmlRes = await fetch(`${server.baseUrl}/`);
    assert.equal(htmlRes.status, 200);
    const threeRes = await fetch(`${server.baseUrl}/vendor/three/build/three.module.min.js`);
    assert.equal(threeRes.status, 200);
  } finally {
    await Promise.allSettled([clientA.close(), clientF.close(), clientC.close()]);
    await server.close();
  }

  // 7. Persistence check across restart
  server = await startPreviewerServer({ port: 0, dataDir });
  try {
    const res = await fetch(`${server.baseUrl}/api/state`);
    const state = (await res.json()) as {
      animation: { name: string };
      studioConfig: { rigPath: string };
    };
    assert.equal(state.animation.name, "StudioSyncedHighKick");
    assert.equal(state.studioConfig.rigPath, "game.Workspace.CombatRig");
  } finally {
    await server.close();
    rmSync(dataDir, { recursive: true, force: true });
  }
});

test("Cascadeur physics solve, view-mode toggle, Studio exports, MCP tools and overlay contact sheets", async () => {
  const dataDir = mkdtempSync(join(tmpdir(), "roblox-previewer-physics-e2e-"));
  const server = await startPreviewerServer({ port: 0, dataDir });
  const client = new Client({ name: "freebuff-physics-test", version: "1.0.0" });

  try {
    await client.connect(
      new StreamableHTTPClientTransport(new URL(`${server.baseUrl}/mcp/freebuff`))
    );

    // 1. Sparse blocking preset -> physics solved state via HTTP
    const loadRes = await fetch(`${server.baseUrl}/api/sample/blocking_leap_slash`, {
      method: "POST",
    });
    assert.equal(loadRes.status, 200);
    const loadJson = (await loadRes.json()) as {
      ok: boolean;
      rawAnimation: { keyframes: Array<{ poses: Array<{ joint: string }>; contacts?: Record<string, boolean>; time: number }> };
      physicsReport: {
        bakeMode: string;
        frames: Array<{
          time: number;
          comVelocity: number[];
          zmp: number[];
          inSupportPolygon: boolean;
          footSlideStuds: number;
          footPinError: number;
        }>;
        comTrajectory: unknown[];
        footSlideStuds: { maxStuds: number; avgStuds: number };
        momentum: { maxFootSlideStuds: number; avgFootSlideStuds: number; zmpStabilityPct: number };
      };
    };
    assert.equal(loadJson.ok, true);
    assert.ok(loadJson.physicsReport.frames.length > 2);
    assert.equal(loadJson.physicsReport.frames.length, loadJson.physicsReport.comTrajectory.length);
    assert.equal(loadJson.physicsReport.bakeMode, "dense");
    assert.ok(loadJson.physicsReport.footSlideStuds.maxStuds <= 0.3, "leap foot slide must stay small");
    assert.ok(loadJson.physicsReport.footSlideStuds.avgStuds <= 0.2);
    const firstLeapFrame = loadJson.physicsReport.frames[0];
    assert.equal(firstLeapFrame.comVelocity.length, 3);
    assert.equal(firstLeapFrame.zmp.length, 2);
    assert.equal(typeof firstLeapFrame.inSupportPolygon, "boolean");
    assert.equal(firstLeapFrame.footPinError, firstLeapFrame.footSlideStuds);
    assert.equal(loadJson.physicsReport.momentum.maxFootSlideStuds, loadJson.physicsReport.footSlideStuds.maxStuds);
    assert.ok(loadJson.physicsReport.momentum.zmpStabilityPct >= 0);
    // Raw blocking poses preserve contact/airborne metadata for the pose editor
    const rawHasMeta = loadJson.rawAnimation.keyframes.some(
      (kf) => kf.contacts !== undefined || (kf as { airborne?: boolean }).airborne !== undefined
    );
    assert.ok(rawHasMeta, "rawAnimation must preserve blocking contact/airborne pins");

    // 2. GET /api/state includes physics contract fields + blocking presets
    const stateRes = await fetch(`${server.baseUrl}/api/state`);
    const state = (await stateRes.json()) as {
      animation: { name: string; keyframes: unknown[] };
      rawAnimation: { name: string; keyframes: unknown[] } | null;
      physicsReport: {
        solver: string;
        fps: number;
        groundY: number;
        comTrajectory: number[][];
        supportPolygon: number[][];
        frames: Array<{
          time: number;
          com: number[];
          supportPolygon: number[][];
          grounded: boolean;
          contacts: Record<string, boolean>;
        }>;
        momentum: Record<string, number>;
        footSlideStuds: { maxStuds: number; avgStuds: number };
        bakeMode: string;
      } | null;
      activeViewMode: string;
      activeBakeMode: string;
      physicsParams: { fps: number; bakeMode: string; pinFeetHorizontal: boolean; conserveAngularMomentum: boolean };
      blockingPresets: Array<{ id: string; poseCount: number }>;
    };
    assert.equal(state.activeViewMode, "physics");
    assert.equal(state.activeBakeMode, "dense");
    assert.ok(state.physicsParams, "physicsParams must be exposed on /api/state");
    assert.equal(state.physicsParams.bakeMode, "dense");
    assert.equal(state.physicsParams.pinFeetHorizontal, true);
    assert.ok(state.rawAnimation, "rawAnimation must be stored for Raw blocking toggle");
    assert.ok(state.physicsReport, "physicsReport must be populated on /api/state");
    assert.equal(state.physicsReport.groundY, 0);
    assert.ok(state.physicsReport.frames.length > 2);
    assert.ok(state.physicsReport.comTrajectory.length === state.physicsReport.frames.length);
    assert.ok(state.physicsReport.frames[0].com.length === 3);
    for (const k of ["LeftFoot", "RightFoot", "LeftHand", "RightHand"]) {
      assert.equal(typeof state.physicsReport.frames[0].contacts[k], "boolean");
    }
    assert.ok(state.blockingPresets.length >= 3, "3 sparse blocking presets must be advertised");
    assert.ok(
      state.animation.keyframes.length > state.rawAnimation.keyframes.length,
      "solved animation must be baked denser than the raw sparse blocking poses"
    );

    // 3. Raw blocking mode swaps animation to the sparse raw poses and back
    const rawRes = await fetch(`${server.baseUrl}/api/view-mode`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ mode: "raw" }),
    });
    assert.equal(rawRes.status, 200);
    const rawState = (await (await fetch(`${server.baseUrl}/api/state`)).json()) as {
      activeViewMode: string;
      animation: { keyframes: unknown[] };
      rawAnimation: { keyframes: unknown[] };
    };
    assert.equal(rawState.activeViewMode, "raw");
    assert.equal(rawState.animation.keyframes.length, rawState.rawAnimation.keyframes.length);
    const physRes = await fetch(`${server.baseUrl}/api/view-mode`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ mode: "physics" }),
    });
    assert.equal(physRes.status, 200);

    // 4. POST /api/physics/solve re-solves current blocking poses with tuned physics
    const solveRes = await fetch(`${server.baseUrl}/api/physics/solve`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        name: "TunedLeap",
        fps: 24,
        physics: { gravity: 24, secondaryStiffness: 320, secondaryDamping: 28, balanceStrength: 0.8 },
      }),
    });
    assert.equal(solveRes.status, 200);
    const solved = (await solveRes.json()) as {
      ok: boolean;
      animation: { name: string };
      rawAnimation: { name: string };
      physicsReport: { fps: number; momentum: { peakLinearSpeed: number } };
    };
    assert.equal(solved.ok, true);
    assert.equal(solved.physicsReport.fps, 24);
    assert.ok(solved.physicsReport.momentum.peakLinearSpeed > 0);

    // 4b. V2 bakeMode: reduced solve drops keys and emits CubicV2 poses
    const reducedSolveRes = await fetch(`${server.baseUrl}/api/physics/solve`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        name: "ReducedLeap",
        fps: 30,
        bakeMode: "reduced",
        physics: { gravity: 38, pinFeetHorizontal: true, conserveAngularMomentum: true, headStabilization: 0.7 },
      }),
    });
    assert.equal(reducedSolveRes.status, 200);
    const reducedSolved = (await reducedSolveRes.json()) as {
      ok: boolean;
      animation: { keyframes: Array<{ poses: Array<{ easingStyle: string }> }> };
      physicsReport: {
        bakeMode: string;
        fps: number;
        options: { pinFeetHorizontal: boolean; conserveAngularMomentum: boolean; headStabilization: number };
        footSlideStuds: { maxStuds: number; avgStuds: number };
      };
    };
    assert.equal(reducedSolved.ok, true);
    assert.equal(reducedSolved.physicsReport.bakeMode, "reduced");
    assert.equal(reducedSolved.physicsReport.fps, 30);
    assert.equal(reducedSolved.physicsReport.options.pinFeetHorizontal, true);
    assert.equal(reducedSolved.physicsReport.options.conserveAngularMomentum, true);
    assert.equal(reducedSolved.physicsReport.options.headStabilization, 0.7);
    assert.ok(reducedSolved.physicsReport.footSlideStuds.maxStuds <= 0.3);
    const firstReducedPose = reducedSolved.animation.keyframes[0].poses[0];
    assert.equal(firstReducedPose.easingStyle, "CubicV2");
    const reducedState = (await (await fetch(`${server.baseUrl}/api/state`)).json()) as {
      activeBakeMode: string;
      physicsParams: { bakeMode: string };
      animation: { keyframes: unknown[] };
      rawAnimation: { keyframes: unknown[] };
    };
    assert.equal(reducedState.activeBakeMode, "reduced");
    assert.equal(reducedState.physicsParams.bakeMode, "reduced");
    assert.ok(reducedState.animation.keyframes.length >= 5);
    assert.ok(reducedState.animation.keyframes.length < reducedState.rawAnimation.keyframes.length + 30);
    // Restore dense active bake mode via a normal solve
    const denseAgain = await fetch(`${server.baseUrl}/api/physics/solve`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ name: "DenseLeap", fps: 30, bakeMode: "dense" }),
    });
    assert.equal(denseAgain.status, 200);
    const denseAgainJson = (await denseAgain.json()) as {
      animation: { keyframes: unknown[] };
      physicsReport: { bakeMode: string };
    };
    assert.equal(denseAgainJson.physicsReport.bakeMode, "dense");
    assert.ok(
      reducedSolved.animation.keyframes.length < denseAgainJson.animation.keyframes.length,
      "reduced solve must emit fewer keyframes than dense at the same fps"
    );
    const denseLuauRes = await fetch(`${server.baseUrl}/api/export/luau?mode=physics&bakeMode=dense`);
    assert.equal(denseLuauRes.status, 200);
    const denseLuau = (await denseLuauRes.json()) as { keyframeCount: number; luauScript: string };
    const reducedLuauRes = await fetch(`${server.baseUrl}/api/export/luau?mode=physics&bakeMode=reduced`);
    assert.equal(reducedLuauRes.status, 200);
    const reducedLuau = (await reducedLuauRes.json()) as { keyframeCount: number; batchMode?: string; bakeMode?: string; luauScript: string };
    assert.ok(reducedLuau.keyframeCount < denseLuau.keyframeCount, "?bakeMode=reduced export must reduce keyframes");
    assert.match(reducedLuau.luauScript, /CubicV2/);
    const reducedRbxRes = await fetch(`${server.baseUrl}/api/export/rbxmx?mode=physics&bakeMode=reduced`);
    assert.equal(reducedRbxRes.status, 200);
    const reducedRbxText = await reducedRbxRes.text();
    const reducedRbxKfs = (reducedRbxText.match(/<Item class="Keyframe"/g) ?? []).length;
    assert.equal(reducedRbxKfs, reducedLuau.keyframeCount);
    assert.ok(reducedRbxText.includes('<Item class="KeyframeSequence"'));

    // 5. Export REST endpoints: Luau script + .rbxmx XML download
    const luauRes = await fetch(`${server.baseUrl}/api/export/luau?mode=physics&bakeMode=dense`);
    assert.equal(luauRes.status, 200);
    const luauJson = (await luauRes.json()) as {
      ok: boolean;
      luauScript: string;
      keyframeCount: number;
      animationName: string;
    };
    assert.equal(luauJson.ok, true);
    assert.ok(luauJson.keyframeCount > 3);
    assert.match(luauJson.luauScript, /Instance\.new\("KeyframeSequence"\)/);
    assert.match(luauJson.luauScript, /Instance\.new\("Pose"\)/);

    const rbxmxRes = await fetch(`${server.baseUrl}/api/export/rbxmx`);
    assert.equal(rbxmxRes.status, 200);
    assert.match(rbxmxRes.headers.get("content-type") ?? "", /xml/);
    assert.match(rbxmxRes.headers.get("content-disposition") ?? "", /\.rbxmx/);
    const rbxmxText = await rbxmxRes.text();
    assert.ok(rbxmxText.trimStart().startsWith("<roblox"));
    assert.ok(rbxmxText.includes('<Item class="KeyframeSequence"'));

    // 6. MCP solve_physics_animation + analyze_animation_physics + export_to_roblox_studio
    const mcpSolve = await client.callTool({
      name: "solve_physics_animation",
      arguments: {
        blocking_preset: "blocking_vault_jump",
        bake_mode: "reduced",
        pin_feet_horizontal: true,
        conserve_angular_momentum: true,
        head_stabilization: 0.8,
      },
    });
    const mcpSolveJson = JSON.parse((mcpSolve.content as Array<{ text: string }>)[0].text);
    assert.equal(mcpSolveJson.ok, true);
    assert.ok(mcpSolveJson.physicsReport.frames.length > 2);
    assert.ok(mcpSolveJson.physicsReport.comTrajectory.length === mcpSolveJson.physicsReport.frames.length);
    assert.equal(mcpSolveJson.physicsReport.bakeMode, "reduced");
    assert.equal(mcpSolveJson.physicsReport.options.conserveAngularMomentum, true);
    assert.equal(mcpSolveJson.physicsReport.options.headStabilization, 0.8);
    assert.equal(mcpSolveJson.activeBakeMode, "reduced");
    assert.ok(mcpSolveJson.animation.keyframeCount >= 5);
    // MCP V1-style call without bake_mode still defaults to dense
    const mcpDense = await client.callTool({
      name: "solve_physics_animation",
      arguments: { blocking_preset: "blocking_vault_jump" },
    });
    const mcpDenseJson = JSON.parse((mcpDense.content as Array<{ text: string }>)[0].text);
    assert.equal(mcpDenseJson.physicsReport.bakeMode, "dense");
    assert.ok(
      mcpDenseJson.animation.keyframeCount > mcpSolveJson.animation.keyframeCount,
      "MCP dense solve must bake more keyframes than reduced"
    );

    const mcpAnalyze = await client.callTool({
      name: "analyze_animation_physics",
      arguments: { fps: 30 },
    });
    const mcpAnalyzeJson = JSON.parse((mcpAnalyze.content as Array<{ text: string }>)[0].text);
    assert.ok(mcpAnalyzeJson.physicsReport.frames.length > 2);
    assert.ok(mcpAnalyzeJson.physicsReport.momentum.peakLinearSpeed >= 0);

    const mcpExport = await client.callTool({
      name: "export_to_roblox_studio",
      arguments: { format: "both", bake_mode: "reduced" },
    });
    const mcpExportJson = JSON.parse((mcpExport.content as Array<{ text: string }>)[0].text);
    assert.equal(mcpExportJson.ok, true);
    assert.match(mcpExportJson.luauScript, /KeyframeSequence/);
    assert.match(mcpExportJson.luauScript, /CubicV2/);
    assert.ok(mcpExportJson.rbxmxXml.includes('<Item class="KeyframeSequence"'));

    // 7. Headless contact sheet still renders PNG with physics overlays active
    const sheetRes = await client.callTool({
      name: "get_contact_sheet",
      arguments: {
        timestamps: [0.0, 0.3, 0.6, 0.9],
        angles: ["front", "side", "three_quarter"],
      },
    });
    const sheetContent = sheetRes.content as Array<{
      type: string;
      data?: string;
      mimeType?: string;
      text?: string;
    }>;
    const sheetImg = sheetContent.find((c) => c.type === "image");
    assert.ok(sheetImg?.data, "Contact sheet must return PNG image after physics solve");
    assert.equal(sheetImg.mimeType, "image/png");
    assertPngBase64(sheetImg.data, "PhysicsContactSheet");

    // 8. Frontend serves V2 Cascadeur Studio UI + ZMP/velocity overlays assets
    const html = await (await fetch(`${server.baseUrl}/`)).text();
    assert.match(html, /studio-shell/);
    assert.match(html, /data-tab="physics"/);
    assert.match(html, /data-tab="pose"/);
    assert.match(html, /blocking-pose-list/);
    assert.match(html, /telemetry-canvas/);
    assert.match(html, /physics-hud/);
    assert.match(html, /ts-zmp/);
    assert.match(html, /bake-mode-toggle/);
    assert.match(html, /btn-apply-blocking/);
    assert.match(html, /btn-add-pose/);
    assert.match(html, /btn-bp-json-mode/);
    assert.match(html, /Physics-Solved/);
    assert.match(html, /Raw Blocking Poses/);
    assert.match(html, /btn-solve-physics/);
    assert.match(html, /btn-export-studio/);
    assert.match(html, /export-modal/);
    assert.match(html, /export-bake-toggle/);
    assert.match(html, /connections-modal/);
    const rigJs = await (await fetch(`${server.baseUrl}/r15-rig.js`)).text();
    assert.match(rigJs, /createPhysicsOverlay/);
    assert.match(rigJs, /pointInPolygon/);
    assert.match(rigJs, /comVelocity/);
    assert.match(rigJs, /inSupportPolygon/);
    const appJs = await (await fetch(`${server.baseUrl}/app.js`)).text();
    assert.match(appJs, /telemetry-canvas/);
    assert.match(appJs, /bakeMode/);
    assert.match(appJs, /blocking-pose-list/);
    const stylesCss = await (await fetch(`${server.baseUrl}/styles.css`)).text();
    assert.match(stylesCss, /100vh/);
    const renderJs = await (await fetch(`${server.baseUrl}/render-app.js`)).text();
    assert.match(renderJs, /physicsOverlay/);
    assert.match(renderJs, /inSupportPolygon/);
  } finally {
    await client.close();
    await server.close();
    rmSync(dataDir, { recursive: true, force: true });
  }
});

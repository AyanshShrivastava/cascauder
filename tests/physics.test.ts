import test from "node:test";
import assert from "node:assert/strict";
import {
  DEFAULT_PHYSICS_OPTIONS,
  R15_HIERARCHY,
  analyzeAnimationPhysics,
  computeR15Kinematics,
  solvePhysicsAnimation,
} from "../src/shared/physics-solver.js";
import { R15_PART_NAMES, sampleAnimationAtTime } from "../src/shared/easing.js";
import { buildBlockingPresets } from "../src/seed-animations.js";
import {
  generateLuauKeyframeSequenceScript,
  generateRbxmxXml,
} from "../src/studio-export.js";
import type { PhysicsReport, SyncedAnimation } from "../src/types.js";

function assertReportContract(report: PhysicsReport, duration: number, fps: number) {
  assert.equal(typeof report.solver, "string");
  assert.ok(report.solver.length > 0, "solver name must be non-empty");
  assert.equal(report.fps, fps);
  assert.equal(report.groundY, 0, "ground plane must be y = 0");
  assert.ok(Array.isArray(report.comTrajectory), "comTrajectory must be an array");
  assert.ok(Array.isArray(report.supportPolygon), "supportPolygon must be an array");
  assert.ok(Array.isArray(report.frames) && report.frames.length >= 2);

  const expectedFrames = Math.max(2, Math.round(duration * fps) + 1);
  assert.equal(report.frames.length, expectedFrames, "frame count must match baked FPS");
  assert.equal(report.comTrajectory.length, report.frames.length);

  let prevTime = -Infinity;
  for (const [i, frame] of report.frames.entries()) {
    assert.ok(Number.isFinite(frame.time), `frame ${i} time must be finite`);
    assert.ok(frame.time >= prevTime - 1e-6, "frame times must be monotonic");
    prevTime = frame.time;
    assert.equal(frame.com.length, 3);
    for (const v of frame.com) assert.ok(Number.isFinite(v), "CoM values must be finite");
    assert.equal(typeof frame.grounded, "boolean");
    assert.ok(Array.isArray(frame.supportPolygon));
    for (const [x, z] of frame.supportPolygon) {
      assert.ok(Number.isFinite(x) && Number.isFinite(z));
    }
    for (const key of ["LeftFoot", "RightFoot", "LeftHand", "RightHand"] as const) {
      assert.equal(typeof frame.contacts[key], "boolean", `contacts.${key} must be boolean`);
    }
    // V2 telemetry contract
    assert.equal(frame.comVelocity.length, 3, "comVelocity must be [vx,vy,vz]");
    assert.ok(frame.comVelocity.every((v) => Number.isFinite(v)), "comVelocity values must be finite");
    assert.equal(frame.zmp.length, 2, "zmp must be [x,z]");
    assert.ok(frame.zmp.every((v) => Number.isFinite(v)), "zmp values must be finite");
    assert.equal(typeof frame.inSupportPolygon, "boolean", "inSupportPolygon must be boolean");
    assert.ok(Number.isFinite(frame.footSlideStuds) && frame.footSlideStuds >= 0, "footSlideStuds must be non-negative");
    assert.equal(frame.footPinError, frame.footSlideStuds, "footPinError must alias footSlideStuds");
    if (!frame.grounded) {
      assert.equal(frame.inSupportPolygon, false, "airborne frames cannot be inside the support polygon");
    }
    const trajPoint = report.comTrajectory[i];
    assert.equal(trajPoint.length, 3);
    assert.ok(trajPoint.every((v) => Number.isFinite(v)));
  }
  assert.ok(report.bakeMode === "dense" || report.bakeMode === "reduced", "bakeMode must be dense or reduced");
  assert.ok(Number.isFinite(report.footSlideStuds.maxStuds) && report.footSlideStuds.maxStuds >= 0);
  assert.ok(Number.isFinite(report.footSlideStuds.avgStuds) && report.footSlideStuds.avgStuds >= 0);
  assert.ok(
    report.footSlideStuds.maxStuds + 1e-6 >= report.footSlideStuds.avgStuds,
    "foot slide max must be >= avg"
  );
  assert.ok(
    Math.abs(report.frames[report.frames.length - 1].time - duration) < 1e-3,
    "last frame time must equal animation duration"
  );

  const m = report.momentum;
  for (const key of [
    "peakLinearSpeed",
    "peakAngularSpeed",
    "airborneFrames",
    "floorPenetrationsPrevented",
    "comBalanceCorrectionAvgDeg",
    "maxFootSlideStuds",
    "avgFootSlideStuds",
    "zmpStabilityPct",
  ] as const) {
    assert.ok(Number.isFinite(m[key]), `momentum.${key} must be finite`);
    assert.ok(m[key] >= 0, `momentum.${key} must be non-negative`);
  }
  assert.ok(m.zmpStabilityPct <= 100, "zmpStabilityPct must be a percentage");
  assert.equal(m.maxFootSlideStuds, report.footSlideStuds.maxStuds);
  assert.equal(m.avgFootSlideStuds, report.footSlideStuds.avgStuds);
  assert.equal(DEFAULT_PHYSICS_OPTIONS.autoBalanceCoM, true);
  assert.equal(DEFAULT_PHYSICS_OPTIONS.pinFeetHorizontal, true);
  assert.equal(DEFAULT_PHYSICS_OPTIONS.conserveAngularMomentum, true);
  assert.equal(DEFAULT_PHYSICS_OPTIONS.headStabilization, 0.6);
}

function pointInPolygon(pt: [number, number], poly: [number, number][]) {
  if (poly.length < 3) return false;
  const [x, z] = pt;
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const [xi, zi] = poly[i];
    const [xj, zj] = poly[j];
    const intersect = zi > z !== zj > z && x < ((xj - xi) * (z - zi)) / (zj - zi + 1e-12) + xi;
    if (intersect) inside = !inside;
  }
  return inside;
}

function kinematicsAt(animation: SyncedAnimation, time: number) {
  const sampled = sampleAnimationAtTime(animation, time);
  const map: Record<string, { position: [number, number, number]; quaternion: [number, number, number, number] }> = {};
  for (const name of R15_PART_NAMES) {
    const joint = sampled.joints[name];
    if (joint) {
      map[name] = {
        position: [...joint.position] as [number, number, number],
        quaternion: [...joint.quaternion] as [number, number, number, number],
      };
    }
  }
  return computeR15Kinematics(map);
}

test("R15 rig hierarchy, mass distribution and rest-pose ground contact are exact", () => {
  assert.equal(R15_PART_NAMES.length, 16);
  for (const name of R15_PART_NAMES) {
    assert.ok(R15_HIERARCHY[name], `R15_HIERARCHY must define ${name}`);
    assert.ok(R15_HIERARCHY[name].mass > 0, `${name} must have positive mass`);
  }
  const totalMass = Object.values(R15_HIERARCHY).reduce((s, h) => s + h.mass, 0);
  assert.ok(totalMass > 30 && totalMass < 100, `R15 total mass should be human-scale, got ${totalMass}`);
  const restKin = computeR15Kinematics({});
  assert.ok(Math.abs(restKin.leftFootMinY) <= 0.02, `rest LeftFoot must sit on y=0 (got ${restKin.leftFootMinY})`);
  assert.ok(Math.abs(restKin.rightFootMinY) <= 0.02, `rest RightFoot must sit on y=0 (got ${restKin.rightFootMinY})`);
  // CoM must sit in the lower torso band of a standing R15 character (~2-4 studs high)
  assert.ok(restKin.com[1] > 2.0 && restKin.com[1] < 4.2, `rest CoM height looks wrong: ${restKin.com[1]}`);
  assert.ok(Math.abs(restKin.com[0]) < 0.25, "rest CoM X must be centered");
  // Support polygon at rest must be a valid grounded hull around the feet
  const report = analyzeAnimationPhysics(
    {
      id: "rest",
      name: "RestPose",
      duration: 0.4,
      loop: false,
      priority: "Action",
      source: "test",
      updatedAt: new Date().toISOString(),
      keyframes: [
        { time: 0, name: "Rest", poses: [] },
        { time: 0.4, name: "RestEnd", poses: [] },
      ],
    },
    30
  );
  assertReportContract(report, 0.4, 30);
  assert.ok(report.frames[0].grounded, "rest pose must be grounded");
  assert.ok(report.frames[0].contacts.LeftFoot && report.frames[0].contacts.RightFoot);
  assert.ok(report.frames[0].supportPolygon.length >= 3, "grounded support polygon must be a hull");
  assert.ok(report.supportPolygon.length >= 3);
});

test("Sparse blocking presets solve into baked R15 animation with full physics report", () => {
  const presets = buildBlockingPresets();
  for (const preset of Object.values(presets)) {
    const solved = solvePhysicsAnimation({
      name: preset.name,
      blockingPoses: preset.blockingPoses,
      duration: preset.duration,
      loop: preset.loop,
      priority: preset.priority,
      fps: 30,
    });
    assertReportContract(solved.physicsReport, preset.duration, 30);

    assert.equal(solved.rawAnimation.keyframes.length, preset.blockingPoses.length);
    assert.ok(
      solved.solvedAnimation.keyframes.length > solved.rawAnimation.keyframes.length,
      "solved animation must be densely baked from sparse blocking poses"
    );
    const rawJoints = new Set(
      solved.rawAnimation.keyframes.flatMap((kf) => kf.poses.map((p) => p.joint))
    );
    const solvedJoints = new Set(
      solved.solvedAnimation.keyframes.flatMap((kf) => kf.poses.map((p) => p.joint))
    );
    for (const part of rawJoints) {
      assert.ok(solvedJoints.has(part), `solved ${preset.id} must contain pose track for ${part}`);
    }
    assert.ok(solvedJoints.has("LowerTorso"), "solved animation must drive LowerTorso root");
    assert.ok(solvedJoints.size >= 10, "solved animation must drive the full body chain");
    for (const kf of solved.solvedAnimation.keyframes) {
      for (const pose of kf.poses) {
        assert.ok(pose.quaternion.every((v) => Number.isFinite(v)));
        assert.ok(pose.rotationDeg.every((v) => Number.isFinite(v)));
        assert.ok(Math.abs(Math.hypot(...pose.quaternion) - 1) < 1e-3, "quaternion must stay unit length");
      }
    }
  }
});

test("Ground contact clamping prevents floor penetration across all solved frames", () => {
  const presets = buildBlockingPresets();
  for (const preset of Object.values(presets)) {
    const solved = solvePhysicsAnimation({
      name: preset.name,
      blockingPoses: preset.blockingPoses,
      duration: preset.duration,
      loop: preset.loop,
      fps: 30,
      physics: { groundSnap: true, footIK: true },
    });
    let minFootY = Infinity;
    for (const frame of solved.physicsReport.frames) {
      const kin = kinematicsAt(solved.solvedAnimation, frame.time);
      minFootY = Math.min(minFootY, kin.leftFootMinY, kin.rightFootMinY);
      const clipTol = -0.07;
      assert.ok(
        kin.leftFootMinY >= clipTol && kin.rightFootMinY >= clipTol,
        `${preset.id} @ t=${frame.time}: foot clipped below ground (L=${kin.leftFootMinY}, R=${kin.rightFootMinY})`
      );
    }
    assert.ok(minFootY > -0.07, `${preset.id} minimum foot height = ${minFootY}`);
  }
});

test("Ballistic gravity integration produces parabolic airborne CoM arcs scaled by gravity", () => {
  const airPoses = [
    {
      time: 0,
      name: "Takeoff",
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [
        { joint: "LowerTorso", position: [0, -0.35, 0] as [number, number, number], rotationDeg: [18, 0, 0] as [number, number, number] },
        { joint: "LeftUpperLeg", rotationDeg: [-22, 0, 0] as [number, number, number] },
        { joint: "RightUpperLeg", rotationDeg: [-22, 0, 0] as [number, number, number] },
      ],
    },
    {
      time: 0.5,
      name: "Airborne",
      airborne: true,
      poses: [
        { joint: "LowerTorso", position: [0, 0.6, 0] as [number, number, number], rotationDeg: [10, 0, 0] as [number, number, number] },
        { joint: "LeftUpperLeg", rotationDeg: [-35, 0, 0] as [number, number, number] },
        { joint: "RightUpperLeg", rotationDeg: [-35, 0, 0] as [number, number, number] },
      ],
    },
    {
      time: 1.0,
      name: "Landing",
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [
        { joint: "LowerTorso", position: [0, -0.45, 0] as [number, number, number], rotationDeg: [22, 0, 0] as [number, number, number] },
        { joint: "LeftUpperLeg", rotationDeg: [-25, 0, 0] as [number, number, number] },
        { joint: "RightUpperLeg", rotationDeg: [-25, 0, 0] as [number, number, number] },
      ],
    },
  ];

  const lowG = solvePhysicsAnimation({
    name: "LowGravityLeap",
    blockingPoses: airPoses,
    duration: 1.0,
    loop: false,
    fps: 30,
    physics: { gravity: 15, ballisticArcs: true },
  });
  const highG = solvePhysicsAnimation({
    name: "HighGravityLeap",
    blockingPoses: airPoses,
    duration: 1.0,
    loop: false,
    fps: 30,
    physics: { gravity: 45, ballisticArcs: true },
  });

  assertReportContract(lowG.physicsReport, 1.0, 30);
  assertReportContract(highG.physicsReport, 1.0, 30);

  const peakComY = (report: PhysicsReport) => Math.max(...report.frames.map((f) => f.com[1]));
  const lowPeak = peakComY(lowG.physicsReport);
  const highPeak = peakComY(highG.physicsReport);
  assert.ok(highPeak > lowPeak + 0.5, `higher gravity must lift the parabolic arc more (${highPeak} vs ${lowPeak})`);

  // Airborne frames must exist and be marked as ungrounded mid-flight
  assert.ok(highG.physicsReport.momentum.airborneFrames > 0, "leap must contain airborne frames");
  const mid = highG.physicsReport.frames[Math.floor(highG.physicsReport.frames.length / 2)];
  assert.equal(mid.grounded, false, "mid-leap frame must be airborne");

  // The solved CoM arc must bow above the straight chord between takeoff and landing CoM Y
  const first = highG.physicsReport.frames[0].com[1];
  const last = highG.physicsReport.frames[highG.physicsReport.frames.length - 1].com[1];
  const chordMid = (first + last) / 2;
  assert.ok(highPeak > chordMid + 0.25, `CoM arc must be parabolic above chord (${highPeak} vs ${chordMid})`);
});

test("Torque spring-damper secondary dynamics add weighted overlap and react to tuning", () => {
  const preset = buildBlockingPresets().blocking_leap_slash;
  const stiff = solvePhysicsAnimation({
    name: "Stiff",
    blockingPoses: preset.blockingPoses,
    duration: preset.duration,
    loop: false,
    fps: 30,
    physics: { secondaryStiffness: 600, secondaryDamping: 60 },
  });
  const soft = solvePhysicsAnimation({
    name: "Soft",
    blockingPoses: preset.blockingPoses,
    duration: preset.duration,
    loop: false,
    fps: 30,
    physics: { secondaryStiffness: 30, secondaryDamping: 4 },
  });

  const probeT = preset.duration * 0.35;
  const rawSample = sampleAnimationAtTime(stiff.rawAnimation, probeT);
  const stiffSample = sampleAnimationAtTime(stiff.solvedAnimation, probeT);
  const softSample = sampleAnimationAtTime(soft.solvedAnimation, probeT);

  const degDiff = (a: [number, number, number], b: [number, number, number]) =>
    Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

  const sharedJoints = Object.keys(stiffSample.joints).filter(
    (j) => rawSample.joints[j] && softSample.joints[j] && j !== "LowerTorso"
  );
  let maxRawVsStiff = 0;
  let maxStiffVsSoft = 0;
  for (const joint of sharedJoints) {
    const r = rawSample.joints[joint].rotationDeg;
    const s = stiffSample.joints[joint].rotationDeg;
    const f = softSample.joints[joint].rotationDeg;
    maxRawVsStiff = Math.max(maxRawVsStiff, degDiff(r, s));
    maxStiffVsSoft = Math.max(maxStiffVsSoft, degDiff(s, f));
  }
  assert.ok(maxRawVsStiff > 0.5, `secondary dynamics must alter motion vs raw tween (max Δ=${maxRawVsStiff}°)`);
  assert.ok(maxStiffVsSoft > 0.2, `secondary stiffness/damping must change the solved motion (max Δ=${maxStiffVsSoft}°)`);
  assert.ok(stiff.physicsReport.momentum.peakAngularSpeed > 5, "momentum must capture angular speed");
  assert.ok(stiff.physicsReport.momentum.peakLinearSpeed > 0.2, "momentum must capture linear CoM speed");
});

test("Roblox Studio Luau generator and .rbxmx exports are valid KeyframeSequences", () => {
  const preset = buildBlockingPresets().blocking_vault_jump;
  const solved = solvePhysicsAnimation({
    name: "Vault Jump Export Test",
    blockingPoses: preset.blockingPoses,
    duration: preset.duration,
    loop: false,
    priority: "Action",
    fps: 24,
  });
  const anim = solved.solvedAnimation;

  const luau = generateLuauKeyframeSequenceScript(anim, {
    projectName: "TestProject",
    placeId: "local",
    rigPath: "game.Workspace.R15",
    animationPath: "game.ReplicatedStorage.AnimSaves.VaultJump",
    pollIntervalMs: 350,
    autoSync: true,
    includeSecondaryParts: true,
  });
  assert.match(luau, /Instance\.new\("KeyframeSequence"\)/);
  assert.match(luau, /Instance\.new\("Pose"\)/);
  assert.match(luau, /Enum\.AnimationPriority\.Action/);
  assert.match(luau, /Vault_Jump_Export_Test|Vault Jump Export Test/);
  assert.ok(luau.includes("LowerTorso"), "export must contain R15 LowerTorso pose");
  assert.ok(luau.includes("HumanoidRootPart"), "export must contain R15 HumanoidRootPart pose");
  const uniqueJoints = new Set(
    anim.keyframes.flatMap((kf) => kf.poses.map((p) => p.joint))
  );
  assert.ok(uniqueJoints.size >= 10, "exported animation must cover the body chain");
  assert.ok(
    (luau.match(/makePose\(/g) ?? []).length >= anim.keyframes.length * uniqueJoints.size,
    "Luau export must emit a Pose for every animated R15 part in every keyframe"
  );
  // Balanced block structure: every function/if/for/do gets an end
  const opens = (luau.match(/\b(function|if|for|while)\b/g) ?? []).length;
  const ends = (luau.match(/\bend\b/g) ?? []).length;
  assert.ok(ends >= opens, `Luau script looks unbalanced (opens=${opens}, ends=${ends})`);

  const rbxmx = generateRbxmxXml(anim);
  assert.ok(rbxmx.trimStart().startsWith("<roblox"), ".rbxmx must start with <roblox>");
  assert.ok(rbxmx.includes('<Item class="KeyframeSequence"'), ".rbxmx must contain a KeyframeSequence item");
  assert.ok(rbxmx.includes('<Item class="Pose"'), ".rbxmx must contain nested R15 Pose items");
  assert.ok(rbxmx.includes("LowerTorso"));
  assert.ok(rbxmx.includes("</roblox>"), ".rbxmx must close the roblox root tag");
  // Every keyframe in the animation must appear as a Keyframe item
  const kfItems = (rbxmx.match(/<Item class="Keyframe"/g) ?? []).length;
  assert.equal(kfItems, anim.keyframes.length, "rbxmx must contain one Keyframe per baked keyframe");
});

test("V2 foot-pinning, ZMP stability, CoM velocity and contact consistency hold across presets", () => {
  const presets = buildBlockingPresets();
  for (const preset of Object.values(presets)) {
    const solved = solvePhysicsAnimation({
      name: preset.name,
      blockingPoses: preset.blockingPoses,
      duration: preset.duration,
      loop: preset.loop,
      priority: preset.priority,
      fps: 30,
      physics: { pinFeetHorizontal: true, footIK: true, groundSnap: true },
    });
    const report = solved.physicsReport;
    assert.equal(report.bakeMode, "dense");
    assert.equal(report.options.pinFeetHorizontal, true);
    assert.ok(
      report.footSlideStuds.maxStuds <= 0.3,
      `${preset.id} max foot slide ${report.footSlideStuds.maxStuds} studs is too high`
    );
    assert.ok(
      report.footSlideStuds.avgStuds <= 0.2,
      `${preset.id} avg foot slide ${report.footSlideStuds.avgStuds} studs is too high`
    );

    // ZMP inside support polygon consistency + CoM velocity finite-difference consistency
    let checkedHullFrames = 0;
    let groundedFrames = 0;
    for (const [i, frame] of report.frames.entries()) {
      if (frame.grounded) {
        groundedFrames++;
        const expected = pointInPolygon(frame.zmp, frame.supportPolygon);
        if (frame.supportPolygon.length >= 3) {
          checkedHullFrames++;
          assert.equal(
            frame.inSupportPolygon,
            expected,
            `${preset.id} frame ${i}: inSupportPolygon must match ZMP point-in-polygon`
          );
        }
      }
      const prev = report.frames[Math.max(0, i - 1)];
      const next = report.frames[Math.min(report.frames.length - 1, i + 1)];
      const dt = Math.max(1e-3, next.time - prev.time);
      const numericV = [
        (next.com[0] - prev.com[0]) / dt,
        (next.com[1] - prev.com[1]) / dt,
        (next.com[2] - prev.com[2]) / dt,
      ];
      const velErr = Math.hypot(
        numericV[0] - frame.comVelocity[0],
        numericV[1] - frame.comVelocity[1],
        numericV[2] - frame.comVelocity[2]
      );
      assert.ok(
        velErr < 1.0,
        `${preset.id} frame ${i}: comVelocity disagrees with numeric derivative (err=${velErr.toFixed(3)})`
      );
    }
    assert.ok(checkedHullFrames > 0, `${preset.id} must have grounded frames with a support hull`);
    assert.ok(report.momentum.zmpStabilityPct >= 0 && report.momentum.zmpStabilityPct <= 100);
    if (report.momentum.zmpStabilityPct > 0) {
      assert.ok(report.momentum.zmpStabilityPct <= (groundedFrames / report.frames.length) * 100 + 1e-6);
    }
  }

  // Horizontal foot pinning must strictly reduce sliding on the leap landing
  const leap = presets.blocking_leap_slash;
  const pinned = solvePhysicsAnimation({
    name: leap.name,
    blockingPoses: leap.blockingPoses,
    duration: leap.duration,
    loop: leap.loop,
    priority: leap.priority,
    fps: 30,
    physics: { pinFeetHorizontal: true, footIK: true, groundSnap: true },
  });
  const unpinned = solvePhysicsAnimation({
    name: leap.name,
    blockingPoses: leap.blockingPoses,
    duration: leap.duration,
    loop: leap.loop,
    priority: leap.priority,
    fps: 30,
    physics: { pinFeetHorizontal: false, footIK: true, groundSnap: true },
  });
  assert.ok(
    pinned.physicsReport.footSlideStuds.maxStuds < unpinned.physicsReport.footSlideStuds.maxStuds,
    `pinFeetHorizontal must reduce max foot slide (${pinned.physicsReport.footSlideStuds.maxStuds} vs ${unpinned.physicsReport.footSlideStuds.maxStuds})`
  );
  assert.ok(
    pinned.physicsReport.footSlideStuds.avgStuds < unpinned.physicsReport.footSlideStuds.avgStuds,
    "pinFeetHorizontal must reduce average foot slide"
  );
  assert.ok(
    pinned.physicsReport.footSlideStuds.avgStuds <= 0.05,
    `leap average foot slide should be near zero, got ${pinned.physicsReport.footSlideStuds.avgStuds}`
  );
});

test("V2 L=Iw airborne conservation and vestibular head stabilization respond to options", () => {
  const preset = buildBlockingPresets().blocking_leap_slash;
  const base = {
    name: preset.name,
    blockingPoses: preset.blockingPoses,
    duration: preset.duration,
    loop: false,
    fps: 30,
  };
  const conserved = solvePhysicsAnimation({ ...base, physics: { conserveAngularMomentum: true } });
  const notConserved = solvePhysicsAnimation({ ...base, physics: { conserveAngularMomentum: false } });
  assert.equal(conserved.physicsReport.options.conserveAngularMomentum, true);
  assert.equal(notConserved.physicsReport.options.conserveAngularMomentum, false);

  const stableHead = solvePhysicsAnimation({ ...base, physics: { headStabilization: 0 } });
  const fullHead = solvePhysicsAnimation({ ...base, physics: { headStabilization: 1 } });
  assert.equal(stableHead.physicsReport.options.headStabilization, 0);
  assert.equal(fullHead.physicsReport.options.headStabilization, 1);

  let maxConserveDiff = 0;
  let maxHeadDiff = 0;
  for (let t = 0; t <= preset.duration + 1e-6; t += 0.033) {
    const a = sampleAnimationAtTime(conserved.solvedAnimation, t);
    const b = sampleAnimationAtTime(notConserved.solvedAnimation, t);
    for (const joint of Object.keys(a.joints)) {
      if (!b.joints[joint]) continue;
      const ra = a.joints[joint].rotationDeg;
      const rb = b.joints[joint].rotationDeg;
      maxConserveDiff = Math.max(
        maxConserveDiff,
        Math.hypot(ra[0] - rb[0], ra[1] - rb[1], ra[2] - rb[2])
      );
    }
    const ha = sampleAnimationAtTime(stableHead.solvedAnimation, t).joints.Head;
    const hb = sampleAnimationAtTime(fullHead.solvedAnimation, t).joints.Head;
    if (ha && hb) {
      const ra = ha.rotationDeg;
      const rb = hb.rotationDeg;
      maxHeadDiff = Math.max(
        maxHeadDiff,
        Math.hypot(ra[0] - rb[0], ra[1] - rb[1], ra[2] - rb[2])
      );
    }
  }
  assert.ok(maxConserveDiff > 0.2, `conserveAngularMomentum must alter airborne limbs (Δ=${maxConserveDiff.toFixed(3)}°)`);
  assert.ok(maxHeadDiff > 2, `headStabilization must alter the Head track (Δ=${maxHeadDiff.toFixed(3)}°)`);
});

test("V2 reduced bakeMode emits smart CubicV2 keyframes that preserve motion accuracy", () => {
  const preset = buildBlockingPresets().blocking_leap_slash;
  const base = {
    name: "ReducedLeap",
    blockingPoses: preset.blockingPoses,
    duration: preset.duration,
    loop: false,
    fps: 30,
  };
  const dense = solvePhysicsAnimation({ ...base, bakeMode: "dense" });
  const reduced = solvePhysicsAnimation({ ...base, bakeMode: "reduced" });
  assert.equal(dense.physicsReport.bakeMode, "dense");
  assert.equal(reduced.physicsReport.bakeMode, "reduced");

  const denseKfs = dense.solvedAnimation.keyframes;
  const reducedKfs = reduced.solvedAnimation.keyframes;
  assert.ok(reducedKfs.length < denseKfs.length, "reduced bake must drop redundant baked frames");
  assert.ok(reducedKfs.length >= 5, "reduced bake must keep enough keys to preserve physics");
  // First and last keys are preserved
  assert.ok(Math.abs(reducedKfs[0].time - denseKfs[0].time) < 1e-6);
  assert.ok(
    Math.abs(reducedKfs[reducedKfs.length - 1].time - denseKfs[denseKfs.length - 1].time) < 1e-6
  );
  // Every retained keyframe keeps all 16 R15 tracks and uses CubicV2 easing
  for (const [idx, kf] of reducedKfs.entries()) {
    assert.equal(kf.poses.length, 16, "reduced keyframes must keep all 16 R15 tracks");
    for (const pose of kf.poses) {
      assert.equal(pose.easingStyle, "CubicV2", `key ${idx} ${pose.joint} must use CubicV2 easing`);
      assert.ok(pose.quaternion.every((v) => Number.isFinite(v)));
      assert.ok(Math.abs(Math.hypot(...pose.quaternion) - 1) < 1e-3);
    }
  }

  // Sampled motion stays close to the dense solve
  let maxRotErr = 0;
  let maxPosErr = 0;
  for (let t = 0.04; t < preset.duration; t += 0.07) {
    const a = sampleAnimationAtTime(dense.solvedAnimation, t);
    const b = sampleAnimationAtTime(reduced.solvedAnimation, t);
    for (const joint of Object.keys(a.joints)) {
      if (!b.joints[joint]) continue;
      const ra = a.joints[joint].rotationDeg;
      const rb = b.joints[joint].rotationDeg;
      maxRotErr = Math.max(maxRotErr, Math.hypot(ra[0] - rb[0], ra[1] - rb[1], ra[2] - rb[2]));
      const pa = a.joints[joint].position;
      const pb = b.joints[joint].position;
      maxPosErr = Math.max(maxPosErr, Math.hypot(pa[0] - pb[0], pa[1] - pb[1], pa[2] - pb[2]));
    }
  }
  assert.ok(maxRotErr < 10, `reduced rotation error ${maxRotErr.toFixed(2)}° exceeds tolerance`);
  assert.ok(maxPosErr < 0.25, `reduced root position error ${maxPosErr.toFixed(3)} studs exceeds tolerance`);

  // Export of the reduced animation emits CubicV2 poses with fewer keyframes than dense
  const cfg = {
    projectName: "ReducedTest",
    placeId: "local",
    rigPath: "game.Workspace.R15",
    animationPath: "game.ReplicatedStorage.AnimSaves.ReducedLeap",
    pollIntervalMs: 350,
    autoSync: true,
    includeSecondaryParts: true,
  };
  const luauDense = generateLuauKeyframeSequenceScript(dense.solvedAnimation, cfg);
  const luauReduced = generateLuauKeyframeSequenceScript(reduced.solvedAnimation, cfg);
  assert.match(luauReduced, /CubicV2/);
  assert.ok(
    (luauReduced.match(/makePose\(/g) ?? []).length < (luauDense.match(/makePose\(/g) ?? []).length,
    "reduced Luau export must contain fewer pose keys than dense"
  );
  const rbxReduced = generateRbxmxXml(reduced.solvedAnimation);
  const rbxKfs = (rbxReduced.match(/<Item class="Keyframe"/g) ?? []).length;
  assert.equal(rbxKfs, reducedKfs.length, "reduced rbxmx must contain one Keyframe per retained key");
});

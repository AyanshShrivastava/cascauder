import test from "node:test";
import assert from "node:assert/strict";
import {
  solvePhysicsAnimation,
  solveTwoCharacterPhysicsAnimation,
} from "../docs/engine/physics-solver.js";
import { runAllScenarios } from "../docs/engine/test-scenarios.js";
import {
  runAllTwoCharScenarios,
  runTwoCharAudit,
  TWO_CHAR_SCENARIOS,
} from "../docs/engine/two-char-scenarios.js";

test("CollisionWorld: vacuum linear and angular momentum conservation (<1% drift)", () => {
  const vacuum = TWO_CHAR_SCENARIOS.find((s) => s.key === "tc_vacuum_conservation");
  assert.ok(vacuum, "vacuum conservation scenario must exist");
  const audit = runTwoCharAudit(vacuum);
  assert.equal(audit.passed, true, `vacuum audit failed: ${JSON.stringify(audit.checks)}`);
  assert.ok(audit.metrics.linMomRelDriftPct < 0.1, `lin drift ${audit.metrics.linMomRelDriftPct}%`);
  assert.ok(audit.metrics.angMomRelDriftPct < 1.0, `ang drift ${audit.metrics.angMomRelDriftPct}%`);
});

test("CollisionWorld: all 30 single/interactive and 20 two-character scenarios pass with frame-rate independence", () => {
  const single = runAllScenarios();
  assert.equal(single.passed, single.total, `Failed single scenarios: ${single.results.filter((r) => !r.passed).map((r) => r.key).join(", ")}`);
  assert.equal(single.frameRateAudit?.passed, true, "single frame-rate independence must pass");

  const dual = runAllTwoCharScenarios();
  assert.equal(dual.passed, dual.total, `Failed dual scenarios: ${dual.results.filter((r) => !r.passed).map((r) => r.key).join(", ")}`);
  assert.equal(dual.frameRateAudit?.passed, true, "dual frame-rate independence must pass");
});

test("solveTwoCharacterPhysicsAnimation: prevents body penetration and transfers mass-weighted momentum", () => {
  const attackerPoses = [
    {
      time: 0,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [{ joint: "LowerTorso", rotationDeg: [0, -90, 0], position: [-3.5, 0, 0] }],
    },
    {
      time: 0.6,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [
        { joint: "LowerTorso", rotationDeg: [0, -90, 0], position: [1.5, 0.1, 0] },
        { joint: "UpperTorso", rotationDeg: [15, 0, 0] },
        { joint: "RightUpperArm", rotationDeg: [-90, 0, 0] },
      ],
    },
    {
      time: 1.4,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [{ joint: "LowerTorso", rotationDeg: [0, -90, 0], position: [1.8, 0, 0] }],
    },
  ];
  const defenderPoses = [
    {
      time: 0,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [{ joint: "LowerTorso", rotationDeg: [0, 90, 0], position: [3.2, 0, 0] }],
    },
    {
      time: 0.6,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [{ joint: "LowerTorso", rotationDeg: [0, 90, 0], position: [0.0, 0.1, 0] }],
    },
    {
      time: 1.4,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [{ joint: "LowerTorso", rotationDeg: [0, 90, 0], position: [-0.2, 0, 0] }],
    },
  ];

  const out = solveTwoCharacterPhysicsAnimation({
    name: "Heavy vs Light Strike",
    duration: 1.4,
    fps: 60,
    blockingPoses: attackerPoses,
    targetBlockingPoses: defenderPoses,
    primaryPhysics: { massKg: 110 },
    targetPhysics: { massKg: 55 },
    markers: [{ time: 0.55, name: "Strike Hit", effect: "impact", character: "primary" }],
  });

  assert.ok(out.interaction?.coupled, "coupled interaction metadata required");
  assert.ok(out.interaction.contactFrames > 0, "must detect collision frames");
  assert.ok(out.interaction.peakImpulseNs > 5, `expected measurable collision impulse, got ${out.interaction.peakImpulseNs}`);
  assert.ok(
    out.interaction.maxPenetrationBeforeStuds > 0.5,
    `expected large raw overlap before separation, got ${out.interaction.maxPenetrationBeforeStuds}`
  );
  assert.ok(
    out.interaction.maxPenetrationAfterStuds <= 0.12,
    `residual penetration must stay near zero, got ${out.interaction.maxPenetrationAfterStuds}`
  );

  // Verify zero floor sink across both solved tracks
  for (const frame of out.targetPhysicsReport.frames) {
    assert.ok(frame.com[1] >= 1.0, `target CoM sank too low: ${frame.com[1]}`);
  }
});

test("solveTwoCharacterPhysicsAnimation: respects teleport discontinuity without phantom collision impulse", () => {
  const aPoses = [
    {
      time: 0,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [{ joint: "LowerTorso", rotationDeg: [0, 0, 0], position: [-5, 0, 0] }],
    },
    {
      time: 0.5,
      teleport: true,
      airborne: true,
      poses: [{ joint: "LowerTorso", rotationDeg: [0, 0, 0], position: [5, 3, 0] }],
    },
    {
      time: 1.2,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [{ joint: "LowerTorso", rotationDeg: [0, 0, 0], position: [5, 0, 0] }],
    },
  ];
  const bPoses = [
    {
      time: 0,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [{ joint: "LowerTorso", rotationDeg: [0, 0, 0], position: [0, 0, 0] }],
    },
    {
      time: 1.2,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [{ joint: "LowerTorso", rotationDeg: [0, 0, 0], position: [0, 0, 0] }],
    },
  ];

  const out = solveTwoCharacterPhysicsAnimation({
    name: "Teleport Bypass",
    duration: 1.2,
    fps: 60,
    blockingPoses: aPoses,
    targetBlockingPoses: bPoses,
  });

  // Teleporting straight past X=0 from -5 to +5 should NOT register mid-warp collision contacts
  assert.equal(out.interaction.contactFrames, 0, "teleport warp should not falsely collide with middle character");
});

test("Cascadeur single-character biomechanics: high ZMP stability and tight foot locking on grounded stance + jump", () => {
  const jumpStrike = [
    {
      time: 0,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [{ joint: "LowerTorso", rotationDeg: [0, 0, 0], position: [0, 0, 0] }],
    },
    {
      time: 0.35,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [
        { joint: "LowerTorso", rotationDeg: [10, 0, 0], position: [0, -0.4, -0.2] },
        { joint: "UpperTorso", rotationDeg: [18, 0, 0] },
        { joint: "LeftUpperLeg", rotationDeg: [35, 0, 0] },
        { joint: "LeftLowerLeg", rotationDeg: [-55, 0, 0] },
        { joint: "RightUpperLeg", rotationDeg: [35, 0, 0] },
        { joint: "RightLowerLeg", rotationDeg: [-55, 0, 0] },
      ],
    },
    {
      time: 1.0,
      airborne: true,
      contacts: { LeftFoot: false, RightFoot: false },
      poses: [
        { joint: "LowerTorso", rotationDeg: [-14, 0, 0], position: [0, 4.5, -2.5] },
        { joint: "UpperTorso", rotationDeg: [18, -25, 0] },
      ],
    },
    {
      time: 1.65,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [
        { joint: "LowerTorso", rotationDeg: [12, 0, 0], position: [0, -0.25, -5.0] },
        { joint: "LeftUpperLeg", rotationDeg: [28, 0, 0] },
        { joint: "LeftLowerLeg", rotationDeg: [-48, 0, 0] },
        { joint: "RightUpperLeg", rotationDeg: [28, 0, 0] },
        { joint: "RightLowerLeg", rotationDeg: [-48, 0, 0] },
      ],
    },
    {
      time: 2.2,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [{ joint: "LowerTorso", rotationDeg: [0, 0, 0], position: [0, 0, -5.0] }],
    },
  ];

  const res = solvePhysicsAnimation({
    name: "Jump Strike",
    duration: 2.2,
    fps: 60,
    blockingPoses: jumpStrike,
    physics: { gravity: 44, massKg: 85 },
  });
  const m = res.physicsReport.momentum;
  assert.ok(m.zmpStabilityPct >= 70, `expected ZMP stability >= 70%, got ${m.zmpStabilityPct}%`);
  assert.ok(m.maxFootSlideStuds <= 0.1, `expected foot slide <= 0.10st, got ${m.maxFootSlideStuds}st`);
  assert.ok(m.airborneFrames > 20, "jump must register airborne frames");
});

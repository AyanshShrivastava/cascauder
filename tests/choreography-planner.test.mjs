import test from "node:test";
import assert from "node:assert/strict";

import {
  extractChoreographyFromPrompt,
  planChoreographyWithBeats,
} from "../docs/engine/choreography-planner.js";
import { compileChoreographyToBlockingPoses } from "../docs/engine/pose-library.js";
import { auditAndPolishPosesForPrompt } from "../docs/engine/prompt-critic.js";
import {
  executeValidateR15Poses,
  repairBlockingPoses,
} from "../docs/engine/pose-tools.js";
import {
  computeR15Kinematics,
  solvePhysicsAnimation,
} from "../docs/engine/physics-solver.js";
import { quatToEulerDeg } from "../docs/engine/easing.js";

const getJoint = (kf, name) => kf.poses.find((p) => p.joint === name);

const MARTIAL_ARTS_PROMPT =
  "A 3-second martial arts fighting game combo. From 0.0s to 0.5s, the character drops into a deep, coiled crouch with arms pulled back for anticipation. From 0.5s to 1.2s, they explode upward into a high-flying spinning knee strike, twisting their torso mid-air at peak apex. From 1.2s to 2.0s, they transition mid-air by raising both clasped fists high above their head and plummeting downward with heavy gravity. From 2.0s to 2.3s, they slam both fists into the ground in a wide-legged landing stance, absorbing the heavy shock with a deep knee bend. From 2.3s to 3.0s, they smoothly recover back into a balanced, ready fighting stance.";

test("100M-param tiny model (only 2 vague beats) still produces 100/100 AAA martial arts animation with V6 physics", () => {
  // Simulates an ultra-weak 100M-parameter model returning only 2 generic beats
  const tinyModelBeats = [
    { time: 0.0, name: "crouch", preset: "crouch", airborne: false },
    { time: 3.0, name: "stand", preset: "stand", airborne: false },
  ];

  const planned = planChoreographyWithBeats(tinyModelBeats, MARTIAL_ARTS_PROMPT, 3.0);
  assert.equal(planned.rescuedFromPrompt, true);
  assert.ok(planned.beats.length >= 8, `expected rich synthesized beats (>=8), got ${planned.beats.length}`);
  assert.ok(planned.autoMarkers.length >= 2, "should synthesize takeoff & ground slam impact markers");
  assert.ok(
    planned.beats.some((b) => /Hold$/.test(b.name)),
    "should synthesize fighting-game hit-stop hold beat on heavy ground slam"
  );
  assert.ok(
    planned.beats.some((b) => /Recover_Push_Rise|recovery/i.test(b.name)),
    "should synthesize smooth recovery rise bridge after low slam"
  );

  const compiled = compileChoreographyToBlockingPoses(planned.beats, 3.0, { massKg: 72 });
  const polished = auditAndPolishPosesForPrompt(compiled, MARTIAL_ARTS_PROMPT, 3.0, { massKg: 72 });
  const repaired = repairBlockingPoses(polished.poses, { massKg: 72, gravity: 40 });
  const val = executeValidateR15Poses({ blockingPoses: repaired.poses }, 3.0, { massKg: 72 });

  assert.equal(val.score, 100, `expected 100/100, got ${val.score} (${JSON.stringify(val.issues)})`);

  // Verify iconic silhouettes exist even though the tiny model gave almost nothing
  assert.ok(repaired.poses.some((p) => !p.airborne && getJoint(p, "LeftUpperArm").rotationDeg[0] <= -35), "arms pulled back crouch");
  assert.ok(repaired.poses.some((p) => p.airborne && getJoint(p, "RightUpperLeg").rotationDeg[0] >= 75 && getJoint(p, "RightLowerLeg").rotationDeg[0] <= -100), "flying knee strike");
  assert.ok(repaired.poses.some((p) => p.airborne && Math.abs(getJoint(p, "LowerTorso").rotationDeg[1]) >= 120), "mid-air spin apex");
  assert.ok(repaired.poses.some((p) => p.airborne && getJoint(p, "LeftUpperArm").rotationDeg[0] >= 150 && getJoint(p, "RightUpperArm").rotationDeg[0] >= 150), "both clasped fists overhead");
  assert.ok(repaired.poses.some((p) => !p.airborne && p.contacts?.LeftHand && p.contacts?.RightHand && getJoint(p, "LeftUpperLeg").rotationDeg[2] <= -24), "wide-legged ground fist slam");

  // Solve with upgraded AutoPhysics V6 (Hand Ground-Contact IK + Impact Knee-Flexion Wave + Alive Breathing)
  const solved = solvePhysicsAnimation({
    name: "Tiny_100M_Martial_Arts",
    duration: 3.0,
    loop: false,
    fps: 60,
    blockingPoses: repaired.poses,
    physics: { massKg: 72, gravity: 40, frictionMu: 0.9 },
  });

  const bio = solved.physicsReport.biomechanics;
  assert.equal(solved.physicsReport.solver, "AnimAi-AutoPhysics-V5-Cascadeur-OpenSim");
  assert.equal(bio.cinemaUpgrade, "V6-HandIK-ImpactWave-Breathing");
  assert.ok(bio.handGroundContacts > 0, `expected handGroundContacts > 0, got ${bio.handGroundContacts}`);
  assert.ok(bio.peakImpactKneeFlexDeg > 5, `expected dynamic landing knee-flexion shockwave > 5°, got ${bio.peakImpactKneeFlexDeg}`);

  const frames = solved.solvedAnimation.keyframes;
  let airFrames = 0;
  for (const kf of frames) {
    const map = {};
    for (const p of kf.poses) map[p.joint] = { position: p.position, quaternion: p.quaternion };
    const kin = computeR15Kinematics(map, 1.0);
    const minFootY = Math.min(kin.leftFootMinY, kin.rightFootMinY);
    if (minFootY > 0.15) airFrames++;
    assert.ok(minFootY >= -0.05, `foot floor penetration at t=${kf.time}: ${minFootY}`);
    assert.ok(Math.min(kin.leftHandPos[1], kin.rightHandPos[1]) >= -0.08, `hand floor penetration at t=${kf.time}`);
  }
  const airSec = airFrames / 60;
  assert.ok(airSec >= 1.0 && airSec <= 1.7, `expected athletic airborne span 1.0..1.7s, got ${airSec.toFixed(2)}s`);
});

test("100M-param noisy/unordered beats and empty beats arrays compile cleanly across diverse genres", () => {
  const noisy = [
    { time: 2.2, name: "big ground smash", preset: "mega_slam_xyz" },
    { time: 0.9, name: "super spin knee", preset: "weird_knee_jump" },
    { time: 0.4, name: "low wait", preset: "crouch" },
  ];
  const planned = planChoreographyWithBeats(noisy, MARTIAL_ARTS_PROMPT, 3.0);
  const compiled = compileChoreographyToBlockingPoses(planned.beats, 3.0, {});
  const repaired = repairBlockingPoses(compiled, {});
  assert.ok(repaired.score >= 95, `noisy draft score=${repaired.score}`);

  // Empty beats array (0-parameter / completely failed model output) on 3 unrelated prompts
  const prompts = [
    { p: "A 2-second backflip combo: crouch low, explode into a tucked backflip, absorb the landing, and recover.", d: 2.0 },
    { p: "A 2-second boxing combo: quick jab, power cross, rising uppercut, back to ready fighting stance.", d: 2.0 },
    { p: "A 2-second sword slash combo: wind up, diagonal slash, overhead cleave, recover to ready stance.", d: 2.0 },
  ];
  for (const { p, d } of prompts) {
    const ext = extractChoreographyFromPrompt(p, d);
    assert.ok(ext.length >= 3, `prompt "${p}" should yield >= 3 beats`);
    const p2 = planChoreographyWithBeats([], p, d);
    const comp = compileChoreographyToBlockingPoses(p2.beats, d, {});
    const rep = repairBlockingPoses(comp, {});
    assert.ok(rep.score >= 95, `expected >= 95 for "${p}", got ${rep.score}`);
  }
});

test("AutoPhysics V6 adds subtle alive thoracic breathing micro-motion on calm grounded stance", () => {
  const idleBeats = [
    { time: 0.0, name: "Guard_Start", preset: "ready_fighting_stance", airborne: false },
    { time: 2.0, name: "Guard_End", preset: "ready_fighting_stance", airborne: false },
  ];
  const poses = compileChoreographyToBlockingPoses(idleBeats, 2.0, {});
  const solved = solvePhysicsAnimation({
    name: "Breathing_Idle",
    duration: 2.0,
    loop: true,
    fps: 30,
    blockingPoses: poses,
    physics: { massKg: 72, gravity: 35 },
  });
  const torsoPitches = solved.solvedAnimation.keyframes.map((kf) => {
    const ut = kf.poses.find((p) => p.joint === "UpperTorso");
    return quatToEulerDeg(ut.quaternion)[0];
  });
  const span = Math.max(...torsoPitches) - Math.min(...torsoPitches);
  assert.ok(span >= 0.8 && span <= 6.0, `expected alive breathing torso wave 0.8..6.0°, got ${span.toFixed(2)}°`);
});

test("expanded ACTION_RULES handle superhero landing, parkour vault, emotes, spellcast, and walk cycles cleanly", () => {
  const cases = [
    { p: "A 2-second superhero landing: leap high in the air, plummet fast, and crash into a one-hand superhero landing.", d: 2.0 },
    { p: "A 2-second parkour vault: sprint forward, leap into a one-hand vault over a barrier, land and recover.", d: 2.0 },
    { p: "A 2-second friendly wave hello animation, then relax back to neutral.", d: 2.0 },
    { p: "A 2-second respectful bow animation and rise smoothly back upright.", d: 2.0 },
    { p: "A 2-second mage casting a fire spell forward with dramatic recoil and recover.", d: 2.0 },
    { p: "A 2-second brisk walk cycle with swinging arms.", d: 2.0 },
  ];
  for (const { p, d } of cases) {
    const ext = extractChoreographyFromPrompt(p, d);
    assert.ok(ext.length >= 2, `prompt "${p}" should yield >= 2 beats, got ${ext.length}`);
    const planned = planChoreographyWithBeats([], p, d);
    const compiled = compileChoreographyToBlockingPoses(planned.beats, d, {});
    const repaired = repairBlockingPoses(compiled, {});
    assert.ok(repaired.score >= 95, `expected >= 95 for "${p}", got ${repaired.score} (${JSON.stringify(repaired.issues)})`);
  }
});

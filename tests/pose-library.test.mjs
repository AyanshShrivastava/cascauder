import test from "node:test";
import assert from "node:assert/strict";

import {
  resolvePresetKey,
  compileChoreographyToBlockingPoses,
} from "../docs/engine/pose-library.js";
import {
  extractTimeWindows,
  auditAndPolishPosesForPrompt,
} from "../docs/engine/prompt-critic.js";
import {
  executeValidateR15Poses,
  repairBlockingPoses,
} from "../docs/engine/pose-tools.js";
import {
  computeR15Kinematics,
  solvePhysicsAnimation,
} from "../docs/engine/physics-solver.js";
import { eulerDegToQuat } from "../docs/engine/easing.js";

const getJoint = (kf, name) => kf.poses.find((p) => p.joint === name);

function minFootY(kf, massScale = 1) {
  const map = { HumanoidRootPart: { position: [0, 0, 0], quaternion: [0, 0, 0, 1] } };
  for (const p of kf.poses) {
    map[p.joint] = {
      position: p.position || [0, 0, 0],
      quaternion: eulerDegToQuat(p.rotationDeg || [0, 0, 0], "XYZ"),
    };
  }
  const kin = computeR15Kinematics(map, massScale);
  return Math.min(kin.leftFootMinY, kin.rightFootMinY);
}

const MARTIAL_ARTS_PROMPT =
  "A 3-second martial arts fighting game combo. From 0.0s to 0.5s, the character drops into a deep, coiled crouch with arms pulled back for anticipation. From 0.5s to 1.2s, they explode upward into a high-flying spinning knee strike, twisting their torso mid-air at peak apex. From 1.2s to 2.0s, they transition mid-air by raising both clasped fists high above their head and plummeting downward with heavy gravity. From 2.0s to 2.3s, they slam both fists into the ground in a wide-legged landing stance, absorbing the heavy shock with a deep knee bend. From 2.3s to 3.0s, they smoothly recover back into a balanced, ready fighting stance.";

test("resolvePresetKey handles exact names, aliases, and fuzzy phrases", () => {
  assert.equal(resolvePresetKey("deep_crouch_coil"), "deep_crouch_coil");
  assert.equal(resolvePresetKey("ground slam"), "ground_fist_slam_wide");
  assert.equal(resolvePresetKey("Spinning-Knee"), "spinning_knee_apex");
  assert.equal(resolvePresetKey("overhead clasp"), "airborne_overhead_clasp");
  assert.equal(resolvePresetKey("backflip"), "backflip_tuck");
  assert.equal(resolvePresetKey("fighting stance"), "ready_fighting_stance");
});

test("compileChoreographyToBlockingPoses produces grounded feet, valid limits, and readable apex", () => {
  const beats = [
    { time: 0.0, name: "Start_Guard", preset: "ready_fighting_stance", airborne: false },
    { time: 0.45, name: "Coil_Crouch", preset: "deep_crouch_coil", armPose: "pulled_back", airborne: false },
    { time: 0.78, name: "Launch", preset: "launch_leap", airborne: true, hipY: 1.85 },
    { time: 1.12, name: "Spin_Knee", preset: "spinning_knee_apex", airborne: true, hipY: 3.15 },
    { time: 1.55, name: "Overhead_Clasp", preset: "airborne_overhead_clasp", airborne: true, hipY: 2.85 },
    { time: 1.9, name: "Plummet_Dive", preset: "airborne_dive_plummet", armPose: "overhead_clasped", airborne: true, hipY: 1.85 },
    { time: 2.2, name: "Ground_Slam", preset: "ground_fist_slam_wide", stanceWidth: "wide", airborne: false },
    { time: 3.0, name: "Ready_Finish", preset: "ready_fighting_stance", airborne: false },
  ];

  const poses = compileChoreographyToBlockingPoses(beats, 3.0, { massKg: 72 });
  assert.equal(poses.length, 8);
  assert.equal(poses[0].time, 0);
  assert.equal(poses[poses.length - 1].time, 3);

  for (let i = 1; i < poses.length; i++) {
    assert.ok(poses[i].time > poses[i - 1].time, "timestamps must strictly increase");
  }

  for (const kf of poses) {
    assert.ok(getJoint(kf, "LeftLowerLeg").rotationDeg[0] <= 0, "no hyperextended left knee");
    assert.ok(getJoint(kf, "RightLowerLeg").rotationDeg[0] <= 0, "no hyperextended right knee");
    assert.ok(getJoint(kf, "LeftLowerArm").rotationDeg[0] >= 0, "no hyperextended left elbow");
    assert.ok(getJoint(kf, "RightLowerArm").rotationDeg[0] >= 0, "no hyperextended right elbow");
    if (!kf.airborne) {
      const fy = minFootY(kf);
      assert.ok(fy >= -0.05 && fy <= 0.08, `grounded ${kf.name} footY=${fy} should sit near 0`);
    } else {
      assert.ok(getJoint(kf, "LowerTorso").position[1] >= 1.25, `aerial ${kf.name} hipY should be airborne`);
    }
  }

  const repaired = repairBlockingPoses(poses, { massKg: 72, gravity: 40 });
  assert.ok(repaired.score >= 95, `expected score >= 95, got ${repaired.score} (${repaired.issues.join("; ")})`);
});

test("extractTimeWindows parses multi-phase prompts accurately", () => {
  const windows = extractTimeWindows(MARTIAL_ARTS_PROMPT, 3.0);
  assert.equal(windows.length, 5);
  assert.equal(windows[0].start, 0.0);
  assert.equal(windows[0].end, 0.5);
  assert.match(windows[0].text, /coiled crouch/i);
  assert.equal(windows[3].start, 2.0);
  assert.equal(windows[3].end, 2.3);
  assert.match(windows[3].text, /wide-legged/i);
});

test("auditAndPolishPosesForPrompt repairs a terrible weak-model martial arts draft", () => {
  // Deliberately awful draft mimicking weak 3B / Flash-Lite failure modes:
  // floating early during crouch, weak jump, flat spin, arms hanging during plummet,
  // narrow upright slam, tilted recovery finish.
  const weakDraft = [
    {
      time: 0.0,
      name: "Start",
      airborne: false,
      contacts: { LeftFoot: true, RightFoot: true },
      poses: [
        { joint: "LowerTorso", position: [0, 0.3, 0], rotationDeg: [0, 0, 0] },
        { joint: "UpperTorso", position: [0, 0, 0], rotationDeg: [5, 0, 0] },
        { joint: "LeftUpperArm", position: [0, 0, 0], rotationDeg: [10, 0, -5] },
        { joint: "RightUpperArm", position: [0, 0, 0], rotationDeg: [10, 0, 5] },
        { joint: "LeftLowerLeg", position: [0, 0, 0], rotationDeg: [-10, 0, 0] },
        { joint: "RightLowerLeg", position: [0, 0, 0], rotationDeg: [-10, 0, 0] },
      ],
    },
    {
      time: 0.45,
      name: "Bad_Float_Crouch",
      airborne: true,
      contacts: { LeftFoot: false, RightFoot: false },
      poses: [
        { joint: "LowerTorso", position: [0, 1.4, 0], rotationDeg: [0, 0, 0] },
        { joint: "UpperTorso", position: [0, 0, 0], rotationDeg: [8, 0, 0] },
        { joint: "LeftUpperArm", position: [0, 0, 0], rotationDeg: [12, 0, -6] },
        { joint: "RightUpperArm", position: [0, 0, 0], rotationDeg: [12, 0, 6] },
        { joint: "LeftLowerLeg", position: [0, 0, 0], rotationDeg: [-15, 0, 0] },
        { joint: "RightLowerLeg", position: [0, 0, 0], rotationDeg: [-15, 0, 0] },
      ],
    },
    {
      time: 1.0,
      name: "Weak_Jump",
      airborne: true,
      contacts: { LeftFoot: false, RightFoot: false },
      poses: [
        { joint: "LowerTorso", position: [0, 0.9, 0], rotationDeg: [0, 0, 0] },
        { joint: "UpperTorso", position: [0, 0, 0], rotationDeg: [5, 0, 0] },
        { joint: "RightUpperLeg", position: [0, 0, 0], rotationDeg: [20, 0, 0] },
        { joint: "RightLowerLeg", position: [0, 0, 0], rotationDeg: [-25, 0, 0] },
      ],
    },
    {
      time: 1.65,
      name: "Weak_Plummet",
      airborne: true,
      contacts: { LeftFoot: false, RightFoot: false },
      poses: [
        { joint: "LowerTorso", position: [0, 1.0, 0], rotationDeg: [0, 0, 0] },
        { joint: "LeftUpperArm", position: [0, 0, 0], rotationDeg: [20, 0, -10] },
        { joint: "RightUpperArm", position: [0, 0, 0], rotationDeg: [20, 0, 10] },
      ],
    },
    {
      time: 2.15,
      name: "Bad_Slam",
      airborne: true,
      contacts: { LeftFoot: false, RightFoot: false },
      poses: [
        { joint: "LowerTorso", position: [0, 0.5, 0], rotationDeg: [0, 0, 0] },
        { joint: "UpperTorso", position: [0, 0, 0], rotationDeg: [10, 0, 0] },
        { joint: "LeftUpperLeg", position: [0, 0, 0], rotationDeg: [10, 0, -4] },
        { joint: "RightUpperLeg", position: [0, 0, 0], rotationDeg: [10, 0, 4] },
        { joint: "LeftLowerLeg", position: [0, 0, 0], rotationDeg: [-20, 0, 0] },
        { joint: "RightLowerLeg", position: [0, 0, 0], rotationDeg: [-20, 0, 0] },
      ],
    },
    {
      time: 3.0,
      name: "Bad_Finish",
      airborne: true,
      contacts: { LeftFoot: false, RightFoot: false },
      poses: [
        { joint: "LowerTorso", position: [0, 0.6, 0], rotationDeg: [25, 0, 15] },
        { joint: "UpperTorso", position: [0, 0, 0], rotationDeg: [35, 0, 22] },
      ],
    },
  ];

  const critiqued = auditAndPolishPosesForPrompt(weakDraft, MARTIAL_ARTS_PROMPT, 3.0, { massKg: 72 });
  assert.ok(critiqued.correctionsApplied >= 5, `expected >= 5 fixes, got ${critiqued.correctionsApplied}`);

  const crouch = critiqued.poses.find((p) => p.name === "Bad_Float_Crouch");
  assert.equal(crouch.airborne, false, "crouch anticipation must stay grounded");
  assert.ok(getJoint(crouch, "LeftUpperArm").rotationDeg[0] <= -30, "arms pulled back in crouch");
  assert.ok(getJoint(crouch, "LeftLowerLeg").rotationDeg[0] <= -60, "deep crouch knee bend");

  const jump = critiqued.poses.find((p) => p.name === "Weak_Jump");
  assert.equal(jump.airborne, true);
  assert.ok(getJoint(jump, "LowerTorso").position[1] >= 2.6, "high-flying apex hipY");
  assert.ok(
    getJoint(jump, "RightUpperLeg").rotationDeg[0] >= 75 &&
      getJoint(jump, "RightLowerLeg").rotationDeg[0] <= -95,
    "strong flying knee silhouette"
  );
  assert.ok(
    Math.abs(getJoint(jump, "LowerTorso").rotationDeg[1]) +
      Math.abs(getJoint(jump, "UpperTorso").rotationDeg[1]) >= 45,
    "visible spinning torso twist"
  );

  const plummet = critiqued.poses.find((p) => p.name === "Weak_Plummet");
  assert.ok(getJoint(plummet, "LeftUpperArm").rotationDeg[0] >= 145, "left fist overhead");
  assert.ok(getJoint(plummet, "RightUpperArm").rotationDeg[0] >= 145, "right fist overhead");

  const slam = critiqued.poses.find((p) => p.name === "Bad_Slam");
  assert.equal(slam.airborne, false, "ground slam must be grounded");
  assert.ok(getJoint(slam, "LeftUpperLeg").rotationDeg[2] <= -24, "wide left leg");
  assert.ok(getJoint(slam, "RightUpperLeg").rotationDeg[2] >= 24, "wide right leg");
  assert.ok(getJoint(slam, "LeftLowerLeg").rotationDeg[0] <= -75, "deep shock-absorbing knees");
  assert.ok(getJoint(slam, "UpperTorso").rotationDeg[0] <= -38, "forward slam torso pitch (-Z)");
  assert.equal(slam.contacts.LeftHand, true);
  assert.equal(slam.contacts.RightHand, true);

  const finish = critiqued.poses.find((p) => p.name === "Bad_Finish");
  assert.equal(finish.airborne, false, "final ready stance must be grounded");
  assert.ok(Math.abs(getJoint(finish, "UpperTorso").rotationDeg[0]) <= 18, "upright finish torso");
  assert.ok(getJoint(finish, "LeftUpperArm").rotationDeg[0] >= 30, "guard arms up");

  const repaired = repairBlockingPoses(critiqued.poses, { massKg: 72, gravity: 40 });
  const validation = executeValidateR15Poses({ blockingPoses: repaired.poses }, 3.0, { massKg: 72 });
  assert.ok(validation.score >= 95, `expected score >= 95, got ${validation.score} (${validation.issues.join("; ")})`);

  const solved = solvePhysicsAnimation({
    name: "Weak Draft Repaired",
    duration: 3.0,
    loop: false,
    fps: 60,
    blockingPoses: repaired.poses,
    physics: { massKg: 72, gravity: 40 },
  });
  const frames = solved.solvedAnimation.keyframes;
  assert.ok(frames.length > 100);
  let airborneCount = 0;
  for (const kf of frames) {
    const map = {};
    for (const p of kf.poses) {
      map[p.joint] = { position: p.position, quaternion: p.quaternion };
    }
    const kin = computeR15Kinematics(map, 1.0);
    const minY = Math.min(kin.leftFootMinY, kin.rightFootMinY);
    if (minY > 0.15) airborneCount++;
    assert.ok(
      minY >= -0.05,
      `floor penetration at t=${kf.time}: ${minY}`
    );
  }
  const airRatio = airborneCount / frames.length;
  assert.ok(airRatio > 0.25 && airRatio < 0.72, `expected balanced airborne ratio, got ${airRatio.toFixed(2)}`);
});

test("pose library & critic generalize cleanly to sword combo and backflip prompts", () => {
  const swordBeats = [
    { time: 0.0, name: "Guard", preset: "guard_stance", airborne: false },
    { time: 0.35, name: "Windup", preset: "sword_slash_windup", airborne: false },
    { time: 0.65, name: "Slash", preset: "sword_slash_diagonal", airborne: false },
    { time: 1.0, name: "Overhead_Cut", preset: "sword_slash_overhead", airborne: false },
    { time: 1.5, name: "Follow_Through", preset: "sword_follow_through", airborne: false },
    { time: 2.0, name: "Recover", preset: "ready_fighting_stance", airborne: false },
  ];
  const swordPoses = compileChoreographyToBlockingPoses(swordBeats, 2.0, {});
  const swordChecked = auditAndPolishPosesForPrompt(
    swordPoses,
    "A 2-second heavy sword slash combo ending in a ready fighting stance.",
    2.0
  );
  assert.equal(swordChecked.poses.filter((p) => p.airborne).length, 0, "grounded sword combo stays grounded");
  assert.ok(repairBlockingPoses(swordChecked.poses, {}).score >= 95);

  const flipBeats = [
    { time: 0.0, name: "Ready", preset: "neutral", airborne: false },
    { time: 0.35, name: "Deep_Dip", preset: "deep_crouch_coil", airborne: false },
    { time: 0.65, name: "Takeoff", preset: "launch_leap", airborne: true, hipY: 1.7 },
    { time: 1.05, name: "Backflip_Apex", preset: "backflip_tuck", airborne: true, hipY: 3.0 },
    { time: 1.55, name: "Land", preset: "landing_shock_absorb", airborne: false },
    { time: 2.0, name: "Stick", preset: "neutral", airborne: false },
  ];
  const flipPoses = compileChoreographyToBlockingPoses(flipBeats, 2.0, {});
  assert.ok(repairBlockingPoses(flipPoses, {}).score >= 95);
  assert.equal(flipPoses[3].airborne, true);
  assert.ok(getJoint(flipPoses[3], "LeftLowerLeg").rotationDeg[0] <= -100, "backflip keeps knees deeply tucked");
});

test("all POSE_PRESETS and POSE_CATEGORIES compile cleanly with valid joint limits and floor seating", async () => {
  const { POSE_PRESETS, POSE_LABELS, POSE_CATEGORIES, compileBeatToKeyframe } = await import("../docs/engine/pose-library.js");
  const { executeGetArchetypeGuide } = await import("../docs/engine/pose-tools.js");

  for (const cat of POSE_CATEGORIES) {
    assert.ok(cat.presets.length >= 6, `category ${cat.id} should have >= 6 presets`);
    for (const key of cat.presets) {
      assert.ok(POSE_PRESETS[key], `missing preset ${key} in POSE_PRESETS`);
      assert.ok(POSE_LABELS[key], `missing label for ${key} in POSE_LABELS`);
    }
  }

  for (const key of Object.keys(POSE_PRESETS)) {
    const kf = compileBeatToKeyframe({ preset: key, time: 0.5, name: key }, 0, 1.0, { massKg: 72 });
    assert.ok(getJoint(kf, "LeftLowerLeg").rotationDeg[0] <= 0, `${key}: left knee hyperextended`);
    assert.ok(getJoint(kf, "RightLowerLeg").rotationDeg[0] <= 0, `${key}: right knee hyperextended`);
    assert.ok(getJoint(kf, "LeftLowerArm").rotationDeg[0] >= 0, `${key}: left elbow hyperextended`);
    assert.ok(getJoint(kf, "RightLowerArm").rotationDeg[0] >= 0, `${key}: right elbow hyperextended`);
    if (!kf.airborne) {
      const fy = minFootY(kf);
      assert.ok(fy >= -0.12 && fy <= 0.14, `${key}: grounded footY=${fy.toFixed(3)} out of range`);
    }
  }

  // Verify ARCHETYPE_GUIDES follow R15 right-hand-rule FK (-rx = forward lean)
  for (const archetype of ["jump_slash", "flying_kick", "parkour_vault", "superhero_landing", "sprint_stride"]) {
    const guide = executeGetArchetypeGuide({ moveType: archetype });
    assert.ok(guide?.phases?.length >= 3, `${archetype} guide should have phases`);
    const crouchOrLand = guide.phases.find((k) => /coil|crouch|land|sprint|slam|approach|impact/i.test(k.name));
    if (Array.isArray(crouchOrLand?.upperTorso)) {
      assert.ok(crouchOrLand.upperTorso[0] <= 0, `${archetype} ${crouchOrLand.name} upperTorso[0] should be <= 0 (forward lean), got ${crouchOrLand.upperTorso[0]}`);
    }
  }
});

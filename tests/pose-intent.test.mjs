import test from "node:test";
import assert from "node:assert/strict";
import {
  analyzePoseSequence,
  enhanceBlockingPosesForPhysics,
} from "../docs/engine/pose-intent.js";
import {
  computeR15Kinematics,
  solvePhysicsAnimation,
} from "../docs/engine/physics-solver.js";
import {
  executeValidateR15Poses,
  repairBlockingPoses,
} from "../docs/engine/pose-tools.js";
import { eulerDegToQuat, R15_PART_NAMES } from "../docs/engine/easing.js";

function makePose(time, name, overrides = {}, opts = {}) {
  const poses = R15_PART_NAMES.filter((j) => j !== "HumanoidRootPart").map((joint) => {
    const ov = overrides[joint] || {};
    return {
      joint,
      position: ov.position || [0, 0, 0],
      rotationDeg: ov.rotationDeg || [0, 0, 0],
    };
  });
  return {
    time,
    name,
    ...(opts.airborne !== undefined ? { airborne: opts.airborne } : {}),
    ...(opts.contacts !== undefined ? { contacts: opts.contacts } : {}),
    poses,
  };
}

function toPoseMap(kf) {
  const map = { HumanoidRootPart: { position: [0, 0, 0], quaternion: [0, 0, 0, 1] } };
  for (const p of kf.poses) {
    map[p.joint] = {
      position: p.position || [0, 0, 0],
      quaternion: eulerDegToQuat(p.rotationDeg || [0, 0, 0], "XYZ"),
    };
  }
  return map;
}

test("pose-intent detects implicit jump arc even when airborne flag is omitted", () => {
  const sparseJump = [
    makePose(0, "Stand"),
    makePose(0.25, "Crouch", {
      LowerTorso: { position: [0, -0.45, 0], rotationDeg: [10, 0, 0] },
      UpperTorso: { rotationDeg: [18, 0, 0] },
      LeftUpperLeg: { rotationDeg: [38, 0, 0] },
      RightUpperLeg: { rotationDeg: [38, 0, 0] },
      LeftLowerLeg: { rotationDeg: [-65, 0, 0] },
      RightLowerLeg: { rotationDeg: [-65, 0, 0] },
    }),
    makePose(0.6, "Tuck Peak", {
      LowerTorso: { position: [0, 1.9, -1.0], rotationDeg: [15, 0, 0] },
      LeftUpperLeg: { rotationDeg: [58, 0, 0] },
      RightUpperLeg: { rotationDeg: [58, 0, 0] },
      LeftLowerLeg: { rotationDeg: [-95, 0, 0] },
      RightLowerLeg: { rotationDeg: [-95, 0, 0] },
      LeftUpperArm: { rotationDeg: [65, 0, -15] },
      RightUpperArm: { rotationDeg: [65, 0, 15] },
    }),
    makePose(1.0, "Land", {
      LowerTorso: { position: [0, -0.35, -2.0], rotationDeg: [12, 0, 0] },
      LeftUpperLeg: { rotationDeg: [34, 0, 0] },
      RightUpperLeg: { rotationDeg: [34, 0, 0] },
      LeftLowerLeg: { rotationDeg: [-58, 0, 0] },
      RightLowerLeg: { rotationDeg: [-58, 0, 0] },
    }),
  ];

  const analysis = analyzePoseSequence(sparseJump, {
    computeKinematics: (kf) => computeR15Kinematics(toPoseMap(kf), 1.0),
  });

  assert.equal(analysis.hasImplicitJump, true);
  assert.equal(analysis.poses[1].role, "crouch_anticipation");
  assert.equal(analysis.poses[2].inferredAirborne, true);
  assert.equal(analysis.poses[2].role, "airborne_tuck");
  assert.equal(analysis.poses[3].role, "landing_impact");
  assert.ok(analysis.phaseSequence.includes("Crouch"));
  assert.ok(analysis.phaseSequence.includes("Air Tuck"));
  assert.ok(analysis.phaseSequence.includes("Landing"));
});

test("enhanceBlockingPosesForPhysics preserves explicit airborne/contacts flags", () => {
  const poses = [
    makePose(0, "Grounded Explicit", {}, { airborne: false, contacts: { LeftFoot: true, RightFoot: false } }),
    makePose(0.5, "Air Explicit", { LowerTorso: { position: [0, 0.2, 0] } }, { airborne: true, contacts: { LeftFoot: false, RightFoot: false } }),
  ];

  const { poses: out } = enhanceBlockingPosesForPhysics(poses, {
    computeKinematics: (kf) => computeR15Kinematics(toPoseMap(kf), 1.0),
  });
  assert.equal(out[0].airborne, false);
  assert.equal(out[0].contacts.LeftFoot, true);
  assert.equal(out[0].contacts.RightFoot, false);
  assert.equal(out[1].airborne, true);
  assert.equal(out[1]._intent.fulcrum, "None");
});

test("pose-intent detects gait stride and single-leg balance", () => {
  const gait = [
    makePose(0, "Step L", {
      LowerTorso: { position: [0, -0.05, 0] },
      LeftUpperLeg: { rotationDeg: [34, 0, 0] },
      RightUpperLeg: { rotationDeg: [-26, 0, 0] },
      LeftLowerLeg: { rotationDeg: [-16, 0, 0] },
      RightLowerLeg: { rotationDeg: [-22, 0, 0] },
      LeftFoot: { rotationDeg: [10, 0, 0] },
      RightFoot: { rotationDeg: [-14, 0, 0] },
    }),
    makePose(0.4, "Step R", {
      LowerTorso: { position: [0, -0.05, -1.6] },
      LeftUpperLeg: { rotationDeg: [-26, 0, 0] },
      RightUpperLeg: { rotationDeg: [34, 0, 0] },
      LeftLowerLeg: { rotationDeg: [-22, 0, 0] },
      RightLowerLeg: { rotationDeg: [-16, 0, 0] },
      LeftFoot: { rotationDeg: [-14, 0, 0] },
      RightFoot: { rotationDeg: [10, 0, 0] },
    }),
  ];
  const gAnalysis = analyzePoseSequence(gait, {
    computeKinematics: (kf) => computeR15Kinematics(toPoseMap(kf), 1.0),
  });
  assert.equal(gAnalysis.hasGait, true);
  assert.equal(gAnalysis.transitions[0].type, "stride");

  const oneLeg = [
    makePose(0, "Crane", {
      LeftUpperLeg: { rotationDeg: [78, 0, 0] },
      LeftLowerLeg: { rotationDeg: [-85, 0, 0] },
      RightUpperLeg: { rotationDeg: [0, 0, 0] },
      RightLowerLeg: { rotationDeg: [-6, 0, 0] },
    }, { contacts: { LeftFoot: false, RightFoot: true } }),
    makePose(0.5, "Hold", {
      LeftUpperLeg: { rotationDeg: [78, 0, 0] },
      LeftLowerLeg: { rotationDeg: [-85, 0, 0] },
      RightUpperLeg: { rotationDeg: [0, 0, 0] },
      RightLowerLeg: { rotationDeg: [-6, 0, 0] },
    }, { contacts: { LeftFoot: false, RightFoot: true } }),
  ];
  const bAnalysis = analyzePoseSequence(oneLeg, {
    computeKinematics: (kf) => computeR15Kinematics(toPoseMap(kf), 1.0),
  });
  assert.equal(bAnalysis.hasSingleLegBalance, true);
  assert.equal(bAnalysis.poses[0].fulcrum, "RightFoot");
  assert.ok(bAnalysis.poses[0].weightBias > 0.5);
});

test("AutoPhysics V5 reports OpenSim biomechanics, muscle activation, torque, and pose intent", () => {
  const sparseCombat = [
    makePose(0, "Guard", {
      UpperTorso: { rotationDeg: [6, -15, 0] },
      LeftUpperArm: { rotationDeg: [45, 0, -10] },
      RightUpperArm: { rotationDeg: [50, 0, 12] },
      LeftLowerArm: { rotationDeg: [75, 0, 0] },
      RightLowerArm: { rotationDeg: [80, 0, 0] },
    }),
    makePose(0.28, "Windup", {
      LowerTorso: { position: [0, -0.25, 0.2], rotationDeg: [8, -28, 0] },
      UpperTorso: { rotationDeg: [10, -40, 0] },
      RightUpperArm: { rotationDeg: [-25, -18, 22] },
      RightLowerArm: { rotationDeg: [70, 0, 0] },
      LeftUpperLeg: { rotationDeg: [24, 0, 0] },
      LeftLowerLeg: { rotationDeg: [-32, 0, 0] },
    }),
    makePose(0.55, "Punch", {
      LowerTorso: { position: [0, -0.15, -1.2], rotationDeg: [12, 22, 0] },
      UpperTorso: { rotationDeg: [16, 42, 0] },
      RightUpperArm: { rotationDeg: [92, 0, 5] },
      RightLowerArm: { rotationDeg: [8, 0, 0] },
      LeftUpperArm: { rotationDeg: [-15, 0, -25] },
      LeftUpperLeg: { rotationDeg: [32, 0, 0] },
      LeftLowerLeg: { rotationDeg: [-42, 0, 0] },
      RightUpperLeg: { rotationDeg: [-24, 0, 0] },
    }),
    makePose(1.0, "Recover"),
  ];

  const repaired = repairBlockingPoses(sparseCombat, { massKg: 82 });
  assert.ok(repaired.poseIntent?.phaseSequence?.length >= 2);
  const val = executeValidateR15Poses({ blockingPoses: repaired.poses }, 1.0, { massKg: 82 });
  assert.ok(val.poseIntent?.summary);

  const res = solvePhysicsAnimation({
    name: "Sparse Combat V5",
    duration: 1.0,
    loop: false,
    fps: 60,
    blockingPoses: repaired.poses,
    physics: {
      massKg: 82,
      gravity: 40,
      frictionMu: 0.9,
      muscleActivationTau: 0.01,
      muscleDeactivationTau: 0.04,
    },
  });

  const rep = res.physicsReport;
  assert.equal(rep.solver, "AnimAi-AutoPhysics-V5-Cascadeur-OpenSim");
  assert.ok(rep.biomechanics, "missing biomechanics report");
  assert.ok(rep.biomechanics.peakJointTorqueNm > 40, `unexpected torque ${rep.biomechanics.peakJointTorqueNm}`);
  assert.ok(rep.biomechanics.meanMuscleActivation > 0.1 && rep.biomechanics.meanMuscleActivation <= 1.0);
  assert.equal(rep.biomechanics.frictionMu, 0.9);
  assert.ok(rep.poseIntent?.summary, "missing poseIntent in physics report");

  for (const kf of res.solvedAnimation.keyframes) {
    const map = {};
    for (const p of kf.poses) {
      map[p.joint] = { position: p.position, quaternion: p.quaternion };
    }
    const kin = computeR15Kinematics(map, 82 / 72);
    assert.ok(
      Math.min(kin.leftFootMinY, kin.rightFootMinY) >= -0.05,
      `floor penetration detected at t=${kf.time}: ${Math.min(kin.leftFootMinY, kin.rightFootMinY)}`
    );
  }
});

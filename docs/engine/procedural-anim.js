/**
 * AnimAi — Deterministic Procedural Human Animation & Physics-Aware Blending
 * --------------------------------------------------------------------------
 * Zero AI, zero LLM calls, zero baked static clips.
 * Generates believable human motion from biomechanics, phase oscillators,
 * analytical 2-bone IK (arms & legs), anatomical limits, and trajectory-
 * preserving inertializer blending across interrupted action transitions.
 */

import { eulerDegToQuat, R15_PART_NAMES } from "./easing.js";
import {
  add3,
  addScaled3,
  clamp,
  conjQ,
  cross3,
  dot3,
  expMapQ,
  len3,
  logMapDiffQ,
  mulQ,
  norm3,
  rotateVecQ,
  scale3,
  slerpQ,
  smoothstep,
  sub3,
} from "./math3d.js";
import {
  buildAerialPosturePose,
  createNeutralLocalPose,
  enforceJointLimits,
} from "./aerial-rigid-body.js";

/* ==========================================================================
   Analytical 2-Bone Arm IK (for procedural Reaching)
   ========================================================================== */

export function solveTwoBoneArmIK(localPose, rootPos, rootQuat, side, targetWorld) {
  const upperName = `${side}UpperArm`;
  const lowerName = `${side}LowerArm`;
  const handName = `${side}Hand`;
  const sign = side === "Left" ? -1 : 1;
  const L1 = 0.9;
  const L2 = 0.84;
  const maxD = L1 + L2 - 0.02;

  // Approximate shoulder socket in world space
  const uTorsoQ = mulQ(rootQuat, localPose.UpperTorso.quaternion);
  const shoulderLocal = [sign * 1.45, 1.0, 0];
  const upperTorsoPos = add3(rootPos, rotateVecQ([0, 0.2, 0], rootQuat));
  const shoulderWorld = add3(upperTorsoPos, rotateVecQ(shoulderLocal, uTorsoQ));

  const toTgtWorld = sub3(targetWorld, shoulderWorld);
  const rawDist = len3(toTgtWorld);
  const dist = clamp(rawDist, 0.25, maxD);
  const dirLocal = rotateVecQ(norm3(toTgtWorld, [0, 0, -1]), conjQ(uTorsoQ));

  // Law of cosines for elbow bend (positive X bends elbow forward in R15 convention)
  const cosElbow = clamp((L1 * L1 + L2 * L2 - dist * dist) / (2 * L1 * L2), -0.985, 0.985);
  const elbowBendRad = Math.PI - Math.acos(cosElbow);
  const cosShoulder = clamp((L1 * L1 + dist * dist - L2 * L2) / (2 * L1 * dist), -0.985, 0.985);
  const shoulderOffsetRad = Math.acos(cosShoulder);

  // Convert target direction to pitch (X) and lateral splay (Z) relative to hanging-down (-Y)
  const yaw = Math.atan2(dirLocal[0], -dirLocal[2]);
  const fwdMag = Math.hypot(dirLocal[0], dirLocal[2]);
  const pitchDown = Math.atan2(fwdMag, -dirLocal[1]); // 0 down, PI/2 horizontal, PI up

  const upperXDeg = clamp(((pitchDown + shoulderOffsetRad * 0.45) * 180) / Math.PI, -40, 175);
  const upperZDeg = clamp(sign * Math.min(48, Math.abs(yaw) * 28), -80, 80);
  const upperYDeg = clamp((yaw * 180) / Math.PI * 0.35, -55, 55);
  const elbowDeg = clamp((elbowBendRad * 180) / Math.PI, 4, 145);

  localPose[upperName].quaternion = eulerDegToQuat([upperXDeg, upperYDeg, upperZDeg], "XYZ");
  localPose[lowerName].quaternion = eulerDegToQuat([elbowDeg, 0, 0], "XYZ");
  localPose[handName].quaternion = eulerDegToQuat([-elbowDeg * 0.15, 0, 0], "XYZ");
}

/* ==========================================================================
   Procedural Motion Generators (Walk, Run, Stop, Turn, Jump, Land, Squat, Reach, Balance, Sit)
   ========================================================================== */

function setDeg(pose, joint, x, y, z) {
  pose[joint].quaternion = eulerDegToQuat([x, y, z], "XYZ");
}

/**
 * Generates biomechanically grounded human walk or run cycle from phase + speed ratio.
 */
export function generateGaitPose(phaseRad, speedRatio = 0.5, isRun = false, turnRate = 0, cushionOffset = 0) {
  const pose = createNeutralLocalPose();
  const s = clamp(speedRatio, 0, 1.3);
  const strideAmp = (isRun ? 54 : 34) * s;
  const kneeSwingAmp = (isRun ? 88 : 52) * s;
  const armAmp = (isRun ? 58 : 32) * s;
  const leanFwd = (isRun ? 16 : 6) * s;
  const bounceAmp = (isRun ? 0.22 : 0.09) * s;
  const pelvicTwist = (isRun ? 13 : 8) * s;
  const pelvicList = (isRun ? 5 : 3.5) * s;

  const sinP = Math.sin(phaseRad);
  const cosP = Math.cos(phaseRad);
  const sin2P = Math.sin(phaseRad * 2);

  // Pelvis oscillation: vertical bob at 2x gait freq, twist & obliquity at 1x
  const bob = Math.abs(sinP) * bounceAmp + cushionOffset;
  setDeg(pose, "UpperTorso", leanFwd + Math.abs(sin2P) * 2.5 * s, -sinP * pelvicTwist * 1.45, -cosP * pelvicList + turnRate * 8);
  setDeg(pose, "Head", -leanFwd * 0.65, sinP * pelvicTwist * 0.6 + turnRate * 14, cosP * pelvicList * 0.5);

  // Left Leg
  const lHipX = sinP * strideAmp;
  const lKneeX = -Math.max(isRun ? 10 : 4, Math.max(0, -cosP) * kneeSwingAmp + (sinP > 0 ? 12 : 4) * s);
  const lAnkleX = clamp(-lHipX * 0.38 - Math.max(0, cosP) * 14 * s, -36, 32);
  setDeg(pose, "LeftUpperLeg", lHipX, 0, -2.5);
  setDeg(pose, "LeftLowerLeg", lKneeX, 0, 0);
  setDeg(pose, "LeftFoot", lAnkleX, 0, 0);

  // Right Leg (opposite phase)
  const rHipX = -sinP * strideAmp;
  const rKneeX = -Math.max(isRun ? 10 : 4, Math.max(0, cosP) * kneeSwingAmp + (sinP < 0 ? 12 : 4) * s);
  const rAnkleX = clamp(-rHipX * 0.38 - Math.max(0, -cosP) * 14 * s, -36, 32);
  setDeg(pose, "RightUpperLeg", rHipX, 0, 2.5);
  setDeg(pose, "RightLowerLeg", rKneeX, 0, 0);
  setDeg(pose, "RightFoot", rAnkleX, 0, 0);

  // Counter-swinging arms with bent elbows & relaxed wrists
  const lArmX = -sinP * armAmp + (isRun ? 18 : 4) * s;
  const rArmX = sinP * armAmp + (isRun ? 18 : 4) * s;
  const elbowBase = isRun ? 78 : 22;
  setDeg(pose, "LeftUpperArm", lArmX, 0, -8 - 4 * s);
  setDeg(pose, "LeftLowerArm", elbowBase + Math.max(0, lArmX) * 0.35, 0, 0);
  setDeg(pose, "LeftHand", -6 * sinP * s, 0, 0);
  setDeg(pose, "RightUpperArm", rArmX, 0, 8 + 4 * s);
  setDeg(pose, "RightLowerArm", elbowBase + Math.max(0, rArmX) * 0.35, 0, 0);
  setDeg(pose, "RightHand", 6 * sinP * s, 0, 0);

  // Hip vertical bounce hint (used by grounded height control)
  pose.LowerTorso.position = [0, bob, 0];
  enforceJointLimits(pose);
  return pose;
}

/**
 * Generates CoM-balanced squat pose at depth 0..1 (0 standing, 1 deep squat).
 */
export function generateSquatPose(depth = 0.85) {
  const d = clamp(depth, 0, 1);
  const pose = createNeutralLocalPose();
  const hipFlex = 78 * d;
  const kneeFlex = -104 * d;
  const ankleFlex = 28 * d;
  const torsoFwd = 32 * d;

  setDeg(pose, "UpperTorso", torsoFwd, 0, 0);
  setDeg(pose, "Head", -torsoFwd * 0.72, 0, 0);
  setDeg(pose, "LeftUpperLeg", hipFlex, 0, -10 * d);
  setDeg(pose, "RightUpperLeg", hipFlex, 0, 10 * d);
  setDeg(pose, "LeftLowerLeg", kneeFlex, 0, 0);
  setDeg(pose, "RightLowerLeg", kneeFlex, 0, 0);
  setDeg(pose, "LeftFoot", ankleFlex, 0, 0);
  setDeg(pose, "RightFoot", ankleFlex, 0, 0);
  // Counter-balance arms reaching forward
  setDeg(pose, "LeftUpperArm", 68 * d, 0, -10);
  setDeg(pose, "RightUpperArm", 68 * d, 0, 10);
  setDeg(pose, "LeftLowerArm", 20 + 18 * d, 0, 0);
  setDeg(pose, "RightLowerArm", 20 + 18 * d, 0, 0);

  pose.LowerTorso.position = [0, -0.92 * d, 0.14 * d];
  enforceJointLimits(pose);
  return pose;
}

/**
 * Generates seated / standing transition pose (sitProgress 0 standing -> 1 sitting).
 */
export function generateSitPose(sitProgress = 1.0) {
  const d = clamp(sitProgress, 0, 1);
  const pose = createNeutralLocalPose();
  setDeg(pose, "UpperTorso", 12 * Math.sin(d * Math.PI) + 4 * d, 0, 0);
  setDeg(pose, "Head", -6 * Math.sin(d * Math.PI), 0, 0);
  setDeg(pose, "LeftUpperLeg", 88 * d, 0, -6 * d);
  setDeg(pose, "RightUpperLeg", 88 * d, 0, 6 * d);
  setDeg(pose, "LeftLowerLeg", -88 * d, 0, 0);
  setDeg(pose, "RightLowerLeg", -88 * d, 0, 0);
  setDeg(pose, "LeftFoot", 4 * d, 0, 0);
  setDeg(pose, "RightFoot", 4 * d, 0, 0);
  setDeg(pose, "LeftUpperArm", 28 * d, 0, -8);
  setDeg(pose, "RightUpperArm", 28 * d, 0, 8);
  setDeg(pose, "LeftLowerArm", 52 * d, 0, 0);
  setDeg(pose, "RightLowerArm", 52 * d, 0, 0);
  pose.LowerTorso.position = [0, -0.82 * d, 0];
  enforceJointLimits(pose);
  return pose;
}

/**
 * Generates dynamic balance / push-recovery posture reacting to lateral/forward sway & velocity.
 */
export function generateBalancePose(leanXDeg = 0, leanZDeg = 0, swayPhase = 0) {
  const pose = createNeutralLocalPose();
  const s = Math.sin(swayPhase);
  const lx = clamp(leanXDeg, -38, 38);
  const lz = clamp(leanZDeg, -32, 32);

  setDeg(pose, "UpperTorso", lx * 0.72, s * 4, lz * 0.75);
  setDeg(pose, "Head", -lx * 0.45, -s * 3, -lz * 0.5);
  // Hip/knee bend to lower CoM when unstable
  const instab = clamp(Math.hypot(lx, lz) / 28, 0, 1);
  setDeg(pose, "LeftUpperLeg", 22 * instab - lx * 0.25, 0, -8 - lz * 0.3);
  setDeg(pose, "RightUpperLeg", 22 * instab - lx * 0.25, 0, 8 - lz * 0.3);
  setDeg(pose, "LeftLowerLeg", -32 * instab, 0, 0);
  setDeg(pose, "RightLowerLeg", -32 * instab, 0, 0);
  setDeg(pose, "LeftFoot", 12 * instab, 0, 0);
  setDeg(pose, "RightFoot", 12 * instab, 0, 0);
  // Counter-balance arms flare outward opposite lean direction
  setDeg(pose, "LeftUpperArm", 24 + instab * 25 - lx * 0.8, 0, -34 - Math.max(0, lz * 1.4) - instab * 40);
  setDeg(pose, "RightUpperArm", 24 + instab * 25 - lx * 0.8, 0, 34 + Math.max(0, -lz * 1.4) + instab * 40);
  setDeg(pose, "LeftLowerArm", 28 + instab * 22, 0, 0);
  setDeg(pose, "RightLowerArm", 28 + instab * 22, 0, 0);

  pose.LowerTorso.position = [0, -0.22 * instab, 0];
  enforceJointLimits(pose);
  return pose;
}

/**
 * Generates braking/stopping stride posture from deceleration rate.
 */
export function generateStopPose(decelFactor = 0.8) {
  const d = clamp(decelFactor, 0, 1);
  const pose = createNeutralLocalPose();
  setDeg(pose, "UpperTorso", -16 * d, 12 * d, 0);
  setDeg(pose, "Head", 10 * d, -8 * d, 0);
  setDeg(pose, "LeftUpperLeg", 36 * d, 0, -6);
  setDeg(pose, "LeftLowerLeg", -18 * d, 0, 0);
  setDeg(pose, "LeftFoot", 14 * d, 0, 0);
  setDeg(pose, "RightUpperLeg", -18 * d, 0, 6);
  setDeg(pose, "RightLowerLeg", -34 * d, 0, 0);
  setDeg(pose, "RightFoot", -12 * d, 0, 0);
  setDeg(pose, "LeftUpperArm", -18 * d, 0, -24 * d);
  setDeg(pose, "RightUpperArm", 32 * d, 0, 26 * d);
  setDeg(pose, "LeftLowerArm", 40 * d, 0, 0);
  setDeg(pose, "RightLowerArm", 48 * d, 0, 0);
  pose.LowerTorso.position = [0, -0.24 * d, 0];
  enforceJointLimits(pose);
  return pose;
}

/**
 * Generates standing-to-reach pose using analytical 2-bone arm IK + spine twist + weight shift.
 */
export function generateReachPose(targetWorld, rootPos, rootQuat, side = "Right") {
  const pose = createNeutralLocalPose();
  const relTarget = rotateVecQ(sub3(targetWorld, rootPos), conjQ(rootQuat));
  const twistYaw = clamp(Math.atan2(relTarget[0], -relTarget[2]) * (180 / Math.PI) * 0.45, -35, 35);
  const forwardReach = clamp((-relTarget[2] - 0.8) / 1.8, 0, 1);
  const verticalBias = clamp(relTarget[1] / 2.2, -1, 1);

  setDeg(pose, "UpperTorso", 18 * forwardReach - verticalBias * 14, twistYaw * (side === "Right" ? 1 : -1), 0);
  setDeg(pose, "Head", -12 * forwardReach + verticalBias * 20, -twistYaw * 0.3, 0);
  setDeg(pose, "LeftUpperLeg", 14 * forwardReach, 0, -6);
  setDeg(pose, "RightUpperLeg", -10 * forwardReach, 0, 6);
  setDeg(pose, "LeftLowerLeg", -18 * forwardReach, 0, 0);
  setDeg(pose, "RightLowerLeg", -14 * forwardReach, 0, 0);

  // Opposite arm counterbalances
  const offSide = side === "Right" ? "Left" : "Right";
  const offSign = offSide === "Left" ? -1 : 1;
  setDeg(pose, `${offSide}UpperArm`, -18 * forwardReach, 0, offSign * (18 + 18 * forwardReach));
  setDeg(pose, `${offSide}LowerArm`, 26, 0, 0);

  solveTwoBoneArmIK(pose, rootPos, rootQuat, side, targetWorld);
  pose.LowerTorso.position = [0, -0.1 * forwardReach, 0];
  enforceJointLimits(pose);
  return pose;
}

/**
 * Generates jump phase pose: anticipation crouch -> takeoff triple extension -> aerial -> landing cushion.
 */
export function generateJumpPhasePose(phase, airborneAction = "tuck", landingCushion = 0) {
  if (phase === "crouch") {
    return generateSquatPose(0.62);
  }
  if (phase === "takeoff") {
    const pose = createNeutralLocalPose();
    setDeg(pose, "UpperTorso", -10, 0, 0);
    setDeg(pose, "Head", 6, 0, 0);
    setDeg(pose, "LeftUpperLeg", -14, 0, -4);
    setDeg(pose, "RightUpperLeg", -14, 0, 4);
    setDeg(pose, "LeftLowerLeg", -4, 0, 0);
    setDeg(pose, "RightLowerLeg", -4, 0, 0);
    setDeg(pose, "LeftFoot", -34, 0, 0);
    setDeg(pose, "RightFoot", -34, 0, 0);
    setDeg(pose, "LeftUpperArm", 148, 0, -14);
    setDeg(pose, "RightUpperArm", 148, 0, 14);
    setDeg(pose, "LeftLowerArm", 18, 0, 0);
    setDeg(pose, "RightLowerArm", 18, 0, 0);
    return pose;
  }
  if (phase === "land") {
    return generateSquatPose(clamp(0.2 + landingCushion * 0.72, 0.15, 0.92));
  }
  return buildAerialPosturePose(airborneAction, 0.95);
}

/* ==========================================================================
   Physics-Aware Transition Blender (Inertializer — Zero Snapping!)
   ========================================================================== */

/**
 * Maintains per-joint rotational & root positional inertial decay offsets so switching
 * between ANY two procedural actions preserves linear & angular velocity smoothly.
 */
export class PhysicsInertializer {
  constructor(halfLifeSec = 0.12) {
    this.halfLifeSec = Math.max(0.03, halfLifeSec);
    this.posOffset = [0, 0, 0];
    this.posVel = [0, 0, 0];
    this.rotOffset = {};
    this.rotVel = {};
    for (const name of R15_PART_NAMES) {
      this.rotOffset[name] = [0, 0, 0];
      this.rotVel[name] = [0, 0, 0];
    }
    this.lastTargetPose = null;
    this.lastRootVel = [0, 0, 0];
  }

  /**
   * Call on the exact frame an action changes (or is interrupted!).
   * Captures current pose/velocity discontinuity as an inertial offset that decays to zero.
   */
  transition(currentPose, newTargetPose, currentPosOffset = [0, 0, 0], currentVel = [0, 0, 0], newTargetVel = [0, 0, 0]) {
    this.posOffset = sub3(currentPosOffset, newTargetPose?.LowerTorso?.position || [0, 0, 0]);
    this.posVel = sub3(currentVel, newTargetVel);
    for (const name of R15_PART_NAMES) {
      if (name === "HumanoidRootPart") continue;
      const curQ = currentPose?.[name]?.quaternion || [0, 0, 0, 1];
      const nxtQ = newTargetPose?.[name]?.quaternion || [0, 0, 0, 1];
      this.rotOffset[name] = logMapDiffQ(nxtQ, curQ);
      this.rotVel[name] = [0, 0, 0];
    }
    this.lastTargetPose = newTargetPose;
  }

  /**
   * Critically damped exponential decay update (exact analytical solution — unconditionally stable!).
   */
  update(targetPose, dt) {
    const d = (2 * Math.LN2) / this.halfLifeSec;
    const e = Math.exp(-d * dt);
    const out = createNeutralLocalPose();

    // Exact critically-damped decay for root position offset
    const x0 = this.posOffset;
    const v0 = this.posVel;
    const j1 = add3(v0, scale3(x0, d));
    this.posOffset = scale3(addScaled3(x0, j1, dt), e);
    this.posVel = scale3(sub3(v0, scale3(j1, d * dt)), e);

    const tgtRootP = targetPose?.LowerTorso?.position || [0, 0, 0];
    out.LowerTorso.position = add3(tgtRootP, this.posOffset);
    out.LowerTorso.quaternion = targetPose?.LowerTorso?.quaternion || [0, 0, 0, 1];

    // Exact critically-damped decay for every joint quaternion offset
    for (const name of R15_PART_NAMES) {
      if (name === "HumanoidRootPart" || name === "LowerTorso") continue;
      const r0 = this.rotOffset[name];
      const w0 = this.rotVel[name];
      const j = add3(w0, scale3(r0, d));
      const nextR = scale3(addScaled3(r0, j, dt), e);
      const nextW = scale3(sub3(w0, scale3(j, d * dt)), e);
      this.rotOffset[name] = nextR;
      this.rotVel[name] = nextW;

      const tgtQ = targetPose?.[name]?.quaternion || [0, 0, 0, 1];
      out[name].quaternion = len3(nextR) > 1e-5 ? mulQ(expMapQ(nextR), tgtQ) : [...tgtQ];
    }

    this.lastTargetPose = targetPose;
    return out;
  }
}

export { smoothstep };

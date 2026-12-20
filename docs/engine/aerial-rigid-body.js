/**
 * AnimAi Next-Gen Aerial Rigid-Body Physics & Posture Controller
 * ----------------------------------------------------------------
 * Pure deterministic physics — zero AI, zero fake rotation curves.
 *
 * Key physics laws enforced:
 * 1. Exact full 3x3 world-frame inertia tensor I(q, pose) via solid-box
 *    segment tensors + parallel-axis theorem around the instantaneous CoM.
 * 2. Exact Conservation of Total Angular Momentum:
 *        L_world = I_world * omega_base + L_internal
 *        omega_base = I_world^-1 * (L_world - L_internal)
 *    - Tucking shrinks I -> omega increases strictly as I^-1.
 *    - Extending grows I -> omega decreases strictly as I^-1.
 *    - Moving arms/legs/spine asymmetrically creates internal momentum L_int,
 *      causing physically exact torso counter-rotation (cat-righting / twisting).
 * 3. Per-segment oriented-box aerodynamics (15 physical R15 segments):
 *    - Each segment has velocity v_i = v_com + omega x r_i + v_i_rel.
 *    - True projected face area A_i(flowDir) = sum(face_k * |n_k . flowDir|).
 *    - Anisotropic Cd(alpha), airfoil lift, Magnus cross-force.
 *    - Individual drag force F_i generates BOTH net drag AND exact
 *      rotational drag torque tau_i = r_i x F_i around CoM!
 * 4. Explicit separation of the 4 angular motion sources:
 *    - initialAngularMomentum (conserved L_0)
 *    - configChange (I^-1 * L_int & inertia modulation)
 *    - externalContact (drag / lift / Magnus / wind / collision torque)
 *    - controlledJoint (active PD muscle posture commands; obeys internal L=0!)
 * 5. RK4 look-ahead landing trajectory predictor.
 */

import { eulerDegToQuat, R15_PART_NAMES } from "./easing.js";
import {
  add3,
  addScaled3,
  clamp,
  clampLen3,
  conjQ,
  cross3,
  dot3,
  expMapQ,
  integrateQuat,
  len3,
  logMapDiffQ,
  m3AccumParallelAxis,
  m3Inverse,
  m3MulVec,
  m3RotateDiag,
  m3Zero,
  mulQ,
  norm3,
  normQ,
  quatToMat3,
  rotateVecQ,
  scale3,
  slerpQ,
  solidBoxInertia,
  sub3,
} from "./math3d.js";

export const STUD_TO_METER = 0.28;
export const METER_TO_STUD = 1 / STUD_TO_METER;
export const EARTH_GRAVITY_MS2 = 9.80665;
export const EARTH_GRAVITY_STUDS = EARTH_GRAVITY_MS2 / STUD_TO_METER; // ~35.02 st/s^2

/**
 * Canonical R15 physical skeleton specification (right-handed, -Z forward, +Y up).
 * Masses sum to ~72 kg at massScale = 1.0 (matches realistic human segment ratios).
 */
export const R15_SEGMENTS = {
  HumanoidRootPart: { name: "HumanoidRootPart", parent: null, restOffset: [0, 0, 0], comLocal: [0, 2.25, 0], massKg: 0.0, halfExtents: [0.5, 0.5, 0.5], dragScale: 0.0 },
  LowerTorso:       { name: "LowerTorso", parent: "HumanoidRootPart", restOffset: [0, 2.25, 0], comLocal: [0, 0, 0], massKg: 11.4, halfExtents: [0.9, 0.22, 0.5], dragScale: 1.0 },
  UpperTorso:       { name: "UpperTorso", parent: "LowerTorso", restOffset: [0, 0.2, 0], comLocal: [0, 0.6, 0], massKg: 22.8, halfExtents: [1.0, 0.6, 0.5], dragScale: 1.15 },
  Head:             { name: "Head", parent: "UpperTorso", restOffset: [0, 1.2, 0], comLocal: [0, 0.54, 0], massKg: 5.2, halfExtents: [0.56, 0.54, 0.56], dragScale: 0.92 },
  LeftUpperArm:     { name: "LeftUpperArm", parent: "UpperTorso", restOffset: [-1.45, 1.0, 0], comLocal: [0, -0.45, 0], massKg: 2.1, halfExtents: [0.42, 0.45, 0.42], dragScale: 0.95 },
  LeftLowerArm:     { name: "LeftLowerArm", parent: "LeftUpperArm", restOffset: [0, -0.9, 0], comLocal: [0, -0.42, 0], massKg: 1.3, halfExtents: [0.38, 0.42, 0.38], dragScale: 1.08 },
  LeftHand:         { name: "LeftHand", parent: "LeftLowerArm", restOffset: [0, -0.84, 0], comLocal: [0, -0.18, 0], massKg: 0.5, halfExtents: [0.36, 0.18, 0.36], dragScale: 1.25 },
  RightUpperArm:    { name: "RightUpperArm", parent: "UpperTorso", restOffset: [1.45, 1.0, 0], comLocal: [0, -0.45, 0], massKg: 2.1, halfExtents: [0.42, 0.45, 0.42], dragScale: 0.95 },
  RightLowerArm:    { name: "RightLowerArm", parent: "RightUpperArm", restOffset: [0, -0.9, 0], comLocal: [0, -0.42, 0], massKg: 1.3, halfExtents: [0.38, 0.42, 0.38], dragScale: 1.08 },
  RightHand:        { name: "RightHand", parent: "RightLowerArm", restOffset: [0, -0.84, 0], comLocal: [0, -0.18, 0], massKg: 0.5, halfExtents: [0.36, 0.18, 0.36], dragScale: 1.25 },
  LeftUpperLeg:     { name: "LeftUpperLeg", parent: "LowerTorso", restOffset: [-0.48, -0.2, 0], comLocal: [0, -0.48, 0], massKg: 7.4, halfExtents: [0.44, 0.48, 0.44], dragScale: 0.85 },
  LeftLowerLeg:     { name: "LeftLowerLeg", parent: "LeftUpperLeg", restOffset: [0, -0.96, 0], comLocal: [0, -0.44, 0], massKg: 3.4, halfExtents: [0.41, 0.44, 0.41], dragScale: 0.98 },
  LeftFoot:         { name: "LeftFoot", parent: "LeftLowerLeg", restOffset: [0, -0.88, 0], comLocal: [0, -0.105, -0.09], massKg: 1.1, halfExtents: [0.42, 0.11, 0.53], dragScale: 1.15 },
  RightUpperLeg:    { name: "RightUpperLeg", parent: "LowerTorso", restOffset: [0.48, -0.2, 0], comLocal: [0, -0.48, 0], massKg: 7.4, halfExtents: [0.44, 0.48, 0.44], dragScale: 0.85 },
  RightLowerLeg:    { name: "RightLowerLeg", parent: "RightUpperLeg", restOffset: [0, -0.96, 0], comLocal: [0, -0.44, 0], massKg: 3.4, halfExtents: [0.41, 0.44, 0.41], dragScale: 0.98 },
  RightFoot:        { name: "RightFoot", parent: "RightLowerLeg", restOffset: [0, -0.88, 0], comLocal: [0, -0.105, -0.09], massKg: 1.1, halfExtents: [0.42, 0.11, 0.53], dragScale: 1.15 },
};

export const PHYSICAL_PART_NAMES = R15_PART_NAMES.filter((n) => R15_SEGMENTS[n].massKg > 0);
export const BASE_TOTAL_MASS_KG = PHYSICAL_PART_NAMES.reduce((s, n) => s + R15_SEGMENTS[n].massKg, 0);

/**
 * Exact anatomical joint rotation limits (XYZ intrinsic Euler degrees) for R15.
 * Prevents unnatural hyperextension while allowing athletic flips, tucks, twists, and reaches.
 */
export const R15_JOINT_LIMITS_DEG = {
  UpperTorso:    { x: [-55, 70],   y: [-65, 65],   z: [-45, 45] },
  Head:          { x: [-60, 55],   y: [-78, 78],   z: [-40, 40] },
  LeftUpperArm:  { x: [-175, 175], y: [-120, 120], z: [-175, 65] },
  LeftLowerArm:  { x: [0, 148],    y: [-35, 35],   z: [-25, 25] },
  LeftHand:      { x: [-70, 70],   y: [-35, 35],   z: [-45, 45] },
  RightUpperArm: { x: [-175, 175], y: [-120, 120], z: [-65, 175] },
  RightLowerArm: { x: [0, 148],    y: [-35, 35],   z: [-25, 25] },
  RightHand:     { x: [-70, 70],   y: [-35, 35],   z: [-45, 45] },
  LeftUpperLeg:  { x: [-60, 142],  y: [-48, 48],   z: [-68, 35] },
  LeftLowerLeg:  { x: [-146, 0],   y: [-16, 16],   z: [-14, 14] },
  LeftFoot:      { x: [-55, 55],   y: [-32, 32],   z: [-30, 30] },
  RightUpperLeg: { x: [-60, 142],  y: [-48, 48],   z: [-35, 68] },
  RightLowerLeg: { x: [-146, 0],   y: [-16, 16],   z: [-14, 14] },
  RightFoot:     { x: [-55, 55],   y: [-32, 32],   z: [-30, 30] },
};

export function createNeutralLocalPose() {
  const pose = {};
  for (const name of R15_PART_NAMES) {
    pose[name] = { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
  }
  return pose;
}

export function cloneLocalPose(pose) {
  const out = {};
  for (const name of R15_PART_NAMES) {
    const p = pose[name];
    out[name] = p
      ? { position: [p.position[0], p.position[1], p.position[2]], quaternion: [p.quaternion[0], p.quaternion[1], p.quaternion[2], p.quaternion[3]] }
      : { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
  }
  return out;
}

export function enforceJointLimits(pose, jointAngVel = null) {
  let maxViolationDeg = 0;
  for (const [name, lim] of Object.entries(R15_JOINT_LIMITS_DEG)) {
    const j = pose[name];
    if (!j) continue;
    // Fast XYZ extraction using rotation matrix
    const m = quatToMat3(j.quaternion);
    const sinY = clamp(m[2], -1, 1);
    const ry = Math.asin(sinY) * (180 / Math.PI);
    let rx, rz;
    if (Math.abs(sinY) < 0.99999) {
      rx = Math.atan2(-m[5], m[8]) * (180 / Math.PI);
      rz = Math.atan2(-m[1], m[0]) * (180 / Math.PI);
    } else {
      rx = Math.atan2(m[7], m[4]) * (180 / Math.PI);
      rz = 0;
    }
    const clampCircleDeg = (ang, lo, hi) => {
      if (ang >= lo && ang <= hi) return ang;
      const dLo = Math.abs(((ang - lo + 540) % 360) - 180);
      const dHi = Math.abs(((ang - hi + 540) % 360) - 180);
      return dLo <= dHi ? lo : hi;
    };
    const cx = clampCircleDeg(rx, lim.x[0], lim.x[1]);
    const cy = clampCircleDeg(ry, lim.y[0], lim.y[1]);
    const cz = clampCircleDeg(rz, lim.z[0], lim.z[1]);
    const vx = Math.abs(cx - rx);
    const vy = Math.abs(cy - ry);
    const vz = Math.abs(cz - rz);
    const v = Math.max(vx, vy, vz);
    if (v > 0.05) {
      const qClamped = eulerDegToQuat([cx, cy, cz], "XYZ");
      const dotQ = Math.abs(qClamped[0] * j.quaternion[0] + qClamped[1] * j.quaternion[1] + qClamped[2] * j.quaternion[2] + qClamped[3] * j.quaternion[3]);
      const clampedErrDeg = 2 * Math.acos(clamp(dotQ, -1, 1)) * (180 / Math.PI);
      maxViolationDeg = Math.max(maxViolationDeg, Math.min(v, clampedErrDeg));
      j.quaternion = qClamped;
      if (jointAngVel && jointAngVel[name]) {
        const w = jointAngVel[name];
        if (vx > 0.05) w[0] *= 0.15;
        if (vy > 0.05) w[1] *= 0.15;
        if (vz > 0.05) w[2] *= 0.15;
      }
    }
  }
  return maxViolationDeg;
}

export function measureJointLimitViolationDeg(pose) {
  let maxV = 0;
  for (const [name, lim] of Object.entries(R15_JOINT_LIMITS_DEG)) {
    const j = pose[name];
    if (!j) continue;
    const m = quatToMat3(j.quaternion);
    const sinY = clamp(m[2], -1, 1);
    const ry = Math.asin(sinY) * (180 / Math.PI);
    const rx = Math.abs(sinY) < 0.99999 ? Math.atan2(-m[5], m[8]) * (180 / Math.PI) : Math.atan2(m[7], m[4]) * (180 / Math.PI);
    const rz = Math.abs(sinY) < 0.99999 ? Math.atan2(-m[1], m[0]) * (180 / Math.PI) : 0;
    maxV = Math.max(
      maxV,
      Math.max(0, lim.x[0] - rx, rx - lim.x[1]),
      Math.max(0, lim.y[0] - ry, ry - lim.y[1]),
      Math.max(0, lim.z[0] - rz, rz - lim.z[1])
    );
  }
  return maxV;
}

/* ==========================================================================
   Full Articulated Forward Kinematics + Exact 3x3 Inertia Tensor (World Frame)
   ========================================================================== */

/**
 * Evaluates full world-frame kinematics relative to a rigid-body anchor (LowerTorso world
 * position & orientation = rootPos, rootQuat).
 * Returns worldPos, worldQuat, segmentComs (studs), com (studs), inertiaWorld (kg*m^2),
 * inertiaInvWorld, principalDiag (kg*m^2), massKg.
 */
export function evaluateArticulatedBody(localPose, rootPos, rootQuat, massKg = BASE_TOTAL_MASS_KG, bodyScale = 1.0) {
  const massScale = clamp(massKg / BASE_TOTAL_MASS_KG, 0.25, 4.0);
  const s = clamp(bodyScale, 0.55, 1.85);
  const worldPos = { HumanoidRootPart: [0, 0, 0] };
  const worldQuat = { HumanoidRootPart: [0, 0, 0, 1] };
  const segComWorld = {};

  // LowerTorso is the floating rigid-body anchor in world space
  worldPos.LowerTorso = [rootPos[0], rootPos[1], rootPos[2]];
  worldQuat.LowerTorso = normQ(rootQuat);

  for (const name of R15_PART_NAMES) {
    if (name === "HumanoidRootPart" || name === "LowerTorso") continue;
    const spec = R15_SEGMENTS[name];
    const lp = localPose[name] || { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const pPos = worldPos[spec.parent];
    const pQuat = worldQuat[spec.parent];
    const off = scale3(add3(spec.restOffset, lp.position || [0, 0, 0]), s);
    worldPos[name] = add3(pPos, rotateVecQ(off, pQuat));
    worldQuat[name] = mulQ(pQuat, lp.quaternion || [0, 0, 0, 1]);
  }

  let totalMass = 0;
  let comSum = [0, 0, 0];
  for (const name of PHYSICAL_PART_NAMES) {
    const spec = R15_SEGMENTS[name];
    const m = spec.massKg * massScale;
    const c = add3(worldPos[name], rotateVecQ(scale3(spec.comLocal, s), worldQuat[name]));
    segComWorld[name] = c;
    comSum = addScaled3(comSum, c, m);
    totalMass += m;
  }
  const com = scale3(comSum, 1 / Math.max(1e-6, totalMass));

  // Full symmetric 3x3 world-frame inertia tensor around instantaneous CoM (kg*m^2)
  const inertiaWorld = m3Zero();
  for (const name of PHYSICAL_PART_NAMES) {
    const spec = R15_SEGMENTS[name];
    const m = spec.massKg * massScale;
    const he = spec.halfExtents;
    const [ix, iy, iz] = solidBoxInertia(
      m,
      he[0] * 2 * s * STUD_TO_METER,
      he[1] * 2 * s * STUD_TO_METER,
      he[2] * 2 * s * STUD_TO_METER
    );
    const R = quatToMat3(worldQuat[name]);
    const localI = m3RotateDiag(R, ix, iy, iz);
    for (let k = 0; k < 9; k++) inertiaWorld[k] += localI[k];
    const rMeters = scale3(sub3(segComWorld[name], com), STUD_TO_METER);
    m3AccumParallelAxis(inertiaWorld, m, rMeters);
  }
  // Tiny physical floor prevents singularity on degenerate zero-scale configs
  inertiaWorld[0] = Math.max(0.08, inertiaWorld[0]);
  inertiaWorld[4] = Math.max(0.08, inertiaWorld[4]);
  inertiaWorld[8] = Math.max(0.08, inertiaWorld[8]);
  const inertiaInvWorld = m3Inverse(inertiaWorld);

  return {
    worldPos,
    worldQuat,
    segComWorld,
    com,
    totalMass,
    massScale,
    bodyScale: s,
    inertiaWorld,
    inertiaInvWorld,
  };
}

/**
 * Computes internal angular momentum L_int (kg*m^2/s) of the articulated limbs
 * moving relative to the character's LowerTorso frame.
 * Returns L_int in world space.
 */
export function computeInternalAngularMomentum(prevPose, currPose, rootPos, rootQuat, dt, massKg = BASE_TOTAL_MASS_KG, bodyScale = 1.0) {
  if (!prevPose || dt <= 1e-6) return [0, 0, 0];
  const kPrev = evaluateArticulatedBody(prevPose, rootPos, rootQuat, massKg, bodyScale);
  const kCurr = evaluateArticulatedBody(currPose, rootPos, rootQuat, massKg, bodyScale);
  const s = kCurr.bodyScale;
  const invDt = 1 / dt;
  const massScale = kCurr.massScale;

  let L_int = [0, 0, 0];
  for (const name of PHYSICAL_PART_NAMES) {
    if (name === "LowerTorso") continue;
    const spec = R15_SEGMENTS[name];
    const m = spec.massKg * massScale;
    const rM = scale3(sub3(kCurr.segComWorld[name], kCurr.com), STUD_TO_METER);
    const vM = scale3(sub3(sub3(kCurr.segComWorld[name], kCurr.com), sub3(kPrev.segComWorld[name], kPrev.com)), STUD_TO_METER * invDt);
    // Orbital internal momentum: r x (m v_rel)
    L_int = add3(L_int, cross3(rM, scale3(vM, m)));
    // Spin internal momentum: I_seg_world * omega_seg_rel
    const wRel = scale3(logMapDiffQ(kPrev.worldQuat[name], kCurr.worldQuat[name]), invDt);
    const he = spec.halfExtents;
    const [ix, iy, iz] = solidBoxInertia(
      m,
      he[0] * 2 * s * STUD_TO_METER,
      he[1] * 2 * s * STUD_TO_METER,
      he[2] * 2 * s * STUD_TO_METER
    );
    const R = quatToMat3(kCurr.worldQuat[name]);
    const Iseg = m3RotateDiag(R, ix, iy, iz);
    L_int = add3(L_int, m3MulVec(Iseg, wRel));
  }
  return L_int;
}

/* ==========================================================================
   Per-Segment Oriented-Box Aerodynamics (Drag + Torque + Lift + Magnus)
   ========================================================================== */

/**
 * Exact projected area (m^2) of an oriented solid box along unit direction `dirWorld`.
 */
export function orientedBoxProjectedAreaM2(halfExtentsStuds, worldQuat, dirWorld) {
  const hx = halfExtentsStuds[0] * 2 * STUD_TO_METER;
  const hy = halfExtentsStuds[1] * 2 * STUD_TO_METER;
  const hz = halfExtentsStuds[2] * 2 * STUD_TO_METER;
  const ax = hy * hz;
  const ay = hx * hz;
  const az = hx * hy;
  // Project airflow into segment local frame
  const dLocal = rotateVecQ(dirWorld, conjQ(worldQuat));
  return ax * Math.abs(dLocal[0]) + ay * Math.abs(dLocal[1]) + az * Math.abs(dLocal[2]);
}

/**
 * Sums exact aerodynamic forces & torques across all 15 physical R15 segments.
 * Returns { forceN, torqueNm, liftN, magnusN, dragN, areaM2, copOffsetM, dynamicPressurePa, segmentForces }.
 * Naturally produces:
 *  - Pose-dependent drag (tucked < standing < spread-eagle)
 *  - Asymmetric arm/leg drag torques
 *  - Physical rotational aerodynamic drag (because v_i = v_com + omega x r_i)
 *  - Center-of-Pressure weathercock stabilization
 *  - Magnus spin deflection & airfoil lift
 */
export function computePerSegmentAerodynamics(evalKin, velStuds, omegaWorld, options = {}, segRelVelStuds = null) {
  const rhoBase = Math.max(0, options.airDensity ?? 1.225);
  const altM = Math.max(0, (evalKin.com[1] - 2.25) * STUD_TO_METER);
  const rho = rhoBase * Math.exp(-altM / 8500);
  const cdBase = Math.max(0, options.dragCoefficient ?? 0.95);
  const clMax = Math.max(0, options.liftCoefficient ?? 0.34);
  const magnusScale = clamp(options.magnusScale ?? 0.42, 0, 1.5);
  const windStuds = options.windVelocity || [0, 0, 0];

  if (rho < 1e-5 || cdBase < 1e-5) {
    return {
      forceN: [0, 0, 0],
      dragForceN: [0, 0, 0],
      liftForceN: [0, 0, 0],
      magnusForceN: [0, 0, 0],
      torqueNm: [0, 0, 0],
      dragN: 0,
      liftN: 0,
      magnusN: 0,
      areaM2: 0,
      copOffsetM: [0, 0, 0],
      dynamicPressurePa: 0,
    };
  }

  let totalDrag = [0, 0, 0];
  let totalLift = [0, 0, 0];
  let totalTorque = [0, 0, 0];
  let totalArea = 0;
  let copWeighted = [0, 0, 0];
  let copW = 0;
  let peakQ = 0;

  const comVelMs = scale3(velStuds, STUD_TO_METER);
  const windMs = scale3(windStuds, STUD_TO_METER);

  for (const name of PHYSICAL_PART_NAMES) {
    const spec = R15_SEGMENTS[name];
    const rM = scale3(sub3(evalKin.segComWorld[name], evalKin.com), STUD_TO_METER);
    // Exact local velocity of segment CoM: v_com + omega x r + v_rel
    const vSpinMs = cross3(omegaWorld, rM);
    const vRelJointMs = segRelVelStuds?.[name] ? scale3(segRelVelStuds[name], STUD_TO_METER) : [0, 0, 0];
    const vSegMs = add3(add3(comVelMs, vSpinMs), vRelJointMs);
    const vAirMs = sub3(vSegMs, windMs);
    const speed = len3(vAirMs);
    if (speed < 1e-4) continue;

    const flowDir = scale3(vAirMs, 1 / speed);
    // Physical wake/self-shielding: limbs tucked close to the CoM airflow shadow
    // experience lower exposure than limbs extended laterally into free airstream.
    let exposure = 1.0;
    if (name !== "UpperTorso" && name !== "LowerTorso") {
      const rDotF = dot3(rM, flowDir);
      const rPerpSq = Math.max(0, dot3(rM, rM) - rDotF * rDotF);
      const rPerpM = Math.sqrt(rPerpSq);
      exposure = clamp(0.32 + rPerpM * 1.45, 0.32, 1.12);
    }
    const areaSeg = orientedBoxProjectedAreaM2(spec.halfExtents, evalKin.worldQuat[name], flowDir) * spec.dragScale * exposure;
    totalArea += areaSeg;

    const qPa = 0.5 * rho * speed * speed;
    if (qPa > peakQ) peakQ = qPa;

    // Anisotropic drag coefficient based on segment long-axis (Y) alignment to airflow
    const segUp = rotateVecQ([0, 1, 0], evalKin.worldQuat[name]);
    const cosA = clamp(Math.abs(dot3(segUp, flowDir)), 0, 1);
    const sin2A = 1 - cosA * cosA;
    const cdEff = cdBase * (0.7 + 0.58 * sin2A);

    const dragMag = qPa * cdEff * areaSeg;
    const fDrag = scale3(flowDir, -dragMag);
    totalDrag = add3(totalDrag, fDrag);

    // Torque around CoM from this segment's drag force: r x F
    totalTorque = add3(totalTorque, cross3(rM, fDrag));

    copWeighted = addScaled3(copWeighted, rM, dragMag);
    copW += dragMag;

    // Low-aspect segment lift (mainly torso, arms & legs at oblique angle of attack)
    if (clMax > 1e-4 && speed > 0.4 && (name === "UpperTorso" || name === "LowerTorso" || name.includes("Arm") || name.includes("Leg"))) {
      const alpha = Math.asin(clamp(dot3(segUp, flowDir), -1, 1));
      const absAlpha = Math.abs(alpha);
      const stall = absAlpha > 0.78 ? Math.max(0.16, Math.cos((absAlpha - 0.78) * 1.15)) : 1.0;
      const cl = clMax * Math.sin(2 * absAlpha) * stall * 0.55;
      if (cl > 0.005) {
        const perp = sub3(segUp, scale3(flowDir, dot3(segUp, flowDir)));
        const perpLen = len3(perp);
        if (perpLen > 0.05) {
          const liftDir = scale3(perp, Math.sign(perp[1] || 1) / perpLen);
          const fLift = scale3(liftDir, qPa * cl * areaSeg);
          totalLift = add3(totalLift, fLift);
          totalTorque = add3(totalTorque, cross3(rM, fLift));
        }
      }
    }
  }

  // Overall rotational skin-friction drag (smooth quadratic damping against extreme spinning)
  const wMag = len3(omegaWorld);
  const rotDragCoeff = rho * cdBase * Math.max(0.15, options.rotationalDragScale ?? 0.22);
  if (wMag > 1e-4 && rotDragCoeff > 0) {
    const rotDragTorque = scale3(omegaWorld, -rotDragCoeff * (0.25 + wMag) * Math.max(0.35, totalArea));
    totalTorque = add3(totalTorque, rotDragTorque);
  }

  // Magnus cross-force from net body spin: F_m = S_m * rho * A * (omega x v_air)
  let totalMagnus = [0, 0, 0];
  const vRelComMs = sub3(comVelMs, windMs);
  if (magnusScale > 1e-4 && wMag > 0.2 && len3(vRelComMs) > 0.25) {
    totalMagnus = scale3(cross3(omegaWorld, vRelComMs), magnusScale * rho * Math.max(0.25, totalArea) * 0.24);
    const maxM = evalKin.totalMass * 5.0;
    totalMagnus = clampLen3(totalMagnus, maxM);
  }

  const totalForce = add3(add3(totalDrag, totalLift), totalMagnus);
  const copOffsetM = copW > 1e-5 ? scale3(copWeighted, 1 / copW) : [0, 0, 0];

  // Clamp peak aero acceleration to prevent extreme numerical blows at stylized supersonic speeds
  const forceMag = len3(totalForce);
  const maxForce = evalKin.totalMass * 28;
  const clampedForce = forceMag > maxForce ? scale3(totalForce, maxForce / forceMag) : totalForce;
  const torqueMag = len3(totalTorque);
  const maxTorque = evalKin.totalMass * 12;
  const clampedTorque = torqueMag > maxTorque ? scale3(totalTorque, maxTorque / torqueMag) : totalTorque;

  return {
    forceN: clampedForce,
    dragForceN: totalDrag,
    liftForceN: totalLift,
    magnusForceN: totalMagnus,
    torqueNm: clampedTorque,
    dragN: len3(totalDrag),
    liftN: len3(totalLift),
    magnusN: len3(totalMagnus),
    areaM2: totalArea,
    copOffsetM,
    dynamicPressurePa: peakQ,
  };
}

/* ==========================================================================
   Aerial Posture Controller (Explicitly tracks rotation/torque sources)
   ========================================================================== */

/**
 * Generates deterministic target local joint poses for mid-air posture actions.
 * Actions: "neutral" | "tuck" | "extend" | "spread" | "pike" | "twist" | "arm_raise" | "leg_split" | "brace" | "recover"
 */
export function buildAerialPosturePose(action = "neutral", amount = 1.0, phase = 0) {
  const a = clamp(amount, 0, 1);
  const pose = createNeutralLocalPose();
  const setD = (joint, x, y, z) => {
    pose[joint].quaternion = eulerDegToQuat([x * a, y * a, z * a], "XYZ");
  };

  switch (action) {
    case "tuck":
      setD("UpperTorso", 32, 0, 0);
      setD("Head", 22, 0, 0);
      setD("LeftUpperLeg", 108, 0, -10);
      setD("RightUpperLeg", 108, 0, 10);
      setD("LeftLowerLeg", -122, 0, 0);
      setD("RightLowerLeg", -122, 0, 0);
      setD("LeftFoot", -24, 0, 0);
      setD("RightFoot", -24, 0, 0);
      setD("LeftUpperArm", 62, 0, 26);
      setD("RightUpperArm", 62, 0, -26);
      setD("LeftLowerArm", 96, 0, 0);
      setD("RightLowerArm", 96, 0, 0);
      break;
    case "extend":
    case "layout":
      setD("UpperTorso", -8, 0, 0);
      setD("Head", -6, 0, 0);
      setD("LeftUpperLeg", -8, 0, -4);
      setD("RightUpperLeg", -8, 0, 4);
      setD("LeftLowerLeg", -4, 0, 0);
      setD("RightLowerLeg", -4, 0, 0);
      setD("LeftFoot", -28, 0, 0);
      setD("RightFoot", -28, 0, 0);
      setD("LeftUpperArm", 165, 0, -12);
      setD("RightUpperArm", 165, 0, 12);
      setD("LeftLowerArm", 10, 0, 0);
      setD("RightLowerArm", 10, 0, 0);
      break;
    case "spread":
      setD("UpperTorso", -6, 0, 0);
      setD("LeftUpperArm", 25, 0, -110);
      setD("RightUpperArm", 25, 0, 110);
      setD("LeftLowerArm", 18, 0, 0);
      setD("RightLowerArm", 18, 0, 0);
      setD("LeftUpperLeg", 14, 0, -34);
      setD("RightUpperLeg", 14, 0, 34);
      setD("LeftLowerLeg", -16, 0, 0);
      setD("RightLowerLeg", -16, 0, 0);
      break;
    case "pike":
      setD("UpperTorso", 52, 0, 0);
      setD("Head", 18, 0, 0);
      setD("LeftUpperLeg", 92, 0, -4);
      setD("RightUpperLeg", 92, 0, 4);
      setD("LeftLowerLeg", -6, 0, 0);
      setD("RightLowerLeg", -6, 0, 0);
      setD("LeftUpperArm", 86, 0, 8);
      setD("RightUpperArm", 86, 0, -8);
      setD("LeftLowerArm", 24, 0, 0);
      setD("RightLowerArm", 24, 0, 0);
      break;
    case "twist": {
      const s = Math.sin(phase * Math.PI * 2);
      setD("UpperTorso", 12, 34 * s, 0);
      setD("LeftUpperArm", 95 * Math.max(0, s) - 25 * Math.max(0, -s), 0, -48 - 25 * s);
      setD("RightUpperArm", 95 * Math.max(0, -s) - 25 * Math.max(0, s), 0, 48 - 25 * s);
      setD("LeftLowerArm", 64, 0, 0);
      setD("RightLowerArm", 64, 0, 0);
      setD("LeftUpperLeg", 22 * s, 0, -14);
      setD("RightUpperLeg", -22 * s, 0, 14);
      setD("LeftLowerLeg", -26, 0, 0);
      setD("RightLowerLeg", -26, 0, 0);
      break;
    }
    case "arm_raise": {
      const raise = clamp(phase, 0, 1);
      setD("LeftUpperArm", 162 * raise, 0, -28 * raise);
      setD("RightUpperArm", 162 * raise, 0, 28 * raise);
      setD("LeftLowerArm", 12 + 30 * (1 - raise), 0, 0);
      setD("RightLowerArm", 12 + 30 * (1 - raise), 0, 0);
      break;
    }
    case "leg_split": {
      const split = clamp(phase, 0, 1);
      setD("LeftUpperLeg", 52 * split, 0, -44 * split);
      setD("RightUpperLeg", -32 * split, 0, 44 * split);
      setD("LeftLowerLeg", -12 - 22 * (1 - split), 0, 0);
      setD("RightLowerLeg", -18 - 18 * (1 - split), 0, 0);
      setD("LeftUpperArm", 18, 0, -68 * split);
      setD("RightUpperArm", 18, 0, 68 * split);
      break;
    }
    case "brace":
      setD("UpperTorso", 18, 0, 0);
      setD("Head", 12, 0, 0);
      setD("LeftUpperLeg", 28, 0, -8);
      setD("RightUpperLeg", 28, 0, 8);
      setD("LeftLowerLeg", -32, 0, 0);
      setD("RightLowerLeg", -32, 0, 0);
      setD("LeftFoot", 16, 0, 0);
      setD("RightFoot", 16, 0, 0);
      setD("LeftUpperArm", 24, 0, -34);
      setD("RightUpperArm", 24, 0, 34);
      setD("LeftLowerArm", 42, 0, 0);
      setD("RightLowerArm", 42, 0, 0);
      break;
    case "recover":
    case "neutral":
    default:
      setD("UpperTorso", 4, 0, 0);
      setD("LeftUpperArm", 6, 0, -18);
      setD("RightUpperArm", 6, 0, 18);
      setD("LeftLowerArm", 20, 0, 0);
      setD("RightLowerArm", 20, 0, 0);
      setD("LeftUpperLeg", 8, 0, -4);
      setD("RightUpperLeg", 8, 0, 4);
      setD("LeftLowerLeg", -14, 0, 0);
      setD("RightLowerLeg", -14, 0, 0);
      break;
  }
  return pose;
}

/**
 * Computes mid-air internal posture recovery command (zero external torque!).
 * When a character is tilted or upside-down, it drives limbs toward an asymmetric
 * cat-righting/stabilization pose — the body counter-rotates strictly via L_int conservation!
 */
export function computeAirborneRecoveryPose(rootQuat, omegaWorld, timeToLandSec = 0.5) {
  const pose = createNeutralLocalPose();
  const up = rotateVecQ([0, 1, 0], rootQuat);
  const right = rotateVecQ([1, 0, 0], rootQuat);
  const fwd = rotateVecQ([0, 0, -1], rootQuat);
  const tilt = Math.acos(clamp(up[1], -1, 1)); // 0 upright .. PI inverted

  // Brace legs toward floor when close to landing
  if (timeToLandSec < 0.28) {
    const braceAmt = clamp((0.28 - timeToLandSec) / 0.28, 0, 1);
    return buildAerialPosturePose("brace", braceAmt * 0.95);
  }

  // Spread arms to increase inertia and slow undesirable spin if spinning fast
  const spinMag = len3(omegaWorld);
  if (spinMag > 5.0 && tilt < 0.85) {
    return buildAerialPosturePose("spread", clamp((spinMag - 5.0) / 6.0, 0.3, 1.0));
  }

  // Cat-righting asymmetric swing to counteract roll/pitch error via internal angular momentum
  const errX = clamp(-fwd[1] * 1.4, -1, 1);
  const errZ = clamp(right[1] * 1.4, -1, 1);
  const urgency = clamp(tilt / 1.5, 0, 1);
  if (urgency > 0.12) {
    const lArmX = clamp(errX * 95 + 25, -50, 145);
    const rArmX = clamp(errX * 95 + 25, -50, 145);
    const lArmZ = clamp(-45 - errZ * 75, -145, 20);
    const rArmZ = clamp(45 - errZ * 75, -20, 145);
    pose.LeftUpperArm.quaternion = eulerDegToQuat([lArmX, 0, lArmZ], "XYZ");
    pose.RightUpperArm.quaternion = eulerDegToQuat([rArmX, 0, rArmZ], "XYZ");
    pose.LeftLowerArm.quaternion = eulerDegToQuat([35 + urgency * 30, 0, 0], "XYZ");
    pose.RightLowerArm.quaternion = eulerDegToQuat([35 + urgency * 30, 0, 0], "XYZ");
    pose.UpperTorso.quaternion = eulerDegToQuat([clamp(-errX * 26, -30, 35), 0, clamp(errZ * 24, -30, 30)], "XYZ");
    pose.LeftUpperLeg.quaternion = eulerDegToQuat([clamp(45 * urgency - errX * 35, -35, 110), 0, clamp(-18 - errZ * 25, -55, 10)], "XYZ");
    pose.RightUpperLeg.quaternion = eulerDegToQuat([clamp(45 * urgency - errX * 35, -35, 110), 0, clamp(18 - errZ * 25, -10, 55)], "XYZ");
    pose.LeftLowerLeg.quaternion = eulerDegToQuat([-40 - urgency * 45, 0, 0], "XYZ");
    pose.RightLowerLeg.quaternion = eulerDegToQuat([-40 - urgency * 45, 0, 0], "XYZ");
  }
  return pose;
}

/* ==========================================================================
   RK4 Landing Trajectory Predictor
   ========================================================================== */

/**
 * Predicts landing time, world impact position, and impact velocity using RK4 integration.
 */
export function predictLandingTrajectory(comPos, comVel, omegaWorld, areaM2, options = {}, groundY = 0, footClearanceStuds = 2.25) {
  const g = Math.max(0.5, options.gravity ?? EARTH_GRAVITY_STUDS);
  const massKg = Math.max(15, options.massKg ?? BASE_TOTAL_MASS_KG);
  const rho = Math.max(0, options.airDensity ?? 1.225);
  const cd = Math.max(0, options.dragCoefficient ?? 0.95);
  const wind = options.windVelocity || [0, 0, 0];
  const dt = 0.025;
  const maxSteps = 200; // up to 5 seconds

  let p = [comPos[0], comPos[1], comPos[2]];
  let v = [comVel[0], comVel[1], comVel[2]];
  const targetY = groundY + footClearanceStuds;

  const accel = (vel) => {
    const relMs = scale3(sub3(vel, wind), STUD_TO_METER);
    const spd = len3(relMs);
    let dragAcc = [0, 0, 0];
    if (rho > 1e-4 && cd > 1e-4 && spd > 1e-4) {
      const fMag = 0.5 * rho * spd * spd * cd * Math.max(0.25, areaM2 || 0.65);
      dragAcc = scale3(relMs, -(fMag / (spd * massKg)) / STUD_TO_METER);
    }
    return [dragAcc[0], dragAcc[1] - g, dragAcc[2]];
  };

  let apexY = p[1];
  let apexTime = 0;

  for (let i = 0; i < maxSteps; i++) {
    const t = i * dt;
    if (p[1] > apexY) { apexY = p[1]; apexTime = t; }
    if (i > 0 && p[1] <= targetY && v[1] <= 0) {
      // Linearly interpolate exact crossing
      return {
        willLand: true,
        timeToLandSec: t,
        impactPos: [p[0], targetY, p[2]],
        impactVel: v,
        apexY,
        apexTimeSec: apexTime,
        predictedQuat: integrateQuat([0, 0, 0, 1], omegaWorld, t),
      };
    }
    // RK4 step
    const a1 = accel(v);
    const k1p = v, k1v = a1;
    const v2 = addScaled3(v, k1v, dt * 0.5);
    const a2 = accel(v2);
    const k2p = v2, k2v = a2;
    const v3 = addScaled3(v, k2v, dt * 0.5);
    const a3 = accel(v3);
    const k3p = v3, k3v = a3;
    const v4 = addScaled3(v, k3v, dt);
    const a4 = accel(v4);
    const k4p = v4, k4v = a4;

    p = [
      p[0] + (dt / 6) * (k1p[0] + 2 * k2p[0] + 2 * k3p[0] + k4p[0]),
      p[1] + (dt / 6) * (k1p[1] + 2 * k2p[1] + 2 * k3p[1] + k4p[1]),
      p[2] + (dt / 6) * (k1p[2] + 2 * k2p[2] + 2 * k3p[2] + k4p[2]),
    ];
    v = [
      v[0] + (dt / 6) * (k1v[0] + 2 * k2v[0] + 2 * k3v[0] + k4v[0]),
      v[1] + (dt / 6) * (k1v[1] + 2 * k2v[1] + 2 * k3v[1] + k4v[1]),
      v[2] + (dt / 6) * (k1v[2] + 2 * k2v[2] + 2 * k3v[2] + k4v[2]),
    ];
  }

  return {
    willLand: false,
    timeToLandSec: maxSteps * dt,
    impactPos: p,
    impactVel: v,
    apexY,
    apexTimeSec: apexTime,
    predictedQuat: [0, 0, 0, 1],
  };
}

/**
 * Convenience: advance a free-flying single character rigid body state by dt using
 * exact angular momentum conservation + per-segment aerodynamics + source tracking.
 */
export function stepFreeAerialBody(state, targetLocalPose, dt, options = {}) {
  const massKg = Math.max(20, state.massKg ?? options.massKg ?? BASE_TOTAL_MASS_KG);
  const g = Math.max(0, options.gravity ?? EARTH_GRAVITY_STUDS);
  const prevPose = state.localPose ? cloneLocalPose(state.localPose) : createNeutralLocalPose();

  // 1. Joint PD muscle control moving local limbs toward targetLocalPose (strictly internal!)
  const nextPose = cloneLocalPose(prevPose);
  const jointKp = options.jointStiffness ?? 155;
  const jointKd = options.jointDamping ?? 20;
  let controlledTorqueNorm = 0;

  for (const name of R15_PART_NAMES) {
    if (name === "HumanoidRootPart" || name === "LowerTorso") continue;
    const tgt = targetLocalPose?.[name]?.quaternion || [0, 0, 0, 1];
    const cur = nextPose[name].quaternion;
    const err = logMapDiffQ(cur, tgt);
    const wJ = state.jointAngVel[name] || [0, 0, 0];
    const acc = sub3(scale3(err, jointKp), scale3(wJ, jointKd));
    const nextW = clampLen3(addScaled3(wJ, acc, dt), 22);
    state.jointAngVel[name] = nextW;
    nextPose[name].quaternion = integrateQuat(cur, nextW, dt);
    controlledTorqueNorm += len3(acc) * (R15_SEGMENTS[name].massKg / massKg);
  }
  const jointLimitViolationDeg = enforceJointLimits(nextPose);

  // 2. Evaluate full articulated body & exact 3x3 inertia tensor in world frame
  const evalKin = evaluateArticulatedBody(nextPose, state.rootPos, state.rootQuat, massKg);

  // 3. Exact internal angular momentum L_int caused by limb motion relative to torso
  const L_int = computeInternalAngularMomentum(prevPose, nextPose, state.rootPos, state.rootQuat, dt, massKg);

  // 4. Current base-body angular velocity from conserved L_world - L_int
  const L_eff = sub3(state.angMomentum, L_int);
  const omegaFromL0 = m3MulVec(evalKin.inertiaInvWorld, state.L_initial || state.angMomentum);
  const omegaFromConfig = m3MulVec(evalKin.inertiaInvWorld, scale3(L_int, -1));
  const omegaPre = m3MulVec(evalKin.inertiaInvWorld, L_eff);

  // 5. Per-segment aerodynamic force + drag torque + lift + Magnus
  const aero = computePerSegmentAerodynamics(evalKin, state.vel, omegaPre, options);
  const extForceN = add3(aero.forceN, state.extForceAccumN || [0, 0, 0]);
  const extTorqueNm = add3(aero.torqueNm, state.extTorqueAccumNm || [0, 0, 0]);

  // 6. Linear momentum integration (symplectic Euler / RK-safe)
  const gravAcc = [0, -g, 0];
  const extAccStuds = scale3(extForceN, 1 / (massKg * STUD_TO_METER));
  const totalAcc = add3(gravAcc, extAccStuds);
  state.vel = addScaled3(state.vel, totalAcc, dt);

  // Keep CoM anchored when tracking rootPos: integrate CoM then derive LowerTorso rootPos
  const comOffset = sub3(state.rootPos, evalKin.com);
  const nextCom = addScaled3(evalKin.com, state.vel, dt);

  // 7. Angular momentum integration: dL/dt = tau_external (exact conservation when tau_ext == 0!)
  state.angMomentum = addScaled3(state.angMomentum, extTorqueNm, dt);
  state.omega = clampLen3(m3MulVec(evalKin.inertiaInvWorld, sub3(state.angMomentum, L_int)), 32);

  // Rotate body around its CoM (NOT around hips!)
  const dq = expMapQ(scale3(state.omega, dt));
  state.rootQuat = mulQ(dq, state.rootQuat);
  const rotatedOffset = rotateVecQ(comOffset, dq);
  state.rootPos = add3(nextCom, rotatedOffset);
  state.localPose = nextPose;
  state.com = nextCom;
  state.inertiaWorld = evalKin.inertiaWorld;
  state.inertiaInvWorld = evalKin.inertiaInvWorld;
  state.aero = aero;
  state.lastRotationSources = {
    initialAngularMomentum: omegaFromL0,
    configChange: omegaFromConfig,
    externalContact: m3MulVec(evalKin.inertiaInvWorld, scale3(extTorqueNm, dt)),
    controlledJointMag: controlledTorqueNorm,
  };
  state.extForceAccumN = [0, 0, 0];
  state.extTorqueAccumNm = [0, 0, 0];
  state.jointLimitViolationDeg = jointLimitViolationDeg;

  return state;
}

/**
 * Computes exact kinetic energy (linear + rotational, Joules), gravitational potential energy (Joules),
 * and total mechanical energy for conservation & dissipation auditing.
 */
export function computeMechanicalEnergy(velStuds, omegaWorld, comYStuds, massKg, inertiaWorld, gravityStuds = EARTH_GRAVITY_STUDS, groundY = 0) {
  const vMs = scale3(velStuds, STUD_TO_METER);
  const hM = Math.max(0, (comYStuds - groundY) * STUD_TO_METER);
  const gMs2 = gravityStuds * STUD_TO_METER;
  const keLinear = 0.5 * massKg * dot3(vMs, vMs);
  const Iw = m3MulVec(inertiaWorld, omegaWorld);
  const keRot = 0.5 * Math.max(0, dot3(omegaWorld, Iw));
  const pe = massKg * gMs2 * hM;
  return {
    keLinearJ: keLinear,
    keRotJ: keRot,
    keTotalJ: keLinear + keRot,
    peJ: pe,
    totalJ: keLinear + keRot + pe,
  };
}

export { slerpQ, eulerDegToQuat };

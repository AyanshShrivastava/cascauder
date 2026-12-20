/**
 * AnimAi — Multi-Character Rigid-Body Physics, Collision & Interaction Engine
 * ---------------------------------------------------------------------------
 * 100% deterministic, zero AI, zero cloud dependencies.
 *
 * Features:
 * - Multi-character simulation world with independent skeletons, masses,
 *   3x3 inertia tensors, velocities, angular momenta, contacts & constraints.
 * - External rigid-body objects (projectiles / props) with sphere collision.
 * - Optional grappling / positional tether spring-damper constraints.
 * - Broad-phase swept bounding spheres + narrow-phase exact capsule-capsule
 *   closest-point collision detection (14 body-segment capsules per R15 rig).
 * - Adaptive CCD substepping so fast airborne characters never tunnel.
 * - Sequential impulse solver (linear + angular impulse, Coulomb friction,
 *   mass-weighted Baumgarte positional correction, energy dissipation audit).
 * - Full-body inertial contact reaction (limb whip, torso twist, head lag,
 *   arm balance flail, posture-sensitive ground landing cushioning).
 */

import { eulerDegToQuat, R15_PART_NAMES } from "./easing.js";
import {
  add3,
  addScaled3,
  clamp,
  clampLen3,
  conjQ,
  cross3,
  dist3,
  dot3,
  expMapQ,
  integrateQuat,
  isFinite3,
  len3,
  logMapDiffQ,
  m3MulVec,
  mulQ,
  norm3,
  normQ,
  rotateVecQ,
  scale3,
  slerpQ,
  sub3,
} from "./math3d.js";
import {
  BASE_TOTAL_MASS_KG,
  cloneLocalPose,
  computeInternalAngularMomentum,
  computeMechanicalEnergy,
  computePerSegmentAerodynamics,
  createNeutralLocalPose,
  EARTH_GRAVITY_STUDS,
  enforceJointLimits,
  evaluateArticulatedBody,
  METER_TO_STUD,
  predictLandingTrajectory,
  R15_SEGMENTS,
  STUD_TO_METER,
} from "./aerial-rigid-body.js";

/* ==========================================================================
   Body-Segment Capsule Definitions (14 collision capsules per R15 rig)
   ========================================================================== */

export const R15_COLLISION_CAPSULES = [
  { part: "LowerTorso",    a: [-0.45, 0.0, 0.0],  b: [0.45, 0.0, 0.0],   radius: 0.5,  group: 1 },
  { part: "UpperTorso",    a: [-0.45, 0.55, 0.0], b: [0.45, 0.55, 0.0],  radius: 0.58, group: 1 },
  { part: "Head",          a: [0.0, 0.44, 0.0],   b: [0.0, 0.66, 0.0],   radius: 0.56, group: 1 },
  { part: "LeftUpperArm",  a: [0.0, -0.1, 0.0],   b: [0.0, -0.8, 0.0],   radius: 0.37, group: 1 },
  { part: "LeftLowerArm",  a: [0.0, -0.06, 0.0],  b: [0.0, -0.78, 0.0],  radius: 0.33, group: 1 },
  { part: "LeftHand",      a: [0.0, -0.18, 0.0],  b: [0.0, -0.18, 0.0],  radius: 0.33, group: 1 },
  { part: "RightUpperArm", a: [0.0, -0.1, 0.0],   b: [0.0, -0.8, 0.0],   radius: 0.37, group: 1 },
  { part: "RightLowerArm", a: [0.0, -0.06, 0.0],  b: [0.0, -0.78, 0.0],  radius: 0.33, group: 1 },
  { part: "RightHand",     a: [0.0, -0.18, 0.0],  b: [0.0, -0.18, 0.0],  radius: 0.33, group: 1 },
  { part: "LeftUpperLeg",  a: [0.0, -0.1, 0.0],   b: [0.0, -0.86, 0.0],  radius: 0.39, group: 1 },
  { part: "LeftLowerLeg",  a: [0.0, -0.08, 0.0],  b: [0.0, -0.8, 0.0],   radius: 0.35, group: 1 },
  { part: "LeftFoot",      a: [0.0, -0.1, 0.25],  b: [0.0, -0.1, -0.48], radius: 0.24, group: 1 },
  { part: "RightUpperLeg", a: [0.0, -0.1, 0.0],   b: [0.0, -0.86, 0.0],  radius: 0.39, group: 1 },
  { part: "RightLowerLeg", a: [0.0, -0.08, 0.0],  b: [0.0, -0.8, 0.0],   radius: 0.35, group: 1 },
  { part: "RightFoot",     a: [0.0, -0.1, 0.25],  b: [0.0, -0.1, -0.48], radius: 0.24, group: 1 },
];

const FOOT_CORNERS_LOCAL = [
  [-0.36, -0.21, -0.55],
  [0.36, -0.21, -0.55],
  [0.36, -0.21, 0.38],
  [-0.36, -0.21, 0.38],
];

const DEFAULT_BODY_RADIUS = 3.2;

/* ==========================================================================
   Exact Segment-Segment Closest Points (Ericson, Real-Time Collision Detection)
   ========================================================================== */

export function closestPointsSegmentSegment(p1, q1, p2, q2) {
  const d1 = sub3(q1, p1);
  const d2 = sub3(q2, p2);
  const r = sub3(p1, p2);
  const a = dot3(d1, d1);
  const e = dot3(d2, d2);
  const f = dot3(d2, r);
  const EPS = 1e-8;
  let s = 0, t = 0;

  if (a <= EPS && e <= EPS) {
    return { s: 0, t: 0, c1: p1, c2: p2, distSq: dot3(r, r) };
  }
  if (a <= EPS) {
    s = 0;
    t = clamp(f / e, 0, 1);
  } else {
    const c = dot3(d1, r);
    if (e <= EPS) {
      t = 0;
      s = clamp(-c / a, 0, 1);
    } else {
      const b = dot3(d1, d2);
      const denom = a * e - b * b;
      s = denom !== 0 ? clamp((b * f - c * e) / denom, 0, 1) : 0;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = clamp(-c / a, 0, 1);
      } else if (t > 1) {
        t = 1;
        s = clamp((b - c) / a, 0, 1);
      }
    }
  }
  const c1 = addScaled3(p1, d1, s);
  const c2 = addScaled3(p2, d2, t);
  const diff = sub3(c1, c2);
  return { s, t, c1, c2, distSq: dot3(diff, diff) };
}

function closestPointSegmentToPoint(a, b, p) {
  const ab = sub3(b, a);
  const denom = dot3(ab, ab);
  const t = denom > 1e-10 ? clamp(dot3(sub3(p, a), ab) / denom, 0, 1) : 0;
  return addScaled3(a, ab, t);
}

/* ==========================================================================
   Character & Prop Factories
   ========================================================================== */

export function createCharacterBody(opts = {}) {
  const massKg = Math.max(25, opts.massKg ?? BASE_TOTAL_MASS_KG);
  const bodyScale = clamp(opts.bodyScale ?? 1.0, 0.55, 1.85);
  const restRootY = 2.25 * bodyScale;
  const rootPos = opts.rootPos ? [...opts.rootPos] : [0, restRootY, 0];
  const rootQuat = opts.rootQuat ? normQ(opts.rootQuat) : [0, 0, 0, 1];
  const vel = opts.vel ? [...opts.vel] : [0, 0, 0];
  const omega = opts.omega ? [...opts.omega] : [0, 0, 0];
  const localPose = opts.localPose ? cloneLocalPose(opts.localPose) : createNeutralLocalPose();
  const evalKin = evaluateArticulatedBody(localPose, rootPos, rootQuat, massKg, bodyScale);
  const angMomentum = m3MulVec(evalKin.inertiaWorld, omega);

  const jointAngVel = {};
  const reactionOffset = {};
  const reactionVel = {};
  for (const name of R15_PART_NAMES) {
    jointAngVel[name] = [0, 0, 0];
    reactionOffset[name] = [0, 0, 0];
    reactionVel[name] = [0, 0, 0];
  }

  return {
    id: opts.id || `char_${Math.random().toString(36).slice(2, 7)}`,
    label: opts.label || opts.id || "Character",
    colorTheme: opts.colorTheme || "classic",
    collisionGroup: opts.collisionGroup ?? 1,
    collisionMask: opts.collisionMask ?? 0xffffffff,
    massKg,
    bodyScale,
    restRootY,
    restitution: clamp(opts.restitution ?? 0.28, 0, 0.95),
    friction: clamp(opts.friction ?? 0.65, 0, 1.5),
    rootPos,
    rootQuat,
    vel,
    omega,
    angMomentum,
    initialAngMomentum: [...angMomentum],
    localPose,
    prevLocalPose: cloneLocalPose(localPose),
    jointAngVel,
    reactionOffset,
    reactionVel,
    com: evalKin.com,
    worldPos: evalKin.worldPos,
    worldQuat: evalKin.worldQuat,
    inertiaWorld: evalKin.inertiaWorld,
    inertiaInvWorld: evalKin.inertiaInvWorld,
    capsules: [],
    boundingSphere: { center: evalKin.com, radius: DEFAULT_BODY_RADIUS },
    grounded: rootPos[1] <= restRootY + 0.13,
    airborne: rootPos[1] > restRootY + 0.13,
    wasAirborne: rootPos[1] > restRootY + 0.13,
    lastLInt: [0, 0, 0],
    balanceRecovery: {
      timer: 0,
      lastImpulseDir: [0, 0, 0],
      lastImpulseNs: 0,
      leanAxis: [0, 0, 0],
      leanAngleRad: 0,
      peakReactionMag: 0,
    },
    reactionEvents: 0,
    contacts: { LeftFoot: false, RightFoot: false, LeftHand: false, RightHand: false },
    activeContacts: [],
    landingState: {
      cushionOffset: 0,
      cushionVel: 0,
      pitchOffsetRad: 0,
      rollOffsetRad: 0,
      lastImpactVy: 0,
      lastGrfN: 0,
      lastLandingPosture: "upright",
    },
    aero: {
      forceN: [0, 0, 0],
      dragForceN: [0, 0, 0],
      liftForceN: [0, 0, 0],
      magnusForceN: [0, 0, 0],
      torqueNm: [0, 0, 0],
      dragN: 0,
      liftN: 0,
      magnusN: 0,
      areaM2: 0.65,
      copOffsetM: [0, 0, 0],
      dynamicPressurePa: 0,
    },
    extForceAccumN: [0, 0, 0],
    extTorqueAccumNm: [0, 0, 0],
    rotationSources: {
      initialAngularMomentum: [0, 0, 0],
      configChange: [0, 0, 0],
      externalContact: [0, 0, 0],
      controlledJointMag: 0,
    },
    landingPrediction: null,
    controller: opts.controller || null,
    jointLimitViolationDeg: 0,
    maxPenetrationStuds: 0,
  };
}

export function createExternalBody(opts = {}) {
  const massKg = Math.max(2, opts.massKg ?? 25);
  const radius = Math.max(0.25, opts.radius ?? 0.72);
  return {
    id: opts.id || `prop_${Math.random().toString(36).slice(2, 7)}`,
    label: opts.label || "Projectile",
    kind: "sphere",
    massKg,
    radius,
    restitution: clamp(opts.restitution ?? 0.45, 0, 0.98),
    friction: clamp(opts.friction ?? 0.4, 0, 1.2),
    collisionGroup: opts.collisionGroup ?? 2,
    collisionMask: opts.collisionMask ?? 0xffffffff,
    pos: opts.pos ? [...opts.pos] : [0, 3.0, 0],
    vel: opts.vel ? [...opts.vel] : [0, 0, 0],
    omega: opts.omega ? [...opts.omega] : [0, 0, 0],
    affectedByGravity: opts.affectedByGravity !== false,
    color: opts.color ?? 0xf43f5e,
  };
}

function updateCharacterGeometry(ch) {
  const s = ch.bodyScale ?? 1.0;
  const evalKin = evaluateArticulatedBody(ch.localPose, ch.rootPos, ch.rootQuat, ch.massKg, s);
  ch.com = evalKin.com;
  ch.worldPos = evalKin.worldPos;
  ch.worldQuat = evalKin.worldQuat;
  ch.inertiaWorld = evalKin.inertiaWorld;
  ch.inertiaInvWorld = evalKin.inertiaInvWorld;

  const capsules = [];
  let maxDist = 1.0 * s;
  for (const def of R15_COLLISION_CAPSULES) {
    const p = evalKin.worldPos[def.part];
    const q = evalKin.worldQuat[def.part];
    const wa = add3(p, rotateVecQ(scale3(def.a, s), q));
    const wb = add3(p, rotateVecQ(scale3(def.b, s), q));
    const radius = def.radius * s;
    capsules.push({
      part: def.part,
      a: wa,
      b: wb,
      radius,
      group: def.group,
    });
    maxDist = Math.max(maxDist, dist3(wa, evalKin.com) + radius, dist3(wb, evalKin.com) + radius);
  }
  ch.capsules = capsules;
  ch.boundingSphere = { center: evalKin.com, radius: maxDist };
  return evalKin;
}

/* ==========================================================================
   Full-Body Inertial Contact Reaction Injector (Torso, Head, Arms, Hips, Legs)
   ========================================================================== */

function applyFullBodyReaction(ch, partName, impulseNs, contactPointWorld) {
  const spec = R15_SEGMENTS[partName] || R15_SEGMENTS.UpperTorso;
  const partMass = Math.max(0.8, spec.massKg * (ch.massKg / BASE_TOTAL_MASS_KG));
  const jMag = len3(impulseNs);
  if (jMag < 1.5) return;

  // Express impulse in character local frame so joint deflection rotates naturally with character
  const jWorldDir = scale3(impulseNs, 1 / jMag);
  const jLocalDir = rotateVecQ(jWorldDir, conjQ(ch.rootQuat));
  const bodyMassRatio = BASE_TOTAL_MASS_KG / Math.max(25, ch.massKg);
  const strength = clamp((jMag / (partMass * 12)) * Math.pow(bodyMassRatio, 0.35), 0, 1.5);

  const kick = (targetPart, gain, axisOverride = null) => {
    const cur = ch.reactionVel[targetPart];
    if (!cur) return;
    const dir = axisOverride || cross3([0, 1, 0], jLocalDir);
    const dLen = len3(dir);
    if (dLen < 1e-4) return;
    const dv = scale3(dir, (strength * gain) / dLen);
    ch.reactionVel[targetPart] = clampLen3(add3(cur, dv), 14);
  };

  // Track balance recovery / stagger metrics driven by actual impact direction & magnitude
  ch.reactionEvents = (ch.reactionEvents || 0) + 1;
  ch.balanceRecovery.timer = Math.max(ch.balanceRecovery.timer, clamp(jMag / (ch.massKg * 3.8), 0.12, 0.9));
  ch.balanceRecovery.lastImpulseDir = jWorldDir;
  ch.balanceRecovery.lastImpulseNs = jMag;
  ch.balanceRecovery.leanAxis = norm3(cross3([0, 1, 0], jLocalDir), [1, 0, 0]);
  ch.balanceRecovery.leanAngleRad = clamp(strength * 0.28, 0, 0.35);
  ch.balanceRecovery.peakReactionMag = Math.max(ch.balanceRecovery.peakReactionMag, strength);

  // Direct struck limb whips back in the impulse direction
  kick(partName, 6.2);
  // Torso bends/twists from contact lever arm
  const rLocal = rotateVecQ(sub3(contactPointWorld, ch.com), conjQ(ch.rootQuat));
  const torqueAxis = cross3(rLocal, jLocalDir);
  kick("UpperTorso", 3.6, torqueAxis);
  // Vestibular head stabilization counter-lags slightly then recovers
  kick("Head", 2.6, scale3(torqueAxis, -0.72));

  // Protective opposite-arm flail & defensive elbow guard based on impact side
  if (partName.includes("Right") || rLocal[0] > 0.2) {
    kick("LeftUpperArm", 3.4, [-jLocalDir[2], 0, -0.85]);
    kick("LeftLowerArm", 2.4, [1.0, 0, 0.2]);
    kick("RightUpperArm", 2.0, [-0.65, 0, 0.5]);
  } else {
    kick("RightUpperArm", 3.4, [-jLocalDir[2], 0, 0.85]);
    kick("RightLowerArm", 2.4, [1.0, 0, -0.2]);
    kick("LeftUpperArm", 2.0, [-0.65, 0, -0.5]);
  }

  // Leg repositioning / protective knee bend on impact (grounded stagger or airborne curl)
  if (partName === "UpperTorso" || partName === "LowerTorso" || partName === "Head") {
    kick("LeftUpperLeg", ch.airborne ? 2.2 : 1.7, [Math.sign(-jLocalDir[2] || 1) * 0.85, 0, -0.32]);
    kick("RightUpperLeg", ch.airborne ? 2.2 : 1.4, [Math.sign(-jLocalDir[2] || 1) * 0.55, 0, 0.32]);
    kick("LeftLowerLeg", ch.airborne ? 1.8 : 1.5, [-0.75, 0, 0]);
    kick("RightLowerLeg", ch.airborne ? 1.8 : 1.5, [-0.75, 0, 0]);
  }
}

/* ==========================================================================
   Physics World Class (Fixed Timestep + Adaptive CCD + Sequential Impulses)
   ========================================================================== */

export class PhysicsWorld {
  constructor(options = {}) {
    this.characters = [];
    this.props = [];
    this.tethers = []; // Soft grappling/positional constraints: { aId, aPart, bId, bPart, restLen, stiffness, damping }
    this.constraints = []; // Iterative velocity-level sustained contact constraints: { kind, aId, aPart, bId, bPart, restLen, startTime, releaseTime, maxForceN, biasFactor }
    this.gravity = options.gravity ?? EARTH_GRAVITY_STUDS;
    this.groundY = options.groundY ?? 0;
    this.groundFriction = options.groundFriction ?? 0.82;
    this.groundRestitution = options.groundRestitution ?? 0.12;
    this.airDensity = options.airDensity ?? 1.225;
    this.dragCoefficient = options.dragCoefficient ?? 0.95;
    this.liftCoefficient = options.liftCoefficient ?? 0.32;
    this.magnusScale = options.magnusScale ?? 0.38;
    this.rotationalDragScale = options.rotationalDragScale ?? 0.22;
    this.windVelocity = options.windVelocity ? [...options.windVelocity] : [0, 0, 0];
    this.fixedDt = options.fixedDt ?? 1 / 120;
    this.solverIterations = options.solverIterations ?? 10;
    this.positionIterations = options.positionIterations ?? 4;
    this.enableSelfAero = options.enableAero !== false;
    this.enableReaction = options.enableReaction !== false;
    this.enableGroundLock = options.enableGroundLock !== false;
    this.enableCollisions = options.enableCollisions !== false;
    this.time = 0;
    this.accumulator = 0;
    this.contactEvents = [];
    this.spatialCellSize = options.spatialCellSize ?? 8.0;
    this.telemetry = {
      energyDissipatedJ: 0,
      maxPenetrationStuds: 0,
      totalImpulsesNs: 0,
      contactCount: 0,
      substepsUsed: 1,
      broadPhasePairs: 0,
      constraintStretchMax: 0,
      initialMomentumNs: null,
      initialAngMomentumNms: null,
      initialEnergyJ: null,
    };
  }

  addCharacter(ch) {
    updateCharacterGeometry(ch);
    this.characters.push(ch);
    return ch;
  }

  addProp(prop) {
    this.props.push(prop);
    return prop;
  }

  addTether(tether) {
    this.tethers.push({
      aId: tether.aId,
      aPart: tether.aPart || "RightHand",
      bId: tether.bId,
      bPart: tether.bPart || "UpperTorso",
      restLen: tether.restLen ?? 1.2,
      stiffness: tether.stiffness ?? 680,
      damping: tether.damping ?? 48,
      startTime: tether.startTime ?? 0,
      releaseTime: tether.releaseTime ?? Infinity,
      active: tether.active !== false,
    });
  }

  /**
   * Registers an iterative velocity-level sustained contact constraint
   * (supports "grab", "distance", "push", "pull") with time window & force cap.
   */
  addConstraint(c) {
    this.constraints.push({
      kind: c.kind || "grab",
      aId: c.aId,
      aPart: c.aPart || "RightHand",
      bId: c.bId,
      bPart: c.bPart || "UpperTorso",
      restLen: c.restLen ?? 1.6,
      startTime: c.startTime ?? 0,
      releaseTime: c.releaseTime ?? Infinity,
      maxImpulseNs: c.maxImpulseNs ?? 120,
      biasFactor: c.biasFactor ?? 0.25,
      pushSpeed: c.pushSpeed ?? 0,
      active: c.active !== false,
    });
  }

  getCharacter(id) {
    return this.characters.find((c) => c.id === id) || null;
  }

  resetEnergyBaseline() {
    const totals = this.computeSystemTotals();
    this.telemetry.initialMomentumNs = totals.momentumNs;
    this.telemetry.initialAngMomentumNms = totals.angMomentumNms;
    this.telemetry.initialEnergyJ = totals.energy.totalJ;
    this.telemetry.energyDissipatedJ = 0;
    this.telemetry.maxPenetrationStuds = 0;
    this.telemetry.totalImpulsesNs = 0;
  }

  computeSystemTotals() {
    let P = [0, 0, 0];
    let L = [0, 0, 0];
    let keLin = 0, keRot = 0, pe = 0;

    for (const ch of this.characters) {
      const vMs = scale3(ch.vel, STUD_TO_METER);
      const pCh = scale3(vMs, ch.massKg);
      P = add3(P, pCh);
      const rM = scale3(ch.com, STUD_TO_METER);
      L = add3(L, add3(cross3(rM, pCh), ch.angMomentum));
      const e = computeMechanicalEnergy(ch.vel, ch.omega, ch.com[1], ch.massKg, ch.inertiaWorld, this.gravity, this.groundY);
      keLin += e.keLinearJ;
      keRot += e.keRotJ;
      pe += e.peJ;
    }
    for (const pr of this.props) {
      const vMs = scale3(pr.vel, STUD_TO_METER);
      const pPr = scale3(vMs, pr.massKg);
      P = add3(P, pPr);
      const rM = scale3(pr.pos, STUD_TO_METER);
      const iS = 0.4 * pr.massKg * Math.pow(pr.radius * STUD_TO_METER, 2);
      L = add3(L, add3(cross3(rM, pPr), scale3(pr.omega, iS)));
      keLin += 0.5 * pr.massKg * dot3(vMs, vMs);
      keRot += 0.5 * iS * dot3(pr.omega, pr.omega);
      pe += pr.massKg * (this.gravity * STUD_TO_METER) * Math.max(0, (pr.pos[1] - this.groundY) * STUD_TO_METER);
    }
    return {
      momentumNs: P,
      angMomentumNms: L,
      energy: { keLinearJ: keLin, keRotJ: keRot, keTotalJ: keLin + keRot, peJ: pe, totalJ: keLin + keRot + pe },
    };
  }

  /**
   * Frame-rate-independent accumulator step. Always advances simulation with fixedDt.
   * Aggregates contactEvents across every fixed step executed within this render frame
   * so high-speed CCD contacts are never lost between two 120 Hz substeps.
   */
  advance(renderDt) {
    const safeDt = clamp(renderDt, 0, 0.1);
    this.accumulator += safeDt;
    const frameEvents = [];
    let steps = 0;
    let maxSub = 1;
    while (this.accumulator >= this.fixedDt - 1e-9 && steps < 16) {
      this.stepFixed(this.fixedDt);
      if (this.contactEvents.length) frameEvents.push(...this.contactEvents);
      if (this.telemetry.substepsUsed > maxSub) maxSub = this.telemetry.substepsUsed;
      this.accumulator -= this.fixedDt;
      steps++;
    }
    this.contactEvents = frameEvents;
    this.telemetry.contactCount = frameEvents.length;
    this.telemetry.substepsUsed = maxSub;
    return steps;
  }

  /**
   * Computes adaptive CCD substep count so no fast body or limb can tunnel through another.
   */
  computeAdaptiveSubsteps(dt) {
    let maxRelSpeed = 0;
    for (let i = 0; i < this.characters.length; i++) {
      const a = this.characters[i];
      maxRelSpeed = Math.max(maxRelSpeed, len3(a.vel) + len3(a.omega) * 2.2);
      for (let j = i + 1; j < this.characters.length; j++) {
        const b = this.characters[j];
        const rel = len3(sub3(a.vel, b.vel)) + (len3(a.omega) + len3(b.omega)) * 2.2;
        if (rel > maxRelSpeed) maxRelSpeed = rel;
      }
    }
    for (const pr of this.props) {
      maxRelSpeed = Math.max(maxRelSpeed, len3(pr.vel) * 1.4);
    }
    const minRadius = 0.22; // foot/hand capsule thickness
    const travel = maxRelSpeed * dt;
    const needed = Math.ceil(travel / (minRadius * 0.24));
    return clamp(needed, 1, 20);
  }

  stepFixed(dt) {
    if (!this.telemetry.initialMomentumNs) this.resetEnergyBaseline();
    const substeps = this.computeAdaptiveSubsteps(dt);
    this.telemetry.substepsUsed = substeps;
    const subDt = dt / substeps;
    const stepEvents = [];

    for (let s = 0; s < substeps; s++) {
      this.contactEvents = [];
      this._substep(subDt);
      if (this.contactEvents.length) stepEvents.push(...this.contactEvents);
    }
    this.contactEvents = stepEvents;
    this.time += dt;
    this.telemetry.contactCount = stepEvents.length;
  }

  _substep(dt) {
    const aeroOpts = {
      airDensity: this.enableSelfAero ? this.airDensity : 0,
      dragCoefficient: this.enableSelfAero ? this.dragCoefficient : 0,
      liftCoefficient: this.enableSelfAero ? this.liftCoefficient : 0,
      magnusScale: this.enableSelfAero ? this.magnusScale : 0,
      rotationalDragScale: this.enableSelfAero ? this.rotationalDragScale : 0,
      windVelocity: this.windVelocity,
    };

    // --- 1. Controller updates + joint PD + secondary reaction spring-dampers ---
    for (const ch of this.characters) {
      ch.prevLocalPose = cloneLocalPose(ch.localPose);
      const prePoseCom = [...ch.com];
      ch.activeContacts = [];
      ch.wasAirborne = ch.airborne;

      // External controller produces target local pose + optional ground drive forces
      let desiredPose = null;
      let driveVelXZ = null;
      let desiredRootYawRate = null;
      let airborneOnly = ch.airborne;
      let postureStiffness = 175;
      let postureDamping = 22;

      if (typeof ch.controller === "function") {
        const cmd = ch.controller(ch, this.time, dt, this) || {};
        desiredPose = cmd.localPose || null;
        if (cmd.extForceN) ch.extForceAccumN = add3(ch.extForceAccumN, cmd.extForceN);
        if (cmd.extTorqueNm) ch.extTorqueAccumNm = add3(ch.extTorqueAccumNm, cmd.extTorqueNm);
        if (cmd.driveVelXZ) driveVelXZ = cmd.driveVelXZ;
        if (typeof cmd.desiredRootYawRate === "number") desiredRootYawRate = cmd.desiredRootYawRate;
        if (typeof cmd.postureStiffness === "number") postureStiffness = cmd.postureStiffness;
        if (typeof cmd.postureDamping === "number") postureDamping = cmd.postureDamping;
        if (typeof cmd.forceAirborne === "boolean") airborneOnly = cmd.forceAirborne;
      }

      // Apply secondary inertial reaction spring-dampers on top of local target pose
      for (const name of R15_PART_NAMES) {
        if (name === "HumanoidRootPart" || name === "LowerTorso") continue;
        const spec = R15_SEGMENTS[name];
        const massNorm = clamp(spec.massKg / 5.0, 0.3, 4.0);
        // Decay reaction offset with damped spring
        const rK = 95 / Math.sqrt(massNorm);
        const rC = 2 * Math.sqrt(rK) * 0.72;
        const rOff = ch.reactionOffset[name];
        const rVel = ch.reactionVel[name];
        const rAcc = sub3(scale3(rOff, -rK), scale3(rVel, rC));
        ch.reactionVel[name] = clampLen3(addScaled3(rVel, rAcc, dt), 16);
        ch.reactionOffset[name] = clampLen3(addScaled3(rOff, ch.reactionVel[name], dt), 0.75);

        let tgtQ = desiredPose?.[name]?.quaternion || ch.localPose[name].quaternion;
        if (len3(ch.reactionOffset[name]) > 1e-4) {
          tgtQ = mulQ(expMapQ(ch.reactionOffset[name]), tgtQ);
        }

        const err = logMapDiffQ(ch.localPose[name].quaternion, tgtQ);
        const kp = postureStiffness / Math.sqrt(massNorm);
        const kd = Math.max(postureDamping, 2 * Math.sqrt(kp) * 0.68);
        const jW = ch.jointAngVel[name];
        const jAcc = sub3(scale3(err, kp), scale3(jW, kd));
        ch.jointAngVel[name] = clampLen3(addScaled3(jW, jAcc, dt), 24);
        ch.localPose[name].quaternion = integrateQuat(ch.localPose[name].quaternion, ch.jointAngVel[name], dt);
      }

      ch.jointLimitViolationDeg = enforceJointLimits(ch.localPose, ch.jointAngVel);

      // Decay balance recovery timer
      if (ch.balanceRecovery.timer > 0) {
        ch.balanceRecovery.timer = Math.max(0, ch.balanceRecovery.timer - dt);
        ch.balanceRecovery.leanAngleRad *= Math.exp(-4.5 * dt);
      }

      // Update kinematics & full 3x3 world inertia tensor (with bodyScale)
      let evalKin = updateCharacterGeometry(ch);
      // Preserve exact world CoM when internal limbs flex in mid-air (conservation of linear & angular momentum!)
      if (ch.airborne) {
        const comShift = sub3(prePoseCom, evalKin.com);
        if (len3(comShift) > 1e-6) {
          ch.rootPos = add3(ch.rootPos, comShift);
          evalKin = updateCharacterGeometry(ch);
        }
      }

      // Exact internal angular momentum from articulated limb movement
      const L_int = computeInternalAngularMomentum(ch.prevLocalPose, ch.localPose, ch.rootPos, ch.rootQuat, dt, ch.massKg, ch.bodyScale);
      ch.lastLInt = L_int;
      ch.rotationSources.initialAngularMomentum = m3MulVec(ch.inertiaInvWorld, ch.initialAngMomentum);
      ch.rotationSources.configChange = m3MulVec(ch.inertiaInvWorld, scale3(L_int, -1));

      const omegaPre = clampLen3(m3MulVec(ch.inertiaInvWorld, sub3(ch.angMomentum, L_int)), 32);

      // Aerodynamics across all 15 physical segments
      const aero = computePerSegmentAerodynamics(evalKin, ch.vel, omegaPre, aeroOpts);
      ch.aero = aero;

      // Ground locomotion drive force (only when grounded!)
      if (!airborneOnly && ch.grounded && driveVelXZ) {
        const vxErr = driveVelXZ[0] - ch.vel[0];
        const vzErr = driveVelXZ[1] - ch.vel[2];
        const kDrive = 14.0;
        const maxAccel = 45.0;
        const fx = clamp(vxErr * kDrive, -maxAccel, maxAccel) * ch.massKg * STUD_TO_METER;
        const fz = clamp(vzErr * kDrive, -maxAccel, maxAccel) * ch.massKg * STUD_TO_METER;
        ch.extForceAccumN = add3(ch.extForceAccumN, [fx, 0, fz]);
      }
      if (!airborneOnly && ch.grounded && desiredRootYawRate !== null) {
        const yawErr = desiredRootYawRate - ch.omega[1];
        ch.extTorqueAccumNm = add3(ch.extTorqueAccumNm, [0, clamp(yawErr * 18, -45, 45), 0]);
      }

      // Accumulate external forces & torques
      const totalExtForceN = add3(aero.forceN, ch.extForceAccumN);
      const totalExtTorqueNm = add3(aero.torqueNm, ch.extTorqueAccumNm);
      ch.rotationSources.externalContact = m3MulVec(ch.inertiaInvWorld, scale3(totalExtTorqueNm, dt));

      // Integrate linear velocity (gravity + external)
      const extAccStuds = scale3(totalExtForceN, 1 / (ch.massKg * STUD_TO_METER));
      ch.vel = addScaled3(ch.vel, [extAccStuds[0], extAccStuds[1] - this.gravity, extAccStuds[2]], dt);

      // Integrate angular momentum (exact dL/dt = tau_ext)
      ch.angMomentum = addScaled3(ch.angMomentum, totalExtTorqueNm, dt);
      ch.omega = clampLen3(m3MulVec(ch.inertiaInvWorld, sub3(ch.angMomentum, L_int)), 48);

      // Integrate position & orientation around CoM
      const comOffset = sub3(ch.rootPos, evalKin.com);
      const nextCom = addScaled3(evalKin.com, ch.vel, dt);
      const dq = expMapQ(scale3(ch.omega, dt));
      ch.rootQuat = mulQ(dq, ch.rootQuat);
      ch.rootPos = add3(nextCom, rotateVecQ(comOffset, dq));

      // Clear per-substep force accumulators
      ch.extForceAccumN = [0, 0, 0];
      ch.extTorqueAccumNm = [0, 0, 0];

      // Refresh capsule geometry after integration
      updateCharacterGeometry(ch);

      // Update RK4 landing trajectory prediction when airborne
      if (ch.airborne) {
        ch.landingPrediction = predictLandingTrajectory(
          ch.com, ch.vel, ch.omega, aero.areaM2,
          { gravity: this.gravity, massKg: ch.massKg, airDensity: this.airDensity, dragCoefficient: this.dragCoefficient, windVelocity: this.windVelocity },
          this.groundY, ch.restRootY ?? 2.25
        );
      } else {
        ch.landingPrediction = null;
      }

      // Guard against any NaN/Inf
      if (!isFinite3(ch.rootPos) || !isFinite3(ch.vel)) {
        ch.rootPos = [0, 2.25, 0];
        ch.vel = [0, 0, 0];
        ch.omega = [0, 0, 0];
        ch.angMomentum = [0, 0, 0];
      }
    }

    // --- 2. External rigid-body props integration ---
    for (const pr of this.props) {
      if (pr.affectedByGravity) {
        pr.vel[1] -= this.gravity * dt;
      }
      pr.pos = addScaled3(pr.pos, pr.vel, dt);
      // Ground bounce for props
      if (pr.pos[1] - pr.radius < this.groundY) {
        pr.pos[1] = this.groundY + pr.radius;
        if (pr.vel[1] < 0) {
          const preKE = 0.5 * pr.massKg * Math.pow(pr.vel[1] * STUD_TO_METER, 2);
          pr.vel[1] = -pr.vel[1] * pr.restitution;
          const postKE = 0.5 * pr.massKg * Math.pow(pr.vel[1] * STUD_TO_METER, 2);
          this.telemetry.energyDissipatedJ += Math.max(0, preKE - postKE);
          if (Math.abs(pr.vel[1]) < 0.35) pr.vel[1] = 0;
        }
        pr.vel[0] *= Math.max(0, 1 - pr.friction * dt * 4);
        pr.vel[2] *= Math.max(0, 1 - pr.friction * dt * 4);
      }
    }

    // --- 3. Soft Grappling / Positional Tether Constraints (with L_int preservation) ---
    for (const t of this.tethers) {
      if (!t.active || this.time < (t.startTime ?? 0) || this.time > (t.releaseTime ?? Infinity)) continue;
      const chA = this.getCharacter(t.aId);
      const chB = this.getCharacter(t.bId);
      if (!chA || !chB) continue;
      const pA = chA.worldPos[t.aPart] || chA.com;
      const pB = chB.worldPos[t.bPart] || chB.com;
      const diff = sub3(pB, pA);
      const d = len3(diff);
      if (d < 1e-4) continue;
      const dir = scale3(diff, 1 / d);
      const stretch = d - t.restLen;
      if (Math.abs(stretch) > this.telemetry.constraintStretchMax) {
        this.telemetry.constraintStretchMax = Math.abs(stretch);
      }
      const rA = scale3(sub3(pA, chA.com), STUD_TO_METER);
      const rB = scale3(sub3(pB, chB.com), STUD_TO_METER);
      const vA = add3(scale3(chA.vel, STUD_TO_METER), cross3(chA.omega, rA));
      const vB = add3(scale3(chB.vel, STUD_TO_METER), cross3(chB.omega, rB));
      const vRel = dot3(sub3(vB, vA), dir);
      const fMag = clamp(t.stiffness * stretch * STUD_TO_METER + t.damping * vRel, -chA.massKg * 35, chA.massKg * 35);
      const fVecN = scale3(dir, fMag);

      // Equal and opposite impulse!
      const jNs = scale3(fVecN, dt);
      chA.vel = addScaled3(chA.vel, scale3(jNs, 1 / chA.massKg), METER_TO_STUD);
      chB.vel = addScaled3(chB.vel, scale3(jNs, -1 / chB.massKg), METER_TO_STUD);
      chA.angMomentum = add3(chA.angMomentum, cross3(rA, jNs));
      chB.angMomentum = sub3(chB.angMomentum, cross3(rB, jNs));
      chA.omega = clampLen3(m3MulVec(chA.inertiaInvWorld, sub3(chA.angMomentum, chA.lastLInt || [0, 0, 0])), 32);
      chB.omega = clampLen3(m3MulVec(chB.inertiaInvWorld, sub3(chB.angMomentum, chB.lastLInt || [0, 0, 0])), 32);
    }

    // --- 4. Broad-Phase (Spatial Hash) + Narrow-Phase Collision Detection ---
    const contacts = this.enableCollisions ? this._detectAllCollisions() : [];
    for (const c of contacts) {
      this._prepareContactForPGS(c);
    }
    for (const con of this.constraints) {
      con.jAccum = 0;
    }

    // --- 5. Iterative Projected Gauss-Seidel (PGS) Impulse Solver ---
    for (let iter = 0; iter < this.solverIterations; iter++) {
      for (const c of contacts) {
        this._resolveContactImpulsePGS(c);
      }
      for (const con of this.constraints) {
        this._resolveVelocityConstraint(con, dt, iter === 0);
      }
    }

    // Record converged contact events & trigger articulated limb/torso reactions
    for (const c of contacts) {
      this._finalizeContactEvents(c);
    }

    // --- 6. Multi-Iteration NGS Positional Projection (Zero Interpenetration) ---
    if (contacts.length > 0) {
      this._resolveContactsPositionNGS(contacts);
    }

    // --- 7. Update Ground State, Landing Cushioning & Support Polygons ---
    for (const ch of this.characters) {
      this._resolveGroundContacts(ch, dt);
    }

    // --- 8. Final Ground-Safe Separation Guard (prevents ground lift from re-introducing overlap) ---
    if (this.enableCollisions && this.characters.length > 1 && contacts.length > 0) {
      this._resolvePostGroundOverlap(contacts);
    }
  }

  _resolveVelocityConstraint(con, dt, recordEvent) {
    if (!con.active || this.time < con.startTime || this.time > con.releaseTime) return;
    const a = this.getCharacter(con.aId);
    const b = this.getCharacter(con.bId);
    if (!a || !b) return;
    const pA = a.worldPos[con.aPart] || a.com;
    const pB = b.worldPos[con.bPart] || b.com;
    const diff = sub3(pB, pA);
    const d = len3(diff);
    if (d < 1e-4) return;
    const dir = scale3(diff, 1 / d); // A -> B
    const stretch = d - con.restLen;
    if (Math.abs(stretch) > this.telemetry.constraintStretchMax) {
      this.telemetry.constraintStretchMax = Math.abs(stretch);
    }

    const rAM = scale3(sub3(pA, a.com), STUD_TO_METER);
    const rBM = scale3(sub3(pB, b.com), STUD_TO_METER);
    const vAM = add3(scale3(a.vel, STUD_TO_METER), cross3(a.omega, rAM));
    const vBM = add3(scale3(b.vel, STUD_TO_METER), cross3(b.omega, rBM));
    const vRel = dot3(sub3(vBM, vAM), dir);

    const invMA = 1 / a.massKg;
    const invMB = 1 / b.massKg;
    const rAxD = cross3(rAM, dir);
    const rBxD = cross3(rBM, dir);
    const effInv = invMA + invMB
      + dot3(cross3(m3MulVec(a.inertiaInvWorld, rAxD), rAM), dir)
      + dot3(cross3(m3MulVec(b.inertiaInvWorld, rBxD), rBM), dir);
    if (effInv < 1e-8) return;

    // Accumulated PGS constraint impulse over the substep
    const rawBias = (con.biasFactor / Math.max(1e-4, dt)) * (stretch * STUD_TO_METER) - con.pushSpeed * STUD_TO_METER;
    const bias = clamp(rawBias, -6.0, 6.0);
    const maxStepJ = (con.maxForceN ?? (con.maxImpulseNs * 22)) * dt;
    const dJ = (vRel + bias) / effInv;
    const oldJ = con.jAccum || 0;
    const minJ = con.kind === "pull" ? 0 : -maxStepJ;
    const maxJ = con.kind === "push" ? 0 : maxStepJ;
    const newJ = clamp(oldJ + dJ, minJ, maxJ);
    const jDelta = newJ - oldJ;
    con.jAccum = newJ;

    if (Math.abs(jDelta) > 1e-7) {
      const jVec = scale3(dir, jDelta);
      a.vel = addScaled3(a.vel, scale3(jVec, invMA), METER_TO_STUD);
      b.vel = addScaled3(b.vel, scale3(jVec, -invMB), METER_TO_STUD);
      a.angMomentum = add3(a.angMomentum, cross3(rAM, jVec));
      b.angMomentum = sub3(b.angMomentum, cross3(rBM, jVec));
      a.omega = clampLen3(m3MulVec(a.inertiaInvWorld, sub3(a.angMomentum, a.lastLInt || [0, 0, 0])), 48);
      b.omega = clampLen3(m3MulVec(b.inertiaInvWorld, sub3(b.angMomentum, b.lastLInt || [0, 0, 0])), 48);
    }

    if (recordEvent && Math.abs(newJ) > 0.4) {
      const midPt = scale3(add3(pA, pB), 0.5);
      this.contactEvents.push({
        kind: `constraint-${con.kind}`,
        aId: a.id,
        bId: b.id,
        partA: con.aPart,
        partB: con.bPart,
        point: midPt,
        normal: [...dir],
        penetration: Math.max(0, -stretch),
        impulseNs: Math.abs(newJ),
        frictionNs: 0,
      });
    }
  }

  /**
   * Uniform spatial hash broad-phase returning unique candidate character pairs.
   * Deterministic order, O(N) average scaling for >2 characters.
   */
  _buildSpatialHashPairs() {
    const cell = this.spatialCellSize;
    const buckets = new Map();
    const pairSet = new Set();
    const pairs = [];
    for (let i = 0; i < this.characters.length; i++) {
      const c = this.characters[i];
      const cx = c.boundingSphere.center[0];
      const cy = c.boundingSphere.center[1];
      const cz = c.boundingSphere.center[2];
      const r = c.boundingSphere.radius + 0.15;
      const x0 = Math.floor((cx - r) / cell), x1 = Math.floor((cx + r) / cell);
      const y0 = Math.floor((cy - r) / cell), y1 = Math.floor((cy + r) / cell);
      const z0 = Math.floor((cz - r) / cell), z1 = Math.floor((cz + r) / cell);
      for (let ix = x0; ix <= x1; ix++) {
        for (let iy = y0; iy <= y1; iy++) {
          for (let iz = z0; iz <= z1; iz++) {
            const key = `${ix},${iy},${iz}`;
            let list = buckets.get(key);
            if (!list) {
              list = [];
              buckets.set(key, list);
            }
            for (const j of list) {
              const lo = j < i ? j : i;
              const hi = j < i ? i : j;
              const pKey = lo * 10000 + hi;
              if (!pairSet.has(pKey)) {
                pairSet.add(pKey);
                pairs.push([lo, hi]);
              }
            }
            list.push(i);
          }
        }
      }
    }
    this.telemetry.broadPhasePairs = pairs.length;
    return pairs;
  }

  _detectAllCollisions() {
    const contacts = [];
    const candidatePairs = this._buildSpatialHashPairs();

    // Character <-> Character (via spatial hash broad-phase + exact capsule narrow-phase)
    for (const [i, j] of candidatePairs) {
      const a = this.characters[i];
      const b = this.characters[j];
      if (((a.collisionGroup & b.collisionMask) === 0) || ((b.collisionGroup & a.collisionMask) === 0)) continue;
      const maxDist = a.boundingSphere.radius + b.boundingSphere.radius + 0.15;
      if (dist3(a.boundingSphere.center, b.boundingSphere.center) > maxDist) continue;

      for (let ci = 0; ci < a.capsules.length; ci++) {
        const ca = a.capsules[ci];
        for (let cj = 0; cj < b.capsules.length; cj++) {
          const cb = b.capsules[cj];
          const minR = ca.radius + cb.radius;
          const res = closestPointsSegmentSegment(ca.a, ca.b, cb.a, cb.b);
          if (res.distSq < minR * minR) {
            const d = Math.sqrt(Math.max(0, res.distSq));
            const pen = minR - d;
            const normal = d > 1e-6
              ? scale3(sub3(res.c2, res.c1), 1 / d)
              : norm3(sub3(b.com, a.com), [1, 0, 0]);
            const pt = addScaled3(res.c1, normal, ca.radius - pen * 0.5);
            contacts.push({
              kind: "char-char",
              a, b,
              capIdxA: ci,
              capIdxB: cj,
              partA: ca.part,
              partB: cb.part,
              point: pt,
              normal, // points from A -> B
              penetration: pen,
              restitution: Math.min(a.restitution, b.restitution),
              friction: Math.sqrt(a.friction * b.friction),
            });
            if (pen > this.telemetry.maxPenetrationStuds) this.telemetry.maxPenetrationStuds = pen;
            if (pen > a.maxPenetrationStuds) a.maxPenetrationStuds = pen;
            if (pen > b.maxPenetrationStuds) b.maxPenetrationStuds = pen;
          }
        }
      }
    }

    // Character <-> External Props (sphere vs capsules)
    for (const ch of this.characters) {
      for (const pr of this.props) {
        if (((ch.collisionGroup & pr.collisionMask) === 0) || ((pr.collisionGroup & ch.collisionMask) === 0)) continue;
        if (dist3(ch.boundingSphere.center, pr.pos) > ch.boundingSphere.radius + pr.radius + 0.15) continue;
        for (let ci = 0; ci < ch.capsules.length; ci++) {
          const cap = ch.capsules[ci];
          const cp = closestPointSegmentToPoint(cap.a, cap.b, pr.pos);
          const diff = sub3(pr.pos, cp);
          const d = len3(diff);
          const minR = cap.radius + pr.radius;
          if (d < minR) {
            const pen = minR - d;
            const normal = d > 1e-6 ? scale3(diff, 1 / d) : norm3(sub3(pr.pos, ch.com), [0, 0, -1]);
            const pt = addScaled3(cp, normal, cap.radius - pen * 0.5);
            contacts.push({
              kind: "char-prop",
              a: ch,
              b: pr,
              capIdxA: ci,
              capIdxB: -1,
              partA: cap.part,
              partB: pr.id,
              point: pt,
              normal,
              penetration: pen,
              restitution: Math.min(ch.restitution, pr.restitution),
              friction: Math.sqrt(ch.friction * pr.friction),
            });
            if (pen > this.telemetry.maxPenetrationStuds) this.telemetry.maxPenetrationStuds = pen;
          }
        }
      }
    }

    return contacts;
  }

  _prepareContactForPGS(c) {
    const isCharB = c.kind === "char-char";
    const a = c.a;
    const b = c.b;
    const n = c.normal;

    const rAM = scale3(sub3(c.point, a.com), STUD_TO_METER);
    const bCenter = isCharB ? b.com : b.pos;
    const rBM = scale3(sub3(c.point, bCenter), STUD_TO_METER);
    c.rAM = rAM;
    c.rBM = rBM;

    const invMA = 1 / a.massKg;
    const invMB = 1 / b.massKg;
    const invIB = isCharB ? b.inertiaInvWorld : null;

    const effAlong = (axis) => {
      const rAx = cross3(rAM, axis);
      const rBx = cross3(rBM, axis);
      const angA = dot3(cross3(m3MulVec(a.inertiaInvWorld, rAx), rAM), axis);
      const angB = isCharB ? dot3(cross3(m3MulVec(invIB, rBx), rBM), axis) : 0;
      return invMA + invMB + angA + angB;
    };

    c.invMA = invMA;
    c.invMB = invMB;
    c.effInvNormal = effAlong(n);

    // Orthonormal tangent basis (t1, t2) for exact 3D Coulomb friction cone
    const refAxis = Math.abs(n[0]) < 0.8 ? [1, 0, 0] : [0, 1, 0];
    c.t1 = norm3(cross3(refAxis, n), [0, 0, 1]);
    c.t2 = norm3(cross3(n, c.t1), [0, 1, 0]);
    c.effInvT1 = effAlong(c.t1);
    c.effInvT2 = effAlong(c.t2);

    const vAM0 = add3(scale3(a.vel, STUD_TO_METER), cross3(a.omega, rAM));
    const vBM0 = add3(scale3(b.vel, STUD_TO_METER), cross3(b.omega, rBM));
    const vn0 = dot3(sub3(vBM0, vAM0), n);

    // Measure initial impact KE & target Newton restitution velocity once before PGS iterations
    c.vBias = vn0 < -0.55 ? -c.restitution * vn0 : 0;
    c.jnAccum = 0;
    c.jt1Accum = 0;
    c.jt2Accum = 0;
    c.kePre = this._pairKineticEnergy(a, b, isCharB);
  }

  _pairKineticEnergy(a, b, isCharB) {
    const va = scale3(a.vel, STUD_TO_METER);
    const vb = scale3(b.vel, STUD_TO_METER);
    const keA = 0.5 * a.massKg * dot3(va, va) + 0.5 * dot3(a.omega, m3MulVec(a.inertiaWorld, a.omega));
    let keB = 0.5 * b.massKg * dot3(vb, vb);
    if (isCharB) {
      keB += 0.5 * dot3(b.omega, m3MulVec(b.inertiaWorld, b.omega));
    } else {
      const iProp = 0.4 * b.massKg * Math.pow(b.radius * STUD_TO_METER, 2);
      keB += 0.5 * iProp * dot3(b.omega, b.omega);
    }
    return keA + keB;
  }

  _resolveContactImpulsePGS(c) {
    if (c.effInvNormal < 1e-8) return;
    const isCharB = c.kind === "char-char";
    const a = c.a;
    const b = c.b;
    const n = c.normal;
    const rAM = c.rAM;
    const rBM = c.rBM;
    const invMA = c.invMA;
    const invMB = c.invMB;
    const lIntA = a.lastLInt || [0, 0, 0];
    const lIntB = isCharB ? (b.lastLInt || [0, 0, 0]) : null;

    // 1. Normal impulse with PGS clamping (jnAccum >= 0)
    const vAM = add3(scale3(a.vel, STUD_TO_METER), cross3(a.omega, rAM));
    const vBM = add3(scale3(b.vel, STUD_TO_METER), cross3(b.omega, rBM));
    const vn = dot3(sub3(vBM, vAM), n);
    const dJnRaw = -(vn - c.vBias) / c.effInvNormal;
    const maxJn = Math.max(a.massKg, b.massKg) * 48;
    const newJn = clamp(c.jnAccum + dJnRaw, 0, maxJn);
    const dJn = newJn - c.jnAccum;
    c.jnAccum = newJn;

    if (Math.abs(dJn) > 1e-8) {
      const jVec = scale3(n, dJn);
      a.vel = addScaled3(a.vel, scale3(jVec, -invMA), METER_TO_STUD);
      b.vel = addScaled3(b.vel, scale3(jVec, invMB), METER_TO_STUD);
      a.angMomentum = sub3(a.angMomentum, cross3(rAM, jVec));
      a.omega = clampLen3(m3MulVec(a.inertiaInvWorld, sub3(a.angMomentum, lIntA)), 48);
      if (isCharB) {
        b.angMomentum = add3(b.angMomentum, cross3(rBM, jVec));
        b.omega = clampLen3(m3MulVec(b.inertiaInvWorld, sub3(b.angMomentum, lIntB)), 48);
      } else {
        const iProp = 0.4 * b.massKg * Math.pow(b.radius * STUD_TO_METER, 2);
        b.omega = clampLen3(addScaled3(b.omega, cross3(rBM, jVec), 1 / Math.max(1e-4, iProp)), 48);
      }
    }

    // 2. 2D Tangential Coulomb friction impulse cone (||jt|| <= mu * jnAccum)
    if (c.jnAccum > 1e-6 && c.friction > 1e-4) {
      const vAM2 = add3(scale3(a.vel, STUD_TO_METER), cross3(a.omega, rAM));
      const vBM2 = add3(scale3(b.vel, STUD_TO_METER), cross3(b.omega, rBM));
      const vRel2 = sub3(vBM2, vAM2);
      const vt1 = dot3(vRel2, c.t1);
      const vt2 = dot3(vRel2, c.t2);
      let newT1 = c.jt1Accum - vt1 / Math.max(1e-6, c.effInvT1);
      let newT2 = c.jt2Accum - vt2 / Math.max(1e-6, c.effInvT2);
      const maxFt = c.friction * c.jnAccum;
      const tMag = Math.hypot(newT1, newT2);
      if (tMag > maxFt && tMag > 1e-9) {
        const sc = maxFt / tMag;
        newT1 *= sc;
        newT2 *= sc;
      }
      const dJt1 = newT1 - c.jt1Accum;
      const dJt2 = newT2 - c.jt2Accum;
      c.jt1Accum = newT1;
      c.jt2Accum = newT2;

      if (Math.abs(dJt1) > 1e-8 || Math.abs(dJt2) > 1e-8) {
        const jtVec = add3(scale3(c.t1, dJt1), scale3(c.t2, dJt2));
        a.vel = addScaled3(a.vel, scale3(jtVec, -invMA), METER_TO_STUD);
        b.vel = addScaled3(b.vel, scale3(jtVec, invMB), METER_TO_STUD);
        a.angMomentum = sub3(a.angMomentum, cross3(rAM, jtVec));
        a.omega = clampLen3(m3MulVec(a.inertiaInvWorld, sub3(a.angMomentum, lIntA)), 48);
        if (isCharB) {
          b.angMomentum = add3(b.angMomentum, cross3(rBM, jtVec));
          b.omega = clampLen3(m3MulVec(b.inertiaInvWorld, sub3(b.angMomentum, lIntB)), 48);
        }
      }
    }
  }

  _finalizeContactEvents(c) {
    const isCharB = c.kind === "char-char";
    const a = c.a;
    const b = c.b;
    const jn = c.jnAccum;
    const kePost = this._pairKineticEnergy(a, b, isCharB);
    this.telemetry.energyDissipatedJ += Math.max(0, c.kePre - kePost);
    this.telemetry.totalImpulsesNs += jn;

    if (jn > 0.5) {
      const n = c.normal;
      const jNormalVec = scale3(n, jn);
      const jtMag = Math.hypot(c.jt1Accum, c.jt2Accum);
      this.contactEvents.push({
        kind: c.kind,
        aId: a.id,
        bId: b.id,
        partA: c.partA,
        partB: c.partB,
        point: [...c.point],
        normal: [...n],
        penetration: c.penetration,
        impulseNs: jn,
        frictionNs: jtMag,
      });
      a.activeContacts.push({ point: [...c.point], normal: scale3(n, -1), part: c.partA, otherId: b.id, impulseNs: jn });
      if (isCharB) {
        b.activeContacts.push({ point: [...c.point], normal: [...n], part: c.partB, otherId: a.id, impulseNs: jn });
      }
      if (this.enableReaction) {
        applyFullBodyReaction(a, c.partA, scale3(jNormalVec, -1), c.point);
        if (isCharB) {
          applyFullBodyReaction(b, c.partB, jNormalVec, c.point);
        }
      }
    }
  }

  _resolveContactsPositionNGS(contacts, iters = this.positionIterations) {
    const SLOP = 0.012;
    const PERCENT = 0.72;
    const touched = new Set();

    for (let iter = 0; iter < iters; iter++) {
      let maxIterPen = 0;
      for (const c of contacts) {
        const a = c.a;
        const b = c.b;
        const isCharB = c.kind === "char-char";
        // When bodies already have a strong separating velocity from elastic restitution impulse
        // and overlap is tiny (< 0.055st), allow natural kinematic separation on the next substep
        // so orbital angular momentum (r x mv) is preserved without position-projection drift.
        if (c.vBias > 1.2 && c.penetration < 0.055) continue;
        let normal = c.normal;
        let pen = 0;

        if (isCharB) {
          const ca = a.capsules[c.capIdxA];
          const cb = b.capsules[c.capIdxB];
          if (!ca || !cb) continue;
          const res = closestPointsSegmentSegment(ca.a, ca.b, cb.a, cb.b);
          const minR = ca.radius + cb.radius;
          if (res.distSq >= minR * minR) continue;
          const d = Math.sqrt(Math.max(0, res.distSq));
          pen = minR - d;
          normal = d > 1e-6 ? scale3(sub3(res.c2, res.c1), 1 / d) : c.normal;
        } else {
          const cap = a.capsules[c.capIdxA];
          if (!cap) continue;
          const cp = closestPointSegmentToPoint(cap.a, cap.b, b.pos);
          const diff = sub3(b.pos, cp);
          const d = len3(diff);
          const minR = cap.radius + b.radius;
          if (d >= minR) continue;
          pen = minR - d;
          normal = d > 1e-6 ? scale3(diff, 1 / d) : c.normal;
        }

        const corrPen = pen - SLOP;
        if (corrPen <= 0) continue;
        if (corrPen > maxIterPen) maxIterPen = corrPen;

        const invMA = 1 / a.massKg;
        const invMB = 1 / b.massKg;
        const maxDisp = Math.min(0.45, corrPen * PERCENT);
        const corrMag = maxDisp / (invMA + invMB);
        const corr = scale3(normal, corrMag);
        a.rootPos = addScaled3(a.rootPos, corr, -invMA);
        if (a.rootPos[1] < this.groundY + 0.5) a.rootPos[1] = this.groundY + 0.5;
        updateCharacterGeometry(a);
        touched.add(a);
        if (isCharB) {
          b.rootPos = addScaled3(b.rootPos, corr, invMB);
          if (b.rootPos[1] < this.groundY + 0.5) b.rootPos[1] = this.groundY + 0.5;
          updateCharacterGeometry(b);
          touched.add(b);
        } else {
          b.pos = addScaled3(b.pos, corr, invMB);
          if (b.pos[1] < this.groundY + b.radius) b.pos[1] = this.groundY + b.radius;
        }
      }
      if (maxIterPen < 0.004) break;
    }
    return touched;
  }

  _resolvePostGroundOverlap(contacts) {
    // One lightweight horizontal-biased separation pass if ground clamping re-created overlap
    for (const c of contacts) {
      if (c.kind !== "char-char") continue;
      const ca = c.a.capsules[c.capIdxA];
      const cb = c.b.capsules[c.capIdxB];
      if (!ca || !cb) continue;
      const res = closestPointsSegmentSegment(ca.a, ca.b, cb.a, cb.b);
      const minR = ca.radius + cb.radius;
      if (res.distSq >= minR * minR) continue;
      const d = Math.sqrt(Math.max(0, res.distSq));
      const pen = minR - d - 0.003;
      if (pen <= 0) continue;
      let n = d > 1e-6 ? scale3(sub3(res.c2, res.c1), 1 / d) : c.normal;
      // Keep grounded feet from being pushed below floor by keeping vertical bias >= 0 when grounded
      if (c.a.grounded && n[1] > 0) n = norm3([n[0], 0, n[2]], [1, 0, 0]);
      const invMA = 1 / c.a.massKg;
      const invMB = 1 / c.b.massKg;
      const corrMag = Math.min(0.25, pen * 0.8) / (invMA + invMB);
      const corr = scale3(n, corrMag);
      c.a.rootPos = addScaled3(c.a.rootPos, corr, -invMA);
      c.b.rootPos = addScaled3(c.b.rootPos, corr, invMB);
      if (c.a.grounded) c.a.rootPos[1] = Math.max(c.a.rootPos[1], c.a.restRootY * 0.5);
      if (c.b.grounded) c.b.rootPos[1] = Math.max(c.b.rootPos[1], c.b.restRootY * 0.5);
      updateCharacterGeometry(c.a);
      updateCharacterGeometry(c.b);
    }
  }

  _resolveGroundContacts(ch, dt) {
    const gY = this.groundY;
    const evalKin = updateCharacterGeometry(ch);

    // Collect lowest foot corners + fallback body capsules (knees, torso, head, hands)
    let lowestY = Infinity;
    let lowestPt = null;
    let lowestPart = "LeftFoot";
    let leftF = false, rightF = false, leftH = false, rightH = false;

    const checkFoot = (footName) => {
      const p = ch.worldPos[footName];
      const q = ch.worldQuat[footName];
      const s = ch.bodyScale ?? 1.0;
      let minFootY = Infinity;
      for (const corner of FOOT_CORNERS_LOCAL) {
        const w = add3(p, rotateVecQ(scale3(corner, s), q));
        if (w[1] < minFootY) minFootY = w[1];
        if (w[1] < lowestY) {
          lowestY = w[1];
          lowestPt = w;
          lowestPart = footName;
        }
      }
      return minFootY <= gY + 0.14;
    };

    leftF = checkFoot("LeftFoot");
    rightF = checkFoot("RightFoot");

    // Check remaining body capsules so inverted/tumbling bodies never sink through floor
    for (const cap of ch.capsules) {
      const aY = cap.a[1] - cap.radius;
      const bY = cap.b[1] - cap.radius;
      if (aY < lowestY) { lowestY = aY; lowestPt = [cap.a[0], gY, cap.a[2]]; lowestPart = cap.part; }
      if (bY < lowestY) { lowestY = bY; lowestPt = [cap.b[0], gY, cap.b[2]]; lowestPart = cap.part; }
      if (cap.part === "LeftHand" && Math.min(aY, bY) <= gY + 0.16) leftH = true;
      if (cap.part === "RightHand" && Math.min(aY, bY) <= gY + 0.16) rightH = true;
    }

    const penetration = gY - lowestY;
    const grounded = penetration >= -0.04;
    ch.contacts = { LeftFoot: leftF, RightFoot: rightF, LeftHand: leftH, RightHand: rightH };

    if (grounded && penetration > -0.01) {
      const contactPt = lowestPt ? [lowestPt[0], gY, lowestPt[2]] : [ch.com[0], gY, ch.com[2]];
      const rM = scale3(sub3(contactPt, ch.com), STUD_TO_METER);

      // Floor penetration prevention
      if (penetration > 0) {
        ch.rootPos[1] += penetration;
        updateCharacterGeometry(ch);
      }

      const vPtM = add3(scale3(ch.vel, STUD_TO_METER), cross3(ch.omega, rM));
      const vn = vPtM[1];

      // Detect fresh landing transition for posture-sensitive cushioning & GRF tracking
      if (ch.wasAirborne && vn < -0.35) {
        const up = rotateVecQ([0, 1, 0], ch.rootQuat);
        const tiltDeg = Math.acos(clamp(up[1], -1, 1)) * (180 / Math.PI);
        const impactVy = Math.abs(ch.vel[1]);
        ch.landingState.lastImpactVy = impactVy;
        ch.landingState.lastLandingPosture = tiltDeg < 20 ? "upright" : tiltDeg < 55 ? "tilted" : "tumbling";
        ch.landingState.cushionVel -= clamp(impactVy * 0.42, 0.3, 6.0);
        ch.landingState.pitchOffsetRad = clamp(impactVy * 0.022, 0, 0.32);
        ch.landingState.lastGrfN = ch.massKg * (this.gravity * STUD_TO_METER + Math.abs(vn) * 18);
        if (this.enableReaction) {
          applyFullBodyReaction(ch, lowestPart, [0, ch.massKg * Math.abs(vn) * 0.85, 0], contactPt);
        }
      }

      // Ground normal impulse
      if (vn < 0) {
        const invM = 1 / ch.massKg;
        const n = [0, 1, 0];
        const rAxN = cross3(rM, n);
        const effInv = invM + dot3(cross3(m3MulVec(ch.inertiaInvWorld, rAxN), rM), n);
        const e = Math.abs(vn) < 1.0 ? 0 : this.groundRestitution;
        const jn = -(1 + e) * vn / Math.max(1e-6, effInv);
        const kePre = 0.5 * vn * vn / Math.max(1e-6, effInv);
        ch.vel[1] += jn * invM * METER_TO_STUD;
        ch.angMomentum = add3(ch.angMomentum, cross3(rM, [0, jn, 0]));
        // Only apply ground torque when strongly tilted or tumbling; upright stance keeps clean foot support
        const up = rotateVecQ([0, 1, 0], ch.rootQuat);
        if (up[1] < 0.85) {
          ch.omega = clampLen3(m3MulVec(ch.inertiaInvWorld, sub3(ch.angMomentum, ch.lastLInt || [0, 0, 0])), 24);
        } else {
          // Upright ground stabilization torque dissipates residual flip angular velocity safely
          ch.angMomentum = scale3(ch.angMomentum, Math.exp(-dt * 10));
          ch.omega = scale3(ch.omega, Math.exp(-dt * 10));
        }
        const kePost = 0.5 * Math.pow(vn + jn * effInv, 2) / Math.max(1e-6, effInv);
        this.telemetry.energyDissipatedJ += Math.max(0, kePre - kePost);
        this.telemetry.totalImpulsesNs += jn;

        // Ground Coulomb friction impulse on XZ plane
        const vtM = [vPtM[0], 0, vPtM[2]];
        const vtLen = len3(vtM);
        if (vtLen > 1e-3 && this.enableGroundLock) {
          const jtMax = this.groundFriction * jn;
          const jt = Math.min(jtMax, vtLen * ch.massKg);
          const fDir = scale3(vtM, -1 / vtLen);
          ch.vel[0] += fDir[0] * jt * invM * METER_TO_STUD;
          ch.vel[2] += fDir[2] * jt * invM * METER_TO_STUD;
        }
      } else if (this.enableGroundLock && ch.grounded) {
        // Gentle static contact friction when sliding slowly on floor
        const speedXZ = Math.hypot(ch.vel[0], ch.vel[2]);
        if (speedXZ > 0 && speedXZ < 0.35) {
          ch.vel[0] *= Math.exp(-dt * 18);
          ch.vel[2] *= Math.exp(-dt * 18);
        }
      }
      ch.grounded = true;
      ch.airborne = false;
    } else {
      ch.grounded = false;
      ch.airborne = true;
    }

    // Update landing cushion spring-damper
    const ls = ch.landingState;
    const cK = 140;
    const cC = 2 * Math.sqrt(cK) * 0.85;
    ls.cushionVel += (-cK * ls.cushionOffset - cC * ls.cushionVel) * dt;
    ls.cushionOffset = clamp(ls.cushionOffset + ls.cushionVel * dt, -0.65, 0.05);
    ls.pitchOffsetRad *= Math.exp(-8 * dt);
  }
}

export { updateCharacterGeometry };

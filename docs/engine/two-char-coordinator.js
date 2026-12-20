/**
 * AnimAi — Deterministic Two-Character Pose & Interaction Coordinator
 * -------------------------------------------------------------------
 * Plans two independent character motions from user start/end poses,
 * predicts potential contact timing analytically, runs BOTH an uncoupled
 * ("before") baseline and a fully coupled ("after") PhysicsWorld simulation
 * with collision impulses + optional sustained constraints (grab/push/pull),
 * and returns baked frame tracks ready for live 3D playback, ghost comparison,
 * WebM video recording, and JSON export.
 *
 * ZERO AI, ZERO cloud APIs, 100% deterministic.
 */

import { eulerDegToQuat, R15_PART_NAMES } from "./easing.js";
import {
  add3,
  clamp,
  dist3,
  dot3,
  len3,
  lookBasisQ,
  scale3,
  slerpQ,
  smoothstep,
  sub3,
} from "./math3d.js";
import {
  BASE_TOTAL_MASS_KG,
  buildAerialPosturePose,
  cloneLocalPose,
  createNeutralLocalPose,
  EARTH_GRAVITY_STUDS,
  STUD_TO_METER,
} from "./aerial-rigid-body.js";
import { createCharacterBody, PhysicsWorld } from "./collision-world.js";

function makePoseFromDeg(map) {
  const pose = createNeutralLocalPose();
  for (const [part, deg] of Object.entries(map)) {
    if (pose[part]) pose[part].quaternion = eulerDegToQuat(deg, "XYZ");
  }
  return pose;
}

export const POSE_PRESETS = {
  neutral: {
    label: "Neutral Standing",
    build: () => createNeutralLocalPose(),
  },
  guard_stance: {
    label: "Guard Stance",
    build: () => makePoseFromDeg({
      UpperTorso: [-12, 18, 0],
      Head: [8, -16, 0],
      LeftUpperArm: [-52, 18, -18],
      LeftLowerArm: [82, 0, 0],
      RightUpperArm: [-68, -22, 16],
      RightLowerArm: [96, 0, 0],
      LeftUpperLeg: [18, -8, -6],
      LeftLowerLeg: [-24, 0, 0],
      RightUpperLeg: [-14, 12, 6],
      RightLowerLeg: [-20, 0, 0],
    }),
  },
  push_extend: {
    label: "Two-Hand Push",
    build: () => makePoseFromDeg({
      UpperTorso: [-22, 0, 0],
      Head: [16, 0, 0],
      LeftUpperArm: [-88, 12, -8],
      LeftLowerArm: [14, 0, 0],
      RightUpperArm: [-88, -12, 8],
      RightLowerArm: [14, 0, 0],
      LeftUpperLeg: [28, 0, -6],
      LeftLowerLeg: [-36, 0, 0],
      RightUpperLeg: [-22, 0, 6],
      RightLowerLeg: [-18, 0, 0],
    }),
  },
  pull_brace: {
    label: "Pull / Grapple Brace",
    build: () => makePoseFromDeg({
      UpperTorso: [20, 0, 0],
      Head: [-16, 0, 0],
      LeftUpperArm: [-78, 18, -14],
      LeftLowerArm: [52, 0, 0],
      RightUpperArm: [-78, -18, 14],
      RightLowerArm: [52, 0, 0],
      LeftUpperLeg: [34, 0, -8],
      LeftLowerLeg: [-44, 0, 0],
      RightUpperLeg: [18, 0, 8],
      RightLowerLeg: [-28, 0, 0],
    }),
  },
  sprint_lean: {
    label: "Sprint / Charge",
    build: () => makePoseFromDeg({
      UpperTorso: [-26, -12, 0],
      Head: [20, 10, 0],
      LeftUpperArm: [-58, 0, -10],
      LeftLowerArm: [72, 0, 0],
      RightUpperArm: [46, 0, 10],
      RightLowerArm: [68, 0, 0],
      LeftUpperLeg: [-28, 0, 0],
      LeftLowerLeg: [-32, 0, 0],
      RightUpperLeg: [48, 0, 0],
      RightLowerLeg: [-28, 0, 0],
    }),
  },
  midair_tuck: {
    label: "Mid-Air Tuck",
    build: () => buildAerialPosturePose("tuck", 0.9),
  },
  midair_spread: {
    label: "Mid-Air Spread",
    build: () => buildAerialPosturePose("spread", 0.9),
  },
  jump_kick: {
    label: "Flying Kick",
    build: () => makePoseFromDeg({
      UpperTorso: [16, -18, -8],
      Head: [-12, 16, 6],
      LeftUpperArm: [-35, 0, -48],
      LeftLowerArm: [28, 0, 0],
      RightUpperArm: [-52, 0, 32],
      RightLowerArm: [46, 0, 0],
      RightUpperLeg: [78, 0, 6],
      RightLowerLeg: [-8, 0, 0],
      LeftUpperLeg: [24, 0, -8],
      LeftLowerLeg: [-92, 0, 0],
    }),
  },
  landing_crouch: {
    label: "Landing Absorb",
    build: () => makePoseFromDeg({
      UpperTorso: [-24, 0, 0],
      Head: [16, 0, 0],
      LeftUpperArm: [-42, 0, -24],
      LeftLowerArm: [48, 0, 0],
      RightUpperArm: [-42, 0, 24],
      RightLowerArm: [48, 0, 0],
      LeftUpperLeg: [58, 0, -10],
      LeftLowerLeg: [-96, 0, 0],
      LeftFoot: [32, 0, 0],
      RightUpperLeg: [58, 0, 10],
      RightLowerLeg: [-96, 0, 0],
      RightFoot: [32, 0, 0],
    }),
  },
};

export const POSE_PRESET_KEYS = Object.keys(POSE_PRESETS);

export function buildPresetPose(key) {
  const entry = POSE_PRESETS[key] || POSE_PRESETS.neutral;
  return cloneLocalPose(entry.build());
}

function blendLocalPoses(poseA, poseB, t) {
  const u = clamp(t, 0, 1);
  const out = createNeutralLocalPose();
  for (const name of R15_PART_NAMES) {
    if (name === "HumanoidRootPart" || name === "LowerTorso") continue;
    const qa = poseA[name]?.quaternion || [0, 0, 0, 1];
    const qb = poseB[name]?.quaternion || [0, 0, 0, 1];
    out[name].quaternion = slerpQ(qa, qb, u);
  }
  return out;
}

/**
 * Analytically predicts closest approach time & separation between two linear/ballistic paths.
 */
export function predictInteractionWindow(specA, specB, duration = 2.0) {
  const p0A = specA.startPos;
  const p0B = specB.startPos;
  const vA = scale3(sub3(specA.endPos, specA.startPos), 1 / Math.max(0.2, duration));
  const vB = scale3(sub3(specB.endPos, specB.startPos), 1 / Math.max(0.2, duration));
  const r0 = sub3(p0B, p0A);
  const vRel = sub3(vB, vA);
  const vv = dot3(vRel, vRel);
  const tClosest = vv > 1e-5 ? clamp(-dot3(r0, vRel) / vv, 0, duration) : 0;
  const dMin = len3(sub3(add3(p0B, scale3(vB, tClosest)), add3(p0A, scale3(vA, tClosest))));
  const touchThreshold = 1.9 * ((specA.bodyScale ?? 1) + (specB.bodyScale ?? 1)) * 0.5 + 0.5;
  return {
    willLikelyInteract: dMin <= touchThreshold,
    tClosest: Math.round(tClosest * 1000) / 1000,
    minDistanceStuds: Math.round(dMin * 1000) / 1000,
    touchThresholdStuds: Math.round(touchThreshold * 100) / 100,
  };
}

/**
 * Builds a deterministic controller for one character from start/end pose & motion intent.
 * IMPORTANT: After contact/reaction occurs, the controller backs off horizontal drive briefly
 * so physics impulses genuinely redirect the character instead of fighting them!
 */
function buildCoordinatedController(spec, duration) {
  const startPose = typeof spec.startPose === "string" ? buildPresetPose(spec.startPose) : cloneLocalPose(spec.startPose || createNeutralLocalPose());
  const endPose = typeof spec.endPose === "string" ? buildPresetPose(spec.endPose) : cloneLocalPose(spec.endPose || startPose);
  const moveTime = Math.max(0.25, duration - (spec.startDelay ?? 0));
  const dx = (spec.endPos[0] - spec.startPos[0]) / moveTime;
  const dz = (spec.endPos[2] - spec.startPos[2]) / moveTime;
  const speedXZ = Math.hypot(dx, dz);

  return (ch, t) => {
    const localT = t - (spec.startDelay ?? 0);
    const u = clamp(localT / moveTime, 0, 1);
    const eased = smoothstep(0, 1, u);
    const basePose = blendLocalPoses(startPose, endPose, eased);

    // Yield horizontal locomotion drive during impact stagger/balance recovery so physics rules!
    const recoveryYield = ch.balanceRecovery && ch.balanceRecovery.timer > 0.02
      ? clamp(1 - ch.balanceRecovery.timer * 1.4, 0, 0.35)
      : 1.0;

    if (localT < 0) {
      return { localPose: startPose, driveVelXZ: ch.grounded ? [0, 0] : null, postureStiffness: 185, postureDamping: 22 };
    }
    if (ch.airborne) {
      return {
        localPose: basePose,
        postureStiffness: 120,
        postureDamping: 18,
      };
    }
    // Slight braking near end of intended path
    const driveGain = (u > 0.9 ? (1 - u) / 0.1 : 1.0) * recoveryYield;
    return {
      localPose: basePose,
      driveVelXZ: speedXZ > 0.1 ? [dx * driveGain, dz * driveGain] : [0, 0],
      postureStiffness: 155,
      postureDamping: 20,
    };
  };
}

function buildScenarioWorld(config, enableCollisions) {
  const duration = clamp(config.duration ?? 2.2, 0.6, 8.0);
  const gravity = config.gravity ?? EARTH_GRAVITY_STUDS;
  const interaction = config.interaction || "collision"; // collision | push | pull | grab | none
  const world = new PhysicsWorld({
    gravity,
    enableCollisions,
    enableAero: config.enableAero !== false,
    enableReaction: config.enableReaction !== false,
    restitution: config.restitution ?? 0.32,
  });

  const makeChar = (id, label, colorTheme, spec) => {
    const scale = clamp(spec.bodyScale ?? 1.0, 0.65, 1.55);
    const mass = clamp(spec.massKg ?? BASE_TOTAL_MASS_KG, 30, 160);
    const restY = 2.25 * scale;
    const isAir = spec.mode === "airborne" || (spec.launchVy ?? 0) > 1.0 || spec.startPos[1] > restY + 0.3;
    const startPos = [spec.startPos[0], isAir ? Math.max(restY + 0.4, spec.startPos[1]) : restY, spec.startPos[2]];
    const dirXZ = sub3(spec.endPos, spec.startPos);
    const facing = Math.hypot(dirXZ[0], dirXZ[2]) > 0.05
      ? lookBasisQ([dirXZ[0], 0, dirXZ[2]], [0, 1, 0])
      : eulerDegToQuat([0, spec.facingDeg ?? 0, 0], "XYZ");

    const moveT = Math.max(0.25, duration - (spec.startDelay ?? 0));
    const vx = isAir ? (spec.endPos[0] - startPos[0]) / moveT : (spec.initVx ?? 0);
    const vz = isAir ? (spec.endPos[2] - startPos[2]) / moveT : (spec.initVz ?? 0);
    const vy = spec.launchVy ?? 0;

    return createCharacterBody({
      id,
      label,
      colorTheme,
      massKg: mass,
      bodyScale: scale,
      rootPos: startPos,
      rootQuat: facing,
      vel: [vx, vy, vz],
      omega: spec.initOmega ? [...spec.initOmega] : [0, 0, 0],
      restitution: clamp(spec.restitution ?? config.restitution ?? 0.35, 0, 0.92),
      friction: clamp(spec.friction ?? 0.62, 0, 1.4),
      localPose: typeof spec.startPose === "string" ? buildPresetPose(spec.startPose) : spec.startPose,
      controller: buildCoordinatedController(spec, duration),
    });
  };

  const chA = makeChar("A", config.charA.label || "Character A", "classic", config.charA);
  const chB = makeChar("B", config.charB.label || "Character B", "emerald", config.charB);
  world.addCharacter(chA);
  world.addCharacter(chB);

  // Attach sustained constraint automatically when interaction type requires grab/push/pull
  const prediction = predictInteractionWindow(config.charA, config.charB, duration);
  if (enableCollisions && (interaction === "grab" || interaction === "pull" || interaction === "push")) {
    const startWindow = clamp(prediction.tClosest - 0.35, 0, duration * 0.6);
    const endWindow = clamp(config.releaseTime ?? (startWindow + 1.1), startWindow + 0.25, duration);
    world.addConstraint({
      kind: interaction,
      aId: "A",
      aPart: config.charA.contactPart || "RightHand",
      bId: "B",
      bPart: config.charB.contactPart || "UpperTorso",
      restLen: interaction === "push" ? 2.2 : interaction === "pull" ? 1.85 : 1.75,
      startTime: startWindow,
      releaseTime: endWindow,
      maxImpulseNs: interaction === "push" ? 95 : 110,
      biasFactor: 0.22,
      pushSpeed: interaction === "push" ? 6.5 : 0,
    });
  }

  return { world, prediction, duration };
}

function snapshotCharacter(ch) {
  const joints = {};
  for (const name of R15_PART_NAMES) {
    if (name === "HumanoidRootPart") {
      joints[name] = { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    } else if (name === "LowerTorso") {
      joints[name] = {
        position: [ch.rootPos[0], ch.rootPos[1] - 2.25 * (ch.bodyScale ?? 1), ch.rootPos[2]],
        quaternion: [...ch.rootQuat],
      };
    } else {
      const p = ch.localPose[name];
      joints[name] = p ? { position: [...p.position], quaternion: [...p.quaternion] } : { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    }
  }
  return {
    rootPos: [...ch.rootPos],
    rootQuat: [...ch.rootQuat],
    com: [...ch.com],
    vel: [...ch.vel],
    omega: [...ch.omega],
    grounded: ch.grounded,
    airborne: ch.airborne,
    bodyScale: ch.bodyScale ?? 1,
    massKg: ch.massKg,
    joints,
  };
}

/**
 * Coordinates & solves both uncoupled ("before") and coupled ("after") simulations.
 */
export function coordinateTwoCharacterInteraction(config) {
  const sampleFps = clamp(config.sampleFps ?? 30, 15, 60);
  const sampleDt = 1 / sampleFps;

  const baseRun = buildScenarioWorld(config, false);
  const physRun = buildScenarioWorld(config, true);
  const duration = physRun.duration;
  const steps = Math.max(2, Math.ceil(duration * sampleFps));

  const frames = [];
  let maxDeviationA = 0;
  let maxDeviationB = 0;
  let peakImpulseNs = 0;
  let totalContacts = 0;
  let firstContactTime = null;
  let minPairDist = Infinity;
  let momentumAtContact = null;
  const allEvents = [];

  for (let i = 0; i <= steps; i++) {
    if (i > 0) {
      baseRun.world.advance(sampleDt);
      physRun.world.advance(sampleDt);
    }
    const uA = baseRun.world.getCharacter("A");
    const uB = baseRun.world.getCharacter("B");
    const cA = physRun.world.getCharacter("A");
    const cB = physRun.world.getCharacter("B");

    const devA = dist3(uA.com, cA.com);
    const devB = dist3(uB.com, cB.com);
    if (devA > maxDeviationA) maxDeviationA = devA;
    if (devB > maxDeviationB) maxDeviationB = devB;
    const pairDist = dist3(cA.com, cB.com);
    if (pairDist < minPairDist) minPairDist = pairDist;

    const frameEvents = physRun.world.contactEvents || [];
    if (frameEvents.length > 0) {
      totalContacts += frameEvents.length;
      if (firstContactTime === null) {
        firstContactTime = Math.round(physRun.world.time * 1000) / 1000;
        momentumAtContact = {
          pA: scale3(cA.vel, cA.massKg * STUD_TO_METER),
          pB: scale3(cB.vel, cB.massKg * STUD_TO_METER),
        };
      }
      for (const ev of frameEvents) {
        if (ev.impulseNs > peakImpulseNs) peakImpulseNs = ev.impulseNs;
        allEvents.push({ time: Math.round(physRun.world.time * 1000) / 1000, ...ev });
      }
    }

    frames.push({
      time: Math.round(physRun.world.time * 1000) / 1000,
      coupled: { A: snapshotCharacter(cA), B: snapshotCharacter(cB) },
      uncoupled: { A: snapshotCharacter(uA), B: snapshotCharacter(uB) },
      events: frameEvents.slice(0, 6).map((ev) => ({ ...ev })),
    });
  }

  return {
    config: {
      duration,
      interaction: config.interaction || "collision",
      charA: { ...config.charA },
      charB: { ...config.charB },
    },
    prediction: physRun.prediction,
    summary: {
      duration,
      frameCount: frames.length,
      sampleFps,
      firstContactTime,
      totalContacts,
      peakImpulseNs: Math.round(peakImpulseNs * 10) / 10,
      minPairDistanceStuds: Math.round(minPairDist * 1000) / 1000,
      maxDeviationAStuds: Math.round(maxDeviationA * 1000) / 1000,
      maxDeviationBStuds: Math.round(maxDeviationB * 1000) / 1000,
      maxPenetrationStuds: Math.round(physRun.world.telemetry.maxPenetrationStuds * 1000) / 1000,
      energyDissipatedJ: Math.round(physRun.world.telemetry.energyDissipatedJ * 10) / 10,
      constraintStretchMax: Math.round(physRun.world.telemetry.constraintStretchMax * 1000) / 1000,
      substepsMax: physRun.world.telemetry.substepsUsed,
      momentumAtContact,
    },
    events: allEvents.slice(0, 200),
    frames,
  };
}

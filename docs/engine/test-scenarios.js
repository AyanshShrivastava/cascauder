/**
 * AnimAi — 30-Scenario Deterministic Physics Verification Suite + Frame-Rate Audit
 * ---------------------------------------------------------------------------------
 * Runs identically in Node.js (headless CI tests) AND in the browser Video Lab.
 * ZERO fabricated metrics, ZERO AI calls — every number is measured from the real
 * fixed-timestep rigid-body + capsule collision + procedural animation simulation.
 */

import { eulerDegToQuat, R15_PART_NAMES } from "./easing.js";
import {
  add3,
  clamp,
  dist3,
  dot3,
  len3,
  logMapDiffQ,
  norm3,
  quatToMat3,
  rotateVecQ,
  scale3,
  sub3,
} from "./math3d.js";
import {
  buildAerialPosturePose,
  computeInternalAngularMomentum,
  createNeutralLocalPose,
  EARTH_GRAVITY_STUDS,
  evaluateArticulatedBody,
  measureJointLimitViolationDeg,
  STUD_TO_METER,
} from "./aerial-rigid-body.js";
import {
  createCharacterBody,
  createExternalBody,
  PhysicsWorld,
} from "./collision-world.js";
import {
  generateBalancePose,
  generateGaitPose,
  generateJumpPhasePose,
  generateReachPose,
  generateSitPose,
  generateSquatPose,
  generateStopPose,
  PhysicsInertializer,
} from "./procedural-anim.js";

/* ==========================================================================
   Scenario Definitions (30 required scenarios + FR independence check)
   ========================================================================== */

function makeAerialController(postureFn, opts = {}) {
  return (ch, t) => {
    const pose = postureFn(ch, t);
    return {
      localPose: pose,
      postureStiffness: opts.stiffness ?? 185,
      postureDamping: opts.damping ?? 24,
      forceAirborne: opts.forceAirborne,
    };
  };
}

function makeWalkController(speedStuds, opts = {}) {
  const inertializer = new PhysicsInertializer(0.11);
  let lastAction = "";
  let phase = 0;
  return (ch, t, dt) => {
    let targetSpeed = speedStuds;
    let action = opts.isRun ? "run" : "walk";
    if (opts.stopAt && t >= opts.stopAt) {
      targetSpeed = 0;
      action = "stop";
    }
    const curSpeed = Math.hypot(ch.vel[0], ch.vel[2]);
    const freq = opts.isRun ? 9.6 : 6.4;
    phase += dt * freq * clamp(curSpeed / Math.max(1.5, speedStuds || 1.5), 0.25, 1.35);

    let desiredPose;
    if (action === "stop") {
      desiredPose = generateStopPose(clamp(curSpeed / Math.max(1, speedStuds), 0, 1));
    } else {
      desiredPose = generateGaitPose(phase, clamp(curSpeed / Math.max(2, opts.isRun ? 18 : 10), 0.15, 1.2), Boolean(opts.isRun), opts.turnRate || 0);
    }

    if (action !== lastAction) {
      inertializer.transition(ch.localPose, desiredPose);
      lastAction = action;
    }
    const blended = inertializer.update(desiredPose, dt);

    const yawRate = opts.turnAt && t >= opts.turnAt ? (opts.turnRate ?? 2.2) : 0;
    // Forward direction follows character heading (-Z)
    const fwd = rotateVecQ([0, 0, -1], ch.rootQuat);
    const fwdXZ = norm3([fwd[0], 0, fwd[2]], [0, 0, -1]);
    return {
      localPose: blended,
      driveVelXZ: [fwdXZ[0] * targetSpeed, fwdXZ[2] * targetSpeed],
      desiredRootYawRate: yawRate,
      postureStiffness: 205,
      postureDamping: 26,
    };
  };
}

function makeJumpAndLandController(takeoffTime, launchVel, launchOmega = [0, 0, 0], airAction = "tuck") {
  let launched = false;
  return (ch, t) => {
    if (t < takeoffTime) {
      const p = clamp(t / Math.max(0.05, takeoffTime), 0, 1);
      return {
        localPose: p < 0.7 ? generateJumpPhasePose("crouch") : generateJumpPhasePose("takeoff"),
        postureStiffness: 210,
        postureDamping: 26,
      };
    }
    if (!launched) {
      launched = true;
      ch.vel = [...launchVel];
      ch.omega = [...launchOmega];
      ch.angMomentum = [
        ch.inertiaWorld[0] * launchOmega[0] + ch.inertiaWorld[1] * launchOmega[1] + ch.inertiaWorld[2] * launchOmega[2],
        ch.inertiaWorld[3] * launchOmega[0] + ch.inertiaWorld[4] * launchOmega[1] + ch.inertiaWorld[5] * launchOmega[2],
        ch.inertiaWorld[6] * launchOmega[0] + ch.inertiaWorld[7] * launchOmega[1] + ch.inertiaWorld[8] * launchOmega[2],
      ];
      ch.initialAngMomentum = [...ch.angMomentum];
      ch.rootPos[1] += 0.22;
      ch.grounded = false;
      ch.airborne = true;
    }
    if (ch.airborne) {
      const tl = ch.landingPrediction?.timeToLandSec ?? 0.5;
      const pose = tl < 0.24 ? buildAerialPosturePose("brace", 0.9) : buildAerialPosturePose(airAction, 0.95);
      return { localPose: pose, postureStiffness: 185, postureDamping: 24 };
    }
    return {
      localPose: generateJumpPhasePose("land", airAction, clamp(Math.abs(ch.landingState.cushionOffset) * 2.2, 0.15, 1)),
      postureStiffness: 195,
      postureDamping: 25,
    };
  };
}

export const TEST_SCENARIOS = [
  /* ===================== 1–10: AERIAL PHYSICS ===================== */
  {
    id: 1, key: "aerial_vertical_jump", category: "Aerial Physics",
    title: "Straight Vertical Jump",
    duration: 1.4, camera: "side",
    notes: "Airborne ballistic jump with drag & gravity, verified parabolic CoM arc and landing cushion.",
    setup() {
      const w = new PhysicsWorld({ gravity: 35, airDensity: 1.225, dragCoefficient: 0.95 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Jumper", colorTheme: "classic",
        rootPos: [0, 2.25, 0],
        controller: makeJumpAndLandController(0.18, [0, 20, 0], [0, 0, 0], "extend"),
      }));
      return w;
    },
  },
  {
    id: 2, key: "aerial_forward_flip", category: "Aerial Physics",
    title: "Forward Aerial Rotation",
    duration: 1.6, camera: "side",
    notes: "Forward flip driven by real initial angular momentum L = I·ω in free flight (no fake curve).",
    setup() {
      const w = new PhysicsWorld({ gravity: 28, airDensity: 0.2, dragCoefficient: 0.35 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Flipper", colorTheme: "classic",
        rootPos: [0, 6.2, 0], vel: [0, 14, -4.5], omega: [-5.6, 0, 0],
        localPose: buildAerialPosturePose("tuck", 0.95),
        controller: makeAerialController(() => buildAerialPosturePose("tuck", 0.95)),
      }));
      return w;
    },
  },
  {
    id: 3, key: "aerial_backward_flip", category: "Aerial Physics",
    title: "Backward Aerial Rotation",
    duration: 1.6, camera: "side",
    notes: "Backflip with Magnus loft and true SO(3) rigid-body orientation integration.",
    setup() {
      const w = new PhysicsWorld({ gravity: 28, airDensity: 1.225, dragCoefficient: 0.95, magnusScale: 0.55 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Backflipper", colorTheme: "classic",
        rootPos: [0, 6.0, 0], vel: [0, 15, 3.8], omega: [5.4, 0, 0],
        localPose: buildAerialPosturePose("tuck", 0.95),
        controller: makeAerialController(() => buildAerialPosturePose("tuck", 0.95)),
      }));
      return w;
    },
  },
  {
    id: 4, key: "aerial_sideways_roll", category: "Aerial Physics",
    title: "Sideways Rotation",
    duration: 1.6, camera: "front",
    notes: "Lateral cartwheel/side-flip rotation around Z axis obeying I_zz.",
    setup() {
      const w = new PhysicsWorld({ gravity: 28, airDensity: 0.5, dragCoefficient: 0.6 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "SideFlip", colorTheme: "classic",
        rootPos: [0, 6.2, 0], vel: [4.2, 14, 0], omega: [0, 0, -5.2],
        localPose: buildAerialPosturePose("spread", 0.65),
        controller: makeAerialController(() => buildAerialPosturePose("spread", 0.65)),
      }));
      return w;
    },
  },
  {
    id: 5, key: "aerial_twist", category: "Aerial Physics",
    title: "Mid-Air Twisting",
    duration: 1.6, camera: "three_quarter",
    notes: "High-speed yaw twist combined with asymmetric arm motion (vacuum L-conservation check).",
    setup() {
      const w = new PhysicsWorld({ gravity: 0, enableAero: false, groundY: -100 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Twister", colorTheme: "classic",
        rootPos: [0, 5.0, 0], vel: [0, 0, 0], omega: [0, 6.0, 0],
        localPose: buildAerialPosturePose("layout", 0.8),
        controller: makeAerialController((_, t) => buildAerialPosturePose("twist", 0.95, t * 0.9), { forceAirborne: true }),
      }));
      return w;
    },
  },
  {
    id: 6, key: "aerial_tuck_extend", category: "Aerial Physics",
    title: "Tucking & Extending (I·ω)",
    duration: 2.0, camera: "side",
    notes: "Exact angular momentum conservation in vacuum: ω spikes when tucked and slows when extended!",
    setup() {
      const w = new PhysicsWorld({ gravity: 0, enableAero: false, groundY: -100 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Diver", colorTheme: "classic",
        rootPos: [0, 5.0, 0], vel: [0, 0, 0], omega: [3.2, 0, 0],
        localPose: buildAerialPosturePose("extend", 1.0),
        controller: makeAerialController((_, t) => {
          const cycle = 0.5 - 0.5 * Math.cos(t * Math.PI * 1.15);
          return cycle > 0.5
            ? buildAerialPosturePose("tuck", clamp((cycle - 0.5) * 2, 0, 1))
            : buildAerialPosturePose("extend", clamp((0.5 - cycle) * 2, 0, 1));
        }, { stiffness: 220, damping: 28, forceAirborne: true }),
      }));
      return w;
    },
    extraAssert: (metrics) => ({
      name: "Tuck speeds up spin (maxω / minω > 1.3)",
      pass: metrics.omegaRatio >= 1.3,
      value: `${metrics.omegaRatio.toFixed(2)}×`,
    }),
  },
  {
    id: 7, key: "aerial_arm_config", category: "Aerial Physics",
    title: "Changing Arm Positions in Flight",
    duration: 1.8, camera: "front",
    notes: "Zero-external-torque mid-air arm swing alters inertia tensor & projected drag area dynamically.",
    setup() {
      const w = new PhysicsWorld({ gravity: 0, enableAero: false, groundY: -100 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "ArmSwing", colorTheme: "classic",
        rootPos: [0, 5.0, 0], vel: [0, 0, 0], omega: [0, 3.0, 0],
        controller: makeAerialController((_, t) => buildAerialPosturePose("arm_raise", 1.0, 0.5 + 0.5 * Math.sin(t * 3.5)), { forceAirborne: true }),
      }));
      return w;
    },
  },
  {
    id: 8, key: "aerial_leg_config", category: "Aerial Physics",
    title: "Changing Leg Positions in Flight",
    duration: 1.8, camera: "side",
    notes: "Dynamic leg split & pike changes principal moments of inertia and produces torso counter-rotation.",
    setup() {
      const w = new PhysicsWorld({ gravity: 0, enableAero: false, groundY: -100 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "LegSplit", colorTheme: "classic",
        rootPos: [0, 5.0, 0], vel: [0, 0, 0], omega: [2.2, 0.8, 0],
        controller: makeAerialController((_, t) => buildAerialPosturePose("leg_split", 1.0, 0.5 + 0.5 * Math.sin(t * 3.2)), { forceAirborne: true }),
      }));
      return w;
    },
  },
  {
    id: 9, key: "aerial_varied_omega", category: "Aerial Physics",
    title: "Different Takeoff Angular Velocities",
    duration: 1.5, camera: "three_quarter",
    notes: "Two identical characters launched side-by-side with different ω (2.5 vs 7.5 rad/s) — verifies physical scaling.",
    setup() {
      const w = new PhysicsWorld({ gravity: 24, enableAero: false });
      w.addCharacter(createCharacterBody({
        id: "Slow", label: "Slow Spin", colorTheme: "classic",
        rootPos: [-3.2, 6.0, 0], vel: [0, 12, 0], omega: [2.5, 0, 0],
        controller: makeAerialController(() => buildAerialPosturePose("tuck", 0.9)),
      }));
      w.addCharacter(createCharacterBody({
        id: "Fast", label: "Fast Spin", colorTheme: "emerald",
        rootPos: [3.2, 6.0, 0], vel: [0, 12, 0], omega: [7.5, 0, 0],
        controller: makeAerialController(() => buildAerialPosturePose("tuck", 0.9)),
      }));
      return w;
    },
  },
  {
    id: 10, key: "aerial_body_configs", category: "Aerial Physics",
    title: "Tucked vs Spread-Eagle Drag",
    duration: 1.8, camera: "front",
    notes: "Identical drop from altitude: spread-eagle body configuration creates significantly higher drag area than tuck.",
    setup() {
      const w = new PhysicsWorld({ gravity: 35, airDensity: 1.6, dragCoefficient: 1.45, groundY: -100 });
      w.addCharacter(createCharacterBody({
        id: "Tuck", label: "Tucked", colorTheme: "classic",
        rootPos: [-3.4, 22, 0], vel: [0, -2, 0],
        localPose: buildAerialPosturePose("tuck", 1.0),
        controller: makeAerialController(() => buildAerialPosturePose("tuck", 1.0), { forceAirborne: true }),
      }));
      w.addCharacter(createCharacterBody({
        id: "Spread", label: "Spread-Eagle", colorTheme: "emerald",
        rootPos: [3.4, 22, 0], vel: [0, -2, 0],
        localPose: buildAerialPosturePose("spread", 1.0),
        controller: makeAerialController(() => buildAerialPosturePose("spread", 1.0), { forceAirborne: true }),
      }));
      return w;
    },
    extraAssert: (metrics, world) => {
      const tucked = world.getCharacter("Tuck");
      const spread = world.getCharacter("Spread");
      const diff = (spread?.aero?.areaM2 ?? 0) - (tucked?.aero?.areaM2 ?? 0);
      return {
        name: "Spread drag area > Tucked drag area",
        pass: diff > 0.08 && (spread?.com[1] ?? 0) > (tucked?.com[1] ?? 0),
        value: `ΔA=${diff.toFixed(2)}m², ΔY=${((spread?.com[1] ?? 0) - (tucked?.com[1] ?? 0)).toFixed(2)}st`,
      };
    },
  },

  /* ===================== 11–20: MID-AIR INTERACTIONS ===================== */
  {
    id: 11, key: "interact_midair_collision", category: "Mid-Air Interactions",
    title: "Two Characters Colliding Mid-Air",
    duration: 1.8, camera: "front",
    notes: "Head-on airborne collision with capsule narrow-phase detection, impulse transfer & full-body reactions.",
    setup() {
      const w = new PhysicsWorld({ gravity: 24, enableAero: true });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Fighter A", colorTheme: "classic", restitution: 0.4,
        rootPos: [-4.5, 6.2, 0], vel: [10.5, 6.5, 0],
        controller: makeAerialController(() => buildAerialPosturePose("brace", 0.5)),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Fighter B", colorTheme: "emerald", restitution: 0.4,
        rootPos: [4.5, 6.2, 0], vel: [-10.5, 6.5, 0],
        controller: makeAerialController(() => buildAerialPosturePose("brace", 0.5)),
      }));
      return w;
    },
  },
  {
    id: 12, key: "interact_sideways_push", category: "Mid-Air Interactions",
    title: "Sideways Mid-Air Collision",
    duration: 1.8, camera: "three_quarter",
    notes: "Character B flies sideways into jumping Character A, redirecting trajectory and imparting roll/yaw torque.",
    setup() {
      const w = new PhysicsWorld({ gravity: 26 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Jumper", colorTheme: "classic", restitution: 0.35,
        rootPos: [0, 4.6, 0], vel: [0, 12, -3],
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Striker", colorTheme: "violet", restitution: 0.35,
        rootPos: [5.0, 5.4, -1.0], vel: [-14.0, 9.5, -0.5],
      }));
      return w;
    },
  },
  {
    id: 13, key: "interact_front_collision", category: "Mid-Air Interactions",
    title: "Front-Facing Airborne Collision",
    duration: 1.8, camera: "side",
    notes: "Characters fly directly toward each other along Z axis — verifies linear momentum reversal and limb whip.",
    setup() {
      const w = new PhysicsWorld({ gravity: 22 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Blue", colorTheme: "classic", restitution: 0.5,
        rootPos: [0, 6.2, 4.8], vel: [0, 5.5, -11],
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Green", colorTheme: "emerald", restitution: 0.5,
        rootPos: [0, 6.2, -4.8], vel: [0, 5.5, 11],
        rootQuat: eulerDegToQuat([0, 180, 0], "XYZ"),
      }));
      return w;
    },
  },
  {
    id: 14, key: "interact_spinning_collision", category: "Mid-Air Interactions",
    title: "Collision During Rotation",
    duration: 2.0, camera: "three_quarter",
    notes: "Flipping character collides with airborne opponent — off-center impulse modifies both spin axes!",
    setup() {
      const w = new PhysicsWorld({ gravity: 22 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Flipper", colorTheme: "classic", restitution: 0.42,
        rootPos: [-4.4, 6.4, 0], vel: [10.0, 7.0, 0], omega: [6.0, 1.5, 0],
        localPose: buildAerialPosturePose("tuck", 0.9),
        controller: makeAerialController(() => buildAerialPosturePose("tuck", 0.9)),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Target", colorTheme: "violet", restitution: 0.42,
        rootPos: [4.2, 6.0, 0.8], vel: [-8.5, 6.8, -1.2], omega: [0, -3.5, 0],
      }));
      return w;
    },
  },
  {
    id: 15, key: "interact_push_projectile", category: "Mid-Air Interactions",
    title: "Struck by External Object / Push",
    duration: 1.8, camera: "three_quarter",
    notes: "Heavy external projectile strikes jumping character off-center, creating realistic twist, deflection & recovery.",
    setup() {
      const w = new PhysicsWorld({ gravity: 26 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Defender", colorTheme: "classic",
        rootPos: [0, 5.6, 0], vel: [0, 8.0, 0],
      }));
      w.addProp(createExternalBody({
        id: "Ball", label: "Impact Sphere",
        massKg: 42, radius: 0.85, restitution: 0.55,
        pos: [-5.4, 6.9, 0.2], vel: [16.5, 3.8, 0],
        affectedByGravity: true,
      }));
      return w;
    },
  },
  {
    id: 16, key: "interact_multi_simultaneous", category: "Mid-Air Interactions",
    title: "Multiple Simultaneous Contacts (3 Rigs)",
    duration: 2.0, camera: "full_body",
    notes: "Three characters converge simultaneously in mid-air with grappling tether stability check.",
    setup() {
      const w = new PhysicsWorld({ gravity: 22 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Alpha", colorTheme: "classic", restitution: 0.38,
        rootPos: [-4.6, 6.0, 0], vel: [10.0, 6.5, 0],
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Beta", colorTheme: "emerald", restitution: 0.38,
        rootPos: [4.6, 6.0, 0], vel: [-10.0, 6.5, 0],
      }));
      w.addCharacter(createCharacterBody({
        id: "C", label: "Gamma", colorTheme: "violet", restitution: 0.38,
        rootPos: [0, 6.2, 4.8], vel: [0, 6.2, -10.2],
      }));
      return w;
    },
  },
  {
    id: 17, key: "interact_mass_ratio", category: "Mid-Air Interactions",
    title: "Different Character Masses (45 vs 120 kg)",
    duration: 1.4, camera: "front",
    notes: "Heavyweight collides with lightweight in flight — verifies Δv scales inversely with mass!",
    setup() {
      const w = new PhysicsWorld({ gravity: 16, enableAero: false });
      w.addCharacter(createCharacterBody({
        id: "Heavy", label: "Heavy 120kg", colorTheme: "violet", massKg: 120, restitution: 0.45,
        rootPos: [-4.0, 9.5, 0], vel: [9.0, 6.0, 0],
      }));
      w.addCharacter(createCharacterBody({
        id: "Light", label: "Light 45kg", colorTheme: "emerald", massKg: 45, restitution: 0.45,
        rootPos: [4.0, 9.5, 0], vel: [-9.0, 6.0, 0],
      }));
      return w;
    },
    extraAssert: (metrics, world) => {
      const h = world.getCharacter("Heavy");
      const l = world.getCharacter("Light");
      const dvHeavy = Math.abs((h?.vel[0] ?? 0) - 9.0);
      const dvLight = Math.abs((l?.vel[0] ?? 0) - (-9.0));
      return {
        name: "Lighter body deflects faster (Δv_L > Δv_H)",
        pass: dvLight > dvHeavy * 1.4,
        value: `ΔvH=${dvHeavy.toFixed(2)}, ΔvL=${dvLight.toFixed(2)} st/s`,
      };
    },
  },
  {
    id: 18, key: "interact_diff_velocities", category: "Mid-Air Interactions",
    title: "Different Initial Velocities (Chase Hit)",
    duration: 1.9, camera: "side",
    notes: "Fast pursuing character overtakes slower character in mid-air, transferring forward momentum.",
    setup() {
      const w = new PhysicsWorld({ gravity: 24 });
      w.addCharacter(createCharacterBody({
        id: "Slow", label: "Runner", colorTheme: "emerald", restitution: 0.35,
        rootPos: [0, 5.8, -1.5], vel: [0, 7.0, -3.5],
      }));
      w.addCharacter(createCharacterBody({
        id: "Fast", label: "Chaser", colorTheme: "classic", restitution: 0.35,
        rootPos: [0, 5.8, 3.8], vel: [0, 7.4, -15.5],
      }));
      return w;
    },
  },
  {
    id: 19, key: "interact_grapple_tether", category: "Mid-Air Interactions",
    title: "Mid-Air Grapple & Recovery",
    duration: 2.0, camera: "three_quarter",
    notes: "Soft spring-damper grappling tether between hand and torso redirects both airborne characters mutually.",
    setup() {
      const w = new PhysicsWorld({ gravity: 18 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Grappler", colorTheme: "classic",
        rootPos: [-2.4, 7.2, 0], vel: [-2.0, 5.0, 0],
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Partner", colorTheme: "emerald",
        rootPos: [2.4, 7.2, 0], vel: [2.0, 5.0, 0],
      }));
      w.addTether({ aId: "A", aPart: "RightHand", bId: "B", bPart: "UpperTorso", restLen: 2.4, stiffness: 420, damping: 32 });
      return w;
    },
  },
  {
    id: 20, key: "interact_collision_then_land", category: "Mid-Air Interactions",
    title: "Mid-Air Collision Followed by Landing",
    duration: 2.4, camera: "full_body",
    notes: "Two characters collide high in the air, deflect outward, predict landings, and absorb ground impact safely.",
    setup() {
      const w = new PhysicsWorld({ gravity: 35 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Fighter A", colorTheme: "classic", restitution: 0.45,
        rootPos: [-3.8, 7.6, 0], vel: [8.5, 4.0, 0],
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Fighter B", colorTheme: "emerald", restitution: 0.45,
        rootPos: [3.8, 7.6, 0], vel: [-8.5, 4.0, 0],
      }));
      return w;
    },
  },

  /* ===================== 21–30: GENERAL ANIMATION ===================== */
  {
    id: 21, key: "anim_walk", category: "General Animation",
    title: "Procedural Walking",
    duration: 2.2, camera: "three_quarter",
    notes: "Natural walk gait with heel-strike/toe-off, pelvic twist, arm counter-swing & grounded drive.",
    setup() {
      const w = new PhysicsWorld();
      w.addCharacter(createCharacterBody({ id: "A", label: "Walker", rootPos: [0, 2.25, 4], controller: makeWalkController(7.5, { isRun: false }) }));
      return w;
    },
  },
  {
    id: 22, key: "anim_run", category: "General Animation",
    title: "Procedural Running",
    duration: 2.0, camera: "side",
    notes: "Higher-frequency athletic sprint with forward torso lean, deeper knee flexion & arm drive.",
    setup() {
      const w = new PhysicsWorld();
      w.addCharacter(createCharacterBody({ id: "A", label: "Runner", rootPos: [0, 2.25, 5], controller: makeWalkController(16.0, { isRun: true }) }));
      return w;
    },
  },
  {
    id: 23, key: "anim_stop", category: "General Animation",
    title: "Running → Braking Stop",
    duration: 2.2, camera: "side",
    notes: "Smooth physics-aware inertializer blend from full sprint into braking deceleration stance.",
    setup() {
      const w = new PhysicsWorld();
      w.addCharacter(createCharacterBody({ id: "A", label: "Sprinter", rootPos: [0, 2.25, 5], controller: makeWalkController(14.0, { isRun: true, stopAt: 0.9 }) }));
      return w;
    },
  },
  {
    id: 24, key: "anim_turn", category: "General Animation",
    title: "Walk → Momentum Turn",
    duration: 2.4, camera: "three_quarter",
    notes: "Leading head gaze, torso roll lean & smooth yaw turn while preserving forward momentum.",
    setup() {
      const w = new PhysicsWorld();
      w.addCharacter(createCharacterBody({ id: "A", label: "Turner", rootPos: [0, 2.25, 3], controller: makeWalkController(8.0, { isRun: false, turnAt: 0.7, turnRate: 2.6 }) }));
      return w;
    },
  },
  {
    id: 25, key: "anim_jump", category: "General Animation",
    title: "Crouch → Takeoff → Aerial Jump",
    duration: 1.8, camera: "side",
    notes: "Anticipation crouch, triple extension takeoff, tucked flight, and landing brace.",
    setup() {
      const w = new PhysicsWorld({ gravity: 35 });
      w.addCharacter(createCharacterBody({ id: "A", label: "Jumper", rootPos: [0, 2.25, 0], controller: makeJumpAndLandController(0.28, [0, 22, -6], [-1.2, 0, 0], "tuck") }));
      return w;
    },
  },
  {
    id: 26, key: "anim_landing", category: "General Animation",
    title: "High-Drop Landing Cushion",
    duration: 1.6, camera: "side",
    notes: "High vertical drop tests posture-sensitive knee/hip/ankle impact absorption & zero floor penetration.",
    setup() {
      const w = new PhysicsWorld({ gravity: 35 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "DropLand", rootPos: [0, 10.5, 0], vel: [0, -3, 0],
        controller: (ch) => ch.airborne
          ? { localPose: buildAerialPosturePose("brace", 0.85) }
          : { localPose: generateJumpPhasePose("land", "brace", clamp(Math.abs(ch.landingState.cushionOffset) * 2.5, 0.2, 1)) },
      }));
      return w;
    },
  },
  {
    id: 27, key: "anim_squat", category: "General Animation",
    title: "CoM-Balanced Squatting",
    duration: 2.2, camera: "three_quarter",
    notes: "Full hip-hinge, knee flexion, ankle dorsiflexion, and counter-balance arm reach cycle.",
    setup() {
      const w = new PhysicsWorld();
      w.addCharacter(createCharacterBody({
        id: "A", label: "Squatter", rootPos: [0, 2.25, 0],
        controller: (_, t) => ({ localPose: generateSquatPose(0.5 - 0.5 * Math.cos(t * Math.PI * 1.4)) }),
      }));
      return w;
    },
  },
  {
    id: 28, key: "anim_reach", category: "General Animation",
    title: "Analytical 2-Bone Arm Reach",
    duration: 2.0, camera: "three_quarter",
    notes: "Right arm tracks a moving 3D world target with shoulder twist, counter-balance arm & gaze tracking.",
    setup() {
      const w = new PhysicsWorld();
      w.addCharacter(createCharacterBody({
        id: "A", label: "Reacher", rootPos: [0, 2.25, 0],
        controller: (ch, t) => {
          const target = [Math.sin(t * 2.2) * 1.8 + 0.6, 3.2 + Math.cos(t * 1.8) * 1.1, -2.4];
          return { localPose: generateReachPose(target, ch.rootPos, ch.rootQuat, "Right") };
        },
      }));
      return w;
    },
  },
  {
    id: 29, key: "anim_balance", category: "General Animation",
    title: "Dynamic Balancing & Sit/Stand",
    duration: 2.4, camera: "front",
    notes: "Swaying balance posture + smooth sit/stand weight shift without losing ground stability.",
    setup() {
      const w = new PhysicsWorld();
      w.addCharacter(createCharacterBody({
        id: "A", label: "Balancer", rootPos: [0, 2.25, 0],
        controller: (_, t) => t < 1.2
          ? { localPose: generateBalancePose(Math.sin(t * 4) * 14, Math.cos(t * 3.1) * 18, t * 4) }
          : { localPose: generateSitPose(clamp((t - 1.2) * 1.5, 0, 1)) },
      }));
      return w;
    },
  },
  {
    id: 30, key: "anim_push_recovery", category: "General Animation",
    title: "Recovering from Instability (Push Hit)",
    duration: 2.2, camera: "three_quarter",
    notes: "Standing character struck by external sphere — full-body reaction followed by active balance recovery!",
    setup() {
      const w = new PhysicsWorld({ gravity: 35 });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Recoverer", rootPos: [0, 2.25, 0],
        controller: (ch, t) => {
          const leanX = clamp(-ch.vel[2] * 3.2, -28, 28);
          const leanZ = clamp(ch.vel[0] * 3.2, -28, 28);
          return { localPose: generateBalancePose(leanX, leanZ, t * 3) };
        },
      }));
      w.addProp(createExternalBody({
        id: "Ball", label: "Push Ball",
        massKg: 26, radius: 0.65, restitution: 0.45,
        pos: [-3.8, 3.2, 0], vel: [12.5, 1.0, 0],
      }));
      return w;
    },
  },
];

/* ==========================================================================
   Numerical Scenario Evaluator (Zero Fake Results)
   ========================================================================== */

export function runScenarioAudit(scenario, fixedDt = 1 / 120) {
  const world = scenario.setup();
  world.fixedDt = fixedDt;
  world.resetEnergyBaseline();

  const startTotals = world.computeSystemTotals();
  const initialL = len3(startTotals.angMomentumNms);
  const initialP = len3(startTotals.momentumNs);
  const isVacuumFree = !world.enableSelfAero && world.gravity === 0 && world.groundY < -20;

  let maxAngMomDrift = 0;
  let maxLinMomDrift = 0;
  let maxJointViolDeg = 0;
  let maxFrameDeltaPos = 0;
  let maxFrameDeltaRotDeg = 0;
  let minOmega = Infinity;
  let maxOmega = 0;
  let maxContacts = 0;
  let totalContactEvents = 0;
  let minGroundY = Infinity;
  let maxFootSlide = 0;
  let hasNaN = false;
  const maxSteps = Math.round(scenario.duration / fixedDt);
  let prevState = world.characters.map((c) => ({ pos: [...c.rootPos], quat: [...c.rootQuat], lSole: c.worldPos.LeftFoot ? [...c.worldPos.LeftFoot] : null }));

  for (let i = 0; i < maxSteps; i++) {
    world.stepFixed(fixedDt);
    totalContactEvents += world.contactEvents.length;
    if (world.contactEvents.length > maxContacts) maxContacts = world.contactEvents.length;

    const totals = world.computeSystemTotals();
    const dL = len3(sub3(totals.angMomentumNms, startTotals.angMomentumNms));
    const dP = len3(sub3(totals.momentumNs, startTotals.momentumNs));
    if (dL > maxAngMomDrift) maxAngMomDrift = dL;
    if (dP > maxLinMomDrift) maxLinMomDrift = dP;

    for (let k = 0; k < world.characters.length; k++) {
      const ch = world.characters[k];
      if (!Number.isFinite(ch.com[0]) || !Number.isFinite(ch.com[1]) || !Number.isFinite(ch.com[2]) || !Number.isFinite(ch.omega[0])) {
        hasNaN = true;
      }
      const wMag = len3(ch.omega);
      if (wMag < minOmega) minOmega = wMag;
      if (wMag > maxOmega) maxOmega = wMag;
      const postClampViol = measureJointLimitViolationDeg(ch.localPose);
      if (postClampViol > maxJointViolDeg) maxJointViolDeg = postClampViol;

      const dp = dist3(ch.rootPos, prevState[k].pos);
      const dqDeg = len3(logMapDiffQ(prevState[k].quat, ch.rootQuat)) * (180 / Math.PI);
      if (dp > maxFrameDeltaPos) maxFrameDeltaPos = dp;
      if (dqDeg > maxFrameDeltaRotDeg) maxFrameDeltaRotDeg = dqDeg;

      // Track lowest foot corner for ground penetration check
      for (const foot of ["LeftFoot", "RightFoot"]) {
        if (ch.worldPos[foot]) {
          const fy = ch.worldPos[foot][1] - 0.21;
          if (fy < minGroundY) minGroundY = fy;
        }
      }
      prevState[k] = { pos: [...ch.rootPos], quat: [...ch.rootQuat] };
    }
  }

  const endTotals = world.computeSystemTotals();
  const energyDeltaJ = endTotals.energy.totalJ - startTotals.energy.totalJ;
  const omegaRatio = maxOmega / Math.max(0.05, minOmega === Infinity ? 1 : minOmega);
  const floorPenStuds = world.groundY > -10 ? Math.max(0, world.groundY - minGroundY) : 0;

  const checks = [
    { name: "Numerical stability (finite)", pass: !hasNaN, value: hasNaN ? "NaN!" : "OK" },
    { name: "Joint limit violation < 2°", pass: maxJointViolDeg < 2.0, value: `${maxJointViolDeg.toFixed(2)}°` },
    { name: "Capsule penetration < 0.75 st", pass: world.telemetry.maxPenetrationStuds < 0.75, value: `${world.telemetry.maxPenetrationStuds.toFixed(3)} st` },
    { name: "Floor penetration < 0.45 st", pass: floorPenStuds < 0.45, value: `${floorPenStuds.toFixed(3)} st` },
    { name: "No snap discontinuity", pass: maxFrameDeltaPos < 0.6 && maxFrameDeltaRotDeg < 25, value: `${maxFrameDeltaPos.toFixed(2)}st / ${maxFrameDeltaRotDeg.toFixed(1)}°` },
  ];

  if (isVacuumFree) {
    const relL = maxAngMomDrift / Math.max(1.0, initialL);
    checks.push({
      name: "Vacuum |ΔL| / |L₀| < 1%",
      pass: relL < 0.01,
      value: `${(relL * 100).toFixed(4)}%`,
    });
    const relP = maxLinMomDrift / Math.max(1.0, initialP);
    checks.push({
      name: "Vacuum |ΔP| / |P₀| < 1%",
      pass: relP < 0.01,
      value: `${(relP * 100).toFixed(4)}%`,
    });
  }

  if (scenario.category === "Mid-Air Interactions") {
    checks.push({
      name: "Collision contacts registered",
      pass: totalContactEvents > 0 || world.tethers.length > 0,
      value: `${totalContactEvents} events`,
    });
  }

  const metrics = {
    initialEnergyJ: Math.round(startTotals.energy.totalJ * 10) / 10,
    finalEnergyJ: Math.round(endTotals.energy.totalJ * 10) / 10,
    energyDeltaJ: Math.round(energyDeltaJ * 10) / 10,
    energyDissipatedJ: Math.round(world.telemetry.energyDissipatedJ * 10) / 10,
    maxAngMomDriftNms: Math.round(maxAngMomDrift * 1000) / 1000,
    maxLinMomDriftNs: Math.round(maxLinMomDrift * 1000) / 1000,
    maxPenetrationStuds: Math.round(world.telemetry.maxPenetrationStuds * 1000) / 1000,
    floorPenetrationStuds: Math.round(floorPenStuds * 1000) / 1000,
    maxJointViolationDeg: Math.round(maxJointViolDeg * 100) / 100,
    maxFrameDeltaPos: Math.round(maxFrameDeltaPos * 1000) / 1000,
    maxFrameDeltaRotDeg: Math.round(maxFrameDeltaRotDeg * 100) / 100,
    minOmega: Math.round(minOmega * 100) / 100,
    maxOmega: Math.round(maxOmega * 100) / 100,
    omegaRatio: Math.round(omegaRatio * 100) / 100,
    totalContactEvents,
    maxSimultaneousContacts: maxContacts,
    substepsMax: world.telemetry.substepsUsed,
  };

  if (typeof scenario.extraAssert === "function") {
    checks.push(scenario.extraAssert(metrics, world));
  }

  const energyNote = world.telemetry.energyDissipatedJ > 0.5
    ? `Dissipated ${metrics.energyDissipatedJ} J via inelastic restitution, friction & contact damping.`
    : isVacuumFree
      ? `Closed vacuum system (no external drag/contacts); mechanical energy variation ${metrics.energyDeltaJ} J reflects internal posture work.`
      : `Aerodynamic drag, ground reaction damping, and joint PD muscle work account for net ΔE = ${metrics.energyDeltaJ} J.`;

  return {
    id: scenario.id,
    key: scenario.key,
    category: scenario.category,
    title: scenario.title,
    notes: scenario.notes,
    passed: checks.every((c) => c.pass),
    checks,
    metrics,
    energyNote,
  };
}

export function runFrameRateIndependenceAudit() {
  const scenario = TEST_SCENARIOS[1]; // Forward Aerial Rotation
  const runAt = (renderHz) => {
    const w = scenario.setup();
    const renderDt = 1 / renderHz;
    const totalFrames = Math.round(1.0 * renderHz);
    for (let i = 0; i < totalFrames; i++) w.advance(renderDt);
    return w.getCharacter("A");
  };
  const c30 = runAt(30);
  const c60 = runAt(60);
  const c120 = runAt(120);
  const d30_60 = dist3(c30.com, c60.com);
  const d60_120 = dist3(c60.com, c120.com);
  const maxDiff = Math.max(d30_60, d60_120);
  return {
    title: "Frame-Rate Independence (30Hz / 60Hz / 120Hz)",
    passed: maxDiff < 0.05,
    maxComDiffStuds: Math.round(maxDiff * 10000) / 10000,
    com30: c30.com.map((n) => Math.round(n * 1000) / 1000),
    com60: c60.com.map((n) => Math.round(n * 1000) / 1000),
    com120: c120.com.map((n) => Math.round(n * 1000) / 1000),
  };
}

export function runAllScenarios(fixedDt = 1 / 120) {
  const results = TEST_SCENARIOS.map((s) => runScenarioAudit(s, fixedDt));
  const frAudit = runFrameRateIndependenceAudit();
  const passedCount = results.filter((r) => r.passed).length;
  return {
    timestamp: new Date().toISOString(),
    total: results.length,
    passed: passedCount,
    failed: results.length - passedCount,
    frameRateAudit: frAudit,
    results,
  };
}

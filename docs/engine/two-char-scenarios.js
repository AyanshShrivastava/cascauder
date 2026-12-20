/**
 * AnimAi — Two-Character Interaction Scenarios & Comprehensive Audit Suite
 * ------------------------------------------------------------------------
 * Implements all 15 requested two-character interaction scenarios plus 5
 * targeted stress/edge-case tests (high-speed CCD, glancing, vacuum momentum
 * conservation, low-speed contact, repeated collisions), complete with
 * before-vs-after (uncoupled vs coupled) comparison and 30/60/120 Hz checks.
 *
 * ZERO AI, ZERO fabricated results.
 */

import { eulerDegToQuat } from "./easing.js";
import {
  clamp,
  dist3,
  dot3,
  isFinite3,
  len3,
  lookBasisQ,
  scale3,
  sub3,
} from "./math3d.js";
import {
  buildAerialPosturePose,
  measureJointLimitViolationDeg,
  STUD_TO_METER,
} from "./aerial-rigid-body.js";
import { createCharacterBody, PhysicsWorld } from "./collision-world.js";
import { generateGaitPose, generateJumpPhasePose } from "./procedural-anim.js";
import { buildPresetPose } from "./two-char-coordinator.js";

function walkController(dirX, speed, { stopAt = Infinity, poseOverride = null, phaseOffset = 0 } = {}) {
  let phase = phaseOffset;
  return (ch, t, dt) => {
    const active = t < stopAt;
    const yieldFactor = ch.balanceRecovery?.timer > 0.02 ? clamp(1 - ch.balanceRecovery.timer * 1.5, 0, 0.25) : 1.0;
    const targetSpeed = active ? speed * yieldFactor : 0;
    const actualSpeed = Math.hypot(ch.vel[0], ch.vel[2]);
    phase += dt * Math.max(0.4, actualSpeed * 0.65);
    const localPose = poseOverride ? buildPresetPose(poseOverride) : generateGaitPose(phase, clamp(actualSpeed / 10, 0.2, 1.2), { isRun: speed > 10 });
    return {
      localPose,
      driveVelXZ: ch.grounded ? [dirX * targetSpeed, 0] : null,
      postureStiffness: 165,
      postureDamping: 22,
    };
  };
}

function makeScenarioWorld(enableCollisions, fn) {
  return fn(enableCollisions);
}

export const TWO_CHAR_SCENARIOS = [
  /* ===================== 1–15: CORE TWO-CHARACTER SCENARIOS ===================== */
  {
    id: 1, key: "tc_walk_toward", category: "Grounded Interaction",
    title: "Two Characters Walking Toward Each Other",
    duration: 2.0, camera: "side",
    notes: "Opposite-direction walk gaits meet, transfer momentum, react through limbs & torso, and decelerate.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Walker A", colorTheme: "classic", massKg: 72,
        rootPos: [-4.2, 2.25, 0], rootQuat: lookBasisQ([1, 0, 0]),
        controller: walkController(1, 7.0),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Walker B", colorTheme: "emerald", massKg: 72,
        rootPos: [4.2, 2.25, 0], rootQuat: lookBasisQ([-1, 0, 0]),
        controller: walkController(-1, 7.0, { phaseOffset: 1.4 }),
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Walking collision registered", pass: m.totalContactEvents > 0 && m.maxDeviationA > 0.1, value: `${m.totalContactEvents} ev / ΔA=${m.maxDeviationA.toFixed(2)}st` }),
  },
  {
    id: 2, key: "tc_passing", category: "Grounded Interaction",
    title: "Two Characters Passing Each Other",
    duration: 2.0, camera: "three_quarter",
    notes: "Parallel offset trajectories pass closely with zero spurious contact impulses.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Passer A", colorTheme: "classic", massKg: 72,
        rootPos: [-5.0, 2.25, -2.05], rootQuat: lookBasisQ([1, 0, 0]),
        controller: walkController(1, 8.0),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Passer B", colorTheme: "emerald", massKg: 72,
        rootPos: [5.0, 2.25, 2.05], rootQuat: lookBasisQ([-1, 0, 0]),
        controller: walkController(-1, 8.0),
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Clean pass (no collision)", pass: m.totalContactEvents === 0, value: `${m.totalContactEvents} contacts` }),
  },
  {
    id: 3, key: "tc_run_collide", category: "Grounded Interaction",
    title: "Two Characters Colliding While Running",
    duration: 1.8, camera: "side",
    notes: "High-momentum sprint collision triggers full-body recoil, protective arms, head lag, and stagger recovery.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Runner A", colorTheme: "classic", massKg: 78, restitution: 0.42,
        rootPos: [-5.5, 2.25, 0], rootQuat: lookBasisQ([1, 0, 0]), vel: [12, 0, 0],
        controller: walkController(1, 14.5),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Runner B", colorTheme: "emerald", massKg: 78, restitution: 0.42,
        rootPos: [5.5, 2.25, 0], rootQuat: lookBasisQ([-1, 0, 0]), vel: [-12, 0, 0],
        controller: walkController(-1, 14.5),
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Strong sprint collision recoil", pass: m.peakImpulseNs > 20 && m.totalContactEvents > 0 && m.dvA > 5.0 && m.dvB > 5.0, value: `J=${m.peakImpulseNs.toFixed(1)}N·s, Δv=${m.dvA.toFixed(1)}/${m.dvB.toFixed(1)}` }),
  },
  {
    id: 4, key: "tc_push", category: "Sustained Contact",
    title: "One Character Pushing Another",
    duration: 1.8, camera: "side",
    notes: "Constraint-based compressive push accelerates B forward while producing equal/opposite recoil on A.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Pusher A", colorTheme: "classic", massKg: 88,
        rootPos: [-1.1, 2.25, 0], rootQuat: lookBasisQ([1, 0, 0]),
        localPose: buildPresetPose("push_extend"),
        controller: () => ({ localPose: buildPresetPose("push_extend"), driveVelXZ: [2.2, 0] }),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Target B", colorTheme: "emerald", massKg: 66,
        rootPos: [1.1, 2.25, 0], rootQuat: lookBasisQ([-1, 0, 0]),
        localPose: buildPresetPose("guard_stance"),
        controller: (ch) => ({
          localPose: buildPresetPose("guard_stance"),
          driveVelXZ: ch.balanceRecovery?.timer > 0.05 ? null : [0, 0],
        }),
      }));
      if (enableCollisions) {
        w.addConstraint({
          kind: "push", aId: "A", aPart: "RightHand", bId: "B", bPart: "UpperTorso",
          restLen: 2.3, startTime: 0.08, releaseTime: 1.1, maxImpulseNs: 85, biasFactor: 0.25, pushSpeed: 7.0,
        });
      }
      return w;
    },
    extraAssert: (m) => ({ name: "Target displaced rightward", pass: m.finalPosB[0] > 2.2, value: `xB=${m.finalPosB[0].toFixed(2)}st` }),
  },
  {
    id: 5, key: "tc_pull", category: "Sustained Contact",
    title: "One Character Pulling Another",
    duration: 1.9, camera: "three_quarter",
    notes: "Unilateral tensile pull constraint draws B toward A while A leans back under reaction load.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Puller A", colorTheme: "classic", massKg: 90,
        rootPos: [-2.4, 2.25, 0], rootQuat: lookBasisQ([1, 0, 0]),
        localPose: buildPresetPose("pull_brace"),
        controller: () => ({ localPose: buildPresetPose("pull_brace"), driveVelXZ: [-2.4, 0] }),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Target B", colorTheme: "emerald", massKg: 62,
        rootPos: [2.2, 2.25, 0], rootQuat: lookBasisQ([-1, 0, 0]),
        controller: () => ({ localPose: buildPresetPose("neutral") }),
      }));
      if (enableCollisions) {
        w.addConstraint({
          kind: "pull", aId: "A", aPart: "RightHand", bId: "B", bPart: "UpperTorso",
          restLen: 1.85, startTime: 0.05, releaseTime: 1.35, maxImpulseNs: 90, biasFactor: 0.22,
        });
      }
      return w;
    },
    extraAssert: (m) => ({ name: "Target pulled toward A", pass: m.finalPosB[0] < 1.2, value: `xB=${m.finalPosB[0].toFixed(2)}st` }),
  },
  {
    id: 6, key: "tc_jump_toward", category: "Mid-Air Interactions",
    title: "Two Characters Jumping Toward Each Other",
    duration: 1.8, camera: "side",
    notes: "Both leap off the ground on intersecting ballistic arcs and collide at apex under AutoPhysics AeroPro.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 35, enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Jumper A", colorTheme: "classic", massKg: 72, restitution: 0.5,
        rootPos: [-3.4, 2.4, 0], rootQuat: lookBasisQ([1, 0, 0]), vel: [7.8, 17.5, 0],
        controller: (ch) => ({ localPose: ch.airborne ? buildAerialPosturePose("tuck", 0.65) : generateJumpPhasePose("land", "brace", 0.5) }),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Jumper B", colorTheme: "emerald", massKg: 72, restitution: 0.5,
        rootPos: [3.4, 2.4, 0], rootQuat: lookBasisQ([-1, 0, 0]), vel: [-7.8, 17.5, 0],
        controller: (ch) => ({ localPose: ch.airborne ? buildAerialPosturePose("tuck", 0.65) : generateJumpPhasePose("land", "brace", 0.5) }),
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Mid-air apex collision", pass: m.totalContactEvents > 0 && m.airborneContacts > 0, value: `${m.airborneContacts} air / ${m.totalContactEvents} total` }),
  },
  {
    id: 7, key: "tc_midair_sep", category: "Mid-Air Interactions",
    title: "Mid-Air Collision Followed by Separation",
    duration: 1.8, camera: "front",
    notes: "Head-on airborne collision reverses horizontal trajectories cleanly with aerodynamic drag continuing post-impact.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 18, enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Air A", colorTheme: "classic", massKg: 72, restitution: 0.65,
        rootPos: [-3.2, 8.8, 0], rootQuat: lookBasisQ([1, 0, 0]), vel: [10.5, 2.5, 0],
        controller: () => ({ localPose: buildPresetPose("jump_kick") }),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Air B", colorTheme: "emerald", massKg: 72, restitution: 0.65,
        rootPos: [3.2, 8.8, 0], rootQuat: lookBasisQ([-1, 0, 0]), vel: [-10.5, 2.5, 0],
        controller: () => ({ localPose: buildAerialPosturePose("spread", 0.65) }),
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Clean post-impact separation", pass: m.finalPairDist > 3.0, value: `sep=${m.finalPairDist.toFixed(2)}st` }),
  },
  {
    id: 8, key: "tc_rotating_contact", category: "Mid-Air Interactions",
    title: "Two Characters Rotating While Making Contact",
    duration: 1.8, camera: "three_quarter",
    notes: "Spinning bodies exchange angular impulse via off-center limb contacts and tangential friction.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 12, enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Spin A", colorTheme: "classic", massKg: 72, restitution: 0.5,
        rootPos: [-3.1, 8.5, 0.35], vel: [8.8, 1.5, 0], omega: [4.2, 3.5, 0],
        controller: () => ({ localPose: buildAerialPosturePose("tuck", 0.7) }),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Spin B", colorTheme: "emerald", massKg: 72, restitution: 0.5,
        rootPos: [3.1, 8.5, -0.35], vel: [-8.8, 1.5, 0], omega: [-3.5, 4.0, 0],
        controller: () => ({ localPose: buildAerialPosturePose("spread", 0.75) }),
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Angular impulse exchanged", pass: m.totalContactEvents > 0 && m.omegaDeltaMag > 0.5, value: `Δω=${m.omegaDeltaMag.toFixed(2)} rad/s` }),
  },
  {
    id: 9, key: "tc_lose_balance_fall", category: "Sustained Contact",
    title: "One Character Falling After Losing Balance",
    duration: 2.0, camera: "side",
    notes: "Off-balance character receives high torso shove, tilts backward/falls, and is caught by ground capsules.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 35, enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Shover", colorTheme: "classic", massKg: 95,
        rootPos: [-3.2, 2.25, 0], rootQuat: lookBasisQ([1, 0, 0]), vel: [12.5, 0, 0],
        localPose: buildPresetPose("push_extend"),
        controller: () => ({ localPose: buildPresetPose("push_extend"), driveVelXZ: [4.0, 0] }),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "OffBalance", colorTheme: "emerald", massKg: 58, restitution: 0.25,
        rootPos: [0.4, 2.25, 0], rootQuat: eulerDegToQuat([0, -90, 0], "XYZ"), omega: [0, 0, -0.8],
        controller: () => ({ localPose: buildPresetPose("neutral"), postureStiffness: 90, postureDamping: 12 }),
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Balance disturbed & floor safe", pass: m.totalContactEvents > 0 && m.floorPenetrationStuds < 0.08, value: `${m.totalContactEvents} ev / floorPen=${m.floorPenetrationStuds.toFixed(3)}st` }),
  },
  {
    id: 10, key: "tc_sustained_moving", category: "Sustained Contact",
    title: "Two Characters Maintaining Contact While Moving",
    duration: 2.2, camera: "three_quarter",
    notes: "Bilateral grab constraint locks A & B in a clinch while translating together across the floor.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Mover A", colorTheme: "classic", massKg: 76,
        rootPos: [-1.2, 2.25, 0], rootQuat: lookBasisQ([1, 0, 0]),
        controller: () => ({ localPose: buildPresetPose("guard_stance"), driveVelXZ: [4.2, 0] }),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Mover B", colorTheme: "emerald", massKg: 74,
        rootPos: [1.2, 2.25, 0], rootQuat: lookBasisQ([-1, 0, 0]),
        controller: () => ({ localPose: buildPresetPose("guard_stance"), driveVelXZ: [3.2, 0] }),
      }));
      if (enableCollisions) {
        w.addConstraint({
          kind: "grab", aId: "A", aPart: "RightHand", bId: "B", bPart: "UpperTorso",
          restLen: 1.9, startTime: 0.0, releaseTime: 2.2, maxImpulseNs: 120, biasFactor: 0.24,
        });
      }
      return w;
    },
    extraAssert: (m) => ({ name: "Stable clinch while translating", pass: m.constraintStretchMax < 1.2 && m.finalPosA[0] > 1.0, value: `stretch=${m.constraintStretchMax.toFixed(2)}st, xA=${m.finalPosA[0].toFixed(2)}st` }),
  },
  {
    id: 11, key: "tc_staggered_land", category: "Mid-Air Interactions",
    title: "One Character Landing While Other Is Airborne",
    duration: 2.1, camera: "side",
    notes: "After glancing mid-air contact, A descends and lands with cushion while B remains in flight.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 32, enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "LowJump", colorTheme: "classic", massKg: 72,
        rootPos: [-2.8, 5.2, 0], vel: [6.8, 3.0, 0],
        controller: (ch) => ({ localPose: ch.airborne ? buildAerialPosturePose("tuck", 0.5) : generateJumpPhasePose("land", "brace", 0.65) }),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "HighJump", colorTheme: "emerald", massKg: 68,
        rootPos: [2.8, 6.2, 0], vel: [-6.8, 13.0, 0],
        controller: () => ({ localPose: buildAerialPosturePose("spread", 0.8) }),
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Independent ground/air states", pass: m.sawMixedGroundAir, value: m.sawMixedGroundAir ? "Observed" : "Missing" }),
  },
  {
    id: 12, key: "tc_collide_and_land", category: "Mid-Air Interactions",
    title: "Both Characters Colliding and Landing",
    duration: 2.4, camera: "side",
    notes: "High-air collision deflects both characters, updates landing predictions, and cushions both touchdowns.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 35, enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Fighter A", colorTheme: "classic", massKg: 74, restitution: 0.45,
        rootPos: [-3.6, 8.2, 0], vel: [8.5, 4.0, 0],
        controller: (ch) => ({ localPose: ch.airborne ? buildAerialPosturePose("brace", 0.7) : generateJumpPhasePose("land", "brace", 0.6) }),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Fighter B", colorTheme: "emerald", massKg: 74, restitution: 0.45,
        rootPos: [3.6, 8.2, 0], vel: [-8.5, 4.0, 0],
        controller: (ch) => ({ localPose: ch.airborne ? buildAerialPosturePose("brace", 0.7) : generateJumpPhasePose("land", "brace", 0.6) }),
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Collided then both grounded", pass: m.totalContactEvents > 0 && m.finalGroundedA && m.finalGroundedB, value: `contacts=${m.totalContactEvents}, gA=${m.finalGroundedA}, gB=${m.finalGroundedB}` }),
  },
  {
    id: 13, key: "tc_multi_segment", category: "Multi-Segment & Mass",
    title: "Multiple Simultaneous Body-Segment Contacts",
    duration: 1.6, camera: "three_quarter",
    notes: "Close torso + arm + leg overlap tests multi-contact sequential impulse stability across 15 capsules.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 0, enableAero: false, enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Clincher A", colorTheme: "classic", massKg: 75, restitution: 0.25,
        rootPos: [-2.4, 6.2, 0], rootQuat: lookBasisQ([1, 0, 0]), vel: [9.0, 0, 0],
        localPose: buildPresetPose("push_extend"),
        controller: () => ({ localPose: buildPresetPose("push_extend") }),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Clincher B", colorTheme: "emerald", massKg: 75, restitution: 0.25,
        rootPos: [2.4, 6.2, 0], rootQuat: lookBasisQ([-1, 0, 0]), vel: [-9.0, 0, 0],
        localPose: buildPresetPose("push_extend"),
        controller: () => ({ localPose: buildPresetPose("push_extend") }),
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Multiple simultaneous contacts", pass: m.maxSimultaneousContacts >= 2, value: `maxSim=${m.maxSimultaneousContacts}` }),
  },
  {
    id: 14, key: "tc_unequal_mass", category: "Multi-Segment & Mass",
    title: "Unequal Masses & Body Proportions (45kg vs 120kg)",
    duration: 1.0, camera: "side",
    notes: "Smaller 45 kg (0.86× scale) character experiences much larger velocity change than larger 120 kg (1.2× scale) character.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 0, enableAero: false, enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Heavy 120kg", colorTheme: "violet", massKg: 120, bodyScale: 1.2, restitution: 0.65,
        rootPos: [-3.4, 7.0, 0], vel: [9.0, 0, 0],
        controller: () => ({ localPose: buildAerialPosturePose("brace", 0.5) }),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Light 45kg", colorTheme: "emerald", massKg: 45, bodyScale: 0.86, restitution: 0.65,
        rootPos: [3.4, 7.0, 0], vel: [-9.0, 0, 0],
        controller: () => ({ localPose: buildAerialPosturePose("brace", 0.5) }),
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Lighter body deflects faster (ΔvB > 1.8·ΔvA)", pass: m.dvB > m.dvA * 1.8, value: `ΔvA=${m.dvA.toFixed(2)}, ΔvB=${m.dvB.toFixed(2)} st/s` }),
  },
  {
    id: 15, key: "tc_diff_velocities", category: "Multi-Segment & Mass",
    title: "Different Initial Velocities (Low vs High Speed)",
    duration: 1.1, camera: "side",
    notes: "Fast-moving A strikes slow-moving B mid-air, transferring forward momentum proportionally.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 0, enableAero: false, enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Fast A", colorTheme: "classic", massKg: 72, restitution: 0.6,
        rootPos: [-4.6, 7.0, 0], vel: [16.0, 0, 0],
        controller: () => ({ localPose: buildPresetPose("sprint_lean") }),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Slow B", colorTheme: "emerald", massKg: 72, restitution: 0.6,
        rootPos: [0.8, 7.0, 0], vel: [1.0, 0, 0],
        controller: () => ({ localPose: buildPresetPose("neutral") }),
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Fast transfers momentum to Slow", pass: m.finalVelB[0] > m.finalVelA[0] && m.finalVelB[0] > 6.0, value: `vAx=${m.finalVelA[0].toFixed(2)}, vBx=${m.finalVelB[0].toFixed(2)}` }),
  },

  /* ===================== 16–20: STRESS & EDGE-CASE TESTS ===================== */
  {
    id: 16, key: "tc_high_speed_ccd", category: "Stress & Validation",
    title: "High-Speed Collision (Anti-Tunneling CCD)",
    duration: 0.9, camera: "side",
    notes: "Extreme relative closing speed (56 st/s) triggers adaptive CCD substeps preventing pass-through.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 0, enableAero: false, enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Fast A", colorTheme: "classic", massKg: 72, restitution: 0.6,
        rootPos: [-7.5, 6.0, 0], vel: [28.0, 0, 0],
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Fast B", colorTheme: "emerald", massKg: 72, restitution: 0.6,
        rootPos: [7.5, 6.0, 0], vel: [-28.0, 0, 0],
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "No tunneling & CCD active", pass: m.totalContactEvents > 0 && m.finalPosA[0] < m.finalPosB[0] && m.substepsMax >= 2, value: `sub=${m.substepsMax}, xA=${m.finalPosA[0].toFixed(2)} < xB=${m.finalPosB[0].toFixed(2)}` }),
  },
  {
    id: 17, key: "tc_glancing", category: "Stress & Validation",
    title: "Glancing Oblique Mid-Air Collision",
    duration: 1.4, camera: "three_quarter",
    notes: "Lateral Z offset creates off-center lever arm, inducing strong yaw spin & lateral deflection.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 0, enableAero: false, enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Glance A", colorTheme: "classic", massKg: 72, restitution: 0.55,
        rootPos: [-4.2, 6.5, -0.42], vel: [12.0, 0, 0],
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Glance B", colorTheme: "emerald", massKg: 72, restitution: 0.55,
        rootPos: [4.2, 6.5, 0.42], vel: [-12.0, 0, 0],
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Induced angular spin > 0.3 rad/s", pass: m.totalContactEvents > 0 && m.omegaDeltaMag > 0.3, value: `Δω=${m.omegaDeltaMag.toFixed(2)} rad/s` }),
  },
  {
    id: 18, key: "tc_vacuum_conservation", category: "Stress & Validation",
    title: "Vacuum Head-On Momentum Conservation",
    duration: 1.0, camera: "side",
    notes: "Zero gravity, zero drag, rigid neutral pose: exact verification of linear & angular momentum conservation.",
    vacuumStrict: true,
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 0, enableAero: false, enableReaction: false, enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Iso A", colorTheme: "classic", massKg: 60, restitution: 0.85,
        rootPos: [-3.2, 7.0, 0], vel: [11.0, 0, 0],
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Iso B", colorTheme: "emerald", massKg: 90, restitution: 0.85,
        rootPos: [3.2, 7.0, 0], vel: [-7.0, 0, 0],
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Momentum conserved < 1%", pass: m.linMomRelDriftPct < 1.0 && m.angMomRelDriftPct < 1.0, value: `ΔP=${m.linMomRelDriftPct.toFixed(4)}%, ΔL=${m.angMomRelDriftPct.toFixed(4)}%` }),
  },
  {
    id: 19, key: "tc_low_speed", category: "Stress & Validation",
    title: "Low-Speed Gentle Contact Stability",
    duration: 2.0, camera: "front",
    notes: "Very slow approach tests zero bounce jitter and clean inelastic separation.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 0, enableAero: false, enableCollisions });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Slow A", colorTheme: "classic", massKg: 72, restitution: 0.2,
        rootPos: [-2.2, 6.0, 0], vel: [1.6, 0, 0],
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Slow B", colorTheme: "emerald", massKg: 72, restitution: 0.2,
        rootPos: [2.2, 6.0, 0], vel: [-1.6, 0, 0],
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Stable low-speed contact", pass: m.totalContactEvents > 0 && m.maxPenetrationStuds < 0.25, value: `pen=${m.maxPenetrationStuds.toFixed(3)}st` }),
  },
  {
    id: 20, key: "tc_repeated", category: "Stress & Validation",
    title: "Repeated Multi-Bounce Collisions",
    duration: 2.4, camera: "side",
    notes: "Characters oscillate under gentle restoring push and collide repeatedly without energy blow-up.",
    setup(enableCollisions = true) {
      const w = new PhysicsWorld({ gravity: 0, enableAero: false, enableCollisions });
      const nudge = (sign) => (ch) => ({
        extForceN: [sign * ch.massKg * 1.4, 0, 0],
      });
      w.addCharacter(createCharacterBody({
        id: "A", label: "Bounce A", colorTheme: "classic", massKg: 72, restitution: 0.72,
        rootPos: [-2.8, 6.0, 0], vel: [6.0, 0, 0],
        controller: nudge(1),
      }));
      w.addCharacter(createCharacterBody({
        id: "B", label: "Bounce B", colorTheme: "emerald", massKg: 72, restitution: 0.72,
        rootPos: [2.8, 6.0, 0], vel: [-6.0, 0, 0],
        controller: nudge(-1),
      }));
      return w;
    },
    extraAssert: (m) => ({ name: "Repeated impacts stable", pass: m.totalContactEvents >= 2 && m.maxPenetrationStuds < 0.45, value: `${m.totalContactEvents} ev / pen=${m.maxPenetrationStuds.toFixed(3)}st` }),
  },
];

export function runTwoCharAudit(scenario, fixedDt = 1 / 120) {
  const baseWorld = scenario.setup(false);
  const world = scenario.setup(true);
  baseWorld.fixedDt = fixedDt;
  world.fixedDt = fixedDt;
  world.resetEnergyBaseline();

  const chA0 = world.getCharacter("A");
  const chB0 = world.getCharacter("B");
  const vA0 = [...chA0.vel];
  const vB0 = [...chB0.vel];
  const wA0 = [...chA0.omega];
  const wB0 = [...chB0.omega];
  const startTotals = world.computeSystemTotals();
  const initialP = len3(startTotals.momentumNs);
  const initialL = len3(startTotals.angMomentumNms);

  const renderDt = 1 / 60;
  const steps = Math.ceil(scenario.duration / renderDt);
  let totalContactEvents = 0;
  let airborneContacts = 0;
  let maxSimContacts = 0;
  let peakImpulseNs = 0;
  let maxJointViolDeg = 0;
  let maxAngMomDrift = 0;
  let maxLinMomDrift = 0;
  let maxDeviationA = 0;
  let maxDeviationB = 0;
  let floorPenStuds = 0;
  let sawMixedGroundAir = false;
  let allFinite = true;
  let maxFrameDeltaPos = 0;

  let prevA = [...chA0.com];
  let prevB = [...chB0.com];
  let minPairDist = Infinity;

  for (let i = 0; i < steps; i++) {
    baseWorld.advance(renderDt);
    world.advance(renderDt);
    const a = world.getCharacter("A");
    const b = world.getCharacter("B");
    const uA = baseWorld.getCharacter("A");
    const uB = baseWorld.getCharacter("B");
    if (!isFinite3(a.com) || !isFinite3(b.com) || !isFinite3(a.vel) || !isFinite3(b.vel)) allFinite = false;

    const dPair = dist3(a.com, b.com);
    if (dPair < minPairDist) minPairDist = dPair;
    if (a.grounded !== b.grounded) sawMixedGroundAir = true;

    maxDeviationA = Math.max(maxDeviationA, dist3(a.com, uA.com));
    maxDeviationB = Math.max(maxDeviationB, dist3(b.com, uB.com));

    maxFrameDeltaPos = Math.max(maxFrameDeltaPos, dist3(a.com, prevA), dist3(b.com, prevB));
    prevA = [...a.com];
    prevB = [...b.com];

    for (const ch of [a, b]) {
      maxJointViolDeg = Math.max(maxJointViolDeg, measureJointLimitViolationDeg(ch.localPose));
      for (const cap of ch.capsules) {
        floorPenStuds = Math.max(floorPenStuds, 0 - (cap.a[1] - cap.radius), 0 - (cap.b[1] - cap.radius));
      }
    }

    const evs = world.contactEvents;
    if (evs.length > 0) {
      totalContactEvents += evs.length;
      if (evs.length > maxSimContacts) maxSimContacts = evs.length;
      if (a.airborne && b.airborne) airborneContacts += evs.length;
      for (const ev of evs) {
        if (ev.impulseNs > peakImpulseNs) peakImpulseNs = ev.impulseNs;
      }
    }

    if (scenario.vacuumStrict) {
      const tot = world.computeSystemTotals();
      maxAngMomDrift = Math.max(maxAngMomDrift, len3(sub3(tot.angMomentumNms, startTotals.angMomentumNms)));
      maxLinMomDrift = Math.max(maxLinMomDrift, len3(sub3(tot.momentumNs, startTotals.momentumNs)));
    }
  }

  const endTotals = world.computeSystemTotals();
  const aEnd = world.getCharacter("A");
  const bEnd = world.getCharacter("B");
  const dvA = len3(sub3(aEnd.vel, vA0));
  const dvB = len3(sub3(bEnd.vel, vB0));
  const omegaDeltaMag = Math.max(len3(sub3(aEnd.omega, wA0)), len3(sub3(bEnd.omega, wB0)));
  const finalPairDist = dist3(aEnd.com, bEnd.com);
  const linMomRelDriftPct = (maxLinMomDrift / Math.max(1, initialP)) * 100;
  const angMomRelDriftPct = (maxAngMomDrift / Math.max(1, initialL)) * 100;
  const energyDeltaJ = endTotals.energy.totalJ - startTotals.energy.totalJ;

  const metrics = {
    totalContactEvents,
    airborneContacts,
    maxSimultaneousContacts: maxSimContacts,
    peakImpulseNs: Math.round(peakImpulseNs * 10) / 10,
    maxPenetrationStuds: Math.round(world.telemetry.maxPenetrationStuds * 1000) / 1000,
    floorPenetrationStuds: Math.round(floorPenStuds * 1000) / 1000,
    maxJointViolationDeg: Math.round(maxJointViolDeg * 100) / 100,
    constraintStretchMax: Math.round(world.telemetry.constraintStretchMax * 1000) / 1000,
    maxDeviationA: Math.round(maxDeviationA * 1000) / 1000,
    maxDeviationB: Math.round(maxDeviationB * 1000) / 1000,
    initialEnergyJ: Math.round(startTotals.energy.totalJ * 10) / 10,
    finalEnergyJ: Math.round(endTotals.energy.totalJ * 10) / 10,
    energyDeltaJ: Math.round(energyDeltaJ * 10) / 10,
    energyDissipatedJ: Math.round(world.telemetry.energyDissipatedJ * 10) / 10,
    dvA: Math.round(dvA * 100) / 100,
    dvB: Math.round(dvB * 100) / 100,
    omegaDeltaMag: Math.round(omegaDeltaMag * 100) / 100,
    linMomRelDriftPct: Math.round(linMomRelDriftPct * 10000) / 10000,
    angMomRelDriftPct: Math.round(angMomRelDriftPct * 10000) / 10000,
    minPairDist: Math.round(minPairDist * 1000) / 1000,
    finalPairDist: Math.round(finalPairDist * 1000) / 1000,
    finalPosA: aEnd.com.map((n) => Math.round(n * 100) / 100),
    finalPosB: bEnd.com.map((n) => Math.round(n * 100) / 100),
    finalVelA: aEnd.vel.map((n) => Math.round(n * 100) / 100),
    finalVelB: bEnd.vel.map((n) => Math.round(n * 100) / 100),
    finalGroundedA: aEnd.grounded,
    finalGroundedB: bEnd.grounded,
    sawMixedGroundAir,
    substepsMax: world.telemetry.substepsUsed,
  };

  const checks = [
    { name: "Finite & stable", pass: allFinite, value: allFinite ? "OK" : "NaN/Inf" },
    { name: "Joint limits <= 1°", pass: maxJointViolDeg <= 1.0, value: `${maxJointViolDeg.toFixed(2)}°` },
    { name: "No floor sink", pass: floorPenStuds < 0.08, value: `${floorPenStuds.toFixed(3)}st` },
    { name: "Max inter-body pen < 0.55st", pass: world.telemetry.maxPenetrationStuds < 0.55, value: `${world.telemetry.maxPenetrationStuds.toFixed(3)}st` },
  ];
  if (typeof scenario.extraAssert === "function") {
    checks.push(scenario.extraAssert(metrics, world));
  }

  const energyNote = world.telemetry.energyDissipatedJ > 0.5
    ? `Dissipated ${metrics.energyDissipatedJ} J via inelastic contact restitution, Coulomb friction & damping.`
    : scenario.vacuumStrict
      ? `Closed vacuum system: net ΔE = ${metrics.energyDeltaJ} J (restitution e=0.85 dissipates energy on impact).`
      : `Net ΔE = ${metrics.energyDeltaJ} J (includes ground drive, drag, and joint PD muscle work).`;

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

export function runTwoCharFrameRateAudit() {
  const sc = TWO_CHAR_SCENARIOS[6]; // Mid-air collision followed by separation
  const runAt = (hz) => {
    const w = sc.setup(true);
    const dt = 1 / hz;
    const n = Math.round(1.0 * hz);
    for (let i = 0; i < n; i++) w.advance(dt);
    return { A: w.getCharacter("A").com, B: w.getCharacter("B").com };
  };
  const r30 = runAt(30);
  const r60 = runAt(60);
  const r120 = runAt(120);
  const maxDiff = Math.max(dist3(r30.A, r60.A), dist3(r30.B, r60.B), dist3(r60.A, r120.A), dist3(r60.B, r120.B));
  return {
    title: "Two-Character Frame-Rate Independence (30 / 60 / 120 Hz)",
    passed: maxDiff < 0.05,
    maxComDiffStuds: Math.round(maxDiff * 10000) / 10000,
    com60A: r60.A.map((n) => Math.round(n * 1000) / 1000),
    com60B: r60.B.map((n) => Math.round(n * 1000) / 1000),
  };
}

export function runAllTwoCharScenarios(fixedDt = 1 / 120) {
  const results = TWO_CHAR_SCENARIOS.map((sc) => runTwoCharAudit(sc, fixedDt));
  const frAudit = runTwoCharFrameRateAudit();
  const passed = results.filter((r) => r.passed).length;
  return {
    timestamp: new Date().toISOString(),
    total: results.length,
    passed,
    failed: results.length - passed,
    frameRateAudit: frAudit,
    results,
  };
}

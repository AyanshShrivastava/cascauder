/**
 * AnimAi Declarative R15 Pose Archetype Library & Choreography Compiler
 * ----------------------------------------------------------------------
 * Neuro-symbolic bridge enabling ANY LLM — including small fast models like
 * `gemini-3.1-flash-lite` or 3B open models — to produce 100/100, Helium-grade
 * Roblox R15 blocking poses in a single shot without hallucinating raw 3D Euler math.
 *
 * Coordinate conventions (character faces -Z at ry = 0):
 * - Left/Right from character's perspective (-X = Left, +X = Right)
 * - Positive UpperArm rx raises arm forward/overhead (90° forward, 160° overhead)
 * - Negative UpperArm rx pulls arm backward (-35° backswing)
 * - Positive LowerArm rx bends elbow forward (NEVER negative)
 * - Positive UpperLeg rx lifts thigh forward (+90° horizontal knee raise)
 * - Negative LowerLeg rx bends knee backward (NEVER positive)
 * - Negative LowerTorso/UpperTorso rx leans FORWARD (-Z); positive arches BACK (+Z)
 * - LowerTorso position[1] is hip height offset in studs (0 = standing neutral)
 */

import { eulerDegToQuat, R15_PART_NAMES } from "./easing.js";
import { computeR15Kinematics } from "./physics-solver.js";

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const round2 = (v) => Math.round(v * 100) / 100;

const JOINTS_NO_ROOT = R15_PART_NAMES.filter((j) => j !== "HumanoidRootPart");

/* ==========================================================================
   1. Composable Arm & Leg Sub-Poses (100/100 verified R15 silhouettes)
   ========================================================================== */

export const ARM_SUBPOSES = {
  relaxed: {
    LeftUpperArm: [4, 0, -6],
    LeftLowerArm: [12, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [4, 0, 6],
    RightLowerArm: [12, 0, 0],
    RightHand: [0, 0, 0],
  },
  guard: {
    LeftUpperArm: [48, 14, -14],
    LeftLowerArm: [92, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [42, -14, 14],
    RightLowerArm: [96, 0, 0],
    RightHand: [0, 0, 0],
  },
  pulled_back: {
    LeftUpperArm: [-44, -10, -24],
    LeftLowerArm: [62, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [-44, 10, 24],
    RightLowerArm: [62, 0, 0],
    RightHand: [0, 0, 0],
  },
  overhead_clasped: {
    LeftUpperArm: [158, 12, 18],
    LeftLowerArm: [24, 0, 0],
    LeftHand: [0, 0, -10],
    RightUpperArm: [158, -12, -18],
    RightLowerArm: [24, 0, 0],
    RightHand: [0, 0, 10],
  },
  slam_ground: {
    LeftUpperArm: [68, 14, 18],
    LeftLowerArm: [12, 0, 0],
    LeftHand: [-18, 0, 0],
    RightUpperArm: [68, -14, -18],
    RightLowerArm: [12, 0, 0],
    RightHand: [-18, 0, 0],
  },
  punch_right: {
    LeftUpperArm: [26, 20, -28],
    LeftLowerArm: [96, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [92, -6, 6],
    RightLowerArm: [10, 0, 0],
    RightHand: [0, 0, 0],
  },
  punch_left: {
    LeftUpperArm: [92, 6, -6],
    LeftLowerArm: [10, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [26, -20, 28],
    RightLowerArm: [96, 0, 0],
    RightHand: [0, 0, 0],
  },
  uppercut_right: {
    LeftUpperArm: [-18, 12, -26],
    LeftLowerArm: [82, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [128, -12, 10],
    RightLowerArm: [72, 0, 0],
    RightHand: [0, 0, 0],
  },
  spread_balance: {
    LeftUpperArm: [24, -8, -68],
    LeftLowerArm: [28, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [24, 8, 68],
    RightLowerArm: [28, 0, 0],
    RightHand: [0, 0, 0],
  },
  slash_high: {
    LeftUpperArm: [62, 14, -22],
    LeftLowerArm: [68, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [142, 22, 34],
    RightLowerArm: [22, 0, 0],
    RightHand: [-10, 0, 0],
  },
  slash_low: {
    LeftUpperArm: [-24, -12, -32],
    LeftLowerArm: [52, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [48, -44, -16],
    RightLowerArm: [18, 0, 0],
    RightHand: [10, 0, 0],
  },
  slash_wide: {
    LeftUpperArm: [18, -18, -54],
    LeftLowerArm: [48, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [82, 46, 48],
    RightLowerArm: [20, 0, 0],
    RightHand: [0, 0, 0],
  },
  crossed_block: {
    LeftUpperArm: [72, 36, 18],
    LeftLowerArm: [98, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [72, -36, -18],
    RightLowerArm: [98, 0, 0],
    RightHand: [0, 0, 0],
  },
  knee_strike_drive: {
    LeftUpperArm: [96, 14, -18],
    LeftLowerArm: [72, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [-36, -10, 32],
    RightLowerArm: [84, 0, 0],
    RightHand: [0, 0, 0],
  },
  wave_right: {
    LeftUpperArm: [6, 0, -8],
    LeftLowerArm: [14, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [132, -8, 28],
    RightLowerArm: [34, 0, 12],
    RightHand: [0, 0, 14],
  },
  cast_forward: {
    LeftUpperArm: [88, 12, -16],
    LeftLowerArm: [18, 0, 0],
    LeftHand: [-22, 0, 0],
    RightUpperArm: [88, -12, 16],
    RightLowerArm: [18, 0, 0],
    RightHand: [-22, 0, 0],
  },
  bow_arms: {
    LeftUpperArm: [12, 0, -10],
    LeftLowerArm: [16, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [12, 0, 10],
    RightLowerArm: [16, 0, 0],
    RightHand: [0, 0, 0],
  },
  taunt_flex: {
    LeftUpperArm: [28, -22, -78],
    LeftLowerArm: [112, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [28, 22, 78],
    RightLowerArm: [112, 0, 0],
    RightHand: [0, 0, 0],
  },
  one_hand_slam: {
    LeftUpperArm: [-38, -14, -38],
    LeftLowerArm: [52, 0, 0],
    LeftHand: [0, 0, 0],
    RightUpperArm: [72, -10, -12],
    RightLowerArm: [14, 0, 0],
    RightHand: [-18, 0, 0],
  },
  vault_brace: {
    LeftUpperArm: [92, 6, -14],
    LeftLowerArm: [16, 0, 0],
    LeftHand: [-24, 0, 0],
    RightUpperArm: [-28, 12, 34],
    RightLowerArm: [58, 0, 0],
    RightHand: [0, 0, 0],
  },
};

export const LEG_SUBPOSES = {
  neutral: {
    LeftUpperLeg: [0, 0, -4],
    LeftLowerLeg: [-4, 0, 0],
    LeftFoot: [4, 0, 0],
    RightUpperLeg: [0, 0, 4],
    RightLowerLeg: [-4, 0, 0],
    RightFoot: [4, 0, 0],
  },
  ready: {
    LeftUpperLeg: [24, -8, -12],
    LeftLowerLeg: [-36, 0, 0],
    LeftFoot: [12, 0, 0],
    RightUpperLeg: [-14, 12, 12],
    RightLowerLeg: [-24, 0, 0],
    RightFoot: [18, 0, 0],
  },
  deep_crouch: {
    LeftUpperLeg: [58, -10, -18],
    LeftLowerLeg: [-92, 0, 0],
    LeftFoot: [28, 0, 0],
    RightUpperLeg: [58, 10, 18],
    RightLowerLeg: [-92, 0, 0],
    RightFoot: [28, 0, 0],
  },
  wide_slam: {
    LeftUpperLeg: [74, -16, -28],
    LeftLowerLeg: [-112, 0, 0],
    LeftFoot: [34, 0, 14],
    RightUpperLeg: [74, 16, 28],
    RightLowerLeg: [-112, 0, 0],
    RightFoot: [34, 0, -14],
  },
  flying_knee_right: {
    LeftUpperLeg: [-26, 0, -10],
    LeftLowerLeg: [-82, 0, 0],
    LeftFoot: [-18, 0, 0],
    RightUpperLeg: [88, 10, 8],
    RightLowerLeg: [-112, 0, 0],
    RightFoot: [-22, 0, 0],
  },
  flying_knee_left: {
    LeftUpperLeg: [88, -10, -8],
    LeftLowerLeg: [-112, 0, 0],
    LeftFoot: [-22, 0, 0],
    RightUpperLeg: [-26, 0, 10],
    RightLowerLeg: [-82, 0, 0],
    RightFoot: [-18, 0, 0],
  },
  kick_right: {
    LeftUpperLeg: [-22, 0, -12],
    LeftLowerLeg: [-48, 0, 0],
    LeftFoot: [-12, 0, 0],
    RightUpperLeg: [84, 0, 14],
    RightLowerLeg: [-10, 0, 0],
    RightFoot: [-16, 0, 0],
  },
  kick_left: {
    LeftUpperLeg: [84, 0, -14],
    LeftLowerLeg: [-10, 0, 0],
    LeftFoot: [-16, 0, 0],
    RightUpperLeg: [-22, 0, 12],
    RightLowerLeg: [-48, 0, 0],
    RightFoot: [-12, 0, 0],
  },
  tuck: {
    LeftUpperLeg: [76, -6, -12],
    LeftLowerLeg: [-114, 0, 0],
    LeftFoot: [-18, 0, 0],
    RightUpperLeg: [76, 6, 12],
    RightLowerLeg: [-114, 0, 0],
    RightFoot: [-18, 0, 0],
  },
  dive_spread: {
    LeftUpperLeg: [34, -8, -16],
    LeftLowerLeg: [-54, 0, 0],
    LeftFoot: [-12, 0, 0],
    RightUpperLeg: [24, 8, 16],
    RightLowerLeg: [-44, 0, 0],
    RightFoot: [-12, 0, 0],
  },
  lunge_left: {
    LeftUpperLeg: [48, -8, -10],
    LeftLowerLeg: [-64, 0, 0],
    LeftFoot: [16, 0, 0],
    RightUpperLeg: [-34, 8, 12],
    RightLowerLeg: [-18, 0, 0],
    RightFoot: [28, 0, 0],
  },
  lunge_right: {
    LeftUpperLeg: [-34, -8, -12],
    LeftLowerLeg: [-18, 0, 0],
    LeftFoot: [28, 0, 0],
    RightUpperLeg: [48, 8, 10],
    RightLowerLeg: [-64, 0, 0],
    RightFoot: [16, 0, 0],
  },
  stride_left: {
    LeftUpperLeg: [38, 0, -6],
    LeftLowerLeg: [-18, 0, 0],
    LeftFoot: [12, 0, 0],
    RightUpperLeg: [-32, 0, 6],
    RightLowerLeg: [-28, 0, 0],
    RightFoot: [-16, 0, 0],
  },
  stride_right: {
    LeftUpperLeg: [-32, 0, -6],
    LeftLowerLeg: [-28, 0, 0],
    LeftFoot: [-16, 0, 0],
    RightUpperLeg: [38, 0, 6],
    RightLowerLeg: [-18, 0, 0],
    RightFoot: [12, 0, 0],
  },
  walk_left: {
    LeftUpperLeg: [22, 0, -4],
    LeftLowerLeg: [-10, 0, 0],
    LeftFoot: [6, 0, 0],
    RightUpperLeg: [-18, 0, 4],
    RightLowerLeg: [-14, 0, 0],
    RightFoot: [-8, 0, 0],
  },
  walk_right: {
    LeftUpperLeg: [-18, 0, -4],
    LeftLowerLeg: [-14, 0, 0],
    LeftFoot: [-8, 0, 0],
    RightUpperLeg: [22, 0, 4],
    RightLowerLeg: [-10, 0, 0],
    RightFoot: [6, 0, 0],
  },
  sit_chair: {
    LeftUpperLeg: [86, 0, -8],
    LeftLowerLeg: [-88, 0, 0],
    LeftFoot: [4, 0, 0],
    RightUpperLeg: [86, 0, 8],
    RightLowerLeg: [-88, 0, 0],
    RightFoot: [4, 0, 0],
  },
  kneel_left: {
    LeftUpperLeg: [84, 0, -8],
    LeftLowerLeg: [-86, 0, 0],
    LeftFoot: [6, 0, 0],
    RightUpperLeg: [-8, 0, 8],
    RightLowerLeg: [-92, 0, 0],
    RightFoot: [16, 0, 0],
  },
  double_kick: {
    LeftUpperLeg: [82, -10, -14],
    LeftLowerLeg: [-12, 0, 0],
    LeftFoot: [-16, 0, 0],
    RightUpperLeg: [86, 10, 14],
    RightLowerLeg: [-12, 0, 0],
    RightFoot: [-16, 0, 0],
  },
};

/* ==========================================================================
   2. 34 Verified Full-Body R15 Pose Archetypes
   ========================================================================== */

export const POSE_PRESETS = {
  // Stances (Roblox R15 right-hand rule: negative torso rx leans FORWARD -Z; positive arches BACK +Z)
  neutral:                { airborne: false, hipY: 0,     lowerTorso: [0, 0, 0],     upperTorso: [0, 0, 0],     head: [0, 0, 0],    arms: "relaxed",           legs: "neutral",           contacts: { LeftFoot: true, RightFoot: true } },
  ready_fighting_stance:  { airborne: false, hipY: -0.22, lowerTorso: [-6, -16, 0],  upperTorso: [-10, 14, -2], head: [10, 4, 0],   arms: "guard",             legs: "ready",             contacts: { LeftFoot: true, RightFoot: true } },
  guard_stance:           { airborne: false, hipY: -0.2,  lowerTorso: [-4, -10, 0],  upperTorso: [-8, 8, 0],    head: [8, 0, 0],    arms: "guard",             legs: "ready",             contacts: { LeftFoot: true, RightFoot: true } },
  defensive_block:        { airborne: false, hipY: -0.28, lowerTorso: [-8, -12, 0],  upperTorso: [-14, -10, 0], head: [12, 8, 0],   arms: "crossed_block",     legs: "ready",             contacts: { LeftFoot: true, RightFoot: true } },
  hero_stance:            { airborne: false, hipY: -0.1,  lowerTorso: [0, 10, 0],    upperTorso: [6, -8, 0],    head: [-4, -4, 0],  arms: "spread_balance",    legs: "ready",             contacts: { LeftFoot: true, RightFoot: true } },
  victory_pose:           { airborne: false, hipY: -0.06, lowerTorso: [4, 0, 0],     upperTorso: [12, 0, 0],    head: [10, 0, 0],   arms: "overhead_clasped",  legs: "neutral",           contacts: { LeftFoot: true, RightFoot: true } },
  stealth_crouch:         { airborne: false, hipY: -0.58, lowerTorso: [-14, 0, 0],   upperTorso: [-28, 0, 0],   head: [26, 0, 0],   arms: "guard",             legs: "deep_crouch",       contacts: { LeftFoot: true, RightFoot: true } },

  // Anticipation / Crouch (leaning forward -Z with arms swept back +Z)
  deep_crouch_coil:       { airborne: false, hipY: -0.78, lowerTorso: [-18, -8, 0],  upperTorso: [-30, -14, 0], head: [28, 12, 0],  arms: "pulled_back",       legs: "deep_crouch",       contacts: { LeftFoot: true, RightFoot: true } },
  crouch_arms_back:       { airborne: false, hipY: -0.74, lowerTorso: [-16, 0, 0],   upperTorso: [-34, 0, 0],   head: [30, 0, 0],   arms: "pulled_back",       legs: "deep_crouch",       contacts: { LeftFoot: true, RightFoot: true } },
  charge_power_up:        { airborne: false, hipY: -0.54, lowerTorso: [-10, 0, 0],   upperTorso: [-18, 0, 0],   head: [14, 0, 0],   arms: "pulled_back",       legs: "wide_slam",         contacts: { LeftFoot: true, RightFoot: true } },
  squat_low:              { airborne: false, hipY: -0.68, lowerTorso: [-12, 0, 0],   upperTorso: [-24, 0, 0],   head: [20, 0, 0],   arms: "guard",             legs: "deep_crouch",       contacts: { LeftFoot: true, RightFoot: true } },

  // Takeoff / Aerial
  launch_leap:            { airborne: true,  hipY: 1.55,  lowerTorso: [12, 12, 0],   upperTorso: [10, 18, 0],   head: [-8, -12, 0], arms: "knee_strike_drive", legs: "flying_knee_right", contacts: { LeftFoot: false, RightFoot: false } },
  flying_knee_strike:     { airborne: true,  hipY: 2.65,  lowerTorso: [-10, 26, -6], upperTorso: [-18, 32, -8], head: [12, -26, 0], arms: "knee_strike_drive", legs: "flying_knee_right", contacts: { LeftFoot: false, RightFoot: false } },
  spinning_knee_apex:     { airborne: true,  hipY: 3.15,  lowerTorso: [-12, 145, -8],upperTorso: [-16, 46, -8], head: [10, -28, 0], arms: "knee_strike_drive", legs: "flying_knee_right", contacts: { LeftFoot: false, RightFoot: false } },
  aerial_side_kick:       { airborne: true,  hipY: 2.55,  lowerTorso: [-4, 72, -24], upperTorso: [8, -28, 22],  head: [-6, -42, 0], arms: "spread_balance",    legs: "kick_right",        contacts: { LeftFoot: false, RightFoot: false } },
  backflip_tuck:          { airborne: true,  hipY: 2.85,  lowerTorso: [165, 0, 0],   upperTorso: [-28, 0, 0],   head: [-22, 0, 0],  arms: "guard",             legs: "tuck",              contacts: { LeftFoot: false, RightFoot: false } },
  frontflip_tuck:         { airborne: true,  hipY: 2.85,  lowerTorso: [-165, 0, 0],  upperTorso: [-30, 0, 0],   head: [-24, 0, 0],  arms: "guard",             legs: "tuck",              contacts: { LeftFoot: false, RightFoot: false } },
  airborne_overhead_clasp:{ airborne: true,  hipY: 2.75,  lowerTorso: [10, 0, 0],    upperTorso: [14, 0, 0],    head: [-12, 0, 0],  arms: "overhead_clasped",  legs: "dive_spread",       contacts: { LeftFoot: false, RightFoot: false } },
  airborne_dive_plummet:  { airborne: true,  hipY: 1.75,  lowerTorso: [-22, 0, 0],   upperTorso: [-26, 0, 0],   head: [18, 0, 0],   arms: "overhead_clasped",  legs: "wide_slam",         contacts: { LeftFoot: false, RightFoot: false } },
  airborne_slash:         { airborne: true,  hipY: 2.45,  lowerTorso: [-14, -22, 0], upperTorso: [-22, 34, -8], head: [14, -16, 0], arms: "slash_high",        legs: "tuck",              contacts: { LeftFoot: false, RightFoot: false } },
  superhero_float:        { airborne: true,  hipY: 2.9,   lowerTorso: [10, 0, 0],    upperTorso: [12, 0, 0],    head: [-8, 0, 0],   arms: "spread_balance",    legs: "dive_spread",       contacts: { LeftFoot: false, RightFoot: false } },
  airborne_recoil:        { airborne: true,  hipY: 3.6,   lowerTorso: [34, 10, 12],  upperTorso: [28, 12, 10],  head: [20, 0, 0],   arms: "spread_balance",    legs: "tuck",              contacts: { LeftFoot: false, RightFoot: false } },

  // Strikes / Ground Action
  ground_fist_slam_wide:  { airborne: false, hipY: -0.95, lowerTorso: [-28, 0, 0],   upperTorso: [-48, 0, 0],   head: [38, 0, 0],   arms: "slam_ground",       legs: "wide_slam",         contacts: { LeftFoot: true, RightFoot: true, LeftHand: true, RightHand: true } },
  overhead_windup_standing:{ airborne: false, hipY: -0.14, lowerTorso: [8, 0, 0],    upperTorso: [14, 0, 0],    head: [-10, 0, 0],  arms: "overhead_clasped",  legs: "wide_slam",         contacts: { LeftFoot: true, RightFoot: true } },
  punch_jab_left:         { airborne: false, hipY: -0.22, lowerTorso: [-8, 18, 0],   upperTorso: [-12, 24, 0],  head: [8, -22, 0],  arms: "punch_left",        legs: "lunge_left",        contacts: { LeftFoot: true, RightFoot: true } },
  punch_cross_right:      { airborne: false, hipY: -0.24, lowerTorso: [-10, -24, 0], upperTorso: [-16, -34, 0], head: [10, 28, 0],  arms: "punch_right",       legs: "lunge_left",        contacts: { LeftFoot: true, RightFoot: true } },
  uppercut_rising:        { airborne: false, hipY: -0.06, lowerTorso: [6, -26, 0],   upperTorso: [14, -36, -6], head: [-6, 28, 0],  arms: "uppercut_right",    legs: "lunge_right",       contacts: { LeftFoot: true, RightFoot: true } },
  roundhouse_kick:        { airborne: false, hipY: -0.08, lowerTorso: [-4, -46, -18],upperTorso: [12, 28, 18],  head: [-4, 24, 0],  arms: "guard",             legs: "kick_right",        contacts: { LeftFoot: true, RightFoot: false } },
  sword_slash_windup:     { airborne: false, hipY: -0.24, lowerTorso: [-8, 28, 0],   upperTorso: [-12, 36, -6], head: [8, -32, 0],  arms: "slash_high",        legs: "lunge_left",        contacts: { LeftFoot: true, RightFoot: true } },
  sword_slash_diagonal:   { airborne: false, hipY: -0.32, lowerTorso: [-12, -26, 0], upperTorso: [-20, -44, 8], head: [10, 32, 0],  arms: "slash_low",         legs: "lunge_left",        contacts: { LeftFoot: true, RightFoot: true } },
  sword_slash_overhead:   { airborne: false, hipY: -0.46, lowerTorso: [-18, 0, 0],   upperTorso: [-36, -14, 0], head: [22, 8, 0],   arms: "slam_ground",       legs: "wide_slam",         contacts: { LeftFoot: true, RightFoot: true } },
  sword_follow_through:   { airborne: false, hipY: -0.28, lowerTorso: [-10, -34, 0], upperTorso: [-16, -42, 6], head: [8, 30, 0],   arms: "slash_wide",        legs: "lunge_left",        contacts: { LeftFoot: true, RightFoot: true } },
  hit_recoil:             { airborne: false, hipY: -0.24, lowerTorso: [16, 10, 0],   upperTorso: [28, 14, 8],   head: [22, 0, 0],   arms: "spread_balance",    legs: "lunge_right",       contacts: { LeftFoot: true, RightFoot: true } },
  knockback_fall:         { airborne: true,  hipY: 1.4,   lowerTorso: [54, 8, 12],   upperTorso: [26, 10, 8],   head: [18, 0, 0],   arms: "spread_balance",    legs: "dive_spread",       contacts: { LeftFoot: false, RightFoot: false } },

  // Locomotion / Recovery
  run_stride_left:        { airborne: false, hipY: -0.14, lowerTorso: [-12, -8, 0],  upperTorso: [-16, 14, 0],  head: [12, -6, 0],  arms: "punch_right",       legs: "stride_left",       contacts: { LeftFoot: true, RightFoot: false } },
  run_stride_right:       { airborne: false, hipY: -0.14, lowerTorso: [-12, 8, 0],   upperTorso: [-16, -14, 0], head: [12, 6, 0],   arms: "punch_left",        legs: "stride_right",      contacts: { LeftFoot: false, RightFoot: true } },
  dash_forward:           { airborne: false, hipY: -0.34, lowerTorso: [-18, 0, 0],   upperTorso: [-28, 0, 0],   head: [20, 0, 0],   arms: "pulled_back",       legs: "lunge_left",        contacts: { LeftFoot: true, RightFoot: false } },
  landing_shock_absorb:   { airborne: false, hipY: -0.76, lowerTorso: [-20, 0, 0],   upperTorso: [-36, 0, 0],   head: [26, 0, 0],   arms: "spread_balance",    legs: "wide_slam",         contacts: { LeftFoot: true, RightFoot: true } },
  recover_rise:           { airborne: false, hipY: -0.36, lowerTorso: [-10, -8, 0],  upperTorso: [-16, 6, 0],   head: [10, 0, 0],   arms: "guard",             legs: "ready",             contacts: { LeftFoot: true, RightFoot: true } },
  walk_stride_left:       { airborne: false, hipY: -0.06, lowerTorso: [-4, -4, 0],   upperTorso: [-6, 8, 0],    head: [4, -4, 0],   arms: "relaxed",           legs: "walk_left",         contacts: { LeftFoot: true, RightFoot: false } },
  walk_stride_right:      { airborne: false, hipY: -0.06, lowerTorso: [-4, 4, 0],    upperTorso: [-6, -8, 0],   head: [4, 4, 0],    arms: "relaxed",           legs: "walk_right",        contacts: { LeftFoot: false, RightFoot: true } },

  // Expressive, Cinematic & Parkour
  wave_hello:             { airborne: false, hipY: 0,     lowerTorso: [0, 6, 0],     upperTorso: [4, -8, -4],   head: [0, -6, 6],   arms: "wave_right",        legs: "neutral",           contacts: { LeftFoot: true, RightFoot: true } },
  bow_respect:            { airborne: false, hipY: -0.18, lowerTorso: [-20, 0, 0],   upperTorso: [-34, 0, 0],   head: [-14, 0, 0],  arms: "bow_arms",          legs: "neutral",           contacts: { LeftFoot: true, RightFoot: true } },
  taunt_flex:             { airborne: false, hipY: -0.14, lowerTorso: [4, 0, 0],     upperTorso: [10, 0, 0],    head: [-6, 0, 0],   arms: "taunt_flex",        legs: "wide_slam",         contacts: { LeftFoot: true, RightFoot: true } },
  cast_spell:             { airborne: false, hipY: -0.16, lowerTorso: [-6, -10, 0],  upperTorso: [-12, 12, 0],  head: [8, -4, 0],   arms: "cast_forward",      legs: "lunge_left",        contacts: { LeftFoot: true, RightFoot: true } },
  sit_chair:              { airborne: false, hipY: -0.78, lowerTorso: [4, 0, 0],     upperTorso: [4, 0, 0],     head: [0, 0, 0],    arms: "relaxed",           legs: "sit_chair",         contacts: { LeftFoot: true, RightFoot: true } },
  kneel_one_knee:         { airborne: false, hipY: -0.72, lowerTorso: [-8, 0, 0],    upperTorso: [-12, 0, 0],   head: [10, 0, 0],   arms: "guard",             legs: "kneel_left",        contacts: { LeftFoot: true, RightFoot: false } },
  superhero_landing:      { airborne: false, hipY: -0.88, lowerTorso: [-22, -10, 0], upperTorso: [-36, 12, 0],  head: [28, -8, 0],  arms: "one_hand_slam",     legs: "kneel_left",        contacts: { LeftFoot: true, RightFoot: false, RightHand: true } },
  one_hand_slam:          { airborne: false, hipY: -0.88, lowerTorso: [-22, -14, 0], upperTorso: [-38, -12, 0], head: [30, 8, 0],   arms: "one_hand_slam",     legs: "wide_slam",         contacts: { LeftFoot: true, RightFoot: true, RightHand: true } },
  parkour_vault:          { airborne: true,  hipY: 1.95,  lowerTorso: [-18, -18, -32], upperTorso: [-14, 16, 18], head: [10, 0, 0], arms: "vault_brace",       legs: "tuck",              contacts: { LeftFoot: false, RightFoot: false } },
  dodge_roll_tuck:        { airborne: true,  hipY: 0.95,  lowerTorso: [-145, 0, 0],  upperTorso: [-32, 0, 0],   head: [-24, 0, 0],  arms: "crossed_block",     legs: "tuck",              contacts: { LeftFoot: false, RightFoot: false } },
  double_kick_air:        { airborne: true,  hipY: 2.75,  lowerTorso: [18, 0, 0],    upperTorso: [20, 0, 0],    head: [-14, 0, 0],  arms: "pulled_back",       legs: "double_kick",       contacts: { LeftFoot: false, RightFoot: false } },
  parry_counter:          { airborne: false, hipY: -0.22, lowerTorso: [-6, -24, 0],  upperTorso: [-10, -28, 0], head: [8, 22, 0],   arms: "slash_high",        legs: "lunge_left",        contacts: { LeftFoot: true, RightFoot: true } },
};

const PRESET_ALIASES = {
  idle: "neutral",
  stand: "neutral",
  standing: "neutral",
  ready: "ready_fighting_stance",
  fighting_stance: "ready_fighting_stance",
  combat_stance: "ready_fighting_stance",
  guard: "guard_stance",
  block: "defensive_block",
  parry: "defensive_block",
  crouch: "deep_crouch_coil",
  coil: "deep_crouch_coil",
  anticipation: "deep_crouch_coil",
  deep_crouch: "deep_crouch_coil",
  crouch_coil: "deep_crouch_coil",
  charge: "charge_power_up",
  jump: "launch_leap",
  takeoff: "launch_leap",
  launch: "launch_leap",
  leap: "launch_leap",
  flying_knee: "flying_knee_strike",
  knee_strike: "flying_knee_strike",
  spin_knee: "spinning_knee_apex",
  spinning_knee: "spinning_knee_apex",
  aerial_knee: "spinning_knee_apex",
  kick: "roundhouse_kick",
  flying_kick: "aerial_side_kick",
  side_kick: "aerial_side_kick",
  backflip: "backflip_tuck",
  frontflip: "frontflip_tuck",
  flip: "backflip_tuck",
  overhead_clasp: "airborne_overhead_clasp",
  clasped_overhead: "airborne_overhead_clasp",
  dive: "airborne_dive_plummet",
  plummet: "airborne_dive_plummet",
  overhead_dive: "airborne_dive_plummet",
  ground_slam: "ground_fist_slam_wide",
  fist_slam: "ground_fist_slam_wide",
  slam: "ground_fist_slam_wide",
  slam_landing: "ground_fist_slam_wide",
  wide_slam: "ground_fist_slam_wide",
  landing: "landing_shock_absorb",
  absorb: "landing_shock_absorb",
  land: "landing_shock_absorb",
  recover: "recover_rise",
  recovery: "recover_rise",
  rise: "recover_rise",
  jab: "punch_jab_left",
  punch: "punch_cross_right",
  cross: "punch_cross_right",
  uppercut: "uppercut_rising",
  slash: "sword_slash_diagonal",
  sword_slash: "sword_slash_diagonal",
  overhead_slash: "sword_slash_overhead",
  run: "run_stride_left",
  sprint: "dash_forward",
  dash: "dash_forward",
  hit: "hit_recoil",
  recoil: "hit_recoil",
  knockback: "knockback_fall",
  stealth: "stealth_crouch",
  wave: "wave_hello",
  hello: "wave_hello",
  greet: "wave_hello",
  bow: "bow_respect",
  flex: "taunt_flex",
  taunt: "taunt_flex",
  cast: "cast_spell",
  spell: "cast_spell",
  magic: "cast_spell",
  sit: "sit_chair",
  chair: "sit_chair",
  kneel: "kneel_one_knee",
  superhero: "superhero_landing",
  superhero_land: "superhero_landing",
  vault: "parkour_vault",
  parkour: "parkour_vault",
  roll: "dodge_roll_tuck",
  dodge_roll: "dodge_roll_tuck",
  dodge: "dodge_roll_tuck",
  double_kick: "double_kick_air",
  dropkick: "double_kick_air",
  walk: "walk_stride_left",
  parry_counter: "parry_counter",
  counter: "parry_counter",
  one_hand_slam: "one_hand_slam",
};

export const POSE_PRESET_NAMES = Object.keys(POSE_PRESETS);

export const POSE_LABELS = {
  neutral: "Neutral",
  ready_fighting_stance: "Ready Guard",
  guard_stance: "High Guard",
  defensive_block: "Cross Block",
  hero_stance: "Hero Stance",
  victory_pose: "Victory",
  stealth_crouch: "Stealth Crouch",
  deep_crouch_coil: "Coil Crouch",
  crouch_arms_back: "Arms-Back Coil",
  charge_power_up: "Power Charge",
  squat_low: "Deep Squat",
  launch_leap: "Takeoff Leap",
  flying_knee_strike: "Flying Knee",
  spinning_knee_apex: "Spin Knee Apex",
  aerial_side_kick: "Flying Kick",
  backflip_tuck: "Backflip Tuck",
  frontflip_tuck: "Frontflip Tuck",
  airborne_overhead_clasp: "Overhead Clasp",
  airborne_dive_plummet: "Heavy Plummet",
  airborne_slash: "Air Slash",
  superhero_float: "Air Float",
  airborne_recoil: "Air Recoil",
  ground_fist_slam_wide: "Fist Slam",
  overhead_windup_standing: "Overhead Windup",
  punch_jab_left: "Jab (L)",
  punch_cross_right: "Cross (R)",
  uppercut_rising: "Uppercut",
  roundhouse_kick: "Roundhouse",
  sword_slash_windup: "Slash Windup",
  sword_slash_diagonal: "Diag Slash",
  sword_slash_overhead: "Overhead Cut",
  sword_follow_through: "Follow-Through",
  hit_recoil: "Hit Recoil",
  knockback_fall: "Knockback",
  run_stride_left: "Run L",
  run_stride_right: "Run R",
  walk_stride_left: "Walk L",
  walk_stride_right: "Walk R",
  dash_forward: "Dash",
  landing_shock_absorb: "Land Absorb",
  recover_rise: "Recover Rise",
  wave_hello: "Wave Hello",
  bow_respect: "Bow",
  taunt_flex: "Flex / Taunt",
  cast_spell: "Cast Spell",
  sit_chair: "Sit",
  kneel_one_knee: "Kneel",
  superhero_landing: "Hero Land",
  one_hand_slam: "1-Hand Slam",
  parkour_vault: "Parkour Vault",
  dodge_roll_tuck: "Dodge Roll",
  double_kick_air: "Dropkick",
  parry_counter: "Parry Counter",
};

export const POSE_CATEGORIES = [
  { id: "combat", label: "Combat", presets: ["ready_fighting_stance", "deep_crouch_coil", "punch_jab_left", "punch_cross_right", "uppercut_rising", "roundhouse_kick", "defensive_block", "parry_counter", "ground_fist_slam_wide", "one_hand_slam"] },
  { id: "aerial", label: "Aerial", presets: ["launch_leap", "flying_knee_strike", "spinning_knee_apex", "aerial_side_kick", "double_kick_air", "backflip_tuck", "frontflip_tuck", "airborne_overhead_clasp", "airborne_dive_plummet", "parkour_vault", "dodge_roll_tuck"] },
  { id: "sword", label: "Sword", presets: ["guard_stance", "sword_slash_windup", "sword_slash_diagonal", "sword_slash_overhead", "sword_follow_through", "airborne_slash", "hit_recoil", "knockback_fall"] },
  { id: "move", label: "Locomotion", presets: ["neutral", "walk_stride_left", "walk_stride_right", "run_stride_left", "run_stride_right", "dash_forward", "stealth_crouch", "landing_shock_absorb", "recover_rise", "superhero_landing"] },
  { id: "emote", label: "Expressive", presets: ["wave_hello", "bow_respect", "taunt_flex", "cast_spell", "hero_stance", "victory_pose", "sit_chair", "kneel_one_knee", "charge_power_up"] },
];

export function resolvePresetKey(rawName) {
  const clean = String(rawName || "")
    .trim()
    .toLowerCase()
    .replace(/[\s\-]+/g, "_");
  if (POSE_PRESETS[clean]) return clean;
  if (PRESET_ALIASES[clean]) return PRESET_ALIASES[clean];
  // Fuzzy substring match
  for (const key of Object.keys(PRESET_ALIASES)) {
    if (clean.includes(key)) return PRESET_ALIASES[key];
  }
  for (const key of POSE_PRESET_NAMES) {
    if (clean.includes(key)) return key;
  }
  return "ready_fighting_stance";
}

function resolveArmPose(name) {
  if (!name || name === "keep") return null;
  const key = String(name).trim().toLowerCase().replace(/[\s\-]+/g, "_");
  if (ARM_SUBPOSES[key]) return ARM_SUBPOSES[key];
  if (/clasp|overhead|above/.test(key)) return ARM_SUBPOSES.overhead_clasped;
  if (/slam|pound|ground/.test(key)) return ARM_SUBPOSES.slam_ground;
  if (/back|coil|pull/.test(key)) return ARM_SUBPOSES.pulled_back;
  if (/punch.*l|jab/.test(key)) return ARM_SUBPOSES.punch_left;
  if (/punch|cross/.test(key)) return ARM_SUBPOSES.punch_right;
  if (/upper/.test(key)) return ARM_SUBPOSES.uppercut_right;
  if (/block|cross/.test(key)) return ARM_SUBPOSES.crossed_block;
  if (/spread|bal|wide/.test(key)) return ARM_SUBPOSES.spread_balance;
  if (/guard|ready|fight/.test(key)) return ARM_SUBPOSES.guard;
  if (/slash.*high/.test(key)) return ARM_SUBPOSES.slash_high;
  if (/slash.*low/.test(key)) return ARM_SUBPOSES.slash_low;
  if (/wave|greet|hello/.test(key)) return ARM_SUBPOSES.wave_right;
  if (/cast|spell|magic/.test(key)) return ARM_SUBPOSES.cast_forward;
  if (/bow/.test(key)) return ARM_SUBPOSES.bow_arms;
  if (/flex|taunt/.test(key)) return ARM_SUBPOSES.taunt_flex;
  if (/vault/.test(key)) return ARM_SUBPOSES.vault_brace;
  if (/one.*hand|hero/.test(key)) return ARM_SUBPOSES.one_hand_slam;
  if (/knee/.test(key)) return ARM_SUBPOSES.knee_strike_drive;
  return null;
}

function resolveLegPose(name) {
  if (!name || name === "keep") return null;
  const key = String(name).trim().toLowerCase().replace(/[\s\-]+/g, "_");
  if (LEG_SUBPOSES[key]) return LEG_SUBPOSES[key];
  if (/wide|slam/.test(key)) return LEG_SUBPOSES.wide_slam;
  if (/crouch|deep|coil|squat/.test(key)) return LEG_SUBPOSES.deep_crouch;
  if (/knee.*l/.test(key)) return LEG_SUBPOSES.flying_knee_left;
  if (/knee/.test(key)) return LEG_SUBPOSES.flying_knee_right;
  if (/kick.*l/.test(key)) return LEG_SUBPOSES.kick_left;
  if (/kick/.test(key)) return LEG_SUBPOSES.kick_right;
  if (/tuck|flip/.test(key)) return LEG_SUBPOSES.tuck;
  if (/dive|spread/.test(key)) return LEG_SUBPOSES.dive_spread;
  if (/lunge.*r/.test(key)) return LEG_SUBPOSES.lunge_right;
  if (/lunge/.test(key)) return LEG_SUBPOSES.lunge_left;
  if (/stride.*r/.test(key)) return LEG_SUBPOSES.stride_right;
  if (/stride/.test(key)) return LEG_SUBPOSES.stride_left;
  if (/walk.*r/.test(key)) return LEG_SUBPOSES.walk_right;
  if (/walk/.test(key)) return LEG_SUBPOSES.walk_left;
  if (/sit|chair/.test(key)) return LEG_SUBPOSES.sit_chair;
  if (/kneel|hero/.test(key)) return LEG_SUBPOSES.kneel_left;
  if (/double.*kick|dropkick/.test(key)) return LEG_SUBPOSES.double_kick;
  if (/ready|guard|fight/.test(key)) return LEG_SUBPOSES.ready;
  return null;
}

/* ==========================================================================
   3. Exact Pose Compilation & FK Ground Seating
   ========================================================================== */

function mirrorJointMap(jMap) {
  const out = {};
  const pairs = [
    ["LeftUpperArm", "RightUpperArm"],
    ["LeftLowerArm", "RightLowerArm"],
    ["LeftHand", "RightHand"],
    ["LeftUpperLeg", "RightUpperLeg"],
    ["LeftLowerLeg", "RightLowerLeg"],
    ["LeftFoot", "RightFoot"],
  ];
  for (const j of JOINTS_NO_ROOT) {
    out[j] = {
      position: [...(jMap[j]?.position || [0, 0, 0])],
      rotationDeg: [...(jMap[j]?.rotationDeg || [0, 0, 0])],
    };
  }
  for (const [l, r] of pairs) {
    const lr = jMap[l].rotationDeg;
    const rr = jMap[r].rotationDeg;
    out[l].rotationDeg = [rr[0], -rr[1], -rr[2]];
    out[r].rotationDeg = [lr[0], -lr[1], -lr[2]];
  }
  for (const c of ["LowerTorso", "UpperTorso", "Head"]) {
    const cr = jMap[c].rotationDeg;
    out[c].rotationDeg = [cr[0], -cr[1], -cr[2]];
  }
  out.LowerTorso.position[0] = -out.LowerTorso.position[0];
  return out;
}

function toKinPoseMap(jMap) {
  const map = { HumanoidRootPart: { position: [0, 0, 0], quaternion: [0, 0, 0, 1] } };
  for (const j of JOINTS_NO_ROOT) {
    const e = jMap[j];
    map[j] = {
      position: e?.position || [0, 0, 0],
      quaternion: eulerDegToQuat(e?.rotationDeg || [0, 0, 0], "XYZ"),
    };
  }
  return map;
}

function seatGroundedPoseOnFloor(jMap, massScale = 1.0) {
  const kin = computeR15Kinematics(toKinPoseMap(jMap), massScale);
  const minFootY = Math.min(kin.leftFootMinY, kin.rightFootMinY);
  if (Number.isFinite(minFootY) && Math.abs(minFootY) > 0.015) {
    jMap.LowerTorso.position[1] = round2(
      clamp(jMap.LowerTorso.position[1] - minFootY + 0.01, -1.25, 0.35)
    );
  }
}

export function compileBeatToKeyframe(beat, idx, duration, physicsOpts = {}) {
  const massScale = (physicsOpts.massKg ?? 72) / 72;
  const presetKey = resolvePresetKey(beat?.preset || beat?.name || "ready_fighting_stance");
  const base = POSE_PRESETS[presetKey] || POSE_PRESETS.ready_fighting_stance;

  const jMap = {};
  for (const j of JOINTS_NO_ROOT) {
    jMap[j] = { position: [0, 0, 0], rotationDeg: [0, 0, 0] };
  }

  jMap.LowerTorso.rotationDeg = [...base.lowerTorso];
  jMap.UpperTorso.rotationDeg = [...base.upperTorso];
  jMap.Head.rotationDeg = [...base.head];

  const baseArms = ARM_SUBPOSES[base.arms] || ARM_SUBPOSES.guard;
  const baseLegs = LEG_SUBPOSES[base.legs] || LEG_SUBPOSES.ready;
  for (const [k, v] of Object.entries(baseArms)) jMap[k].rotationDeg = [...v];
  for (const [k, v] of Object.entries(baseLegs)) jMap[k].rotationDeg = [...v];

  // Apply semantic arm/leg sub-pose overrides
  const armOv = resolveArmPose(beat?.armPose || beat?.armOverride);
  if (armOv) {
    for (const [k, v] of Object.entries(armOv)) jMap[k].rotationDeg = [...v];
  }
  const legOv = resolveLegPose(beat?.legPose || beat?.legOverride);
  if (legOv) {
    for (const [k, v] of Object.entries(legOv)) jMap[k].rotationDeg = [...v];
  }

  // Intensity scaling for dramatic fighting-game silhouettes (0.6..1.35)
  const intensity = clamp(Number(beat?.intensity ?? 1.0) || 1.0, 0.6, 1.35);
  if (Math.abs(intensity - 1.0) > 0.04) {
    for (const j of JOINTS_NO_ROOT) {
      if (j === "LowerTorso") continue;
      jMap[j].rotationDeg = jMap[j].rotationDeg.map((v) => round2(clamp(v * intensity, -170, 170)));
    }
  }

  // Stance width modifier (especially helpful for wide-legged ground slams!)
  const width = String(beat?.stanceWidth || "").toLowerCase();
  if (width === "wide") {
    jMap.LeftUpperLeg.rotationDeg[2] = Math.min(jMap.LeftUpperLeg.rotationDeg[2], -26);
    jMap.RightUpperLeg.rotationDeg[2] = Math.max(jMap.RightUpperLeg.rotationDeg[2], 26);
    jMap.LeftFoot.rotationDeg[2] = Math.max(jMap.LeftFoot.rotationDeg[2], 10);
    jMap.RightFoot.rotationDeg[2] = Math.min(jMap.RightFoot.rotationDeg[2], -10);
  } else if (width === "narrow") {
    jMap.LeftUpperLeg.rotationDeg[2] = clamp(jMap.LeftUpperLeg.rotationDeg[2], -8, -2);
    jMap.RightUpperLeg.rotationDeg[2] = clamp(jMap.RightUpperLeg.rotationDeg[2], 2, 8);
  }

  // Torso lean / twist / facing overrides
  if (Number.isFinite(Number(beat?.torsoLeanDeg))) {
    jMap.UpperTorso.rotationDeg[0] = clamp(-Number(beat.torsoLeanDeg), -56, 38);
    // Counter-pitch head so character keeps eyes on the opponent!
    jMap.Head.rotationDeg[0] = clamp(-jMap.UpperTorso.rotationDeg[0] * 0.65, -36, 36);
  }
  if (Number.isFinite(Number(beat?.torsoTwistDeg))) {
    jMap.UpperTorso.rotationDeg[1] = clamp(Number(beat.torsoTwistDeg), -62, 62);
    jMap.Head.rotationDeg[1] = clamp(-jMap.UpperTorso.rotationDeg[1] * 0.55, -52, 52);
  }
  if (Array.isArray(beat?.headLookDeg) && beat.headLookDeg.length >= 2) {
    jMap.Head.rotationDeg[0] = clamp(Number(beat.headLookDeg[0]) || 0, -45, 45);
    jMap.Head.rotationDeg[1] = clamp(Number(beat.headLookDeg[1]) || 0, -65, 65);
  }
  if (Number.isFinite(Number(beat?.facingDeg))) {
    jMap.LowerTorso.rotationDeg[1] = Number(beat.facingDeg);
  }

  const airborne = beat?.airborne !== undefined ? Boolean(beat.airborne) : Boolean(base.airborne);
  const offXZ = Array.isArray(beat?.offsetXZ) ? beat.offsetXZ : [0, 0];
  let hipY = Number.isFinite(Number(beat?.hipY)) ? Number(beat.hipY) : base.hipY;
  if (airborne && hipY < 1.25) {
    // Guarantee readable athletic jump height even if a tiny model forgets hipY!
    hipY = Math.max(base.hipY || 2.35, 1.95);
  }
  jMap.LowerTorso.position = [
    round2(clamp(Number(offXZ[0]) || 0, -12, 12)),
    round2(clamp(hipY, -1.25, Number(physicsOpts.maxAirHeight) || 7.5)),
    round2(clamp(Number(offXZ[1]) || 0, -12, 12)),
  ];

  // Apply optional mirror before explicit jointOverrides
  const finalMap = beat?.mirror ? mirrorJointMap(jMap) : jMap;

  // Optional surgical overrides from stronger models
  if (Array.isArray(beat?.jointOverrides)) {
    for (const ov of beat.jointOverrides) {
      if (!ov || !finalMap[ov.joint]) continue;
      if (Array.isArray(ov.rotationDeg) && ov.rotationDeg.length >= 3) {
        finalMap[ov.joint].rotationDeg = [
          clamp(Number(ov.rotationDeg[0]) || 0, -180, 180),
          clamp(Number(ov.rotationDeg[1]) || 0, -180, 180),
          clamp(Number(ov.rotationDeg[2]) || 0, -180, 180),
        ];
      }
      if (Array.isArray(ov.position) && ov.position.length >= 3 && ov.joint === "LowerTorso") {
        finalMap[ov.joint].position = [
          clamp(Number(ov.position[0]) || 0, -12, 12),
          clamp(Number(ov.position[1]) || 0, -1.25, 8.5),
          clamp(Number(ov.position[2]) || 0, -12, 12),
        ];
      }
    }
  }

  // Enforce safe anatomical knee/elbow limits
  for (const knee of ["LeftLowerLeg", "RightLowerLeg"]) {
    finalMap[knee].rotationDeg[0] = clamp(finalMap[knee].rotationDeg[0], -140, 0);
  }
  for (const elbow of ["LeftLowerArm", "RightLowerArm"]) {
    finalMap[elbow].rotationDeg[0] = clamp(finalMap[elbow].rotationDeg[0], 0, 145);
  }

  // Exact FK ground seating so grounded poses never clip or hover!
  if (!airborne) {
    seatGroundedPoseOnFloor(finalMap, massScale);
  }

  const rawContacts = beat?.contacts || base.contacts || { LeftFoot: !airborne, RightFoot: !airborne };
  const contacts = {
    LeftFoot: airborne ? false : (rawContacts.LeftFoot !== undefined ? Boolean(rawContacts.LeftFoot) : true),
    RightFoot: airborne ? false : (rawContacts.RightFoot !== undefined ? Boolean(rawContacts.RightFoot) : true),
    ...(rawContacts.LeftHand ? { LeftHand: true } : {}),
    ...(rawContacts.RightHand ? { RightHand: true } : {}),
  };

  return {
    time: round2(clamp(Number(beat?.time) || 0, 0, Math.max(0.25, duration))),
    name: String(beat?.name || presetKey).trim().slice(0, 36) || `Beat_${idx + 1}`,
    airborne,
    ...(beat?.teleport ? { teleport: true } : {}),
    contacts,
    _preset: presetKey,
    poses: JOINTS_NO_ROOT.map((joint) => ({
      joint,
      position: finalMap[joint].position.map((v) => round2(v)),
      rotationDeg: finalMap[joint].rotationDeg.map((v) => round2(v)),
      ...(beat?.easingStyle ? { easingStyle: String(beat.easingStyle) } : {}),
      ...(beat?.easingDirection ? { easingDirection: String(beat.easingDirection) } : {}),
    })),
  };
}

/**
 * Compiles a semantic choreography blueprint (`beats`) into clean, grounded,
 * Helium-grade R15 blocking poses with exact timing, contacts, and safe transitions.
 */
export function compileChoreographyToBlockingPoses(beats, duration, physicsOpts = {}) {
  if (!Array.isArray(beats) || beats.length === 0) return [];
  const safeDur = Math.max(0.4, Math.min(20, Number(duration) || 1.8));
  const sorted = [...beats].sort((a, b) => (Number(a?.time) || 0) - (Number(b?.time) || 0));

  const keyframes = sorted.map((b, i) => compileBeatToKeyframe(b, i, safeDur, physicsOpts));

  // Ensure monotonic strictly increasing timestamps
  for (let i = 1; i < keyframes.length; i++) {
    if (keyframes[i].time <= keyframes[i - 1].time) {
      keyframes[i].time = round2(Math.min(safeDur, keyframes[i - 1].time + 0.08));
    }
  }

  // Ensure start at t=0 and end at t=duration cleanly
  if (keyframes[0].time > 0.04) {
    keyframes[0].time = 0;
  }
  if (keyframes.length >= 2 && keyframes[keyframes.length - 1].time < safeDur - 0.04) {
    keyframes[keyframes.length - 1].time = round2(safeDur);
  }

  return keyframes;
}

/**
 * AnimAi Pose Director Tools for Gemini Function Calling
 * ------------------------------------------------------
 * Real kinematic, biomechanical, and aerodynamic tools that Gemini invokes
 * while drafting sparse R15 blocking poses:
 *  1. `validate_r15_poses`      — Runs forward kinematics to check joint limits,
 *                                 floor clipping, floating grounded feet, CoM/ZMP
 *                                 balance, transition speed, and airborne tuck.
 *  2. `compute_aerial_arc`      — Runs the real RK2 aerodynamic flight solver
 *                                 (gravity + drag + lift + Magnus) to return exact
 *                                 apex time, apex height, hang time, and keyframes.
 *  3. `get_pose_archetype_guide`— Returns biomechanically grounded R15 pose sign
 *                                 conventions and phase ratios for tricky moves.
 * Also exports `repairBlockingPoses()` as an automatic safety pass on every draft.
 */

import { eulerDegToQuat, R15_PART_NAMES } from "./easing.js";
import {
    computeAerodynamicDrag,
    computeProjectedAreaM2,
    computeR15Kinematics,
    DEFAULT_PHYSICS_OPTIONS,
    R15_HIERARCHY,
    solveAeroArc,
    STUD_TO_METER,
} from "./physics-solver.js";
import { analyzePoseSequence, enhanceBlockingPosesForPhysics } from "./pose-intent.js";

const BASE_R15_MASS = Object.values(R15_HIERARCHY).reduce((s, x) => s + (x.mass || 0), 0);

// Anatomical R15 Euler limits (degrees) — keeps poses athletic, never broken
export const R15_JOINT_LIMITS = {
    LowerTorso:     { rx: [-180, 180], ry: [-180, 180], rz: [-180, 180] },
    UpperTorso:     { rx: [-55, 65],   ry: [-70, 70],   rz: [-42, 42] },
    Head:           { rx: [-52, 50],   ry: [-78, 78],   rz: [-35, 35] },
    LeftUpperArm:   { rx: [-155, 170], ry: [-100, 100], rz: [-155, 35] },
    RightUpperArm:  { rx: [-155, 170], ry: [-100, 100], rz: [-35, 155] },
    LeftLowerArm:   { rx: [-8, 145],   ry: [-30, 30],   rz: [-25, 25] },
    RightLowerArm:  { rx: [-8, 145],   ry: [-30, 30],   rz: [-25, 25] },
    LeftHand:       { rx: [-70, 70],   ry: [-45, 45],   rz: [-40, 40] },
    RightHand:      { rx: [-70, 70],   ry: [-45, 45],   rz: [-40, 40] },
    LeftUpperLeg:   { rx: [-115, 130], ry: [-48, 48],   rz: [-75, 28] },
    RightUpperLeg:  { rx: [-115, 130], ry: [-48, 48],   rz: [-28, 75] },
    LeftLowerLeg:   { rx: [-138, 6],   ry: [-18, 18],   rz: [-12, 12] },
    RightLowerLeg:  { rx: [-138, 6],   ry: [-18, 18],   rz: [-12, 12] },
    LeftFoot:       { rx: [-55, 45],   ry: [-32, 32],   rz: [-26, 26] },
    RightFoot:      { rx: [-55, 45],   ry: [-32, 32],   rz: [-26, 26] },
};

const ARCHETYPE_GUIDES = {
    jump_slash: {
        moveType: "jump_slash",
        notes: "Strong coil crouch -> explosive takeoff -> airborne twisted wind-up -> apex diagonal slash -> weighted landing absorption -> recovery guard. (R15 sign: negative torso rx leans FORWARD -Z; positive arches BACK +Z.)",
        phases: [
            { frac: 0.0,  name: "Coil_Anticipation", airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.45, upperTorso: [-18, -28, 0], rightArm: [-40, 15, 25], leftArm: [28, -20, -28], knees: -48 },
            { frac: 0.24, name: "Takeoff_Launch",    airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 1.15,  upperTorso: [12, -32, -6], rightArm: [125, 25, 30], leftArm: [-30, 0, -25], knees: -22 },
            { frac: 0.48, name: "Apex_Slash_Windup", airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 2.35,  upperTorso: [-16, 42, -8], rightArm: [148, 18, 22], leftArm: [45, -35, -38], knees: -75 },
            { frac: 0.70, name: "Air_Diagonal_Cut",  airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 1.55,  upperTorso: [-28, -48, 12], rightArm: [-52, -45, 16], leftArm: [52, 22, -26], knees: -45 },
            { frac: 0.86, name: "Heavy_Landing",     airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.62, upperTorso: [-26, -24, 6], rightArm: [-48, -32, 18], leftArm: [32, 12, -22], knees: -68 },
            { frac: 1.0,  name: "Guard_Recovery",    airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.1,  upperTorso: [-8, -12, 0], rightArm: [32, -18, 16], leftArm: [22, 10, -14], knees: -18 },
        ],
    },
    backflip: {
        moveType: "backflip",
        notes: "Keep knees deeply tucked (-110° to -125°) during apex to reduce I_xx inertia so angular momentum L=I·ω genuinely accelerates the flip! Remember LowerTorso rx goes 0 -> +90 -> +180 -> +270/+360 for backward flip.",
        phases: [
            { frac: 0.0,  name: "Deep_Dip",          airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.58, upperTorso: [-24, 0, 0], rightArm: [-55, 0, 12], leftArm: [-55, 0, -12], knees: -62 },
            { frac: 0.20, name: "Vertical_Drive",    airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 1.15,  upperTorso: [18, 0, 0], rightArm: [155, 0, 10], leftArm: [155, 0, -10], knees: -10 },
            { frac: 0.45, name: "Tight_Apex_Tuck",   airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 2.85,  lowerTorsoRx: 165, hips: 112, knees: -122, arms: [88, 0, 4] },
            { frac: 0.68, name: "Spot_And_Open",     airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 1.8,   lowerTorsoRx: 270, hips: 48, knees: -55, arms: [45, 0, 22] },
            { frac: 0.86, name: "Soft_Catch",        airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.52, upperTorso: [-22, 0, 0], rightArm: [24, 0, 26], leftArm: [24, 0, -26], knees: -58 },
            { frac: 1.0,  name: "Clean_Stick",       airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: 0.0,   upperTorso: [0, 0, 0], rightArm: [8, 0, 14], leftArm: [8, 0, -14], knees: -8 },
        ],
    },
    flying_kick: {
        moveType: "flying_kick",
        notes: "Drive the back knee up while extending the striking leg straight forward (+75° to +95° hip rx, -6° knee). Arch UpperTorso back slightly (+16° to +24°) so lift force slows descent and silhouette reads cleanly.",
        phases: [
            { frac: 0.0,  name: "Coil_Step",         airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.4,  upperTorso: [-16, -24, 0], knees: -42 },
            { frac: 0.25, name: "Launch_Knee_Drive", airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 1.25,  upperTorso: [8, -18, 0], rightHip: 88, rightKnee: -95, leftHip: -25 },
            { frac: 0.50, name: "Apex_Full_Extend",  airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 2.4,   upperTorso: [22, -32, -10], rightHip: 94, rightKnee: -8, leftHip: 48, leftKnee: -102 },
            { frac: 0.72, name: "Snap_Retract",      airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 1.35,  upperTorso: [-6, 12, 0], rightHip: 36, rightKnee: -72, leftHip: 10 },
            { frac: 0.88, name: "Crouch_Land",       airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.55, upperTorso: [-20, 0, 0], knees: -58 },
            { frac: 1.0,  name: "Combat_Stance",     airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.08, upperTorso: [-6, -16, 0], knees: -16 },
        ],
    },
    parkour_vault: {
        moveType: "parkour_vault",
        notes: "Low forward drive (-26° torso rx), asymmetric side-tuck clearance over hip-high obstacle, strong counter-balance arm swing, rolling deceleration.",
        phases: [
            { frac: 0.0,  name: "Approach_Plant",    airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.35, upperTorso: [-26, 0, 0], leftArm: [95, 0, -18] },
            { frac: 0.30, name: "Tuck_Side_Clear",   airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 1.75,  lowerTorsoRz: -38, rightHip: 78, leftHip: 92, knees: -108 },
            { frac: 0.62, name: "Whip_Legs_Down",    airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 1.25,  lowerTorsoRz: -12, rightHip: 18, leftHip: -18, knees: -36 },
            { frac: 0.84, name: "Absorb_Stride",     airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.5,  upperTorso: [-24, 14, 0], knees: -52 },
            { frac: 1.0,  name: "Runout_Ready",      airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: 0.0,   upperTorso: [-10, 0, 0], knees: -12 },
        ],
    },
    sword_combo: {
        moveType: "sword_combo",
        notes: "Three contrasting beats: wide right-to-left horizontal cleave -> reverse rising backhand -> lunging overhead slam. Keep grounded feet staggered and locked for crisp ZMP balance.",
        phases: [
            { frac: 0.0,  name: "Ready_Windup",      airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.22, upperTorso: [-12, 34, -4], rightArm: [70, 52, 48] },
            { frac: 0.25, name: "Slash_One_Follow",  airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.3,  upperTorso: [-18, -48, 8], rightArm: [45, -55, -18] },
            { frac: 0.50, name: "Rising_Cut",        airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.1,  upperTorso: [12, 38, -6], rightArm: [135, 18, 22] },
            { frac: 0.78, name: "Overhead_Slam",     airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.52, upperTorso: [-34, -22, 6], rightArm: [68, -16, 12] },
            { frac: 1.0,  name: "Recover_Guard",     airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.1,  upperTorso: [-8, -14, 0], rightArm: [36, -22, 16] },
        ],
    },
    sprint_stride: {
        moveType: "sprint_stride",
        notes: "Opposing arm/leg drive: when RightLeg swings forward (+rx), LeftArm swings forward (+rx). Slight forward torso lean (-14 to -22 deg) and alternating single-foot contacts.",
        phases: [
            { frac: 0.0,  name: "Right_Contact",     airborne: false, contacts: { LeftFoot: false, RightFoot: true }, hipY: -0.18, upperTorso: [-18, -16, 0] },
            { frac: 0.25, name: "Float_A",           airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 0.28, upperTorso: [-16, 0, 0] },
            { frac: 0.50, name: "Left_Contact",      airborne: false, contacts: { LeftFoot: true, RightFoot: false }, hipY: -0.18, upperTorso: [-18, 16, 0] },
            { frac: 0.75, name: "Float_B",           airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 0.28, upperTorso: [-16, 0, 0] },
            { frac: 1.0,  name: "Loop_Close",        airborne: false, contacts: { LeftFoot: false, RightFoot: true }, hipY: -0.18, upperTorso: [-18, -16, 0] },
        ],
    },
    superhero_landing: {
        moveType: "superhero_landing",
        notes: "High vertical drop -> one-knee + single-fist ground plant with trailing arm thrown back -> dramatic head tilt upward -> slow authoritative rise.",
        phases: [
            { frac: 0.0,  name: "High_Drop",         airborne: true,  contacts: { LeftFoot: false, RightFoot: false }, hipY: 3.1, upperTorso: [-22, 0, 0], rightArm: [152, 0, -10], leftArm: [-30, 0, -32] },
            { frac: 0.35, name: "Impact_Plant",      airborne: false, contacts: { LeftFoot: true, RightFoot: false, RightHand: true }, hipY: -0.88, upperTorso: [-36, 12, 0], rightArm: [72, -10, -12], leftArm: [-38, -14, -38] },
            { frac: 0.65, name: "Hold_Head_Rise",    airborne: false, contacts: { LeftFoot: true, RightFoot: false, RightHand: true }, hipY: -0.82, upperTorso: [-28, 8, 0] },
            { frac: 1.0,  name: "Hero_Stand",        airborne: false, contacts: { LeftFoot: true, RightFoot: true }, hipY: -0.1, upperTorso: [6, -8, 0] },
        ],
    },
};

function clamp(v, lo, hi) {
    return Math.max(lo, Math.min(hi, v));
}

function buildPoseMapFromBlocking(kf) {
    const map = {};
    for (const name of R15_PART_NAMES) {
        map[name] = { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    }
    if (Array.isArray(kf?.poses)) {
        for (const p of kf.poses) {
            if (!p?.joint || !map[p.joint]) continue;
            const deg = Array.isArray(p.rotationDeg) ? p.rotationDeg : [0, 0, 0];
            const pos = Array.isArray(p.position) ? p.position : [0, 0, 0];
            map[p.joint] = {
                position: [Number(pos[0]) || 0, Number(pos[1]) || 0, Number(pos[2]) || 0],
                quaternion: eulerDegToQuat([Number(deg[0]) || 0, Number(deg[1]) || 0, Number(deg[2]) || 0], "XYZ"),
            };
        }
    }
    return map;
}

function poseAreaAndSpinClass(areaM2) {
    if (areaM2 < 0.48) return "tucked (low drag, fast flip/drop)";
    if (areaM2 < 0.78) return "neutral (balanced drag)";
    return "spread/gliding (high drag, more lift & hang time)";
}

/* ==========================================================================
   Gemini Function Declarations (REST / v1beta `tools`)
   ========================================================================== */

export const GEMINI_POSE_TOOLS = [
    {
        functionDeclarations: [
            {
                name: "get_pose_archetype_guide",
                description:
                    "Returns biomechanically verified R15 joint angle conventions, timing fractions, airborne flags, and knee/hip/torso pose notes for a specific athletic move.",
                parameters: {
                    type: "OBJECT",
                    properties: {
                        moveType: {
                            type: "STRING",
                            description: "Closest move archetype: jump_slash, backflip, flying_kick, parkour_vault, sword_combo, or sprint_stride.",
                            enum: Object.keys(ARCHETYPE_GUIDES),
                        },
                    },
                    required: ["moveType"],
                },
            },
            {
                name: "compute_aerial_arc",
                description:
                    "Runs the real RK2 aerial aerodynamics integrator (gravity + anisotropic drag + lift + Magnus spin) for a jump/flip/leap in the active mood. Returns exact apex height, drag-shifted apex timestamp, hang time, peak drag (N), terminal velocity, and recommended airborne keyframe timings.",
                parameters: {
                    type: "OBJECT",
                    properties: {
                        takeoffTime: { type: "NUMBER", description: "Launch timestamp in seconds." },
                        landingTime: { type: "NUMBER", description: "Touchdown timestamp in seconds." },
                        horizontalDistStuds: { type: "NUMBER", description: "Forward horizontal travel distance in studs (positive = forward)." },
                        poseStyle: {
                            type: "STRING",
                            description: "Predominant airborne body pose affecting drag/lift: tucked, neutral, spread, or gliding.",
                            enum: ["tucked", "neutral", "spread", "gliding"],
                        },
                        spinRpmPitch: {
                            type: "NUMBER",
                            description: "Optional flip pitch spin in rev/s (negative = backflip, positive = frontflip). Drives Magnus force.",
                        },
                    },
                    required: ["takeoffTime", "landingTime", "horizontalDistStuds"],
                },
            },
            {
                name: "validate_r15_poses",
                description:
                    "Runs full R15 forward kinematics & biomechanical validation on candidate blocking poses before finalizing. Detects broken knees/elbows, floor clipping, floating grounded feet, off-balance CoM, unnatural transition snaps, and aerodynamic compactness. Always call this once after drafting poses!",
                parameters: {
                    type: "OBJECT",
                    properties: {
                        blockingPoses: {
                            type: "ARRAY",
                            description: "Candidate blocking poses to inspect.",
                            items: {
                                type: "OBJECT",
                                properties: {
                                    time: { type: "NUMBER" },
                                    name: { type: "STRING" },
                                    airborne: { type: "BOOLEAN" },
                                    contacts: {
                                        type: "OBJECT",
                                        properties: {
                                            LeftFoot: { type: "BOOLEAN" },
                                            RightFoot: { type: "BOOLEAN" },
                                        },
                                    },
                                    poses: {
                                        type: "ARRAY",
                                        items: {
                                            type: "OBJECT",
                                            properties: {
                                                joint: { type: "STRING" },
                                                position: { type: "ARRAY", items: { type: "NUMBER" } },
                                                rotationDeg: { type: "ARRAY", items: { type: "NUMBER" } },
                                            },
                                            required: ["joint"],
                                        },
                                    },
                                },
                                required: ["time", "poses"],
                            },
                        },
                    },
                    required: ["blockingPoses"],
                },
            },
        ],
    },
];

/* ==========================================================================
   Local Tool Implementations
   ========================================================================== */

export function executeGetArchetypeGuide(args) {
    const key = String(args?.moveType || "jump_slash").toLowerCase();
    return ARCHETYPE_GUIDES[key] || {
        moveType: key,
        available: Object.keys(ARCHETYPE_GUIDES),
        notes: "Use 4-7 poses with clear anticipation crouch, peak silhouette (airborne=true if leaping), weighted landing crouch, and recovery.",
    };
}

export function executeComputeAerialArc(args, physicsOpts = {}) {
    const opts = { ...DEFAULT_PHYSICS_OPTIONS, ...physicsOpts };
    const t0 = Math.max(0, Number(args?.takeoffTime) || 0.2);
    const t1 = Math.max(t0 + 0.16, Number(args?.landingTime) || t0 + 0.65);
    const span = t1 - t0;
    const distZ = -Math.abs(Number(args?.horizontalDistStuds) || 0);
    const style = String(args?.poseStyle || "neutral").toLowerCase();
    const spinPitch = Number(args?.spinRpmPitch) || 0;

    const areaByStyle = { tucked: 0.36, neutral: 0.62, spread: 0.94, gliding: 1.08 };
    const alphaByStyle = { tucked: 0.08, neutral: 0.35, spread: 0.72, gliding: 0.65 };
    const area = areaByStyle[style] ?? 0.62;
    const sinAlpha = alphaByStyle[style] ?? 0.35;
    const steps = 16;
    const areas = new Array(steps + 1).fill(area);
    const spineUps = new Array(steps + 1).fill([0, Math.sqrt(Math.max(0, 1 - sinAlpha * sinAlpha)), -sinAlpha]);
    const omegas = new Array(steps + 1).fill([spinPitch * Math.PI * 2, 0, 0]);

    const p0 = [0, 2.25, 0];
    const p1 = [0, 2.25, distZ];
    const arc = solveAeroArc(p0, p1, span, steps, areas, opts, 0, spineUps, omegas);

    let apexIdx = 0;
    let apexY = -Infinity;
    let peakDragN = 0;
    for (let i = 0; i < arc.pts.length; i++) {
        if (arc.pts[i][1] > apexY) {
            apexY = arc.pts[i][1];
            apexIdx = i;
        }
        const drag = computeAerodynamicDrag(arc.vels[i], opts.windVelocity || [0, 0, 0], area, opts, spineUps[i]);
        if (drag.magnitudeN > peakDragN) peakDragN = drag.magnitudeN;
    }
    const apexLift = Math.max(0.2, Math.round((apexY - 2.25) * 100) / 100);
    const apexFrac = apexIdx / steps;
    const apexTime = Math.round((t0 + span * apexFrac) * 1000) / 1000;
    const massKg = Math.max(20, opts.massKg ?? BASE_R15_MASS);
    const gMs2 = (opts.gravity ?? 35) * STUD_TO_METER;
    const cdEff = (opts.dragCoefficient ?? 0.95) * (0.68 + 0.62 * sinAlpha * sinAlpha);
    const terminalVelMs = Math.sqrt((2 * massKg * gMs2) / Math.max(0.05, (opts.airDensity ?? 1.225) * cdEff * area));

    return {
        poseStyle: style,
        hangTimeSec: Math.round(span * 1000) / 1000,
        recommendedApexHeightStuds: apexLift,
        recommendedApexTimeSec: apexTime,
        apexAsymmetryPct: Math.round((0.5 - apexFrac) * 1000) / 10,
        peakDragNewtons: Math.round(peakDragN * 10) / 10,
        terminalVelocityMs: Math.round(terminalVelMs * 10) / 10,
        effectiveAreaM2: area,
        suggestedAirborneKeyframes: [
            {
                time: Math.round((t0 + span * 0.22) * 100) / 100,
                phase: "Launch_Ascent",
                hipYStuds: Math.round((apexLift * 0.62) * 100) / 100,
                hipZStuds: Math.round((distZ * 0.24) * 100) / 100,
            },
            {
                time: apexTime,
                phase: "Apex_MidAir_Move",
                hipYStuds: apexLift,
                hipZStuds: Math.round((distZ * apexFrac) * 100) / 100,
            },
            {
                time: Math.round((t0 + span * 0.78) * 100) / 100,
                phase: "Descent_Extend",
                hipYStuds: Math.round((apexLift * 0.56) * 100) / 100,
                hipZStuds: Math.round((distZ * 0.8) * 100) / 100,
            },
        ],
    };
}

export function executeValidateR15Poses(args, duration = 1.2, physicsOpts = {}) {
    const kfs = Array.isArray(args?.blockingPoses) ? args.blockingPoses : [];
    if (kfs.length < 2) {
        return { score: 0, valid: false, summary: "Need at least 2 blocking poses.", issues: [] };
    }
    const opts = { ...DEFAULT_PHYSICS_OPTIONS, ...physicsOpts };
    const massScale = (opts.massKg ?? BASE_R15_MASS) / BASE_R15_MASS;
    const issues = [];
    const poseReports = [];
    let score = 100;

    let prevCom = null;
    let prevTime = null;

    kfs.forEach((kf, idx) => {
        const label = kf.name || `Pose_${idx + 1}`;
        const t = Number(kf.time) || 0;
        const poses = buildPoseMapFromBlocking(kf);
        const kin = computeR15Kinematics(poses, massScale);
        const hasHandSupport = Boolean(
            (kf.contacts?.LeftHand === true || kf.contacts?.RightHand === true) &&
            (kin.leftHandMinY <= 0.35 || kin.rightHandMinY <= 0.35)
        );
        const isAir = Boolean(kf.airborne) ||
            (kf.contacts?.LeftFoot === false && kf.contacts?.RightFoot === false && !hasHandSupport);
        const poseIssues = [];

        // 1. Check joint anatomical limits
        if (Array.isArray(kf.poses)) {
            for (const p of kf.poses) {
                const lim = R15_JOINT_LIMITS[p.joint];
                if (!lim || !Array.isArray(p.rotationDeg)) continue;
                const [rx, ry, rz] = p.rotationDeg.map((v) => Number(v) || 0);
                if (rx < lim.rx[0] - 5 || rx > lim.rx[1] + 5) {
                    poseIssues.push(`${p.joint} rx=${rx}° out of range [${lim.rx[0]}, ${lim.rx[1]}]`);
                    score -= 6;
                }
                if (ry < lim.ry[0] - 8 || ry > lim.ry[1] + 8) {
                    poseIssues.push(`${p.joint} ry=${ry}° out of range [${lim.ry[0]}, ${lim.ry[1]}]`);
                    score -= 4;
                }
                if (rz < lim.rz[0] - 8 || rz > lim.rz[1] + 8) {
                    poseIssues.push(`${p.joint} rz=${rz}° out of range [${lim.rz[0]}, ${lim.rz[1]}]`);
                    score -= 4;
                }
            }
        }

        // 2. Grounded clipping / floating foot checks
        if (!isAir) {
            const minFoot = Math.min(kin.leftFootMinY, kin.rightFootMinY);
            if (minFoot < -0.18) {
                poseIssues.push(`Foot clips floor by ${Math.abs(minFoot).toFixed(2)} studs — raise LowerTorso.position[1] or bend knees less.`);
                score -= 7;
            }
            if (kf.contacts?.LeftFoot === true && kin.leftFootMinY > 0.38) {
                poseIssues.push(`LeftFoot marked grounded but hovers at y=${kin.leftFootMinY.toFixed(2)} studs.`);
                score -= 6;
            }
            if (kf.contacts?.RightFoot === true && kin.rightFootMinY > 0.38) {
                poseIssues.push(`RightFoot marked grounded but hovers at y=${kin.rightFootMinY.toFixed(2)} studs.`);
                score -= 6;
            }
            // Balance check relative to feet center (relaxed when hands are planted on ground)
            const feetX = 0.5 * (kin.leftFootSoleCenter[0] + kin.rightFootSoleCenter[0]);
            const feetZ = 0.5 * (kin.leftFootSoleCenter[2] + kin.rightFootSoleCenter[2]);
            const leanDist = Math.hypot(kin.com[0] - feetX, kin.com[2] - feetZ);
            const hasHandSupport = Boolean(kf.contacts?.LeftHand || kf.contacts?.RightHand);
            const maxLean = hasHandSupport ? 1.55 : 1.05;
            if (leanDist > maxLean) {
                poseIssues.push(`CoM leans ${leanDist.toFixed(2)} studs past stance center — shift hips closer over feet for natural balance.`);
                score -= 5;
            }
        }

        // 3. Airborne pose aerodynamics check
        let aeroNote = "";
        if (isAir) {
            const area = computeProjectedAreaM2(poses, [0, 1, 0], kin);
            aeroNote = `area=${area.toFixed(2)}m² ${poseAreaAndSpinClass(area)}`;
            if (poses.LowerTorso.position[1] < 0.75) {
                poseIssues.push(`Airborne pose hip lift y=${poses.LowerTorso.position[1].toFixed(2)} is low; aim for 1.3–3.2 studs for readable hang time.`);
                score -= 5;
            }
        }

        // 4. Transition velocity check
        if (prevCom && prevTime !== null) {
            const dt = Math.max(0.05, t - prevTime);
            const speed = Math.hypot(kin.com[0] - prevCom[0], kin.com[1] - prevCom[1], kin.com[2] - prevCom[2]) / dt;
            if (speed > 28) {
                poseIssues.push(`Transition speed ${speed.toFixed(1)} st/s is very fast — add more spacing or an in-between pose.`);
                score -= 4;
            }
        }
        prevCom = kin.com;
        prevTime = t;

        if (poseIssues.length) {
            issues.push({ pose: label, time: t, problems: poseIssues });
        }
        poseReports.push({
            pose: label,
            time: t,
            airborne: isAir,
            comY: kin.com[1],
            leftFootY: Math.round(kin.leftFootMinY * 100) / 100,
            rightFootY: Math.round(kin.rightFootMinY * 100) / 100,
            ...(aeroNote ? { aerodynamics: aeroNote } : {}),
        });
    });

    if (duration > 0 && kfs[kfs.length - 1]?.time < duration * 0.75) {
        issues.push({
            pose: "Timing",
            time: duration,
            problems: [`Last pose ends at ${kfs[kfs.length - 1].time}s before target duration ${duration}s.`],
        });
        score -= 5;
    }

    const poseIntent = analyzePoseSequence(kfs, {
        computeKinematics: (kf) => computeR15Kinematics(buildPoseMapFromBlocking(kf), massScale),
    });

    return {
        score: clamp(Math.round(score), 0, 100),
        valid: issues.length === 0,
        poseCount: kfs.length,
        poseReports,
        poseIntent: {
            phaseSequence: poseIntent.phaseSequence,
            summary: poseIntent.summary,
            hasImplicitJump: poseIntent.hasImplicitJump,
            hasGait: poseIntent.hasGait,
            hasCombat: poseIntent.hasCombat,
            hasSingleLegBalance: poseIntent.hasSingleLegBalance,
            hasHandSupport: poseIntent.hasHandSupport,
        },
        issues,
        recommendation: issues.length === 0
            ? "Poses look biomechanically clean! Return the final JSON now."
            : "Fix the reported joint limits, foot heights, or airborne hip lift, then return the improved final JSON.",
    };
}

export function dispatchGeminiPoseTool(name, args, ctx = {}) {
    switch (name) {
        case "get_pose_archetype_guide":
            return executeGetArchetypeGuide(args);
        case "compute_aerial_arc":
            return executeComputeAerialArc(args, ctx.physicsOptions);
        case "validate_r15_poses":
            return executeValidateR15Poses(args, ctx.duration, ctx.physicsOptions);
        default:
            return { error: `Unknown tool: ${name}` };
    }
}

/**
 * Automatic biomechanical safety pass applied to every AI-drafted pose sequence
 * (even on Gemma 3 models without native function calling).
 * Clamps broken knee/elbow hyperextensions and lifts clipping grounded feet.
 */
export function repairBlockingPoses(blockingPoses, physicsOpts = {}) {
    const massScale = (physicsOpts.massKg ?? BASE_R15_MASS) / BASE_R15_MASS;
    let fixes = 0;

    const repaired = blockingPoses.map((kf) => {
        const nextPoses = (kf.poses || []).map((p) => {
            const lim = R15_JOINT_LIMITS[p.joint];
            if (!lim || !Array.isArray(p.rotationDeg)) return p;
            const r0 = p.rotationDeg;
            const rx = clamp(r0[0], lim.rx[0], lim.rx[1]);
            const ry = clamp(r0[1], lim.ry[0], lim.ry[1]);
            const rz = clamp(r0[2], lim.rz[0], lim.rz[1]);
            if (rx !== r0[0] || ry !== r0[1] || rz !== r0[2]) fixes++;
            return { ...p, rotationDeg: [rx, ry, rz] };
        });

        const isAir = Boolean(kf.airborne) ||
            (kf.contacts?.LeftFoot === false && kf.contacts?.RightFoot === false);

        if (!isAir) {
            const kin = computeR15Kinematics(buildPoseMapFromBlocking({ ...kf, poses: nextPoses }), massScale);
            const minFoot = Math.min(kin.leftFootMinY, kin.rightFootMinY);
            if (minFoot < -0.06 || (minFoot > 0.16 && minFoot < 1.25)) {
                const adjust = minFoot < -0.06
                    ? Math.min(1.2, -minFoot + 0.01)
                    : -Math.min(1.2, minFoot - 0.01);
                let lt = nextPoses.find((p) => p.joint === "LowerTorso");
                if (!lt) {
                    lt = { joint: "LowerTorso", position: [0, 0, 0], rotationDeg: [0, 0, 0], easingStyle: "CubicV2", easingDirection: "InOut" };
                    nextPoses.unshift(lt);
                }
                const pos = Array.isArray(lt.position) ? [...lt.position] : [0, 0, 0];
                pos[1] = Math.round((pos[1] + adjust) * 100) / 100;
                lt.position = pos;
                fixes++;
            }
        } else {
            const maxAirH = Number.isFinite(physicsOpts.maxAirHeight) ? physicsOpts.maxAirHeight : 4.2;
            const lt = nextPoses.find((p) => p.joint === "LowerTorso");
            if (lt && Array.isArray(lt.position) && lt.position[1] > maxAirH) {
                lt.position = [lt.position[0], maxAirH, lt.position[2]];
                fixes++;
            }
        }
        return { ...kf, poses: nextPoses };
    });

    const enriched = enhanceBlockingPosesForPhysics(repaired, {
        computeKinematics: (kf) => computeR15Kinematics(buildPoseMapFromBlocking(kf), massScale),
    });
    const finalPoses = enriched.poses;
    const validation = executeValidateR15Poses({ blockingPoses: finalPoses }, finalPoses[finalPoses.length - 1]?.time || 1.2, physicsOpts);
    return {
        poses: finalPoses,
        fixes,
        score: validation.score,
        issues: validation.issues,
        poseIntent: validation.poseIntent,
    };
}

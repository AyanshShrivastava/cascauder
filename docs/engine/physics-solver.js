/**
 * AnimAi AutoPhysics V5 (Cascadeur + OpenSim) — Rigid-Body, Biomechanics & Aero Solver
 * -------------------------------------------------------------------------------
 * Fluid-mechanics-grade aerodynamics + rigid-body dynamics for R15 characters:
 * 1. Custom per-mood & user-tunable body weight (massKg) scaling segment masses,
 *    3D inertia tensor, spring torque response, impact KE, GRF (Newtons), and drag.
 * 2. True 3-axis principal inertia tensor (Ixx, Iyy, Izz) around dynamic CoM for
 *    authentic axis-specific angular momentum conservation (tuck flips & yaw spins).
 * 3. Orientation-dependent ANISOTROPIC drag Cd(α) = Cd_base * (0.68 + 0.62 sin²α)
 *    using torso spine angle of attack α relative to airflow + pose area A(pose).
 * 4. Aerodynamic LIFT force F_lift = ½ ρ A C_L(α) |v|² n_lift (low-aspect airfoil
 *    effect peaking at ~45° attack angle with smooth stall falloff).
 * 5. MAGNUS cross-force F_magnus = S_m (ω × v_rel) so backflips gain slight loft,
 *    frontflips drive downward, and spinning kicks subtly curve laterally!
 * 6. Center-of-Pressure (CoP) weathercock pitching torque + distal limb drag trail
 *    + peak dynamic pressure q (Pa) & terminal velocity v_term (m/s).
 * 7. RK2 midpoint shooting integrator matching exact takeoff/landing anchors with
 *    authentic drag-shifted apex timing (earlier than 50%).
 * 8. Multi-frame takeoff anticipation ramp, KE landing cushion, grounded-only
 *    wind-up, coupled 2-pass Foot Pin IK, safe floor guard, inverted-safe head level.
 */

import {
    eulerDegToQuat,
    normalizeAnimation,
    normalizeQuat,
    quatAngleDeg,
    quatToContinuousEulerDeg,
    quatToEulerDeg,
    R15_PART_NAMES,
    sampleAnimationAtTime,
    slerpQuat,
} from "./easing.js";
import {
    computePerSegmentAerodynamics,
    evaluateArticulatedBody,
    predictLandingTrajectory,
} from "./aerial-rigid-body.js";
import {
    closestPointsSegmentSegment,
    R15_COLLISION_CAPSULES,
} from "./collision-world.js";
import { m3MulVec } from "./math3d.js";
import { analyzePoseSequence } from "./pose-intent.js";

export const STUD_TO_METER = 0.28;
export const EARTH_GRAVITY_MS2 = 9.80665;
export const EARTH_GRAVITY_STUDS = EARTH_GRAVITY_MS2 / STUD_TO_METER; // ~35.02 st/s²

export const R15_HIERARCHY = {
    HumanoidRootPart: {
        name: "HumanoidRootPart",
        parent: null,
        restOffset: [0, 0, 0],
        comLocal: [0, 2.25, 0],
        mass: 2.0,
        inertiaFactor: 1.0,
        stiffnessScale: 1.5,
        dampingScale: 1.4,
        dragAreaScale: 0.0,
        halfExtents: [0.5, 0.5, 0.5],
    },
    LowerTorso: {
        name: "LowerTorso",
        parent: "HumanoidRootPart",
        restOffset: [0, 2.25, 0],
        comLocal: [0, 0, 0],
        mass: 11.2,
        inertiaFactor: 1.0,
        stiffnessScale: 1.25,
        dampingScale: 1.15,
        dragAreaScale: 1.0,
        halfExtents: [1.0, 0.25, 0.52],
    },
    UpperTorso: {
        name: "UpperTorso",
        parent: "LowerTorso",
        restOffset: [0, 0.2, 0],
        comLocal: [0, 0.6, 0],
        mass: 22.8,
        inertiaFactor: 1.15,
        stiffnessScale: 1.05,
        dampingScale: 1.0,
        dragAreaScale: 1.25,
        halfExtents: [1.02, 0.68, 0.54],
    },
    Head: {
        name: "Head",
        parent: "UpperTorso",
        restOffset: [0, 1.2, 0],
        comLocal: [0, 0.54, 0],
        mass: 5.2,
        inertiaFactor: 1.35,
        stiffnessScale: 0.78,
        dampingScale: 0.85,
        dragAreaScale: 0.9,
        halfExtents: [0.56, 0.54, 0.56],
    },
    LeftUpperArm: {
        name: "LeftUpperArm",
        parent: "UpperTorso",
        restOffset: [-1.45, 1.0, 0],
        comLocal: [0, -0.45, 0],
        mass: 2.1,
        inertiaFactor: 1.1,
        stiffnessScale: 1.0,
        dampingScale: 0.95,
        dragAreaScale: 0.85,
        halfExtents: [0.42, 0.48, 0.42],
    },
    LeftLowerArm: {
        name: "LeftLowerArm",
        parent: "LeftUpperArm",
        restOffset: [0, -0.9, 0],
        comLocal: [0, -0.42, 0],
        mass: 1.4,
        inertiaFactor: 1.3,
        stiffnessScale: 0.72,
        dampingScale: 0.78,
        dragAreaScale: 1.15,
        halfExtents: [0.38, 0.42, 0.38],
    },
    LeftHand: {
        name: "LeftHand",
        parent: "LeftLowerArm",
        restOffset: [0, -0.84, 0],
        comLocal: [0, -0.18, 0],
        mass: 0.5,
        inertiaFactor: 1.6,
        stiffnessScale: 0.58,
        dampingScale: 0.68,
        dragAreaScale: 1.5,
        halfExtents: [0.36, 0.18, 0.36],
    },
    RightUpperArm: {
        name: "RightUpperArm",
        parent: "UpperTorso",
        restOffset: [1.45, 1.0, 0],
        comLocal: [0, -0.45, 0],
        mass: 2.1,
        inertiaFactor: 1.1,
        stiffnessScale: 1.0,
        dampingScale: 0.95,
        dragAreaScale: 0.85,
        halfExtents: [0.42, 0.48, 0.42],
    },
    RightLowerArm: {
        name: "RightLowerArm",
        parent: "RightUpperArm",
        restOffset: [0, -0.9, 0],
        comLocal: [0, -0.42, 0],
        mass: 1.4,
        inertiaFactor: 1.3,
        stiffnessScale: 0.72,
        dampingScale: 0.78,
        dragAreaScale: 1.15,
        halfExtents: [0.38, 0.42, 0.38],
    },
    RightHand: {
        name: "RightHand",
        parent: "RightLowerArm",
        restOffset: [0, -0.84, 0],
        comLocal: [0, -0.18, 0],
        mass: 0.5,
        inertiaFactor: 1.6,
        stiffnessScale: 0.58,
        dampingScale: 0.68,
        dragAreaScale: 1.5,
        halfExtents: [0.36, 0.18, 0.36],
    },
    LeftUpperLeg: {
        name: "LeftUpperLeg",
        parent: "LowerTorso",
        restOffset: [-0.48, -0.2, 0],
        comLocal: [0, -0.48, 0],
        mass: 7.2,
        inertiaFactor: 1.0,
        stiffnessScale: 1.18,
        dampingScale: 1.1,
        dragAreaScale: 0.75,
        halfExtents: [0.44, 0.48, 0.44],
    },
    LeftLowerLeg: {
        name: "LeftLowerLeg",
        parent: "LeftUpperLeg",
        restOffset: [0, -0.96, 0],
        comLocal: [0, -0.44, 0],
        mass: 3.4,
        inertiaFactor: 1.15,
        stiffnessScale: 1.15,
        dampingScale: 1.05,
        dragAreaScale: 1.0,
        halfExtents: [0.41, 0.44, 0.41],
    },
    LeftFoot: {
        name: "LeftFoot",
        parent: "LeftLowerLeg",
        restOffset: [0, -0.88, 0],
        comLocal: [0, -0.105, -0.09],
        mass: 1.1,
        inertiaFactor: 1.25,
        stiffnessScale: 0.95,
        dampingScale: 0.9,
        dragAreaScale: 1.35,
        halfExtents: [0.42, 0.11, 0.53],
    },
    RightUpperLeg: {
        name: "RightUpperLeg",
        parent: "LowerTorso",
        restOffset: [0.48, -0.2, 0],
        comLocal: [0, -0.48, 0],
        mass: 7.2,
        inertiaFactor: 1.0,
        stiffnessScale: 1.18,
        dampingScale: 1.1,
        dragAreaScale: 0.75,
        halfExtents: [0.44, 0.48, 0.44],
    },
    RightLowerLeg: {
        name: "RightLowerLeg",
        parent: "RightUpperLeg",
        restOffset: [0, -0.96, 0],
        comLocal: [0, -0.44, 0],
        mass: 3.4,
        inertiaFactor: 1.15,
        stiffnessScale: 1.15,
        dampingScale: 1.05,
        dragAreaScale: 1.0,
        halfExtents: [0.41, 0.44, 0.41],
    },
    RightFoot: {
        name: "RightFoot",
        parent: "RightLowerLeg",
        restOffset: [0, -0.88, 0],
        comLocal: [0, -0.105, -0.09],
        mass: 1.1,
        inertiaFactor: 1.25,
        stiffnessScale: 0.95,
        dampingScale: 0.9,
        dragAreaScale: 1.35,
        halfExtents: [0.42, 0.11, 0.53],
    },
};

const BASE_R15_MASS = Object.values(R15_HIERARCHY).reduce(
    (sum, spec) => sum + (spec.mass || 0),
    0
);

export const DEFAULT_PHYSICS_OPTIONS = {
    massKg: 72,                    // Custom real-world character weight (kg)
    gravity: 35.0,                 // Earth-equivalent ~9.81 m/s² in Roblox studs/s²
    airDensity: 1.225,             // Sea-level air density (kg/m³)
    dragCoefficient: 0.95,         // Base human Cd (modulated anisotropically by angle of attack)
    liftCoefficient: 0.34,         // Peak low-aspect airfoil lift coefficient C_Lmax
    magnusScale: 0.42,             // Spin-induced Magnus cross-force gain (0..1)
    aerialControl: 0.6,            // Mid-air zero-angular-momentum counter-torque (0..1)
    autoBalanceCoM: true,
    balanceStrength: 0.76,
    secondaryStiffness: 190,
    secondaryDamping: 17,
    anticipationAmount: 0.28,
    landingCushion: 0.78,
    footLockStrength: 0.96,
    groundSnap: true,
    footIK: true,
    ballisticArcs: true,
    pinFeetHorizontal: true,
    conserveAngularMomentum: true,
    headStabilization: 0.68,
    windVelocity: [0, 0, 0],       // Ambient crosswind / headwind in studs/s
    frictionMu: 0.8,               // OpenSim Core static ground friction coefficient
    dynamicFrictionMu: 0.4,        // OpenSim Core dynamic/sliding friction coefficient
    muscleActivationTau: 0.01,     // OpenSim activation time constant (s)
    muscleDeactivationTau: 0.04,   // OpenSim deactivation time constant (s)
    poseIntentAware: true,         // Semantic understanding of sparse basic blocking poses
};

const DISTAL_AERO_PARTS = [
    "LeftLowerArm",
    "LeftHand",
    "RightLowerArm",
    "RightHand",
    "LeftLowerLeg",
    "LeftFoot",
    "RightLowerLeg",
    "RightFoot",
    "Head",
];

const LIMB_COUPLE_PARTS = [
    { name: "LeftUpperArm", gain: 0.85 },
    { name: "RightUpperArm", gain: 0.85 },
    { name: "LeftLowerArm", gain: 0.45 },
    { name: "RightLowerArm", gain: 0.45 },
    { name: "LeftUpperLeg", gain: 1.0 },
    { name: "RightUpperLeg", gain: 1.0 },
    { name: "LeftLowerLeg", gain: 0.5 },
    { name: "RightLowerLeg", gain: 0.5 },
];

const FOOT_CORNERS_LOCAL = [
    [-0.42, -0.21, -0.62],
    [0.42, -0.21, -0.62],
    [0.42, -0.21, 0.44],
    [-0.42, -0.21, 0.44],
];

export const HAND_CORNERS_LOCAL = [
    [-0.32, -0.18, -0.32],
    [0.32, -0.18, -0.32],
    [0.32, -0.18, 0.32],
    [-0.32, -0.18, 0.32],
];

/* ==========================================================================
   Math Primitives
   ========================================================================== */

function add3(a, b) {
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}
function sub3(a, b) {
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}
function scale3(a, s) {
    return [a[0] * s, a[1] * s, a[2] * s];
}
function lerp3(a, b, t) {
    return [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    ];
}
function dot3(a, b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
function cross3(a, b) {
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ];
}
function len3(a) {
    return Math.hypot(a[0], a[1], a[2]);
}
function norm3(a) {
    const l = len3(a);
    return l > 1e-8 ? [a[0] / l, a[1] / l, a[2] / l] : [0, 1, 0];
}
function clampNum(v, lo, hi) {
    return Math.max(lo, Math.min(hi, v));
}
function round3(n) {
    return Math.round(n * 1000) / 1000;
}
function round2(n) {
    return Math.round(n * 100) / 100;
}

function mat3ToQuat(xAxis, yAxis, zAxis) {
    const m00 = xAxis[0], m01 = yAxis[0], m02 = zAxis[0];
    const m10 = xAxis[1], m11 = yAxis[1], m12 = zAxis[1];
    const m20 = xAxis[2], m21 = yAxis[2], m22 = zAxis[2];
    const tr = m00 + m11 + m22;
    if (tr > 0) {
        const s = Math.sqrt(tr + 1.0) * 2;
        return normalizeQuat([(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s]);
    }
    if (m00 > m11 && m00 > m22) {
        const s = Math.sqrt(1.0 + m00 - m11 - m22) * 2;
        return normalizeQuat([0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s]);
    }
    if (m11 > m22) {
        const s = Math.sqrt(1.0 + m11 - m00 - m22) * 2;
        return normalizeQuat([(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s]);
    }
    const s = Math.sqrt(1.0 + m22 - m00 - m11) * 2;
    return normalizeQuat([(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s]);
}

function quatShortestArc(fromDir, toDir) {
    const f = norm3(fromDir);
    const t = norm3(toDir);
    const d = dot3(f, t);
    if (d > 0.99999) return [0, 0, 0, 1];
    if (d < -0.99999) {
        const ortho = Math.abs(f[0]) < 0.8 ? cross3([1, 0, 0], f) : cross3([0, 0, 1], f);
        const n = norm3(ortho);
        return [n[0], n[1], n[2], 0];
    }
    const c = cross3(f, t);
    return normalizeQuat([c[0], c[1], c[2], 1 + d]);
}

function mulQuat(a, b) {
    return normalizeQuat([
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ]);
}

function conjQuat(q) {
    return [-q[0], -q[1], -q[2], q[3]];
}

function rotateVecByQuat(v, q) {
    const [qx, qy, qz, qw] = q;
    const tx = 2 * (qy * v[2] - qz * v[1]);
    const ty = 2 * (qz * v[0] - qx * v[2]);
    const tz = 2 * (qx * v[1] - qy * v[0]);
    return [
        v[0] + qw * tx + (qy * tz - qz * ty),
        v[1] + qw * ty + (qz * tx - qx * tz),
        v[2] + qw * tz + (qx * ty - qy * tx),
    ];
}

function axisAngleQuat(axis, rad) {
    const half = rad * 0.5;
    const s = Math.sin(half);
    const n = norm3(axis);
    return normalizeQuat([n[0] * s, n[1] * s, n[2] * s, Math.cos(half)]);
}

function quatToAxisAngle(q) {
    const nq = normalizeQuat(q);
    const w = clampNum(nq[3], -1, 1);
    const angle = 2 * Math.acos(w);
    const s = Math.sqrt(Math.max(0, 1 - w * w));
    if (s < 1e-6) return { axis: [1, 0, 0], angle: 0 };
    return { axis: [nq[0] / s, nq[1] / s, nq[2] / s], angle };
}

function angularErrorVector(current, target) {
    let tgt = target;
    const dot = current[0] * tgt[0] + current[1] * tgt[1] + current[2] * tgt[2] + current[3] * tgt[3];
    if (dot < 0) tgt = [-tgt[0], -tgt[1], -tgt[2], -tgt[3]];
    const errQuat = mulQuat(tgt, conjQuat(current));
    const { axis, angle } = quatToAxisAngle(errQuat);
    return scale3(axis, angle);
}

function applyAngularVelocity(q, omega, dt) {
    const mag = len3(omega);
    if (mag < 1e-8) return q;
    const dq = axisAngleQuat(scale3(omega, 1 / mag), mag * dt);
    return mulQuat(dq, q);
}

/* ==========================================================================
   Kinematics, Mass-Scaled 3-Axis Inertia Tensor & AeroPro Fluid Forces
   ========================================================================== */

export function computeR15Kinematics(poses, massScale = 1.0) {
    const worldPos = {};
    const worldQuat = {};
    for (const name of R15_PART_NAMES) {
        const spec = R15_HIERARCHY[name];
        const local = poses[name] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
        const offset = add3(spec.restOffset, local.position);
        if (!spec.parent) {
            worldPos[name] = offset;
            worldQuat[name] = local.quaternion;
        } else {
            const pPos = worldPos[spec.parent];
            const pQuat = worldQuat[spec.parent];
            worldPos[name] = add3(pPos, rotateVecByQuat(offset, pQuat));
            worldQuat[name] = mulQuat(pQuat, local.quaternion);
        }
    }
    let totalMass = 0;
    let comAccum = [0, 0, 0];
    for (const name of R15_PART_NAMES) {
        const spec = R15_HIERARCHY[name];
        if (spec.mass <= 0) continue;
        const m = spec.mass * massScale;
        const partComWorld = add3(worldPos[name], rotateVecByQuat(spec.comLocal, worldQuat[name]));
        comAccum = add3(comAccum, scale3(partComWorld, m));
        totalMass += m;
    }
    const com = scale3(comAccum, 1 / Math.max(1e-6, totalMass));
    const footInfo = (footName) => {
        const pos = worldPos[footName];
        const quat = worldQuat[footName];
        let minY = Infinity;
        const cornersXZ = [];
        for (const c of FOOT_CORNERS_LOCAL) {
            const w = add3(pos, rotateVecByQuat(c, quat));
            if (w[1] < minY) minY = w[1];
            cornersXZ.push([round3(w[0]), round3(w[2])]);
        }
        const soleCenter = add3(pos, rotateVecByQuat([0, -0.21, -0.09], quat));
        return { minY, cornersXZ, soleCenter };
    };
    const lf = footInfo("LeftFoot");
    const rf = footInfo("RightFoot");
    const handInfo = (handName) => {
        const pos = worldPos[handName];
        const quat = worldQuat[handName];
        let minY = Infinity;
        const cornersXZ = [];
        for (const c of HAND_CORNERS_LOCAL) {
            const w = add3(pos, rotateVecByQuat(c, quat));
            if (w[1] < minY) minY = w[1];
            cornersXZ.push([round3(w[0]), round3(w[2])]);
        }
        const palmCenter = add3(pos, rotateVecByQuat([0, -0.18, 0], quat));
        return { minY, cornersXZ, palmCenter };
    };
    const lh = handInfo("LeftHand");
    const rh = handInfo("RightHand");
    return {
        worldPos,
        worldQuat,
        totalMass,
        com: [round3(com[0]), round3(com[1]), round3(com[2])],
        leftFootMinY: lf.minY,
        rightFootMinY: rf.minY,
        leftFootSoleCenter: lf.soleCenter,
        rightFootSoleCenter: rf.soleCenter,
        leftFootCornersXZ: lf.cornersXZ,
        rightFootCornersXZ: rf.cornersXZ,
        leftHandPos: worldPos.LeftHand,
        rightHandPos: worldPos.RightHand,
        leftHandMinY: lh.minY,
        rightHandMinY: rh.minY,
        leftHandPalmCenter: lh.palmCenter,
        rightHandPalmCenter: rh.palmCenter,
        leftHandCornersXZ: lh.cornersXZ,
        rightHandCornersXZ: rh.cornersXZ,
    };
}

function computeInertiaTensor(poses, massScale = 1.0, kinPre = null) {
    const kin = kinPre || computeR15Kinematics(poses, massScale);
    const rootPos = kin.worldPos.LowerTorso || [0, 2.25, 0];
    const rootQuat = kin.worldQuat.LowerTorso || [0, 0, 0, 1];
    const evalBody = evaluateArticulatedBody(poses, rootPos, rootQuat, massScale * BASE_R15_MASS);
    const I = evalBody.inertiaWorld;
    const ixx = Math.max(0.2, I[0]);
    const iyy = Math.max(0.14, I[4]);
    const izz = Math.max(0.2, I[8]);
    return {
        ixx,
        iyy,
        izz,
        scalar: Math.max(0.2, (ixx + iyy + izz) / 3),
        mat3: I,
        invMat3: evalBody.inertiaInvWorld,
        evalBody,
    };
}

/**
 * Pose-dependent projected aerodynamic area A(pose) in m² orthogonal to airflow direction.
 */
export function computeProjectedAreaM2(poses, flowDir, kinPre = null) {
    const kin = kinPre || computeR15Kinematics(poses);
    const dir = len3(flowDir) > 1e-5 ? norm3(flowDir) : [0, 1, 0];
    const absD = [Math.abs(dir[0]), Math.abs(dir[1]), Math.abs(dir[2])];

    let limbSpread = 0;
    const spreadParts = ["LeftHand", "RightHand", "LeftFoot", "RightFoot"];
    for (const part of spreadParts) {
        const d = sub3(kin.worldPos[part], kin.com);
        const perpSq = Math.max(0, dot3(d, d) - Math.pow(dot3(d, dir), 2));
        limbSpread += Math.sqrt(perpSq);
    }
    const spreadNorm = clampNum(limbSpread / 8.8, 0.25, 1.35);

    const torsoArea =
        (0.56 * 0.62 * absD[0] +
            0.56 * 0.31 * absD[1] +
            0.62 * 0.31 * absD[2]) * 1.15;
    const verticalBias = absD[1];
    const horizontalBias = 1 - verticalBias;
    const baseHuman = 0.22 + torsoArea + verticalBias * 0.28 + horizontalBias * 0.44;
    return clampNum(baseHuman * (0.58 + 0.48 * spreadNorm), 0.28, 1.28);
}

/**
 * Computes Center of Pressure offset (in meters) relative to CoM, weighted by each
 * segment's aerodynamic dragAreaScale, producing stabilizing weathercock pitch torque.
 */
function computeCenterOfPressureOffset(kin) {
    let wSum = 0;
    let cop = [0, 0, 0];
    for (const name of R15_PART_NAMES) {
        const spec = R15_HIERARCHY[name];
        const w = spec.dragAreaScale || 0;
        if (w <= 0) continue;
        const pWorld = add3(kin.worldPos[name], rotateVecByQuat(spec.comLocal, kin.worldQuat[name]));
        cop = add3(cop, scale3(pWorld, w));
        wSum += w;
    }
    if (wSum < 1e-6) return [0, 0, 0];
    const copWorld = scale3(cop, 1 / wSum);
    return scale3(sub3(copWorld, kin.com), STUD_TO_METER);
}

/**
 * AeroPro Drag Force:
 * - Orientation-dependent anisotropic Cd(α) = Cd_base * (0.68 + 0.62 * sin²α)
 * - Subtle altitude barometric density decay
 * - Reports dynamic pressure q = ½ ρ |v_rel|² (Pa)
 */
export function computeAerodynamicDrag(velStuds, windStuds, areaM2, options, spineUp = [0, 1, 0], altMeters = 0) {
    const rhoBase = Math.max(0, options.airDensity ?? 1.225);
    const rho = rhoBase * Math.exp(-Math.max(0, altMeters) / 8500);
    const cdBase = Math.max(0, options.dragCoefficient ?? 0.95);
    const relStuds = sub3(velStuds, windStuds || [0, 0, 0]);
    const relMs = scale3(relStuds, STUD_TO_METER);
    const speedMs = len3(relMs);
    if (rho < 1e-4 || cdBase < 1e-4 || speedMs < 1e-4) {
        return { forceN: [0, 0, 0], magnitudeN: 0, accStuds: [0, 0, 0], dynamicPressurePa: 0, cdEff: cdBase };
    }
    const flowDir = scale3(relMs, 1 / speedMs);
    const up = len3(spineUp) > 1e-5 ? norm3(spineUp) : [0, 1, 0];
    const cosA = clampNum(Math.abs(dot3(up, flowDir)), 0, 1);
    const sin2A = 1 - cosA * cosA;
    // Streamlined head-first (0.68x Cd) vs broadside flat-plate (1.30x Cd)
    const cdEff = cdBase * (0.68 + 0.62 * sin2A);
    const qPa = 0.5 * rho * speedMs * speedMs;
    const massKg = Math.max(20, options.massKg ?? BASE_R15_MASS);
    const magN = qPa * cdEff * areaM2;
    const dir = scale3(flowDir, -1);
    const forceN = scale3(dir, magN);
    const accMs2 = Math.min(30, magN / massKg);
    const accStuds = scale3(dir, accMs2 / STUD_TO_METER);
    return { forceN, magnitudeN: magN, accStuds, dynamicPressurePa: qPa, cdEff };
}

/**
 * AeroPro Lift + Magnus Forces:
 * - Low-aspect airfoil lift peaking at ~40° angle of attack with stall falloff
 * - Magnus cross-force F_m = S_m * (ω × v_rel) curving flips & spinning kicks
 */
function computeLiftAndMagnus(velStuds, windStuds, areaM2, options, spineUp = [0, 1, 0], omegaRadS = [0, 0, 0]) {
    const rho = Math.max(0, options.airDensity ?? 1.225);
    const cdEnabled = (options.dragCoefficient ?? 0.95) > 0.01;
    const relStuds = sub3(velStuds, windStuds || [0, 0, 0]);
    const relMs = scale3(relStuds, STUD_TO_METER);
    const speedMs = len3(relMs);
    if (rho < 1e-4 || !cdEnabled || speedMs < 0.35) {
        return {
            liftN: [0, 0, 0],
            liftMagN: 0,
            magnusN: [0, 0, 0],
            magnusMagN: 0,
            accStuds: [0, 0, 0],
        };
    }

    const massKg = Math.max(20, options.massKg ?? BASE_R15_MASS);
    const flowDir = scale3(relMs, 1 / speedMs);
    const qPa = 0.5 * rho * speedMs * speedMs;

    // 1. Airfoil lift: smooth signed angle-of-attack curve (zero step discontinuity)
    const clMax = Math.max(0, options.liftCoefficient ?? 0.34);
    let liftN = [0, 0, 0];
    let liftMagN = 0;
    if (clMax > 1e-4) {
        const up = len3(spineUp) > 1e-5 ? norm3(spineUp) : [0, 1, 0];
        const sinAlpha = clampNum(dot3(up, flowDir), -1, 1);
        const alpha = Math.asin(Math.abs(sinAlpha)); // 0 (flat broadside) .. pi/2 (head-on)
        // Smooth flat-plate/low-aspect airfoil envelope peaking near 38° with gentle stall falloff
        const stallFactor = alpha > 0.78 ? Math.max(0.18, Math.cos((alpha - 0.78) * 1.15)) : 1.0;
        const cl = clMax * Math.sin(2 * alpha) * stallFactor;
        // Direction perpendicular to airflow in the spine-flow plane, gently favoring upward glide
        const perpRaw = sub3(up, scale3(flowDir, dot3(up, flowDir)));
        const perpLen = len3(perpRaw);
        if (perpLen > 0.06 && cl > 0.008) {
            const perpDir = scale3(perpRaw, 1 / perpLen);
            // Smooth sign fade around horizontal so lift never snaps
            const upAlign = Math.tanh(perpDir[1] * 3.5);
            liftMagN = qPa * cl * areaM2;
            liftN = scale3(perpDir, liftMagN * (Math.abs(upAlign) > 0.1 ? Math.sign(upAlign) : 1) * Math.min(1, Math.abs(perpDir[1]) * 2.2 + 0.35));
            liftMagN = len3(liftN);
        }
    }

    // 2. Magnus cross-force: F_m = S_m * rho * area * (omega × v_rel)
    const magnusScale = clampNum(options.magnusScale ?? 0.42, 0, 1.2);
    let magnusN = [0, 0, 0];
    let magnusMagN = 0;
    const wMag = len3(omegaRadS);
    if (magnusScale > 1e-3 && wMag > 0.4) {
        const wCrossV = cross3(omegaRadS, relMs);
        const coeff = magnusScale * rho * areaM2 * 0.28;
        magnusN = scale3(wCrossV, coeff);
        magnusMagN = len3(magnusN);
        // Clamp extreme stylized spins so Magnus remains graceful
        if (magnusMagN > massKg * 5.5) {
            const s = (massKg * 5.5) / magnusMagN;
            magnusN = scale3(magnusN, s);
            magnusMagN *= s;
        }
    }

    const totalMs2 = scale3(add3(liftN, magnusN), 1 / massKg);
    const totalLen = len3(totalMs2);
    const clampedMs2 = totalLen > 12 ? scale3(totalMs2, 12 / totalLen) : totalMs2;
    return {
        liftN,
        liftMagN,
        magnusN,
        magnusMagN,
        accStuds: scale3(clampedMs2, 1 / STUD_TO_METER),
    };
}

/* ==========================================================================
   Geometry & Hull Helpers
   ========================================================================== */

function convexHullXZ(points) {
    if (points.length <= 2) return points;
    const sorted = [...points].sort((a, b) => (a[0] === b[0] ? a[1] - b[1] : a[0] - b[0]));
    const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const lower = [];
    for (const p of sorted) {
        while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], p) <= 0) lower.pop();
        lower.push(p);
    }
    const upper = [];
    for (let i = sorted.length - 1; i >= 0; i--) {
        const p = sorted[i];
        while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], p) <= 0) upper.pop();
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    return [...lower, ...upper];
}

function polygonCentroid(poly) {
    if (poly.length === 0) return [0, 0];
    let sx = 0, sz = 0;
    for (const [x, z] of poly) {
        sx += x;
        sz += z;
    }
    return [sx / poly.length, sz / poly.length];
}

function pointInConvexPolygon(pt, poly) {
    if (poly.length < 3) return false;
    let sign = 0;
    for (let i = 0; i < poly.length; i++) {
        const a = poly[i];
        const b = poly[(i + 1) % poly.length];
        const cross = (b[0] - a[0]) * (pt[1] - a[1]) - (b[1] - a[1]) * (pt[0] - a[0]);
        if (Math.abs(cross) < 1e-6) continue;
        const s = Math.sign(cross);
        if (sign === 0) sign = s;
        else if (s !== sign) return false;
    }
    return true;
}

/* ==========================================================================
   Analytical 2-Bone Leg IK & Inverted-Safe Vestibular Head Stabilization
   ========================================================================== */

function solveLegLiftIK(poses, side, deltaY, massScale = 1.0) {
    if (deltaY <= 0.002) return false;
    const upperName = `${side}UpperLeg`;
    const lowerName = `${side}LowerLeg`;
    const footName = `${side}Foot`;
    const kin = computeR15Kinematics(poses, massScale);
    const hipPos = kin.worldPos[upperName];
    const anklePos = kin.worldPos[footName];
    const L1 = 0.96, L2 = 0.88;
    const targetAnkle = [anklePos[0], anklePos[1] + deltaY, anklePos[2]];
    const toTarget = sub3(targetAnkle, hipPos);
    const dist = clampNum(len3(toTarget), 0.2, L1 + L2 - 0.01);
    const cosKnee = clampNum((L1 * L1 + L2 * L2 - dist * dist) / (2 * L1 * L2), -0.98, 0.98);
    const kneeBendRad = -(Math.PI - Math.acos(cosKnee));
    const cosHipLift = clampNum((L1 * L1 + dist * dist - L2 * L2) / (2 * L1 * dist), -0.98, 0.98);
    const hipForwardLift = Math.acos(cosHipLift);
    const curUpper = poses[upperName] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const curLower = poses[lowerName] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const curFoot = poses[footName] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const curUpperDeg = quatToEulerDeg(curUpper.quaternion);
    const curLowerDeg = quatToEulerDeg(curLower.quaternion);
    const desiredLowerX = Math.min(-4, (kneeBendRad * 180) / Math.PI);
    const blendKnee = Math.max(Math.min(curLowerDeg[0], desiredLowerX), -118);
    const liftDeg = Math.min(58, (hipForwardLift * 180) / Math.PI * 0.75 + deltaY * 14);
    poses[upperName] = {
        position: curUpper.position,
        quaternion: eulerDegToQuat([curUpperDeg[0] + liftDeg, curUpperDeg[1], curUpperDeg[2]], "XYZ"),
    };
    poses[lowerName] = {
        position: curLower.position,
        quaternion: eulerDegToQuat([blendKnee, curLowerDeg[1], curLowerDeg[2]], "XYZ"),
    };
    const curFootDeg = quatToEulerDeg(curFoot.quaternion);
    poses[footName] = {
        position: curFoot.position,
        quaternion: eulerDegToQuat([-liftDeg * 0.25, curFootDeg[1], curFootDeg[2]], "XYZ"),
    };
    return true;
}

function solveWorldFootPinIK(poses, side, targetSoleXZ, targetSoleY = 0, blendWeight = 1.0, pullPelvisForReach = true, massScale = 1.0) {
    if (blendWeight <= 0.001) return 0;
    const upperName = `${side}UpperLeg`;
    const lowerName = `${side}LowerLeg`;
    const footName = `${side}Foot`;
    const L1 = 0.96, L2 = 0.88;
    const maxD = L1 + L2 - 0.015;
    const minD = 0.3;
    let kin = computeR15Kinematics(poses, massScale);
    const curSole = side === "Left" ? kin.leftFootSoleCenter : kin.rightFootSoleCenter;
    const curFootWorldQuat = kin.worldQuat[footName];
    const qLowerTorsoWorld = kin.worldQuat.LowerTorso;
    let fwd = rotateVecByQuat([0, 0, -1], curFootWorldQuat);
    fwd = [fwd[0], 0, fwd[2]];
    if (Math.hypot(fwd[0], fwd[2]) < 1e-3) {
        const torsoFwd = rotateVecByQuat([0, 0, -1], qLowerTorsoWorld);
        fwd = [torsoFwd[0], 0, Math.abs(torsoFwd[2]) + Math.abs(torsoFwd[0]) > 1e-3 ? torsoFwd[2] : -1];
    }
    const fwdXZ = norm3([fwd[0], 0, fwd[2]]);
    const zW = scale3(fwdXZ, -1);
    const yW = [0, 1, 0];
    const xW = norm3(cross3(yW, zW));
    const qFootFlatWorld = mat3ToQuat(xW, yW, norm3(cross3(xW, yW)));
    const desiredFootWorldQuat = slerpQuat(curFootWorldQuat, qFootFlatWorld, clampNum(blendWeight, 0, 1));
    const targetSoleWorld = [
        curSole[0] * (1 - blendWeight) + targetSoleXZ[0] * blendWeight,
        targetSoleY,
        curSole[2] * (1 - blendWeight) + targetSoleXZ[1] * blendWeight,
    ];
    const targetAnkleWorld = sub3(targetSoleWorld, rotateVecByQuat([0, -0.21, -0.09], desiredFootWorldQuat));
    if (pullPelvisForReach) {
        const hipWorld0 = kin.worldPos[upperName];
        const diff0 = sub3(targetAnkleWorld, hipWorld0);
        const d0 = len3(diff0);
        if (d0 > maxD) {
            const excess = Math.min(0.45, d0 - maxD + 0.01);
            const pull = scale3(norm3(diff0), excess * 0.72 * blendWeight);
            poses.LowerTorso.position = add3(poses.LowerTorso.position, pull);
            kin = computeR15Kinematics(poses, massScale);
        }
    }
    const hipWorld = kin.worldPos[upperName];
    const qLtWorld = kin.worldQuat.LowerTorso;
    const dWorld = sub3(targetAnkleWorld, hipWorld);
    const dLocal = rotateVecByQuat(dWorld, conjQuat(qLtWorld));
    const rawDist = len3(dLocal);
    const dist = clampNum(rawDist, minD, maxD);
    const dHat = rawDist > 1e-6 ? scale3(dLocal, 1 / rawDist) : [0, -1, 0];
    const cosKnee = clampNum((L1 * L1 + L2 * L2 - dist * dist) / (2 * L1 * L2), -0.992, 0.992);
    const kneeFlexRad = -(Math.PI - Math.acos(cosKnee));
    const cosAlpha = clampNum((L1 * L1 + dist * dist - L2 * L2) / (2 * L1 * dist), -0.992, 0.992);
    const alphaHip = Math.acos(cosAlpha);
    const authoredShin = rotateVecByQuat([0, 0, -1], poses[upperName].quaternion);
    const splayX = side === "Left" ? -0.14 : 0.14;
    const poleHint = norm3([
        splayX * 0.7 + authoredShin[0] * 0.25,
        clampNum(authoredShin[1] * 0.15, -0.2, 0.2),
        -0.85 + Math.min(0, authoredShin[2]) * 0.15,
    ]);
    const polePerpRaw = sub3(poleHint, scale3(dHat, dot3(poleHint, dHat)));
    const forwardDir = len3(polePerpRaw) > 1e-4
        ? norm3(polePerpRaw)
        : norm3(cross3(norm3(cross3([0, -1, 0], [1, 0, 0])), dHat));
    const uThigh = norm3(add3(scale3(dHat, Math.cos(alphaHip)), scale3(forwardDir, Math.sin(alphaHip))));
    const yAxis = scale3(uThigh, -1);
    const backDir = scale3(forwardDir, -1);
    let xAxisRaw = cross3(yAxis, backDir);
    if (len3(xAxisRaw) < 1e-4) xAxisRaw = [1, 0, 0];
    const xAxis = norm3(xAxisRaw);
    const zAxis = norm3(cross3(xAxis, yAxis));
    const ikUpperQuat = mat3ToQuat(xAxis, yAxis, zAxis);
    const ikLowerQuat = axisAngleQuat([1, 0, 0], kneeFlexRad);
    const curUpper = poses[upperName] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const curLower = poses[lowerName] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const curFoot = poses[footName] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const blendedUpper = slerpQuat(curUpper.quaternion, ikUpperQuat, blendWeight);
    const blendedLower = slerpQuat(curLower.quaternion, ikLowerQuat, blendWeight);
    poses[upperName] = { position: curUpper.position, quaternion: blendedUpper };
    poses[lowerName] = { position: curLower.position, quaternion: blendedLower };
    const actualLowerWorldQuat = mulQuat(qLtWorld, mulQuat(blendedUpper, blendedLower));
    const ikFootQuat = mulQuat(conjQuat(actualLowerWorldQuat), desiredFootWorldQuat);
    poses[footName] = {
        position: curFoot.position,
        quaternion: slerpQuat(curFoot.quaternion, ikFootQuat, blendWeight),
    };
    const afterKin = computeR15Kinematics(poses, massScale);
    const afterSole = side === "Left" ? afterKin.leftFootSoleCenter : afterKin.rightFootSoleCenter;
    return Math.hypot(afterSole[0] - targetSoleXZ[0], afterSole[2] - targetSoleXZ[1]);
}

export function solveHandGroundContactIK(poses, side, targetHandY = 0.08, massScale = 1.0) {
    const upperName = `${side}UpperArm`;
    const lowerName = `${side}LowerArm`;
    const curUpper = poses[upperName] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const curLower = poses[lowerName] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const savedUpperQ = curUpper.quaternion;
    const savedLowerQ = curLower.quaternion;

    const kinInit = computeR15Kinematics(poses, massScale);
    const initMinY = side === "Left" ? kinInit.leftHandMinY : kinInit.rightHandMinY;
    if (initMinY > 1.85 || (poses.LowerTorso?.position?.[1] ?? 0) > 1.8) {
        return false;
    }

    let moved = false;
    for (let iter = 0; iter < 4; iter++) {
        const kin = computeR15Kinematics(poses, massScale);
        const curMinY = side === "Left" ? kin.leftHandMinY : kin.rightHandMinY;
        const errY = targetHandY - curMinY;
        if (Math.abs(errY) < 0.02) break;

        const uDeg = quatToEulerDeg(curUpper.quaternion);
        const lDeg = quatToEulerDeg(curLower.quaternion);

        const probeDeg = 4;
        poses[upperName] = {
            position: curUpper.position,
            quaternion: eulerDegToQuat([clampNum(uDeg[0] + probeDeg, -145, 168), uDeg[1], uDeg[2]], "XYZ"),
        };
        const probeKin = computeR15Kinematics(poses, massScale);
        const probeY = side === "Left" ? probeKin.leftHandMinY : probeKin.rightHandMinY;
        const dyPerDeg = (probeY - curMinY) / probeDeg;

        if (Math.abs(dyPerDeg) > 0.001) {
            const stepDeg = clampNum(errY / dyPerDeg, -28, 28);
            const nextUpperX = clampNum(uDeg[0] + stepDeg, -145, 168);
            const nextLowerX = errY > 0.02
                ? clampNum(lDeg[0] + Math.min(12, errY * 16), 0, 138)
                : clampNum(lDeg[0] - Math.min(10, Math.abs(errY) * 10), 0, 138);
            poses[upperName] = {
                position: curUpper.position,
                quaternion: eulerDegToQuat([nextUpperX, uDeg[1], uDeg[2]], "XYZ"),
            };
            poses[lowerName] = {
                position: curLower.position,
                quaternion: eulerDegToQuat([nextLowerX, lDeg[1], lDeg[2]], "XYZ"),
            };
            moved = true;
        } else {
            poses[upperName] = { position: curUpper.position, quaternion: savedUpperQ };
            poses[lowerName] = { position: curLower.position, quaternion: savedLowerQ };
            break;
        }
    }

    const kinFinal = computeR15Kinematics(poses, massScale);
    const finalMinY = side === "Left" ? kinFinal.leftHandMinY : kinFinal.rightHandMinY;
    const reached = finalMinY <= 0.18 && finalMinY >= -0.06;
    if (!reached) {
        poses[upperName] = { position: curUpper.position, quaternion: savedUpperQ };
        poses[lowerName] = { position: curLower.position, quaternion: savedLowerQ };
        return false;
    }
    return true;
}

export function solveWorldHandPinIK(
    poses,
    side,
    targetAnchorXZ,
    targetAnchorY = 0.04,
    blendWeight = 1.0,
    massScale = 1.0
) {
    const upperName = `${side}UpperArm`;
    const lowerName = `${side}LowerArm`;
    const curUpper = poses[upperName] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const curLower = poses[lowerName] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const savedUpperQ = curUpper.quaternion;
    const savedLowerQ = curLower.quaternion;

    const kin0 = computeR15Kinematics(poses, massScale);
    const handPos0 = side === "Left" ? kin0.leftHandPalmCenter : kin0.rightHandPalmCenter;
    const initialDist = Math.hypot(
        handPos0[0] - targetAnchorXZ[0],
        handPos0[1] - targetAnchorY,
        handPos0[2] - targetAnchorXZ[1]
    );

    if ((poses.LowerTorso?.position?.[1] ?? 0) > 1.8 || handPos0[1] - targetAnchorY > 2.0) {
        return {
            reached: false,
            posErr3D: initialDist,
            minY: side === "Left" ? kin0.leftHandMinY : kin0.rightHandMinY,
        };
    }

    let uDeg = quatToEulerDeg(curUpper.quaternion);
    let lDeg = quatToEulerDeg(curLower.quaternion);
    let bestErr = initialDist;
    let bestUpperQ = savedUpperQ;
    let bestLowerQ = savedLowerQ;
    const isValid = (minY, err3D) => minY <= 0.18 && minY >= -0.05 && err3D <= 0.28;

    const probe = 4;
    for (let iter = 0; iter < 8; iter++) {
        const kin = computeR15Kinematics(poses, massScale);
        const palmCenter = side === "Left" ? kin.leftHandPalmCenter : kin.rightHandPalmCenter;
        const curMinY = side === "Left" ? kin.leftHandMinY : kin.rightHandMinY;
        const errX = targetAnchorXZ[0] - palmCenter[0];
        const errY = targetAnchorY - curMinY;
        const errZ = targetAnchorXZ[1] - palmCenter[2];
        const err3D = Math.hypot(
            palmCenter[0] - targetAnchorXZ[0],
            curMinY - targetAnchorY,
            palmCenter[2] - targetAnchorXZ[1]
        );
        if (err3D < bestErr || (isValid(curMinY, err3D) && !isValid(side === "Left" ? kin0.leftHandMinY : kin0.rightHandMinY, bestErr))) {
            bestErr = err3D;
            bestUpperQ = poses[upperName].quaternion;
            bestLowerQ = poses[lowerName].quaternion;
        }
        if (isValid(curMinY, err3D) && err3D < 0.08 && Math.abs(errY) < 0.025) break;

        // Measure exact FK sensitivity for shoulder pitch (X) and roll (Z)
        poses[upperName] = {
            position: curUpper.position,
            quaternion: eulerDegToQuat([uDeg[0] + probe, uDeg[1], uDeg[2]], "XYZ"),
        };
        const kinX = computeR15Kinematics(poses, massScale);
        const palmX = side === "Left" ? kinX.leftHandPalmCenter : kinX.rightHandPalmCenter;
        const dZx = (palmX[2] - palmCenter[2]) / probe;

        poses[upperName] = {
            position: curUpper.position,
            quaternion: eulerDegToQuat([uDeg[0], uDeg[1], uDeg[2] + probe], "XYZ"),
        };
        const kinZ = computeR15Kinematics(poses, massScale);
        const palmZ = side === "Left" ? kinZ.leftHandPalmCenter : kinZ.rightHandPalmCenter;
        const dXx = (palmZ[0] - palmCenter[0]) / probe;

        if (Math.abs(dXx) > 0.001) {
            uDeg[2] = clampNum(uDeg[2] + clampNum(errX / dXx, -18, 18), -95, 95);
        }
        if (Math.abs(dZx) > 0.001) {
            uDeg[0] = clampNum(uDeg[0] + clampNum(errZ / dZx, -20, 20), -145, 175);
        }

        // Adjust elbow flex to seat lowest palm corner cleanly at targetAnchorY
        if (errY > 0.01) {
            lDeg[0] = clampNum(lDeg[0] + Math.max(8, errY * 180), 0, 130);
        } else if (errY < -0.01) {
            lDeg[0] = clampNum(lDeg[0] + Math.min(-8, errY * 180), 0, 130);
        }

        poses[upperName] = {
            position: curUpper.position,
            quaternion: eulerDegToQuat(uDeg, "XYZ"),
        };
        poses[lowerName] = {
            position: curLower.position,
            quaternion: eulerDegToQuat(lDeg, "XYZ"),
        };
    }

    const kinEnd = computeR15Kinematics(poses, massScale);
    const palmEnd = side === "Left" ? kinEnd.leftHandPalmCenter : kinEnd.rightHandPalmCenter;
    const finalMinY = side === "Left" ? kinEnd.leftHandMinY : kinEnd.rightHandMinY;
    const endErr3D = Math.hypot(
        palmEnd[0] - targetAnchorXZ[0],
        finalMinY - targetAnchorY,
        palmEnd[2] - targetAnchorXZ[1]
    );
    const endOk = isValid(finalMinY, endErr3D);

    if (!endOk) {
        poses[upperName] = { position: curUpper.position, quaternion: bestUpperQ };
        poses[lowerName] = { position: curLower.position, quaternion: bestLowerQ };
        const kinBest = computeR15Kinematics(poses, massScale);
        const palmBest = side === "Left" ? kinBest.leftHandPalmCenter : kinBest.rightHandPalmCenter;
        const bestMinY = side === "Left" ? kinBest.leftHandMinY : kinBest.rightHandMinY;
        const bestFinalErr = Math.hypot(
            palmBest[0] - targetAnchorXZ[0],
            bestMinY - targetAnchorY,
            palmBest[2] - targetAnchorXZ[1]
        );
        return {
            reached: isValid(bestMinY, bestFinalErr),
            posErr3D: bestFinalErr,
            minY: bestMinY,
        };
    }
    return { reached: true, posErr3D: endErr3D, minY: finalMinY };
}

function applyVestibularHeadStabilization(poses, strength, airborne = false, massScale = 1.0) {
    if (strength <= 0.01) return;
    const kin = computeR15Kinematics(poses, massScale);
    const qUpperWorld = kin.worldQuat.UpperTorso;
    const torsoUp = rotateVecByQuat([0, 1, 0], qUpperWorld);
    const uprightFade = clampNum((clampNum(torsoUp[1], -1, 1) - 0.55) / 0.35, 0, 1);
    const effStrength = strength * uprightFade * (airborne ? 0.42 : 0.6);
    if (effStrength <= 0.01) return;

    const qHeadLocal = poses.Head?.quaternion ?? [0, 0, 0, 1];
    const qHeadWorld = mulQuat(qUpperWorld, qHeadLocal);
    const headUp = rotateVecByQuat([0, 1, 0], qHeadWorld);
    const qLevel = quatShortestArc(headUp, [0, 1, 0]);
    const stabilizedWorld = slerpQuat(qHeadWorld, mulQuat(qLevel, qHeadWorld), clampNum(effStrength, 0, 0.72));
    poses.Head = {
        position: poses.Head?.position ?? [0, 0, 0],
        quaternion: mulQuat(conjQuat(qUpperWorld), stabilizedWorld),
    };
}

/* ==========================================================================
   RK2 Shooting Integrator (Anisotropic Drag + Lift + Magnus Spin)
   ========================================================================== */

function integrateAeroFlight(p0, v0, dt, steps, areaSamples, options, spineUps = null, omegas = null) {
    const g = Math.max(1, options.gravity ?? EARTH_GRAVITY_STUDS);
    const wind = options.windVelocity || [0, 0, 0];
    const subDt = dt / Math.max(1, steps);
    const pts = [[...p0]];
    const vels = [[...v0]];
    let p = [...p0];
    let v = [...v0];

    const accelAt = (pos, vel, area, spine, omega) => {
        const altM = Math.max(0, (pos[1] - 2.25) * STUD_TO_METER);
        const drag = computeAerodynamicDrag(vel, wind, area, options, spine, altM);
        const lm = computeLiftAndMagnus(vel, wind, area, options, spine, omega);
        return [
            drag.accStuds[0] + lm.accStuds[0],
            drag.accStuds[1] + lm.accStuds[1] - g,
            drag.accStuds[2] + lm.accStuds[2],
        ];
    };

    for (let i = 1; i <= steps; i++) {
        const i0 = Math.max(0, Math.min(areaSamples.length - 1, i - 1));
        const i1 = Math.max(0, Math.min(areaSamples.length - 1, i));
        const areaA = areaSamples[i0] ?? 0.65;
        const areaB = areaSamples[i1] ?? areaA;
        const spineA = spineUps?.[i0] ?? [0, 1, 0];
        const spineB = spineUps?.[i1] ?? spineA;
        const omegaA = omegas?.[i0] ?? [0, 0, 0];
        const omegaB = omegas?.[i1] ?? omegaA;

        const a1 = accelAt(p, v, areaA, spineA, omegaA);
        const vMid = add3(v, scale3(a1, subDt * 0.5));
        const pMid = add3(p, scale3(v, subDt * 0.5));
        const aMid = accelAt(
            pMid,
            vMid,
            0.5 * (areaA + areaB),
            norm3(lerp3(spineA, spineB, 0.5)),
            lerp3(omegaA, omegaB, 0.5)
        );
        v = add3(v, scale3(aMid, subDt));
        p = add3(p, scale3(vMid, subDt));
        pts.push([...p]);
        vels.push([...v]);
    }
    return { pts, vels };
}

export function solveAeroArc(p0, p1, flightSpan, steps, areaSamples, options, minApexLift = 0, spineUps = null, omegas = null) {
    const g = Math.max(1, options.gravity ?? EARTH_GRAVITY_STUDS);
    const safeSpan = Math.max(0.04, flightSpan);
    const vacuumApexAboveMid = (g * safeSpan * safeSpan) / 8;
    const authoredApex = Math.max(0, Number(minApexLift) || 0);
    // Physically bounded apex: preserve exact real gravity for normal athletic jumps,
    // and smoothly scale effective gravity only when a long multi-beat/slow-mo span
    // would launch far above the authored arc (e.g. 4.8s @ 44 st/s² = 127 studs!).
    const maxAllowedApex = authoredApex > 0.25
        ? clampNum(Math.max(authoredApex * 1.18, 1.8), 1.4, 4.5)
        : clampNum(Math.min(vacuumApexAboveMid, 3.8), 1.2, 3.8);
    let effOptions = options;
    if (authoredApex > vacuumApexAboveMid + 0.25 && safeSpan > 0.12) {
        const requiredG = clampNum((8 * authoredApex) / (safeSpan * safeSpan), 10, 85);
        effOptions = { ...options, gravity: Math.max(g * 0.68, Math.min(requiredG, g * 1.45)) };
    } else if (vacuumApexAboveMid > maxAllowedApex + 0.2 && safeSpan > 0.12) {
        const requiredG = (8 * maxAllowedApex) / (safeSpan * safeSpan);
        effOptions = { ...options, gravity: clampNum(requiredG, 0.25, g) };
    }

    const effG = Math.max(0.25, effOptions.gravity ?? g);
    let v0 = [
        (p1[0] - p0[0]) / safeSpan,
        (p1[1] - p0[1] + 0.5 * effG * safeSpan * safeSpan) / safeSpan,
        (p1[2] - p0[2]) / safeSpan,
    ];

    let best = integrateAeroFlight(p0, v0, safeSpan, steps, areaSamples, effOptions, spineUps, omegas);
    let bestErr = len3(sub3(p1, best.pts[best.pts.length - 1]));
    let gain = 0.96;
    for (let iter = 0; iter < 12; iter++) {
        const err = sub3(p1, best.pts[best.pts.length - 1]);
        const errLen = len3(err);
        if (errLen < 0.004) break;
        const candV0 = add3(v0, scale3(err, gain / Math.max(0.08, safeSpan)));
        const cand = integrateAeroFlight(p0, candV0, safeSpan, steps, areaSamples, effOptions, spineUps, omegas);
        const candErr = len3(sub3(p1, cand.pts[cand.pts.length - 1]));
        if (candErr <= bestErr) {
            v0 = candV0;
            best = cand;
            bestErr = candErr;
            gain = Math.min(1.12, gain * 1.04);
        } else {
            gain *= 0.6;
        }
    }
    return best;
}

/* ==========================================================================
   Smart Keyframe Reducer (preserves airborne + contact metadata!)
   ========================================================================== */

export function reduceKeyframesCubicV2(animation, toleranceDeg = 1.6) {
    const kfs = animation.keyframes;
    if (kfs.length <= 5) {
        return {
            ...animation,
            keyframes: kfs.map((kf, idx) => ({
                ...kf,
                poses: kf.poses.map((p) => ({
                    ...p,
                    easingStyle: "CubicV2",
                    easingDirection: idx === kfs.length - 1 ? "Out" : "InOut",
                })),
            })),
        };
    }
    const poseByName = kfs.map((kf) => {
        const m = {};
        for (const p of kf.poses) m[p.joint] = p;
        return m;
    });
    const keep = new Set([0, kfs.length - 1]);
    const markSegment = (startIdx, endIdx) => {
        if (endIdx - startIdx <= 1) return;
        const t0 = kfs[startIdx].time;
        const span = Math.max(1e-5, kfs[endIdx].time - t0);
        let maxErr = -1, bestIdx = -1;
        for (let m = startIdx + 1; m < endIdx; m++) {
            const alpha = clampNum((kfs[m].time - t0) / span, 0, 1);
            let frameErr = 0;
            for (const joint of R15_PART_NAMES) {
                const pA = poseByName[startIdx][joint];
                const pB = poseByName[endIdx][joint];
                const pM = poseByName[m][joint];
                if (!pA || !pB || !pM) continue;
                const angErr = quatAngleDeg(pM.quaternion, slerpQuat(pA.quaternion, pB.quaternion, alpha));
                const posErrDeg = len3(sub3(pM.position, lerp3(pA.position, pB.position, alpha))) * 45;
                const e = Math.max(angErr, posErrDeg);
                if (e > frameErr) frameErr = e;
            }
            if (frameErr > maxErr) {
                maxErr = frameErr;
                bestIdx = m;
            }
        }
        if (maxErr > toleranceDeg && bestIdx > startIdx && bestIdx < endIdx) {
            keep.add(bestIdx);
            markSegment(startIdx, bestIdx);
            markSegment(bestIdx, endIdx);
        }
    };
    markSegment(0, kfs.length - 1);
    const sortedIndices = Array.from(keep).sort((a, b) => a - b);
    const reducedKeyframes = sortedIndices.map((origIdx, i) => {
        const src = kfs[origIdx];
        const dir = i === sortedIndices.length - 1 ? "Out" : "InOut";
        return {
            ...src,
            name: `SmartV2_${i}`,
            poses: src.poses.map((p) => ({
                ...p,
                easingStyle: "CubicV2",
                easingDirection: dir,
            })),
        };
    });
    return {
        ...animation,
        id: `${animation.id}-reduced`,
        name: animation.name.includes("[CubicV2]")
            ? animation.name
            : `${animation.name} [CubicV2]`,
        keyframes: reducedKeyframes,
    };
}

/* ==========================================================================
   Physics Telemetry & Reporting
   ========================================================================== */

function finalizePhysicsReport(params) {
    const {
        fps,
        bakeMode,
        options,
        frameDt,
        rawRecords,
        floorPenetrationsPrevented,
        comBalanceCorrectionAvgDeg,
        peakSpinRatio,
        midAirFrames,
    } = params;

    const massKg = Math.max(20, options.massKg ?? BASE_R15_MASS);
    const g = Math.max(1, options.gravity ?? EARTH_GRAVITY_STUDS);
    const gMs2 = g * STUD_TO_METER;
    const weightNewtons = massKg * gMs2;
    const wind = options.windVelocity || [0, 0, 0];

    let peakLinearSpeed = 0;
    let peakAngularSpeed = 0;
    let airborneFrames = 0;
    let groundedFrames = 0;
    let stableZmpGroundedFrames = 0;
    let peakGrfBw = 1.0;
    let peakGrfNewtons = weightNewtons;
    let peakDragNewtons = 0;
    let peakLiftNewtons = 0;
    let peakMagnusNewtons = 0;
    let peakDynamicPressurePa = 0;
    let maxProjectedAreaM2 = 0;
    let peakAltitudeStuds = 0;
    let peakJointTorqueNm = 0;
    let peakFrictionUtil = 0;
    let frictionSlipFrames = 0;
    let activationSum = 0;
    let activationCount = 0;

    const frictionMu = clampNum(options.frictionMu ?? 0.8, 0.1, 2.0);
    const slideValues = [];
    const comTrajectory = [];
    const frames = [];

    // Use a physical-time window (~25ms) for velocity/acceleration finite differences so
    // 30 / 60 / 120 / 240 FPS produce consistent speed, drag, GRF, and ZMP metrics.
    const velWin = Math.max(1, Math.round(fps * 0.025));
    const accWin = Math.max(1, Math.round(fps * 0.035));

    const smoothCom = rawRecords.map((_, idx) => {
        const i0 = Math.max(0, idx - velWin);
        const i2 = Math.min(rawRecords.length - 1, idx + velWin);
        let sx = 0, sy = 0, sz = 0, cnt = 0;
        for (let m = i0; m <= i2; m++) {
            const c = rawRecords[m].kin.com;
            sx += c[0];
            sy += c[1];
            sz += c[2];
            cnt++;
        }
        return [sx / cnt, sy / cnt, sz / cnt];
    });

    const baseComY = rawRecords[0]?.kin?.com?.[1] ?? 2.3;

    for (let i = 0; i < rawRecords.length; i++) {
        const f = rawRecords[i];
        let iPrev = Math.max(0, i - velWin);
        let iNext = Math.min(rawRecords.length - 1, i + velWin);
        // Clamp finite-difference window so it never crosses a teleport discontinuity
        for (let m = i; m > iPrev; m--) {
            if (rawRecords[m].teleport) { iPrev = m; break; }
        }
        for (let m = i + 1; m <= iNext; m++) {
            if (rawRecords[m].teleport) { iNext = m - 1; break; }
        }
        const prev = rawRecords[Math.max(0, i - 1)];
        const isTeleportJump = Boolean(f.teleport);
        const span = Math.max(frameDt, (iNext - iPrev) * frameDt);
        const vel = iNext > iPrev
            ? scale3(sub3(rawRecords[iNext].kin.com, rawRecords[iPrev].kin.com), 1 / span)
            : [0, 0, 0];
        const speed = len3(vel);
        if (!isTeleportJump && speed > peakLinearSpeed) peakLinearSpeed = speed;

        const alt = Math.max(0, f.kin.com[1] - baseComY);
        if (alt > peakAltitudeStuds) peakAltitudeStuds = alt;

        if (!f.grounded) airborneFrames++;
        else groundedFrames++;

        // Torso spine axis + angular velocity for anisotropic AeroPro forces
        const spineUp = rotateVecByQuat([0, 1, 0], f.kin.worldQuat.UpperTorso);
        const dqTorso = angularErrorVector(rawRecords[iPrev].kin.worldQuat.LowerTorso, rawRecords[iNext].kin.worldQuat.LowerTorso);
        const omegaTorso = scale3(dqTorso, 1 / span);

        const areaM2 = computeProjectedAreaM2(f.poses, vel, f.kin);
        if (areaM2 > maxProjectedAreaM2) maxProjectedAreaM2 = areaM2;

        const drag = computeAerodynamicDrag(vel, wind, areaM2, options, spineUp, alt * STUD_TO_METER);
        if (drag.magnitudeN > peakDragNewtons) peakDragNewtons = drag.magnitudeN;
        if (drag.dynamicPressurePa > peakDynamicPressurePa) peakDynamicPressurePa = drag.dynamicPressurePa;

        const lm = computeLiftAndMagnus(vel, wind, areaM2, options, spineUp, omegaTorso);
        if (lm.liftMagN > peakLiftNewtons) peakLiftNewtons = lm.liftMagN;
        if (lm.magnusMagN > peakMagnusNewtons) peakMagnusNewtons = lm.magnusMagN;

        const acc = rawRecords.length >= 3 && !isTeleportJump
            ? (() => {
                let a0 = Math.max(0, i - accWin);
                const a1 = Math.min(rawRecords.length - 1, i);
                let a2 = Math.min(rawRecords.length - 1, i + accWin);
                for (let m = a1; m > a0; m--) {
                    if (rawRecords[m].teleport) { a0 = m; break; }
                }
                for (let m = a1 + 1; m <= a2; m++) {
                    if (rawRecords[m].teleport) { a2 = m - 1; break; }
                }
                const dtPrev = Math.max(frameDt, (a1 - a0) * frameDt);
                const dtNext = Math.max(frameDt, (a2 - a1) * frameDt);
                if (a1 === a0 || a2 === a1) return [0, 0, 0];
                const velPrev = scale3(sub3(smoothCom[a1], smoothCom[a0]), 1 / dtPrev);
                const velNext = scale3(sub3(smoothCom[a2], smoothCom[a1]), 1 / dtNext);
                const rawAcc = scale3(sub3(velNext, velPrev), 2 / (dtPrev + dtNext));
                const maxAcc = g * 3.8;
                const aLen = len3(rawAcc);
                const clampedAcc = aLen > maxAcc ? scale3(rawAcc, maxAcc / aLen) : rawAcc;
                return scale3(clampedAcc, i === 0 || i === rawRecords.length - 1 ? 0.55 : 0.85);
            })()
            : [0, 0, 0];

        const grfNVec = f.grounded
            ? [
                massKg * acc[0] * STUD_TO_METER,
                massKg * Math.max(0, (acc[1] + g) * STUD_TO_METER),
                massKg * acc[2] * STUD_TO_METER,
            ]
            : [0, 0, 0];
        const grfMagN = len3(grfNVec);
        const grfBw = f.grounded ? clampNum(grfMagN / Math.max(1, weightNewtons), 0, 5.2) : 0;
        if (grfBw > peakGrfBw) peakGrfBw = grfBw;
        if (grfMagN > peakGrfNewtons) peakGrfNewtons = grfMagN;

        const zmp = [
            round3(f.kin.com[0] - (f.kin.com[1] / g) * acc[0]),
            round3(f.kin.com[2] - (f.kin.com[1] / g) * acc[2]),
        ];
        const inSupportPolygon = f.grounded &&
            f.supportPolygon.length >= 3 &&
            pointInConvexPolygon(zmp, f.supportPolygon);
        if (f.grounded && inSupportPolygon) stableZmpGroundedFrames++;

        let footSlide = 0;
        if (i > 0 && !isTeleportJump) {
            for (const name of R15_PART_NAMES) {
                const ang = quatAngleDeg(prev.poses[name].quaternion, f.poses[name].quaternion);
                const degSec = ang / Math.max(1e-4, frameDt);
                if (degSec > peakAngularSpeed) peakAngularSpeed = degSec;
            }
            if (prev.contacts.LeftFoot && f.contacts.LeftFoot) {
                const sL = Math.hypot(
                    f.kin.leftFootSoleCenter[0] - prev.kin.leftFootSoleCenter[0],
                    f.kin.leftFootSoleCenter[2] - prev.kin.leftFootSoleCenter[2]
                );
                if (sL > footSlide) footSlide = sL;
            }
            if (prev.contacts.RightFoot && f.contacts.RightFoot) {
                const sR = Math.hypot(
                    f.kin.rightFootSoleCenter[0] - prev.kin.rightFootSoleCenter[0],
                    f.kin.rightFootSoleCenter[2] - prev.kin.rightFootSoleCenter[2]
                );
                if (sR > footSlide) footSlide = sR;
            }
            if (prev.grounded && f.grounded) slideValues.push(footSlide);
        }

        const footSlideRounded = round3(footSlide);
        // OpenSim-inspired inverse-dynamics net torque proxy (lumbar/hip/knee lever arm * GRF + inertial spin)
        const horizGrfN = Math.hypot(grfNVec[0], grfNVec[2]);
        const vertGrfN = Math.max(0, grfNVec[1]);
        const frictionUtil = f.grounded && vertGrfN > 15
            ? clampNum(horizGrfN / Math.max(1e-3, frictionMu * vertGrfN), 0, 2.5)
            : 0;
        const frictionSlip = f.grounded && vertGrfN > 25 && frictionUtil > 1.0;
        if (frictionUtil > peakFrictionUtil) peakFrictionUtil = frictionUtil;
        if (frictionSlip) frictionSlipFrames++;

        const comHeightM = Math.max(0.25, f.kin.com[1] * STUD_TO_METER);
        const legLeverM = clampNum(comHeightM * 0.42, 0.18, 0.65);
        const bodyAngSpeedRad = len3(omegaTorso);
        const approxJointTorqueNm = f.grounded
            ? clampNum(vertGrfN * 0.16 + horizGrfN * legLeverM + bodyAngSpeedRad * massKg * 0.14, 0, 950)
            : clampNum(bodyAngSpeedRad * massKg * 0.22 + drag.magnitudeN * 0.35, 0, 650);
        if (approxJointTorqueNm > peakJointTorqueNm) peakJointTorqueNm = approxJointTorqueNm;

        const muscleAct = typeof f.muscleActivation === "number"
            ? clampNum(f.muscleActivation, 0, 1)
            : clampNum(approxJointTorqueNm / Math.max(120, weightNewtons * 0.68), 0.05, 1);
        activationSum += muscleAct;
        activationCount++;

        comTrajectory.push(f.kin.com);
        frames.push({
            time: f.time,
            com: f.kin.com,
            comVelocity: [round3(vel[0]), round3(vel[1]), round3(vel[2])],
            grf: [round2(grfNVec[0]), round2(grfNVec[1]), round2(grfNVec[2])],
            grfBw: round3(grfBw),
            grfN: round2(grfMagN),
            dragForce: [round2(drag.forceN[0]), round2(drag.forceN[1]), round2(drag.forceN[2])],
            dragN: round2(drag.magnitudeN),
            liftForce: [round2(lm.liftN[0]), round2(lm.liftN[1]), round2(lm.liftN[2])],
            liftN: round2(lm.liftMagN),
            magnusN: round2(lm.magnusMagN),
            dynamicPressurePa: round2(drag.dynamicPressurePa),
            areaM2: round3(areaM2),
            jointTorqueNm: round2(approxJointTorqueNm),
            muscleActivation: round3(muscleAct),
            frictionUtil: round3(frictionUtil),
            frictionSlip,
            zmp,
            supportPolygon: f.supportPolygon,
            inSupportPolygon,
            grounded: f.grounded,
            footSlideStuds: footSlideRounded,
            footPinError: footSlideRounded,
            contacts: f.contacts,
        });
    }

    const maxFootSlideStuds = slideValues.length > 0 ? round3(Math.max(...slideValues)) : 0;
    const avgFootSlideStuds = slideValues.length > 0
        ? round3(slideValues.reduce((a, b) => a + b, 0) / slideValues.length)
        : 0;
    const zmpStabilityPct = groundedFrames > 0
        ? Math.round((stableZmpGroundedFrames / groundedFrames) * 1000) / 10
        : null;
    const hangTimeSec = round3(airborneFrames * frameDt);
    const terminalVelocityMs = round2(
        Math.sqrt((2 * massKg * gMs2) / Math.max(0.05, (options.airDensity ?? 1.225) * (options.dragCoefficient ?? 0.95) * Math.max(0.32, maxProjectedAreaM2 || 0.65)))
    );

    const meanMuscleActivation = activationCount > 0 ? round3(activationSum / activationCount) : 0;
    return {
        solver: "AnimAi-AutoPhysics-V5-Cascadeur-OpenSim",
        fps,
        bakeMode,
        groundY: 0,
        gravity: g,
        options,
        comTrajectory,
        supportPolygon: frames[0]?.supportPolygon ?? [],
        footSlideStuds: {
            maxStuds: maxFootSlideStuds,
            avgStuds: avgFootSlideStuds,
        },
        aerodynamics: {
            effectiveMassKg: round2(massKg),
            weightNewtons: round2(weightNewtons),
            airDensity: options.airDensity ?? 1.225,
            dragCoefficient: options.dragCoefficient ?? 0.95,
            peakDragNewtons: round2(peakDragNewtons),
            peakLiftNewtons: round2(peakLiftNewtons),
            peakMagnusNewtons: round2(peakMagnusNewtons),
            peakDynamicPressurePa: round2(peakDynamicPressurePa),
            terminalVelocityMs,
            maxProjectedAreaM2: round3(maxProjectedAreaM2),
            hangTimeSec,
            peakAltitudeStuds: round3(peakAltitudeStuds),
            peakSpinRatio: round2(peakSpinRatio || 1.0),
            midAirFrames: midAirFrames ?? airborneFrames,
        },
        biomechanics: {
            peakJointTorqueNm: round2(peakJointTorqueNm),
            meanMuscleActivation,
            frictionMu,
            peakFrictionUtil: round2(peakFrictionUtil),
            frictionSlipFrames,
            activationTauSec: options.muscleActivationTau ?? 0.01,
            deactivationTauSec: options.muscleDeactivationTau ?? 0.04,
            handGroundContacts: params.handGroundContacts ?? 0,
            peakImpactKneeFlexDeg: round2(params.peakImpactKneeFlexDeg ?? 0),
            cinemaUpgrade: "V6-HandIK-ImpactWave-Breathing",
        },
        ...(params.poseIntent ? { poseIntent: params.poseIntent } : {}),
        frames,
        momentum: {
            peakLinearSpeed: round3(peakLinearSpeed),
            peakAngularSpeed: Math.round(peakAngularSpeed * 10) / 10,
            peakGrfBw: round3(peakGrfBw),
            peakGrfNewtons: round2(peakGrfNewtons),
            airborneFrames,
            groundedFrames,
            floorPenetrationsPrevented,
            comBalanceCorrectionAvgDeg,
            maxFootSlideStuds,
            avgFootSlideStuds,
            zmpStabilityPct,
        },
    };
}

const UNWRAPPED_ANIM_CACHE = new WeakMap();

function buildPoseMapAtTime(animation, t) {
    // Always sample unwrapped inside the solver so t=duration evaluates the real end pose
    // instead of wrapping back to t=0 (which caused cyclic warm-start teleports!).
    let unwrapped = animation;
    const missingDuration = !Number.isFinite(animation.duration) || animation.duration <= 0;
    if (animation.loop || missingDuration) {
        unwrapped = UNWRAPPED_ANIM_CACHE.get(animation);
        if (!unwrapped) {
            const derivedDuration = missingDuration
                ? Math.max(0.01, ...(animation.keyframes || []).map((k) => Number(k.time) || 0))
                : animation.duration;
            unwrapped = { ...animation, duration: derivedDuration, loop: false };
            UNWRAPPED_ANIM_CACHE.set(animation, unwrapped);
        }
    }
    const sample = sampleAnimationAtTime(unwrapped, t);
    const map = {};
    for (const name of R15_PART_NAMES) {
        const j = sample.joints[name];
        map[name] = j
            ? { position: [...j.position], quaternion: [...j.quaternion] }
            : { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    }
    return map;
}

export function analyzeBlockingContacts(rawAnim, massScale, poseIntentAware = true) {
    const poseMaps = rawAnim.keyframes.map((kf) => buildPoseMapAtTime(rawAnim, kf.time));
    const kins = poseMaps.map((p) => computeR15Kinematics(p, massScale));
    const intentInput = rawAnim.keyframes.map((kf, idx) => ({
        time: kf.time,
        name: kf.name || `Pose ${idx + 1}`,
        airborne: kf.airborne,
        contacts: kf.contacts,
        teleport: kf.teleport,
        poses: R15_PART_NAMES.map((joint) => ({
            joint,
            position: poseMaps[idx][joint].position,
            rotationDeg: quatToEulerDeg(poseMaps[idx][joint].quaternion),
        })),
    }));
    const intentAnalysis = poseIntentAware
        ? analyzePoseSequence(intentInput, { kinematics: kins })
        : null;
    const intentByIdx = new Map();
    if (intentAnalysis) {
        for (const pa of intentAnalysis.poses) intentByIdx.set(pa.index, pa);
    }

    const contactsInfo = rawAnim.keyframes.map((kf, idx) => {
        const poses = poseMaps[idx];
        const kin = kins[idx];
        const pa = intentByIdx.get(idx) || null;
        const explicitlyAirborne = kf.airborne === true;
        const explicitlyGrounded = kf.airborne === false;
        const anyExplicitFoot = kf.contacts?.LeftFoot !== undefined || kf.contacts?.RightFoot !== undefined;
        const bothFeetExplicitOff = kf.contacts?.LeftFoot === false && kf.contacts?.RightFoot === false;
        const hipLift = poses.LowerTorso.position[1];
        const leftFootAuto = !explicitlyAirborne && kin.leftFootMinY <= 0.28;
        const rightFootAuto = !explicitlyAirborne && kin.rightFootMinY <= 0.28;
        const leftFootPinned = kf.contacts?.LeftFoot !== undefined
            ? kf.contacts.LeftFoot
            : (pa ? pa.contacts.LeftFoot : leftFootAuto);
        const rightFootPinned = kf.contacts?.RightFoot !== undefined
            ? kf.contacts.RightFoot
            : (pa ? pa.contacts.RightFoot : rightFootAuto);
        const leftHandPinned = Boolean(kf.contacts?.LeftHand ?? pa?.contacts?.LeftHand);
        const rightHandPinned = Boolean(kf.contacts?.RightHand ?? pa?.contacts?.RightHand);
        const hasHandSupport = (leftHandPinned || rightHandPinned) && (kin.leftHandMinY <= 0.35 || kin.rightHandMinY <= 0.35);
        const airborne =
            explicitlyAirborne ||
            (bothFeetExplicitOff && !hasHandSupport) ||
            (!explicitlyGrounded && !anyExplicitFoot && !hasHandSupport && (
                Boolean(pa?.inferredAirborne) ||
                (kin.leftFootMinY > 0.3 && kin.rightFootMinY > 0.3) ||
                hipLift > 0.65
            ));
        const fulcrum = hasHandSupport && !leftFootPinned && !rightFootPinned
            ? "Hands"
            : (pa?.fulcrum || (airborne ? "None" : "BothFeet"));
        return {
            time: kf.time,
            airborne,
            teleport: kf.teleport === true,
            leftFootPinned: !airborne && leftFootPinned,
            rightFootPinned: !airborne && rightFootPinned,
            leftHandPinned,
            rightHandPinned,
            com: kin.com,
            lowerTorsoPos: poses.LowerTorso.position,
            role: pa?.role || "neutral",
            fulcrum,
            weightBias: pa?.weightBias || 0,
        };
    });

    return { contactsInfo, intentAnalysis };
}

export function analyzeAnimationPhysics(animation, fps = 30, optionsPartial) {
    const options = { ...DEFAULT_PHYSICS_OPTIONS, ...optionsPartial };
    const massScale = clampNum((options.massKg ?? BASE_R15_MASS) / BASE_R15_MASS, 0.4, 2.5);
    const frameCount = Math.max(2, Math.round(animation.duration * fps) + 1);
    const dt = animation.duration / Math.max(1, frameCount - 1);
    const rawRecords = [];
    for (let i = 0; i < frameCount; i++) {
        const time = Math.min(animation.duration, Math.round(i * dt * 10000) / 10000);
        const sampled = sampleAnimationAtTime(animation, time);
        const map = {};
        for (const name of R15_PART_NAMES) {
            const j = sampled.joints[name];
            map[name] = j
                ? { position: [...j.position], quaternion: [...j.quaternion] }
                : { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
        }
        const kin = computeR15Kinematics(map, massScale);
        const leftF = kin.leftFootMinY <= 0.18;
        const rightF = kin.rightFootMinY <= 0.18;
        const leftH = kin.leftHandPos[1] <= 0.28;
        const rightH = kin.rightHandPos[1] <= 0.28;
        const hullPts = [];
        if (leftF) hullPts.push(...kin.leftFootCornersXZ);
        if (rightF) hullPts.push(...kin.rightFootCornersXZ);
        if (leftH) hullPts.push([round3(kin.leftHandPos[0]), round3(kin.leftHandPos[2])]);
        if (rightH) hullPts.push([round3(kin.rightHandPos[0]), round3(kin.rightHandPos[2])]);
        const supportPolygon = hullPts.length >= 3 ? convexHullXZ(hullPts) : hullPts;
        rawRecords.push({
            time,
            kin,
            poses: map,
            supportPolygon,
            grounded: leftF || rightF || leftH || rightH,
            contacts: { LeftFoot: leftF, RightFoot: rightF, LeftHand: leftH, RightHand: rightH },
        });
    }
    return finalizePhysicsReport({
        fps,
        bakeMode: "dense",
        options,
        frameDt: dt,
        rawRecords,
        floorPenetrationsPrevented: 0,
        comBalanceCorrectionAvgDeg: 0,
        peakSpinRatio: 1.0,
        midAirFrames: rawRecords.filter((r) => !r.grounded).length,
    });
}

/* ==========================================================================
   Main AutoPhysics V5 (Cascadeur + OpenSim) Solver Pipeline
   ========================================================================== */

export function solvePhysicsAnimation(params) {
    const options = {
        ...DEFAULT_PHYSICS_OPTIONS,
        ...(params.physics ?? {}),
    };
    const massKg = clampNum(options.massKg ?? BASE_R15_MASS, 30, 160);
    options.massKg = massKg;
    const massScale = massKg / BASE_R15_MASS;
    const aerialControl = clampNum(options.aerialControl ?? 0.6, 0, 1);

    const fps = Math.max(12, Math.min(240, Math.round(Number(params.fps) || 30)));
    const bakeMode = params.bakeMode === "reduced" ? "reduced" : "dense";
    const rawAnimation = normalizeAnimation({
        id: `raw-${Date.now()}`,
        name: params.name,
        duration: params.duration,
        loop: params.loop,
        priority: params.priority,
        source: params.source ?? "Blocking Poses",
        keyframes: params.blockingPoses,
    });

    const { contactsInfo, intentAnalysis } = analyzeBlockingContacts(
        rawAnimation,
        massScale,
        options.poseIntentAware !== false
    );
    const frameCount = Math.max(3, Math.round(rawAnimation.duration * fps) + 1);
    const frameDt = rawAnimation.duration / (frameCount - 1);

    // --- Stage 1: Sample Raw Targets + Classify Grounded vs Airborne Spans ---
    const targetFrames = [];
    for (let i = 0; i < frameCount; i++) {
        const t = Math.min(rawAnimation.duration, i * frameDt);
        const poses = buildPoseMapAtTime(rawAnimation, t);
        let kIdx = 0;
        for (let k = 0; k < contactsInfo.length - 1; k++) {
            if (t >= contactsInfo[k].time && t <= contactsInfo[k + 1].time) {
                kIdx = k;
                break;
            }
        }
        const kfA = contactsInfo[kIdx];
        const kfB = contactsInfo[Math.min(contactsInfo.length - 1, kIdx + 1)];
        const span = Math.max(1e-5, kfB.time - kfA.time);
        const u = clampNum((t - kfA.time) / span, 0, 1);
        const dtFromA = t - kfA.time;
        const dtToB = kfB.time - t;
        // On long grounded->airborne or airborne->grounded transitions (> 0.9s), keep
        // feet grounded during the approach/recovery instead of floating for a full second.
        const maxAirApproachSec = Math.min(0.45, span * 0.82);
        const intervalAirborne = options.ballisticArcs && (
            kfB.teleport
                ? Boolean(kfA.airborne && u < 0.999)
                : (
                    (kfA.airborne && kfB.airborne) ||
                    (kfA.airborne && !kfB.airborne && (span <= 0.9 ? u < 0.9 : dtFromA < maxAirApproachSec)) ||
                    (!kfA.airborne && kfB.airborne && (span <= 0.9 ? u > 0.1 : dtToB < maxAirApproachSec))
                )
        );
        const kin = computeR15Kinematics(poses, massScale);
        const teleportTriggered = Boolean(
            i > 0 &&
            contactsInfo.some(
                (c) => c.teleport && c.time > (i - 1) * frameDt + 1e-6 && c.time <= t + frameDt * 0.25
            )
        );
        const touchingAtLanding = !intervalAirborne && kfA.airborne && !kfB.airborne && dtToB <= 0.065;
        const tr = intentAnalysis?.transitions?.[kIdx] || null;
        const smoothU = u * u * (3 - 2 * u);
        const weightBias = (kfA.weightBias || 0) * (1 - smoothU) + (kfB.weightBias || 0) * smoothU;
        const rockerEnv = Math.sin(u * Math.PI);
        targetFrames.push({
            time: Math.round(t * 10000) / 10000,
            poses,
            airborne: intervalAirborne,
            teleport: teleportTriggered,
            leftStrictPin: !intervalAirborne && ((kfA.leftFootPinned && kfB.leftFootPinned) || (touchingAtLanding && kfB.leftFootPinned)),
            rightStrictPin: !intervalAirborne && ((kfA.rightFootPinned && kfB.rightFootPinned) || (touchingAtLanding && kfB.rightFootPinned)),
            leftHandPinned: !intervalAirborne && (
                (kfA.leftHandPinned && kfB.leftHandPinned) ||
                (kfA.leftHandPinned && u <= 0.35) ||
                (kfB.leftHandPinned && dtToB <= 0.08)
            ),
            rightHandPinned: !intervalAirborne && (
                (kfA.rightHandPinned && kfB.rightHandPinned) ||
                (kfA.rightHandPinned && u <= 0.35) ||
                (kfB.rightHandPinned && dtToB <= 0.08)
            ),
            leftRawSole: kin.leftFootSoleCenter,
            rightRawSole: kin.rightFootSoleCenter,
            aeroVel: [0, 0, 0],
            ballisticImpactVy: 0,
            role: u < 0.5 ? kfA.role : kfB.role,
            fulcrum: tr?.fulcrum || (intervalAirborne ? "None" : kfA.fulcrum),
            transitionType: tr?.type || "shift",
            weightBias,
            anticipationGain: tr?.recommendedAnticipation ?? 1.0,
            whipLeadGain: tr?.recommendedWhipLead ?? 1.0,
            leftFootRockerDeg: tr ? tr.leftFootRockerDeg * rockerEnv : 0,
            rightFootRockerDeg: tr ? tr.rightFootRockerDeg * rockerEnv : 0,
            muscleActivation: 0.25,
        });
    }

    // --- Stage 1b: AeroPro RK2 Flight (Anisotropic Drag + Lift + Magnus + L=I·ω + CoP Torque) ---
    let peakSpinRatio = 1.0;
    let midAirFrames = 0;
    let fIdx = 0;
    while (fIdx < targetFrames.length) {
        if (!targetFrames[fIdx].airborne) {
            fIdx++;
            continue;
        }
        const flightStart = fIdx;
        while (
            fIdx + 1 < targetFrames.length &&
            targetFrames[fIdx + 1].airborne &&
            !targetFrames[fIdx + 1].teleport
        ) fIdx++;
        const flightEnd = fIdx;
        midAirFrames += flightEnd - flightStart + 1;

        const anchorBefore = targetFrames[flightStart].teleport
            ? flightStart
            : Math.max(0, flightStart - 1);
        const rawAfter = Math.min(targetFrames.length - 1, flightEnd + 1);
        const anchorAfter = targetFrames[rawAfter].teleport ? flightEnd : rawAfter;
        const t0 = targetFrames[anchorBefore].time;
        const t1 = targetFrames[anchorAfter].time;
        const flightSpan = t1 - t0;
        const steps = Math.max(2, anchorAfter - anchorBefore);

        if (flightSpan > 0.04) {
            const kin0 = computeR15Kinematics(targetFrames[anchorBefore].poses, massScale);
            const kin1 = computeR15Kinematics(targetFrames[anchorAfter].poses, massScale);

            const tensors = [];
            const areas = [];
            const spineUps = [];
            const omegas = [];
            let meanIxx = 0, meanIyy = 0, meanIzz = 0;
            let maxAuthoredLift = 0;

            const omegaWin = Math.max(1, Math.round(fps * 0.025));
            let prevKinLoop = null;
            for (let k = anchorBefore; k <= anchorAfter; k++) {
                const kKin = computeR15Kinematics(targetFrames[k].poses, massScale);
                const T = computeInertiaTensor(targetFrames[k].poses, massScale, kKin);
                tensors.push(T);
                meanIxx += T.ixx;
                meanIyy += T.iyy;
                meanIzz += T.izz;

                const uF = clampNum((targetFrames[k].time - t0) / flightSpan, 0, 1);
                const linY = kin0.com[1] + (kin1.com[1] - kin0.com[1]) * uF;
                maxAuthoredLift = Math.max(maxAuthoredLift, kKin.com[1] - linY);

                const approxDir = prevKinLoop ? sub3(kKin.com, prevKinLoop.com) : [0, 1, 0];
                areas.push(computeProjectedAreaM2(targetFrames[k].poses, approxDir, kKin));
                spineUps.push(rotateVecByQuat([0, 1, 0], kKin.worldQuat.UpperTorso));

                const kPrev = Math.max(anchorBefore, k - omegaWin);
                const kNext = Math.min(anchorAfter, k + omegaWin);
                if (kNext > kPrev) {
                    const dq = angularErrorVector(
                        targetFrames[kPrev].poses.LowerTorso.quaternion,
                        targetFrames[kNext].poses.LowerTorso.quaternion
                    );
                    omegas.push(scale3(dq, 1 / Math.max(frameDt, (kNext - kPrev) * frameDt)));
                } else {
                    omegas.push([0, 0, 0]);
                }
                prevKinLoop = kKin;
            }
            const invN = 1 / Math.max(1, tensors.length);
            meanIxx *= invN;
            meanIyy *= invN;
            meanIzz *= invN;

            // Solve true anisotropic drag + lift + Magnus trajectory (apex-bounded for long spans)
            const aeroArc = solveAeroArc(
                kin0.com,
                kin1.com,
                flightSpan,
                steps,
                areas,
                options,
                maxAuthoredLift,
                spineUps,
                omegas
            );
            const landVel = aeroArc.vels[aeroArc.vels.length - 1];
            const takeoffVel = aeroArc.vels[0] || [0, 0, 0];
            const takeoffOmega = omegas[1] || [0, 0, 0];
            const predictedLanding = predictLandingTrajectory(
                aeroArc.pts[0] || kin0.com,
                takeoffVel,
                takeoffOmega,
                areas[0] ?? 0.65,
                { ...options, massKg },
                0,
                Math.min(kin0.com[1], kin1.com[1], 2.25)
            );
            targetFrames[anchorAfter].predictedLanding = predictedLanding;
            const predVy = predictedLanding.willLand ? Math.max(0, -predictedLanding.impactVel[1]) : 0;
            targetFrames[anchorAfter].ballisticImpactVy = Math.max(0, -landVel[1], Math.min(predVy * 0.85, 22));

            // Snapshot original pose quaternions so in-loop adjustments never contaminate
            // finite-difference angular momentum calculations for the next frame.
            const origRootQuat = [];
            const origUpperQuat = [];
            const origLimbQuat = {};
            for (const { name } of LIMB_COUPLE_PARTS) origLimbQuat[name] = [];
            for (let k = anchorBefore; k <= anchorAfter; k++) {
                origRootQuat.push([...targetFrames[k].poses.LowerTorso.quaternion]);
                origUpperQuat.push([...targetFrames[k].poses.UpperTorso.quaternion]);
                for (const { name } of LIMB_COUPLE_PARTS) {
                    origLimbQuat[name].push([...targetFrames[k].poses[name].quaternion]);
                }
            }

            const cumAxisRates = [0];
            if (options.conserveAngularMomentum && tensors.length >= 3) {
                for (let idx = 1; idx < tensors.length; idx++) {
                    const dq = angularErrorVector(origRootQuat[idx - 1], origRootQuat[idx]);
                    const dqMag = dot3(dq, dq) + 1e-6;
                    const wx = (dq[0] * dq[0]) / dqMag;
                    const wy = (dq[1] * dq[1]) / dqMag;
                    const wz = (dq[2] * dq[2]) / dqMag;
                    const rPitch = meanIxx / (0.5 * (tensors[idx - 1].ixx + tensors[idx].ixx));
                    const rYaw = meanIyy / (0.5 * (tensors[idx - 1].iyy + tensors[idx].iyy));
                    const rRoll = meanIzz / (0.5 * (tensors[idx - 1].izz + tensors[idx].izz));
                    const axisRatio = clampNum(wx * rPitch + wy * rYaw + wz * rRoll, 0.52, 1.85);
                    if (axisRatio > peakSpinRatio) peakSpinRatio = axisRatio;
                    cumAxisRates.push(cumAxisRates[idx - 1] + axisRatio);
                }
            }
            const totalRate = cumAxisRates[cumAxisRates.length - 1] || 1;

            let reactionAccum = [0, 0, 0];
            const reactDecay = Math.exp(-frameDt / 0.14);
            let weatherAccum = [0, 0, 0];
            const weatherDecay = Math.exp(-frameDt / 0.12);

            for (let k = flightStart; k <= flightEnd; k++) {
                const rel = k - anchorBefore;
                const uF = clampNum((targetFrames[k].time - t0) / flightSpan, 0, 1);
                const env = Math.sin(uF * Math.PI);
                targetFrames[k].aeroVel = aeroArc.vels[rel] ?? [0, 0, 0];

                if (options.conserveAngularMomentum && tensors.length >= 3 && Number.isFinite(totalRate) && totalRate > 1e-4) {
                    const rawTau = cumAxisRates[rel] / totalRate;
                    const tau = Number.isFinite(rawTau) ? clampNum(rawTau, 0, 1) : uF;
                    const tauPos = clampNum(tau * (origRootQuat.length - 1), 0, origRootQuat.length - 1);
                    const qLo = Math.floor(tauPos);
                    const qHi = Math.min(origRootQuat.length - 1, qLo + 1);
                    const qA = origRootQuat[qLo] || targetFrames[k].poses.LowerTorso.quaternion;
                    const qB = origRootQuat[qHi] || qA;
                    if (qA && qB) {
                        targetFrames[k].poses.LowerTorso.quaternion = slerpQuat(qA, qB, tauPos - qLo);
                    }
                }

                // Zero-angular-momentum limb coupling (FPS-independent smoothed angular impulse)
                if (aerialControl > 0.02 && k > flightStart && k < flightEnd) {
                    let netLimbAngImpulse = [0, 0, 0];
                    const Tcurr = tensors[rel] || { ixx: 6, iyy: 4, izz: 6 };
                    const wPrev = Math.max(0, rel - omegaWin);
                    const wNext = Math.min(origRootQuat.length - 1, rel + omegaWin);
                    const wDt = Math.max(frameDt, (wNext - wPrev) * frameDt);
                    for (const { name, gain } of LIMB_COUPLE_PARTS) {
                        const dAng = angularErrorVector(origLimbQuat[name][wPrev], origLimbQuat[name][wNext]);
                        const angRate = scale3(dAng, 1 / wDt);
                        const spec = R15_HIERARCHY[name];
                        netLimbAngImpulse = add3(
                            netLimbAngImpulse,
                            scale3(angRate, spec.mass * massScale * 0.022 * spec.inertiaFactor * gain)
                        );
                    }
                    const reactionTarget = [
                        clampNum(-(netLimbAngImpulse[0] / Tcurr.ixx) * aerialControl * 0.48, -0.18, 0.18),
                        clampNum(-(netLimbAngImpulse[1] / Tcurr.iyy) * aerialControl * 0.56, -0.22, 0.22),
                        clampNum(-(netLimbAngImpulse[2] / Tcurr.izz) * aerialControl * 0.42, -0.16, 0.16),
                    ];
                    const rAlpha = 1 - reactDecay;
                    reactionAccum = add3(scale3(reactionAccum, 1 - rAlpha), scale3(reactionTarget, rAlpha));
                    if (len3(reactionAccum) > 0.004) {
                        targetFrames[k].poses.UpperTorso.quaternion = applyAngularVelocity(
                            origUpperQuat[rel],
                            scale3(reactionAccum, env),
                            1
                        );
                    }
                }

                // Per-segment aerodynamic drag, wake shielding, rotational drag, and exact I^-1 * (r x F) torque
                const curKin = computeR15Kinematics(targetFrames[k].poses, massScale);
                const curRootPos = curKin.worldPos.LowerTorso || [0, 2.25, 0];
                const curRootQuat = curKin.worldQuat.LowerTorso || [0, 0, 0, 1];
                const evalBodyNow = evaluateArticulatedBody(targetFrames[k].poses, curRootPos, curRootQuat, massKg);
                const omegaNow = omegas[rel] || [0, 0, 0];
                const segAero = computePerSegmentAerodynamics(
                    evalBodyNow,
                    targetFrames[k].aeroVel,
                    omegaNow,
                    { ...options, massKg }
                );
                // Convert angular acceleration (rad/s²) via physical 0.5*tau² response (tau=0.06s), smoothed
                const wAlpha = 1 - weatherDecay;
                let weatherTarget = [0, 0, 0];
                if (segAero.dragN > 1.5 && len3(segAero.torqueNm) > 0.05) {
                    const angAcc = m3MulVec(evalBodyNow.inertiaInvWorld, segAero.torqueNm);
                    const resp = 0.5 * 0.06 * 0.06; // seconds² -> radians
                    weatherTarget = [
                        clampNum(angAcc[0] * resp * env, -0.09, 0.09),
                        clampNum(angAcc[1] * resp * 0.75 * env, -0.07, 0.07),
                        clampNum(angAcc[2] * resp * env, -0.09, 0.09),
                    ];
                }
                weatherAccum = add3(scale3(weatherAccum, 1 - wAlpha), scale3(weatherTarget, wAlpha));
                if (len3(weatherAccum) > 0.002) {
                    targetFrames[k].poses.UpperTorso.quaternion = applyAngularVelocity(
                        targetFrames[k].poses.UpperTorso.quaternion,
                        weatherAccum,
                        1
                    );
                }

                // Pre-landing knee tuck reflex on steep descent
                const vyNow = targetFrames[k].aeroVel[1] || 0;
                if (vyNow < -7 && uF > 0.65) {
                    const braceGain = clampNum((-vyNow - 7) / 14, 0, 1) * (uF - 0.65) / 0.35;
                    for (const knee of ["LeftLowerLeg", "RightLowerLeg"]) {
                        const kd = quatToEulerDeg(targetFrames[k].poses[knee].quaternion);
                        targetFrames[k].poses[knee].quaternion = eulerDegToQuat(
                            [Math.min(kd[0], -10 - braceGain * 14), kd[1], kd[2]],
                            "XYZ"
                        );
                    }
                }

                // True parabolic tracking envelope: strong ballistic velocity continuity right from
                // takeoff through landing without an artificial S-curve dip at flight boundaries.
                const smoothEnv = env <= 1e-4 ? 0 : Math.min(1, Math.pow(env, 0.28) * 1.06);
                const desiredCom = aeroArc.pts[rel];
                const diff = sub3(desiredCom, curKin.com);
                targetFrames[k].poses.LowerTorso.position[0] += diff[0] * 0.9 * smoothEnv;
                targetFrames[k].poses.LowerTorso.position[1] += clampNum(diff[1] * 0.96 * smoothEnv, -2.0, 2.8);
                targetFrames[k].poses.LowerTorso.position[2] += diff[2] * 0.9 * smoothEnv;
            }

            // Smooth 2-frame grounded launch ramp into ballistic takeoff velocity so vy peaks at liftoff
            if (flightStart >= 2 && !targetFrames[flightStart].teleport && !targetFrames[flightStart - 1].airborne) {
                const vTakeoff = targetFrames[flightStart].aeroVel || [0, 0, 0];
                if (vTakeoff[1] > 1.5) {
                    const liftPush = clampNum(vTakeoff[1] * frameDt * 0.38, 0, 0.32);
                    targetFrames[flightStart - 1].poses.LowerTorso.position[1] += liftPush;
                }
            }
        }
        fIdx++;
    }

    // --- Stage 2: Sub-Stepped 240-480 Hz Mass-Scaled Spring-Damper + Aero Limb Drag Trail ---
    const subSteps = Math.max(2, Math.round(Math.max(240, fps * 2) / fps));
    const subDt = frameDt / subSteps;
    const dynQuat = {};
    const dynAngVel = {};
    for (const name of R15_PART_NAMES) {
        dynQuat[name] = [...targetFrames[0].poses[name].quaternion];
        dynAngVel[name] = [0, 0, 0];
    }
    let dynRootPos = [...targetFrames[0].poses.LowerTorso.position];
    let dynRootVel = [0, 0, 0];
    const invMassSqrt = 1 / Math.sqrt(clampNum(massScale, 0.5, 2.2));
    const wind = options.windVelocity || [0, 0, 0];
    const aeroEnabled = (options.airDensity ?? 1.225) > 0.01 && (options.dragCoefficient ?? 0.95) > 0.01;

    const dynWin = Math.max(1, Math.round(fps * 0.025));
    const actTau = Math.max(0.004, options.muscleActivationTau ?? 0.01);
    const deactTau = Math.max(0.01, options.muscleDeactivationTau ?? 0.04);
    const frictionMuDyn = clampNum(options.dynamicFrictionMu ?? 0.4, 0.1, 1.5);
    const frictionMuStatic = clampNum(options.frictionMu ?? 0.8, 0.15, 2.0);
    let muscleActivation = 0.25;

    const runDynamicsPass = (record) => {
        const out = [];
        for (let i = 0; i < targetFrames.length; i++) {
            const curr = targetFrames[i];
            if (curr.teleport) {
                dynRootPos = [...curr.poses.LowerTorso.position];
                dynRootVel = [0, 0, 0];
                muscleActivation = 0.25;
                for (const name of R15_PART_NAMES) {
                    dynQuat[name] = [...curr.poses[name].quaternion];
                    dynAngVel[name] = [0, 0, 0];
                }
                if (record) {
                    const frameMap = {};
                    for (const name of R15_PART_NAMES) {
                        frameMap[name] = {
                            position: [...curr.poses[name].position],
                            quaternion: [...curr.poses[name].quaternion],
                        };
                    }
                    out.push(frameMap);
                }
                continue;
            }
            const nextRaw = targetFrames[Math.min(targetFrames.length - 1, i + 1)];
            const next = nextRaw.teleport ? curr : nextRaw;
            const pA = targetFrames[Math.max(0, i - dynWin)];
            const pB = targetFrames[Math.min(targetFrames.length - 1, i + dynWin)];
            const estDt = Math.max(frameDt, (Math.min(targetFrames.length - 1, i + dynWin) - Math.max(0, i - dynWin)) * frameDt);
            const estVel = curr.airborne && len3(curr.aeroVel) > 0.1
                ? curr.aeroVel
                : (pA.teleport || pB.teleport
                    ? [0, 0, 0]
                    : scale3(sub3(pB.poses.LowerTorso.position, pA.poses.LowerTorso.position), 1 / estDt));
            const relFlow = sub3(estVel, wind);
            const flowSpeedMs = len3(relFlow) * STUD_TO_METER;
            const flowDragFactor = aeroEnabled && flowSpeedMs > 0.8
                ? clampNum(
                    (0.5 * options.airDensity * options.dragCoefficient * flowSpeedMs * flowSpeedMs) / Math.max(25, massKg),
                    0,
                    3.6
                )
                : 0;
            const flowBackDir = flowSpeedMs > 0.05 ? norm3(scale3(relFlow, -1)) : [0, 1, 0];

            // Estimate local root linear acceleration for Cascadeur parent-child inertial whip
            const canDiffAcc = i > 0 && i < targetFrames.length - 1 && !curr.teleport && !nextRaw.teleport && !targetFrames[i - 1].teleport;
            const prevFrame = targetFrames[Math.max(0, i - 1)];
            const rawRootAcc = canDiffAcc
                ? scale3(
                    sub3(
                        add3(next.poses.LowerTorso.position, prevFrame.poses.LowerTorso.position),
                        scale3(curr.poses.LowerTorso.position, 2)
                    ),
                    1 / Math.max(1e-4, frameDt * frameDt)
                )
                : [0, 0, 0];
            const accMagClamp = Math.min(len3(rawRootAcc), 85);
            const clampedRootAcc = len3(rawRootAcc) > 1e-4 ? scale3(rawRootAcc, accMagClamp / len3(rawRootAcc)) : [0, 0, 0];
            const localRootAcc = rotateVecByQuat(clampedRootAcc, conjQuat(curr.poses.LowerTorso.quaternion));

            // OpenSim Core asymmetric first-order muscle activation dynamics (tau_act=10ms, tau_deact=40ms)
            const speedExcite = clampNum(len3(estVel) / 16, 0, 0.55);
            const accExcite = clampNum(accMagClamp / 45, 0, 0.6);
            const roleExcite = curr.transitionType === "strike" || curr.transitionType === "takeoff" || curr.transitionType === "landing" ? 0.22 : 0;
            const neuralExcite = clampNum(0.18 + speedExcite + accExcite + roleExcite, 0.12, 1.0);
            const tauEff = neuralExcite >= muscleActivation ? actTau : deactTau;
            const actAlpha = 1 - Math.exp(-frameDt / tauEff);
            muscleActivation = clampNum(muscleActivation + (neuralExcite - muscleActivation) * actAlpha, 0.12, 1.0);
            if (record) curr.muscleActivation = muscleActivation;
            // Smooth muscle stiffness authority (keeps idle soft, explosive actions crisp without snaps)
            const muscleDriveScale = 0.84 + 0.28 * muscleActivation;

            // Ground touchdown Coulomb friction brakes excess horizontal flight velocity on landing frame
            if (i > 0 && targetFrames[i - 1].airborne && !curr.airborne && !curr.teleport) {
                const landBrake = clampNum(1 - frictionMuStatic * 0.78, 0.18, 0.75);
                dynRootVel[0] *= landBrake;
                dynRootVel[2] *= landBrake;
            }
            const antMult = curr.anticipationGain ?? 1.0;
            const whipMult = curr.whipLeadGain ?? 1.0;

            for (let s = 0; s < subSteps; s++) {
                const alpha = (s + 1) / subSteps;
                const tgtRoot = lerp3(curr.poses.LowerTorso.position, next.poses.LowerTorso.position, alpha);
                const rootK = curr.airborne
                    ? 1850
                    : options.secondaryStiffness * 1.48 * invMassSqrt * muscleDriveScale;
                const rootC = curr.airborne
                    ? 2 * Math.sqrt(rootK) * 1.0
                    : Math.max(
                        options.secondaryDamping * 1.45,
                        2 * Math.sqrt(Math.max(1, rootK)) * (0.76 + (1 - muscleActivation) * 0.08)
                    );
                const rootAcc = sub3(scale3(sub3(tgtRoot, dynRootPos), rootK), scale3(dynRootVel, rootC));
                dynRootVel = add3(dynRootVel, scale3(rootAcc, subDt));
                // Dynamic Coulomb friction floor on extreme grounded lateral impulses
                if (!curr.airborne && (curr.leftStrictPin || curr.rightStrictPin)) {
                    const horizSpd = Math.hypot(dynRootVel[0], dynRootVel[2]);
                    const slipCap = 20 + frictionMuDyn * 28;
                    if (horizSpd > slipCap) {
                        const sRatio = slipCap / horizSpd;
                        dynRootVel[0] *= sRatio;
                        dynRootVel[2] *= sRatio;
                    }
                }
                const rSpeed = len3(dynRootVel);
                if (rSpeed > 38) dynRootVel = scale3(dynRootVel, 38 / rSpeed);
                dynRootPos = add3(dynRootPos, scale3(dynRootVel, subDt));

                for (const name of R15_PART_NAMES) {
                    if (name === "HumanoidRootPart") continue;
                    const spec = R15_HIERARCHY[name];
                    let tgtQ = slerpQuat(curr.poses[name].quaternion, next.poses[name].quaternion, alpha);

                    // Grounded-only intent-aware anticipation wind-up (FPS-independent window)
                    if (!curr.airborne && options.anticipationAmount > 0.01 && i > 0 && i < targetFrames.length - 1) {
                        const lookAhead = angularErrorVector(pA.poses[name].quaternion, pB.poses[name].quaternion);
                        const antScale = -options.anticipationAmount * antMult * 0.045 * spec.inertiaFactor * Math.sqrt(massScale);
                        if (len3(lookAhead) > 0.12) tgtQ = applyAngularVelocity(tgtQ, scale3(lookAhead, antScale), 1);
                    }

                    // Cascadeur proximal-to-distal kinematic chain whip: τ_inert ∝ -(comLocal × a_parent)
                    if (accMagClamp > 2.5 && (name === "UpperTorso" || name === "Head" || name.includes("Arm") || name.includes("Hand"))) {
                        const comDir = len3(spec.comLocal) > 0.02 ? spec.comLocal : [0, 0.4, 0];
                        const whipVec = cross3(comDir, localRootAcc);
                        const chainBias = name.includes("Hand") ? 1.25 : name.includes("LowerArm") ? 1.12 : 1.0;
                        const whipGain = (name === "Head" ? 0.0042 : name === "UpperTorso" ? 0.0036 : 0.0052) * chainBias * whipMult * spec.inertiaFactor * Math.sqrt(massScale);
                        const whipAngle = clampNum(len3(whipVec) * whipGain, 0, 0.19);
                        if (whipAngle > 0.004) {
                            tgtQ = applyAngularVelocity(tgtQ, scale3(norm3(whipVec), -whipAngle), 1);
                        }
                    }

                    // Aerodynamic limb drag trail (opposes relative airflow, clamped smoothly)
                    if (flowDragFactor > 0.04 && DISTAL_AERO_PARTS.includes(name)) {
                        const trailDeg = clampNum(flowDragFactor * spec.dragAreaScale * (curr.airborne ? 4.0 : 1.5), 0, 14);
                        if (trailDeg > 0.3) {
                            const localFlowBack = rotateVecByQuat(flowBackDir, conjQuat(curr.poses.LowerTorso.quaternion));
                            const dragAxis = cross3([0, -1, 0], localFlowBack);
                            if (len3(dragAxis) > 0.05) {
                                tgtQ = mulQuat(tgtQ, axisAngleQuat(dragAxis, (trailDeg * Math.PI) / 180));
                            }
                        }
                    }

                    const err = angularErrorVector(dynQuat[name], tgtQ);
                    const k = (options.secondaryStiffness * muscleDriveScale * spec.stiffnessScale * invMassSqrt) / spec.inertiaFactor;
                    const c = Math.max(
                        options.secondaryDamping * spec.dampingScale * Math.sqrt(massScale),
                        2 * Math.sqrt(Math.max(1, k)) * 0.62
                    );
                    const angAcc = sub3(scale3(err, k), scale3(dynAngVel[name], c));
                    dynAngVel[name] = add3(dynAngVel[name], scale3(angAcc, subDt));
                    const wLen = len3(dynAngVel[name]);
                    if (wLen > 28) dynAngVel[name] = scale3(dynAngVel[name], 28 / wLen);
                    dynQuat[name] = applyAngularVelocity(dynQuat[name], dynAngVel[name], subDt);
                }
            }
            if (record) {
                // Keep full float64 precision internally so high-FPS finite differences don't quantize!
                const frameMap = {};
                for (const name of R15_PART_NAMES) {
                    frameMap[name] = {
                        position: name === "LowerTorso"
                            ? [dynRootPos[0], dynRootPos[1], dynRootPos[2]]
                            : [...curr.poses[name].position],
                        quaternion: [...dynQuat[name]],
                    };
                }
                out.push(frameMap);
            }
        }
        return out;
    };

    // Only warm-start a cyclic loop if the root actually returns near its start position;
    // otherwise frame 0 snaps violently across the full travel distance!
    const rootLoopDisp = len3(sub3(
        targetFrames[targetFrames.length - 1].poses.LowerTorso.position,
        targetFrames[0].poses.LowerTorso.position
    ));
    if (rawAnimation.loop && rootLoopDisp < 0.85) {
        runDynamicsPass(false);
    }
    const integratedPoses = runDynamicsPass(true);

    // --- Stage 2a: Soft Anatomical Joint-Limit Enforcement + Grounded Axial Counter-Torque ---
    for (let i = 0; i < integratedPoses.length; i++) {
        const p = integratedPoses[i];
        // Prevent spring overshoot from ever hyperextending knees or elbows
        for (const knee of ["LeftLowerLeg", "RightLowerLeg"]) {
            const kd = quatToEulerDeg(p[knee].quaternion);
            if (kd[0] > 0 || kd[0] < -142) {
                p[knee].quaternion = eulerDegToQuat([clampNum(kd[0], -142, 0), clampNum(kd[1], -12, 12), clampNum(kd[2], -12, 12)], "XYZ");
            }
        }
        for (const elbow of ["LeftLowerArm", "RightLowerArm"]) {
            const ed = quatToEulerDeg(p[elbow].quaternion);
            if (ed[0] < 0 || ed[0] > 148) {
                p[elbow].quaternion = eulerDegToQuat([clampNum(ed[0], 0, 148), clampNum(ed[1], -22, 22), clampNum(ed[2], -18, 18)], "XYZ");
            }
        }
        // Newton's 3rd Law grounded counter-twist when legs stride or arms swing fast (FPS-independent window)
        const twWin = Math.max(1, Math.round(fps * 0.03));
        if (!targetFrames[i].airborne && i >= twWin && i < integratedPoses.length - twWin && options.balanceStrength > 0.05) {
            const p0 = integratedPoses[i - twWin];
            const p1 = integratedPoses[i + twWin];
            const lLegVel = angularErrorVector(p0.LeftUpperLeg.quaternion, p1.LeftUpperLeg.quaternion)[0];
            const rLegVel = angularErrorVector(p0.RightUpperLeg.quaternion, p1.RightUpperLeg.quaternion)[0];
            const legTwist = (lLegVel - rLegVel) * 0.14;
            const lArmVel = angularErrorVector(p0.LeftUpperArm.quaternion, p1.LeftUpperArm.quaternion)[0];
            const rArmVel = angularErrorVector(p0.RightUpperArm.quaternion, p1.RightUpperArm.quaternion)[0];
            const armTwist = (rArmVel - lArmVel) * 0.09;
            const counterYaw = clampNum((legTwist + armTwist) * options.balanceStrength, -0.14, 0.14);
            if (Math.abs(counterYaw) > 0.008) {
                p.UpperTorso.quaternion = applyAngularVelocity(p.UpperTorso.quaternion, [0, counterYaw, 0], 1);
            }
        }
    }

    // --- Stage 2b: Multi-Frame Takeoff Anticipation + Kinetic-Energy Landing Cushion + Knee-Flexion Wave ---
    const landingCushion = clampNum(options.landingCushion ?? 0.78, 0, 1.3);
    let peakImpactKneeFlexDeg = 0;
    if (integratedPoses.length >= 4) {
        if (options.anticipationAmount > 0.04) {
            const rampFrames = Math.max(2, Math.round(fps * 0.14));
            for (let i = 1; i < integratedPoses.length; i++) {
                if (!targetFrames[i - 1].airborne && targetFrames[i].airborne) {
                    const maxDip = clampNum(0.28 * options.anticipationAmount * Math.sqrt(massScale), 0.05, 0.38);
                    for (let back = 1; back <= rampFrames; back++) {
                        const idx = i - back;
                        if (idx < 0 || targetFrames[idx].airborne) break;
                        const u = 1 - (back - 1) / rampFrames;
                        const dip = -maxDip * Math.sin(u * Math.PI * 0.5);
                        integratedPoses[idx].LowerTorso.position[1] += dip;
                        const uDeg = quatToEulerDeg(integratedPoses[idx].UpperTorso.quaternion);
                        integratedPoses[idx].UpperTorso.quaternion = eulerDegToQuat([uDeg[0] - dip * 24, uDeg[1], uDeg[2]], "XYZ");
                    }
                }
            }
        }

        if (landingCushion > 0.01) {
            let cushionOffset = 0, cushionVel = 0, pitchOffsetDeg = 0, kneeFlexOffsetDeg = 0;
            const vyWin = Math.max(1, Math.round(fps * 0.03));
            for (let i = 1; i < integratedPoses.length; i++) {
                const wasAir = targetFrames[i - 1].airborne;
                const isAir = targetFrames[i].airborne;
                if (wasAir && !isAir) {
                    const iBack = Math.max(0, i - vyWin);
                    const kinPrev = computeR15Kinematics(integratedPoses[iBack], massScale);
                    const kinNow = computeR15Kinematics(integratedPoses[i], massScale);
                    const dynVy = Math.max(0, -(kinNow.com[1] - kinPrev.com[1]) / Math.max(frameDt, (i - iBack) * frameDt));
                    const impactVy = Math.min(28, Math.max(dynVy, targetFrames[i].ballisticImpactVy || 0));
                    if (impactVy > 0.7) {
                        const massImpulseGain = Math.sqrt(clampNum(massScale, 0.55, 2.0));
                        cushionVel -= clampNum(impactVy * 0.42 * landingCushion * massImpulseGain, 0.3, 4.8);
                        pitchOffsetDeg = Math.max(
                            pitchOffsetDeg,
                            clampNum(impactVy * 1.1 * landingCushion * massImpulseGain, 0, 16)
                        );
                        // Real kinetic knee-flexion shock absorption (distal recoil into hips/knees)
                        kneeFlexOffsetDeg = Math.max(
                            kneeFlexOffsetDeg,
                            clampNum(impactVy * 1.35 * landingCushion * massImpulseGain, 0, 26)
                        );
                    }
                }
                const cK = 148 * invMassSqrt;
                const cC = 2 * Math.sqrt(cK) * 0.86;
                cushionVel += (-cK * cushionOffset - cC * cushionVel) * frameDt;
                cushionOffset = clampNum(cushionOffset + cushionVel * frameDt, -0.58, 0.06);
                pitchOffsetDeg *= Math.exp(-8.5 * frameDt);
                kneeFlexOffsetDeg *= Math.exp(-7.2 * frameDt);

                if (!isAir && (Math.abs(cushionOffset) > 0.003 || kneeFlexOffsetDeg > 0.4)) {
                    integratedPoses[i].LowerTorso.position[1] += cushionOffset;
                    const uDeg = quatToEulerDeg(integratedPoses[i].UpperTorso.quaternion);
                    integratedPoses[i].UpperTorso.quaternion = eulerDegToQuat([uDeg[0] + pitchOffsetDeg, uDeg[1], uDeg[2]], "XYZ");
                    if (kneeFlexOffsetDeg > 0.4) {
                        peakImpactKneeFlexDeg = Math.max(peakImpactKneeFlexDeg, kneeFlexOffsetDeg);
                        for (const side of ["Left", "Right"]) {
                            const ul = quatToEulerDeg(integratedPoses[i][`${side}UpperLeg`].quaternion);
                            const ll = quatToEulerDeg(integratedPoses[i][`${side}LowerLeg`].quaternion);
                            integratedPoses[i][`${side}UpperLeg`].quaternion = eulerDegToQuat(
                                [clampNum(ul[0] + kneeFlexOffsetDeg * 0.52, -110, 125), ul[1], ul[2]],
                                "XYZ"
                            );
                            integratedPoses[i][`${side}LowerLeg`].quaternion = eulerDegToQuat(
                                [clampNum(ll[0] - kneeFlexOffsetDeg, -138, 0), ll[1], ll[2]],
                                "XYZ"
                            );
                        }
                    }
                    if (pitchOffsetDeg > 2) {
                        const flare = Math.min(16, pitchOffsetDeg * 0.85);
                        const la = quatToEulerDeg(integratedPoses[i].LeftUpperArm.quaternion);
                        const ra = quatToEulerDeg(integratedPoses[i].RightUpperArm.quaternion);
                        integratedPoses[i].LeftUpperArm.quaternion = eulerDegToQuat([la[0] + flare * 0.4, la[1], la[2] - flare], "XYZ");
                        integratedPoses[i].RightUpperArm.quaternion = eulerDegToQuat([ra[0] + flare * 0.4, ra[1], ra[2] + flare], "XYZ");
                    }
                }
            }
        }
    }

    // --- Stage 3: ZMP Balance + Counter-Torque + Coupled 2-Pass Foot/Hand Pin IK + Alive Breathing ---
    let floorPenetrationsPrevented = 0, handGroundContacts = 0, balanceDegSum = 0, balanceSamples = 0;
    let leftAnchorXZ = null, leftAnchorRawStartXZ = null;
    let rightAnchorXZ = null, rightAnchorRawStartXZ = null;
    let prevBalShiftX = 0, prevBalShiftZ = 0, prevBalLeanX = 0, prevBalLeanZ = 0;
    const footLockScale = clampNum(options.footLockStrength ?? 0.96, 0, 1);

    const buildPinEnvelope = (flagKey) => targetFrames.map((tf, idx) => {
        if (!tf[flagKey] || footLockScale <= 0.01) return 0;
        const prev1 = idx > 0 && targetFrames[idx - 1][flagKey];
        const next1 = idx + 1 < targetFrames.length && targetFrames[idx + 1][flagKey];
        if (!prev1 && !next1) return 0.9 * footLockScale;
        if (!prev1 || !next1) return 0.96 * footLockScale;
        return 1.0 * footLockScale;
    });
    const leftPinEnv = buildPinEnvelope("leftStrictPin");
    const rightPinEnv = buildPinEnvelope("rightStrictPin");
    const preStage3Coms = integratedPoses.map((p) => computeR15Kinematics(p, massScale).com);
    const zmpWin = Math.max(1, Math.round(fps * 0.035));
    const gZmp = Math.max(1, options.gravity ?? EARTH_GRAVITY_STUDS);
    const rawRecords = [];

    for (let i = 0; i < integratedPoses.length; i++) {
        const poses = integratedPoses[i];
        const meta = targetFrames[i];
        const kinPreStage3 = computeR15Kinematics(poses, massScale);

        if (meta.teleport) {
            leftAnchorXZ = null;
            leftAnchorRawStartXZ = null;
            rightAnchorXZ = null;
            rightAnchorRawStartXZ = null;
            prevBalShiftX = 0;
            prevBalShiftZ = 0;
            prevBalLeanX = 0;
            prevBalLeanZ = 0;
        }

        if (meta.leftStrictPin) {
            if (!leftAnchorXZ || !leftAnchorRawStartXZ) {
                leftAnchorXZ = [kinPreStage3.leftFootSoleCenter[0], kinPreStage3.leftFootSoleCenter[2]];
                leftAnchorRawStartXZ = [meta.leftRawSole[0], meta.leftRawSole[2]];
            }
        } else {
            leftAnchorXZ = null;
            leftAnchorRawStartXZ = null;
        }
        if (meta.rightStrictPin) {
            if (!rightAnchorXZ || !rightAnchorRawStartXZ) {
                rightAnchorXZ = [kinPreStage3.rightFootSoleCenter[0], kinPreStage3.rightFootSoleCenter[2]];
                rightAnchorRawStartXZ = [meta.rightRawSole[0], meta.rightRawSole[2]];
            }
        } else {
            rightAnchorXZ = null;
            rightAnchorRawStartXZ = null;
        }

        const computeTargetForPin = (anchorXZ, rawStartXZ, curRawSole, envWeight) => {
            if (!anchorXZ || !rawStartXZ || envWeight <= 0.01) return null;
            const rawDelta = Math.hypot(curRawSole[0] - rawStartXZ[0], curRawSole[2] - rawStartXZ[1]);
            if (rawDelta <= 1.55) return { target: anchorXZ, weight: envWeight };
            const excessFrac = clampNum((rawDelta - 1.55) / 0.85, 0, 1);
            const smoothExcess = excessFrac * excessFrac * (3 - 2 * excessFrac);
            return {
                target: [
                    anchorXZ[0] + (curRawSole[0] - rawStartXZ[0]) * smoothExcess,
                    anchorXZ[1] + (curRawSole[2] - rawStartXZ[1]) * smoothExcess,
                ],
                weight: envWeight * (1 - 0.35 * smoothExcess),
            };
        };

        const leftPin = options.pinFeetHorizontal && options.footIK && !meta.airborne
            ? computeTargetForPin(leftAnchorXZ, leftAnchorRawStartXZ, meta.leftRawSole, leftPinEnv[i])
            : null;
        const rightPin = options.pinFeetHorizontal && options.footIK && !meta.airborne
            ? computeTargetForPin(rightAnchorXZ, rightAnchorRawStartXZ, meta.rightRawSole, rightPinEnv[i])
            : null;

        let tgtShiftX = 0, tgtShiftZ = 0, tgtLeanX = 0, tgtLeanZ = 0;
        if (options.autoBalanceCoM && !meta.airborne && !meta.teleport) {
            // Estimate horizontal CoM acceleration within teleport-safe window for dynamic ZMP control
            let a0 = Math.max(0, i - zmpWin);
            let a2 = Math.min(integratedPoses.length - 1, i + zmpWin);
            for (let m = i; m > a0; m--) {
                if (targetFrames[m].teleport || targetFrames[m].airborne) { a0 = m; break; }
            }
            for (let m = i + 1; m <= a2; m++) {
                if (targetFrames[m].teleport || targetFrames[m].airborne) { a2 = m - 1; break; }
            }
            let comAccX = 0, comAccZ = 0;
            if (i > a0 && a2 > i) {
                const dtPrev = Math.max(frameDt, (i - a0) * frameDt);
                const dtNext = Math.max(frameDt, (a2 - i) * frameDt);
                const vxP = (preStage3Coms[i][0] - preStage3Coms[a0][0]) / dtPrev;
                const vxN = (preStage3Coms[a2][0] - preStage3Coms[i][0]) / dtNext;
                const vzP = (preStage3Coms[i][2] - preStage3Coms[a0][2]) / dtPrev;
                const vzN = (preStage3Coms[a2][2] - preStage3Coms[i][2]) / dtNext;
                comAccX = clampNum((vxN - vxP) * (2 / (dtPrev + dtNext)), -gZmp * 1.4, gZmp * 1.4);
                comAccZ = clampNum((vzN - vzP) * (2 / (dtPrev + dtNext)), -gZmp * 1.4, gZmp * 1.4);
            }

            const hullPts = [];
            const addAnchoredCorners = (soleXZ, curSole, corners) => {
                const dxS = soleXZ[0] - curSole[0];
                const dzS = soleXZ[1] - curSole[2];
                for (const [cx, cz] of corners) hullPts.push([cx + dxS, cz + dzS]);
            };
            if (leftPin && leftPin.weight > 0.45) addAnchoredCorners(leftPin.target, kinPreStage3.leftFootSoleCenter, kinPreStage3.leftFootCornersXZ);
            else if (meta.leftStrictPin || kinPreStage3.leftFootMinY <= 0.25) hullPts.push(...kinPreStage3.leftFootCornersXZ);
            if (rightPin && rightPin.weight > 0.45) addAnchoredCorners(rightPin.target, kinPreStage3.rightFootSoleCenter, kinPreStage3.rightFootCornersXZ);
            else if (meta.rightStrictPin || kinPreStage3.rightFootMinY <= 0.25) hullPts.push(...kinPreStage3.rightFootCornersXZ);

            if (hullPts.length >= 3) {
                const poly = convexHullXZ(hullPts);
                const [cx, cz] = polygonCentroid(poly);
                const comXZ = [kinPreStage3.com[0], kinPreStage3.com[2]];
                const dynZmpXZ = [
                    comXZ[0] - (kinPreStage3.com[1] / gZmp) * comAccX * 0.72,
                    comXZ[1] - (kinPreStage3.com[1] / gZmp) * comAccZ * 0.72,
                ];
                // Check dynamic ZMP first so grounded lunges/stops counter-lean cleanly like Cascadeur fulcrum physics
                const zmpOut = !pointInConvexPolygon(dynZmpXZ, poly);
                const comOut = !pointInConvexPolygon(comXZ, poly);
                if (zmpOut || comOut) {
                    const refPt = zmpOut ? dynZmpXZ : comXZ;
                    const dx = cx - refPt[0];
                    const dz = cz - refPt[1];
                    const dist = Math.hypot(dx, dz);
                    const maxShift = comOut ? 0.76 : 0.46;
                    const shift = Math.min(maxShift, dist * clampNum(options.balanceStrength * 1.18, 0, 0.96));
                    const dirLen = Math.max(1e-6, dist);
                    tgtShiftX = (dx / dirLen) * shift;
                    tgtShiftZ = (dz / dirLen) * shift;
                    tgtLeanZ = clampNum(-tgtShiftX * 21 - (comAccX / gZmp) * 8, -16, 16);
                    tgtLeanX = clampNum(tgtShiftZ * 21 + (comAccZ / gZmp) * 8, -16, 16);
                }
            }
        }
        const balAlpha = 1 - Math.exp(-frameDt / 0.085);
        if (i === 0) {
            prevBalShiftX = tgtShiftX;
            prevBalShiftZ = tgtShiftZ;
            prevBalLeanX = tgtLeanX;
            prevBalLeanZ = tgtLeanZ;
        } else {
            prevBalShiftX = prevBalShiftX + (tgtShiftX - prevBalShiftX) * balAlpha;
            prevBalShiftZ = prevBalShiftZ + (tgtShiftZ - prevBalShiftZ) * balAlpha;
            prevBalLeanX = prevBalLeanX + (tgtLeanX - prevBalLeanX) * balAlpha;
            prevBalLeanZ = prevBalLeanZ + (tgtLeanZ - prevBalLeanZ) * balAlpha;
        }

        if (Math.hypot(prevBalShiftX, prevBalShiftZ) > 0.005 || Math.hypot(prevBalLeanX, prevBalLeanZ) > 0.15) {
            poses.LowerTorso.position[0] += prevBalShiftX;
            poses.LowerTorso.position[2] += prevBalShiftZ;
            const leanQ = eulerDegToQuat([prevBalLeanX, 0, prevBalLeanZ], "XYZ");
            poses.UpperTorso.quaternion = mulQuat(leanQ, poses.UpperTorso.quaternion);
            if (Math.abs(prevBalLeanZ) > 1.2) {
                const armComp = clampNum(prevBalLeanZ * 0.85, -14, 14);
                const la = quatToEulerDeg(poses.LeftUpperArm.quaternion);
                const ra = quatToEulerDeg(poses.RightUpperArm.quaternion);
                poses.LeftUpperArm.quaternion = eulerDegToQuat([la[0], la[1], la[2] - armComp * 0.65], "XYZ");
                poses.RightUpperArm.quaternion = eulerDegToQuat([ra[0], ra[1], ra[2] - armComp * 0.65], "XYZ");
            }
            balanceDegSum += Math.hypot(prevBalLeanX, prevBalLeanZ);
            balanceSamples++;
        }

        let framePinErr = 0;
        if (leftPin || rightPin) {
            for (let pass = 0; pass < (leftPin && rightPin ? 2 : 1); pass++) {
                const allowPull = pass === 0;
                if (leftPin) framePinErr = Math.max(framePinErr, solveWorldFootPinIK(poses, "Left", leftPin.target, 0, leftPin.weight, allowPull, massScale));
                if (rightPin) framePinErr = Math.max(framePinErr, solveWorldFootPinIK(poses, "Right", rightPin.target, 0, rightPin.weight, allowPull, massScale));
            }
        }

        if (options.groundSnap) {
            let lifted = false;
            // Seat hovering grounded stances cleanly onto y = 0 so feet never float at rest
            if (!meta.airborne && (meta.leftStrictPin || meta.rightStrictPin)) {
                const kinHover = computeR15Kinematics(poses, massScale);
                const minFootY = Math.min(
                    meta.leftStrictPin ? kinHover.leftFootMinY : Infinity,
                    meta.rightStrictPin ? kinHover.rightFootMinY : Infinity
                );
                if (Number.isFinite(minFootY) && minFootY > 0.04 && minFootY < 0.75) {
                    poses.LowerTorso.position[1] -= minFootY - 0.004;
                    lifted = true;
                }
            }
            const kinG = computeR15Kinematics(poses, massScale);
            if (kinG.leftFootMinY < -0.002) {
                const pen = -kinG.leftFootMinY;
                if (leftPin && leftPin.weight > 0.65) solveWorldFootPinIK(poses, "Left", leftPin.target, pen + 0.002, leftPin.weight, false, massScale);
                else if (options.footIK && !meta.airborne) solveLegLiftIK(poses, "Left", pen, massScale);
                const recheckL = computeR15Kinematics(poses, massScale);
                if (recheckL.leftFootMinY < -0.001) {
                    poses.LowerTorso.position[1] += -recheckL.leftFootMinY + 0.002;
                    lifted = true;
                }
                floorPenetrationsPrevented++;
            }
            const kinGR = computeR15Kinematics(poses, massScale);
            if (kinGR.rightFootMinY < -0.002) {
                const pen = -kinGR.rightFootMinY;
                if (rightPin && rightPin.weight > 0.65) solveWorldFootPinIK(poses, "Right", rightPin.target, pen + 0.002, rightPin.weight, false, massScale);
                else if (options.footIK && !meta.airborne) solveLegLiftIK(poses, "Right", pen, massScale);
                const recheckR = computeR15Kinematics(poses, massScale);
                if (recheckR.rightFootMinY < -0.001) {
                    poses.LowerTorso.position[1] += -recheckR.rightFootMinY + 0.002;
                    lifted = true;
                }
                floorPenetrationsPrevented++;
            }
            if (lifted && (leftPin || rightPin)) {
                if (leftPin) solveWorldFootPinIK(poses, "Left", leftPin.target, 0, leftPin.weight, false, massScale);
                if (rightPin) solveWorldFootPinIK(poses, "Right", rightPin.target, 0, rightPin.weight, false, massScale);
            }
        }

        if (options.headStabilization > 0.01) {
            applyVestibularHeadStabilization(poses, options.headStabilization, meta.airborne, massScale);
        }

        // Semantic Pose-Intent: gentle single-leg stance weight transfer & heel-toe ankle rocker
        if (options.poseIntentAware !== false && !meta.airborne && !meta.teleport) {
            const wBias = meta.weightBias || 0;
            if (Math.abs(wBias) > 0.6 && (meta.leftStrictPin !== meta.rightStrictPin)) {
                const shiftX = clampNum(wBias * 0.14 * options.balanceStrength, -0.16, 0.16);
                poses.LowerTorso.position[0] += shiftX;
            }
            if (meta.transitionType === "stride" || meta.transitionType === "takeoff" || meta.transitionType === "landing") {
                const rL = clampNum(meta.leftFootRockerDeg || 0, -16, 12);
                const rR = clampNum(meta.rightFootRockerDeg || 0, -16, 12);
                if (!meta.leftStrictPin && Math.abs(rL) > 1.2) {
                    const lf = quatToEulerDeg(poses.LeftFoot.quaternion);
                    poses.LeftFoot.quaternion = eulerDegToQuat([clampNum(lf[0] + rL * 0.35, -35, 30), lf[1], lf[2]], "XYZ");
                }
                if (!meta.rightStrictPin && Math.abs(rR) > 1.2) {
                    const rf = quatToEulerDeg(poses.RightFoot.quaternion);
                    poses.RightFoot.quaternion = eulerDegToQuat([clampNum(rf[0] + rR * 0.35, -35, 30), rf[1], rf[2]], "XYZ");
                }
            }
        }

        // Hand Ground-Contact IK & zero-clipping guard for fist slams / vaults / crawls
        if (options.groundSnap && !meta.airborne) {
            const kinH = computeR15Kinematics(poses, massScale);
            if (meta.leftHandPinned && kinH.leftHandPos[1] <= 1.85) {
                if (solveHandGroundContactIK(poses, "Left", 0.08, massScale)) handGroundContacts++;
            } else if (kinH.leftHandPos[1] < 0.06) {
                if (solveHandGroundContactIK(poses, "Left", 0.08, massScale)) {
                    handGroundContacts++;
                    floorPenetrationsPrevented++;
                }
            }
            if (meta.rightHandPinned && kinH.rightHandPos[1] <= 1.85) {
                if (solveHandGroundContactIK(poses, "Right", 0.08, massScale)) handGroundContacts++;
            } else if (kinH.rightHandPos[1] < 0.06) {
                if (solveHandGroundContactIK(poses, "Right", 0.08, massScale)) {
                    handGroundContacts++;
                    floorPenetrationsPrevented++;
                }
            }
        }

        // Subtle alive thoracic breathing micro-wave on calm grounded stances
        if (!meta.airborne && !meta.teleport && !meta.leftHandPinned && !meta.rightHandPinned) {
            const breathPhase = meta.time * Math.PI * 2 * 0.28;
            const breathPitch = Math.sin(breathPhase) * 1.15;
            const breathShoulder = Math.sin(breathPhase + 0.4) * 0.55;
            const uBreath = quatToEulerDeg(poses.UpperTorso.quaternion);
            poses.UpperTorso.quaternion = eulerDegToQuat([uBreath[0] + breathPitch, uBreath[1], uBreath[2]], "XYZ");
            const laB = quatToEulerDeg(poses.LeftUpperArm.quaternion);
            const raB = quatToEulerDeg(poses.RightUpperArm.quaternion);
            poses.LeftUpperArm.quaternion = eulerDegToQuat([laB[0], laB[1], laB[2] - breathShoulder], "XYZ");
            poses.RightUpperArm.quaternion = eulerDegToQuat([raB[0], raB[1], raB[2] + breathShoulder], "XYZ");
        }

        const finalKin = computeR15Kinematics(poses, massScale);
        const leftF = !meta.airborne && finalKin.leftFootMinY <= 0.18;
        const rightF = !meta.airborne && finalKin.rightFootMinY <= 0.18;
        const leftH = !meta.airborne && (meta.leftHandPinned || finalKin.leftHandMinY <= 0.18);
        const rightH = !meta.airborne && (meta.rightHandPinned || finalKin.rightHandMinY <= 0.18);
        const grounded = leftF || rightF || leftH || rightH;
        const hullPts = [];
        if (leftF) hullPts.push(...finalKin.leftFootCornersXZ);
        if (rightF) hullPts.push(...finalKin.rightFootCornersXZ);
        if (leftH) hullPts.push(...finalKin.leftHandCornersXZ);
        if (rightH) hullPts.push(...finalKin.rightHandCornersXZ);
        rawRecords.push({
            time: meta.time,
            kin: finalKin,
            poses,
            supportPolygon: hullPts.length >= 3 ? convexHullXZ(hullPts) : hullPts,
            grounded,
            teleport: Boolean(meta.teleport),
            muscleActivation: meta.muscleActivation ?? 0.25,
            contacts: { LeftFoot: leftF, RightFoot: rightF, LeftHand: leftH, RightHand: rightH },
            footPinErr: grounded ? framePinErr : 0,
        });
    }

    const comBalanceCorrectionAvgDeg = balanceSamples > 0 ? Math.round((balanceDegSum / balanceSamples) * 10) / 10 : 0;
    const poseIntentReport = intentAnalysis
        ? {
            phaseSequence: intentAnalysis.phaseSequence,
            summary: intentAnalysis.summary,
            hasImplicitJump: intentAnalysis.hasImplicitJump,
            hasGait: intentAnalysis.hasGait,
            hasCombat: intentAnalysis.hasCombat,
            hasSingleLegBalance: intentAnalysis.hasSingleLegBalance,
            fulcrumCount: intentAnalysis.fulcrumCount,
        }
        : null;
    const physicsReport = finalizePhysicsReport({
        fps,
        bakeMode,
        options,
        frameDt,
        rawRecords,
        floorPenetrationsPrevented,
        comBalanceCorrectionAvgDeg,
        peakSpinRatio,
        midAirFrames,
        handGroundContacts,
        peakImpactKneeFlexDeg,
        poseIntent: poseIntentReport,
    });

    const prevEulerByJoint = {};
    const solvedKeyframes = integratedPoses.map((poses, idx) => {
        const isTeleport = Boolean(targetFrames[idx].teleport);
        if (isTeleport) {
            for (const k of Object.keys(prevEulerByJoint)) delete prevEulerByJoint[k];
        }
        return {
            time: targetFrames[idx].time,
            name: `Phys_${idx}`,
            airborne: targetFrames[idx].airborne,
            ...(isTeleport ? { teleport: true } : {}),
            contacts: rawRecords[idx]?.contacts,
            poses: R15_PART_NAMES.map((joint) => {
                const p = poses[joint];
                const rotDeg = quatToContinuousEulerDeg(p.quaternion, prevEulerByJoint[joint] || null);
                prevEulerByJoint[joint] = rotDeg;
                return {
                    joint,
                    position: [round3(p.position[0]), round3(p.position[1]), round3(p.position[2])],
                    rotationDeg: rotDeg,
                    quaternion: p.quaternion,
                    easingStyle: "Linear",
                    easingDirection: "Out",
                    weight: 1,
                };
            }),
        };
    });

    const cleanBaseName = rawAnimation.name.replace(/\s*\[Physics-Solved\]$/i, "").trim() || "Animation";
    const denseSolvedAnimation = {
        id: `phys-${Date.now()}`,
        name: cleanBaseName,
        duration: rawAnimation.duration,
        loop: rawAnimation.loop,
        priority: rawAnimation.priority,
        source: "AnimAi AutoPhysics V5 (Cascadeur + OpenSim)",
        updatedAt: new Date().toISOString(),
        keyframes: solvedKeyframes,
    };

    const solvedAnimation = bakeMode === "reduced"
        ? reduceKeyframesCubicV2(denseSolvedAnimation)
        : denseSolvedAnimation;

    return {
        rawAnimation,
        solvedAnimation,
        physicsReport,
        _internal: {
            densePoses: integratedPoses,
            targetFrames,
            rawRecords,
            options,
            fps,
            frameDt,
            massScale,
            floorPenetrationsPrevented,
            comBalanceCorrectionAvgDeg,
            peakSpinRatio,
            midAirFrames,
        },
    };
}

/* ==========================================================================
   Coupled Two-Character Rigid-Body + Articulated Impact Solver
   ========================================================================== */

function buildWorldCapsulesFromPose(poses, massKg) {
    const lt = poses.LowerTorso || { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const rootPos = [lt.position[0], 2.25 + lt.position[1], lt.position[2]];
    const rootQuat = lt.quaternion || [0, 0, 0, 1];
    const evalKin = evaluateArticulatedBody(poses, rootPos, rootQuat, massKg, 1.0);
    const capsules = [];
    let radius = 1.0;
    for (const def of R15_COLLISION_CAPSULES) {
        const p = evalKin.worldPos[def.part];
        const q = evalKin.worldQuat[def.part];
        const wa = add3(p, rotateVecByQuat(def.a, q));
        const wb = add3(p, rotateVecByQuat(def.b, q));
        capsules.push({ part: def.part, a: wa, b: wb, radius: def.radius });
        radius = Math.max(
            radius,
            len3(sub3(wa, evalKin.com)) + def.radius,
            len3(sub3(wb, evalKin.com)) + def.radius
        );
    }
    return { evalKin, capsules, radius };
}

function measurePairCapsuleMaxPenetration(capInfoA, capInfoB) {
    const maxDist = capInfoA.radius + capInfoB.radius + 0.12;
    if (len3(sub3(capInfoA.evalKin.com, capInfoB.evalKin.com)) > maxDist) {
        return { maxPen: 0, deepest: null, overlaps: [] };
    }
    const overlaps = [];
    let maxPen = 0;
    let deepest = null;
    for (let i = 0; i < capInfoA.capsules.length; i++) {
        const ca = capInfoA.capsules[i];
        for (let j = 0; j < capInfoB.capsules.length; j++) {
            const cb = capInfoB.capsules[j];
            const minR = ca.radius + cb.radius;
            const res = closestPointsSegmentSegment(ca.a, ca.b, cb.a, cb.b);
            if (res.distSq < minR * minR) {
                const d = Math.sqrt(Math.max(0, res.distSq));
                const pen = minR - d;
                const normal = d > 1e-6
                    ? scale3(sub3(res.c2, res.c1), 1 / d)
                    : norm3(sub3(capInfoB.evalKin.com, capInfoA.evalKin.com));
                const pt = add3(res.c1, scale3(normal, Math.max(0, ca.radius - pen * 0.5)));
                const entry = { capIdxA: i, capIdxB: j, partA: ca.part, partB: cb.part, pen, normal, pt };
                overlaps.push(entry);
                if (pen > maxPen) {
                    maxPen = pen;
                    deepest = entry;
                }
            }
        }
    }
    return { maxPen, deepest, overlaps };
}

function makeReactionState() {
    const off = {};
    const vel = {};
    for (const part of R15_PART_NAMES) {
        off[part] = [0, 0, 0];
        vel[part] = [0, 0, 0];
    }
    return {
        posOff: [0, 0, 0],
        velOff: [0, 0, 0],
        angMomOff: [0, 0, 0],
        rotOffQ: [0, 0, 0, 1],
        whipOff: off,
        whipVel: vel,
    };
}

function injectCoupledLimbWhip(state, partName, impulseNs, contactPtWorld, evalKin, rootQuat, massKg) {
    const jMag = len3(impulseNs);
    if (jMag < 0.8) return;
    const spec = R15_HIERARCHY[partName] || R15_HIERARCHY.UpperTorso;
    const partMass = Math.max(0.8, spec.mass * (massKg / BASE_R15_MASS));
    const jLocal = rotateVecByQuat(scale3(impulseNs, 1 / jMag), conjQuat(rootQuat));
    const strength = clampNum((jMag / (partMass * 13)) * Math.pow(BASE_R15_MASS / massKg, 0.35), 0, 1.35);

    const kick = (target, gain, axisOverride = null) => {
        const wv = state.whipVel[target];
        if (!wv) return;
        const axis = axisOverride || cross3([0, 1, 0], jLocal);
        const aLen = len3(axis);
        if (aLen < 1e-4) return;
        const dv = scale3(axis, (strength * gain) / aLen);
        const next = add3(wv, dv);
        const nLen = len3(next);
        state.whipVel[target] = nLen > 12 ? scale3(next, 12 / nLen) : next;
    };

    kick(partName, 4.8);
    const rLocal = rotateVecByQuat(sub3(contactPtWorld, evalKin.com), conjQuat(rootQuat));
    const torqueAxis = cross3(rLocal, jLocal);
    kick("UpperTorso", 3.1, torqueAxis);
    kick("Head", 2.2, scale3(torqueAxis, -0.68));
    if (partName.includes("Right") || rLocal[0] > 0.2) {
        kick("LeftUpperArm", 2.6, [-jLocal[2], 0, -0.75]);
        kick("RightUpperArm", 1.8, [-0.55, 0, 0.45]);
    } else {
        kick("RightUpperArm", 2.6, [-jLocal[2], 0, 0.75]);
        kick("LeftUpperArm", 1.8, [-0.55, 0, -0.45]);
    }
}

/**
 * Solves two interacting R15 animations together with real mass-weighted Newton's 3rd Law
 * momentum transfer, rotational collision torque, articulated hit-whip reactions, multi-pass
 * capsule-capsule NGS separation (zero pass-through), and teleport discontinuity handling.
 */
export function solveTwoCharacterPhysicsAnimation(params) {
    const fps = Math.max(12, Math.min(240, Math.round(Number(params.fps) || 60)));
    const bakeMode = params.bakeMode === "reduced" ? "reduced" : "dense";
    const baseOpts = { ...DEFAULT_PHYSICS_OPTIONS, ...(params.physics ?? {}) };
    const optsA = { ...baseOpts, ...(params.primaryPhysics ?? {}) };
    const optsB = { ...baseOpts, ...(params.targetPhysics ?? {}) };

    const resA = solvePhysicsAnimation({
        name: params.name || "Character A",
        duration: params.duration,
        loop: params.loop,
        priority: params.priority,
        source: params.source ?? "Blocking Poses",
        fps,
        bakeMode: "dense",
        blockingPoses: params.blockingPoses,
        physics: optsA,
    });

    const targetPoses = params.targetBlockingPoses;
    if (!Array.isArray(targetPoses) || targetPoses.length < 2) {
        return {
            ...resA,
            targetRawAnimation: null,
            targetSolvedAnimation: null,
            targetPhysicsReport: null,
            interaction: null,
        };
    }

    const resB = solvePhysicsAnimation({
        name: `${params.name || "Animation"} (Target)`,
        duration: params.duration,
        loop: params.loop,
        priority: params.priority,
        source: params.source ?? "Blocking Poses",
        fps,
        bakeMode: "dense",
        blockingPoses: targetPoses,
        physics: optsB,
    });

    const posesA = resA._internal.densePoses;
    const posesB = resB._internal.densePoses;
    const framesA = resA._internal.targetFrames;
    const framesB = resB._internal.targetFrames;
    const frameDt = resA._internal.frameDt;
    const massA = clampNum(optsA.massKg ?? BASE_R15_MASS, 25, 180);
    const massB = clampNum(optsB.massKg ?? BASE_R15_MASS, 25, 180);
    const massScaleA = massA / BASE_R15_MASS;
    const massScaleB = massB / BASE_R15_MASS;
    const invMA = 1 / massA;
    const invMB = 1 / massB;
    const restitution = clampNum(params.restitution ?? 0.36, 0.05, 0.85);
    const N = Math.min(posesA.length, posesB.length);
    const markers = Array.isArray(params.markers) ? params.markers : [];
    const strikeMarkers = markers.filter((m) => m && (m.effect === "impact" || m.effect === "launch"));

    // Compute uncoupled base world velocities (zeroed across teleport boundaries!)
    const baseKinA = posesA.map((p) => buildWorldCapsulesFromPose(p, massA));
    const baseKinB = posesB.map((p) => buildWorldCapsulesFromPose(p, massB));

    const computeBaseVel = (kinList, frameMeta, idx) => {
        if (frameMeta[idx]?.teleport) return [0, 0, 0];
        const i0 = (idx > 0 && !frameMeta[idx]?.teleport) ? idx - 1 : idx;
        const i1 = (idx + 1 < N && !frameMeta[idx + 1]?.teleport) ? idx + 1 : idx;
        if (i1 <= i0) return [0, 0, 0];
        return scale3(sub3(kinList[i1].evalKin.com, kinList[i0].evalKin.com), 1 / ((i1 - i0) * frameDt));
    };

    const stA = makeReactionState();
    const stB = makeReactionState();
    let maxPenBefore = 0;
    let maxPenAfter = 0;
    let peakImpulseNs = 0;
    let contactFrames = 0;
    let totalContactImpulses = 0;
    let floorGuardsTriggered = 0;

    const coupledPosesA = [];
    const coupledPosesB = [];
    const coupledRecordsA = [];
    const coupledRecordsB = [];

    const clonePoseFrame = (src) => {
        const out = {};
        for (const k of R15_PART_NAMES) {
            out[k] = { position: [...src[k].position], quaternion: [...src[k].quaternion] };
        }
        return out;
    };

    const applyStateToPose = (basePose, st, massScale) => {
        const out = clonePoseFrame(basePose);
        out.LowerTorso.position[0] += st.posOff[0];
        out.LowerTorso.position[1] += st.posOff[1];
        out.LowerTorso.position[2] += st.posOff[2];
        out.LowerTorso.quaternion = mulQuat(st.rotOffQ, out.LowerTorso.quaternion);
        for (const part of R15_PART_NAMES) {
            if (part === "HumanoidRootPart" || part === "LowerTorso") continue;
            const wOff = st.whipOff[part];
            if (len3(wOff) > 1e-4) {
                out[part].quaternion = applyAngularVelocity(out[part].quaternion, wOff, 1);
            }
        }
        // Keep knees/elbows inside anatomical ranges
        for (const knee of ["LeftLowerLeg", "RightLowerLeg"]) {
            const kd = quatToEulerDeg(out[knee].quaternion);
            if (kd[0] > 0 || kd[0] < -142) {
                out[knee].quaternion = eulerDegToQuat([clampNum(kd[0], -142, 0), clampNum(kd[1], -12, 12), clampNum(kd[2], -12, 12)], "XYZ");
            }
        }
        for (const elbow of ["LeftLowerArm", "RightLowerArm"]) {
            const ed = quatToEulerDeg(out[elbow].quaternion);
            if (ed[0] < 0 || ed[0] > 148) {
                out[elbow].quaternion = eulerDegToQuat([clampNum(ed[0], 0, 148), clampNum(ed[1], -22, 22), clampNum(ed[2], -18, 18)], "XYZ");
            }
        }
        return out;
    };

    const integrateReactionState = (st, meta, evalKin, dt) => {
        if (meta.teleport) {
            st.posOff = [0, 0, 0];
            st.velOff = [0, 0, 0];
            st.angMomOff = [0, 0, 0];
            st.rotOffQ = [0, 0, 0, 1];
            for (const part of R15_PART_NAMES) {
                st.whipOff[part] = [0, 0, 0];
                st.whipVel[part] = [0, 0, 0];
            }
            return;
        }
        // Integrate momentum displacement with smooth posture recovery so sequences settle cleanly
        const velDamp = meta.airborne ? Math.exp(-dt * 2.2) : Math.exp(-dt * 6.5);
        const posSpring = meta.airborne ? 1.4 : 4.2;
        st.velOff = add3(scale3(st.velOff, velDamp), scale3(st.posOff, -posSpring * dt));
        const vMag = len3(st.velOff);
        if (vMag > 36) st.velOff = scale3(st.velOff, 36 / vMag);
        st.posOff = add3(st.posOff, scale3(st.velOff, dt));
        const pMag = len3(st.posOff);
        if (pMag > 4.5) st.posOff = scale3(st.posOff, 4.5 / pMag);

        // Rotational impact recoil decay
        st.angMomOff = scale3(st.angMomOff, Math.exp(-dt * (meta.airborne ? 2.4 : 5.8)));
        const omegaOff = m3MulVec(evalKin.inertiaInvWorld, st.angMomOff);
        const wLen = len3(omegaOff);
        const safeOmega = wLen > 14 ? scale3(omegaOff, 14 / wLen) : omegaOff;
        if (len3(safeOmega) > 1e-4) {
            st.rotOffQ = applyAngularVelocity(st.rotOffQ, safeOmega, dt);
        }
        st.rotOffQ = slerpQuat(st.rotOffQ, [0, 0, 0, 1], clampNum(dt * (meta.airborne ? 1.8 : 4.8), 0, 0.4));

        // Articulated limb whip spring-damper
        for (const part of R15_PART_NAMES) {
            if (part === "HumanoidRootPart" || part === "LowerTorso") continue;
            const spec = R15_HIERARCHY[part];
            const kW = 92 / Math.max(0.5, spec.inertiaFactor);
            const cW = 2 * Math.sqrt(kW) * 0.72;
            const acc = sub3(scale3(st.whipOff[part], -kW), scale3(st.whipVel[part], cW));
            st.whipVel[part] = add3(st.whipVel[part], scale3(acc, dt));
            st.whipOff[part] = add3(st.whipOff[part], scale3(st.whipVel[part], dt));
            const offLen = len3(st.whipOff[part]);
            if (offLen > 0.65) st.whipOff[part] = scale3(st.whipOff[part], 0.65 / offLen);
        }
    };

    for (let i = 0; i < N; i++) {
        const metaA = framesA[i];
        const metaB = framesB[i];
        const t = metaA.time;

        integrateReactionState(stA, metaA, baseKinA[i].evalKin, frameDt);
        integrateReactionState(stB, metaB, baseKinB[i].evalKin, frameDt);

        const poseA = applyStateToPose(posesA[i], stA, massScaleA);
        const poseB = applyStateToPose(posesB[i], stB, massScaleB);

        const capBeforeA = buildWorldCapsulesFromPose(poseA, massA);
        const capBeforeB = buildWorldCapsulesFromPose(poseB, massB);
        const rawOverlap = measurePairCapsuleMaxPenetration(baseKinA[i], baseKinB[i]);
        if (rawOverlap.maxPen > maxPenBefore) maxPenBefore = rawOverlap.maxPen;

        const det = measurePairCapsuleMaxPenetration(capBeforeA, capBeforeB);
        const nearStrikeMarker = strikeMarkers.some((m) => Math.abs(m.time - t) <= Math.max(0.06, frameDt * 2.2));
        const pairComDist = len3(sub3(capBeforeB.evalKin.com, capBeforeA.evalKin.com));

        if (!metaA.teleport && !metaB.teleport && (det.overlaps.length > 0 || (nearStrikeMarker && pairComDist < 4.8))) {
            const baseVelA = computeBaseVel(baseKinA, framesA, i);
            const baseVelB = computeBaseVel(baseKinB, framesB, i);
            const vA = add3(baseVelA, stA.velOff);
            const vB = add3(baseVelB, stB.velOff);

            // Process up to 3 deepest simultaneous contacts for stable momentum exchange
            const sortedOverlaps = [...det.overlaps].sort((x, y) => y.pen - x.pen).slice(0, 3);
            if (sortedOverlaps.length === 0 && nearStrikeMarker) {
                // Near an explicit impact/launch marker with close proximity, find closest capsule pair
                let minD = Infinity;
                let bestC = null;
                for (let ci = 0; ci < capBeforeA.capsules.length; ci++) {
                    const ca = capBeforeA.capsules[ci];
                    for (let cj = 0; cj < capBeforeB.capsules.length; cj++) {
                        const cb = capBeforeB.capsules[cj];
                        const res = closestPointsSegmentSegment(ca.a, ca.b, cb.a, cb.b);
                        const d = Math.sqrt(Math.max(0, res.distSq)) - (ca.radius + cb.radius);
                        if (d < minD) {
                            minD = d;
                            const sep = sub3(res.c2, res.c1);
                            const n = len3(sep) > 1e-5 ? norm3(sep) : norm3(sub3(capBeforeB.evalKin.com, capBeforeA.evalKin.com));
                            bestC = { capIdxA: ci, capIdxB: cj, partA: ca.part, partB: cb.part, pen: 0, normal: n, pt: scale3(add3(res.c1, res.c2), 0.5) };
                        }
                    }
                }
                if (bestC && minD < 0.85) sortedOverlaps.push(bestC);
            }

            if (sortedOverlaps.length > 0) contactFrames++;

            for (const c of sortedOverlaps) {
                const n = c.normal; // A -> B
                const rAM = scale3(sub3(c.pt, capBeforeA.evalKin.com), STUD_TO_METER);
                const rBM = scale3(sub3(c.pt, capBeforeB.evalKin.com), STUD_TO_METER);
                const omegaA = m3MulVec(capBeforeA.evalKin.inertiaInvWorld, stA.angMomOff);
                const omegaB = m3MulVec(capBeforeB.evalKin.inertiaInvWorld, stB.angMomOff);
                const vPtA = add3(scale3(vA, STUD_TO_METER), cross3(omegaA, rAM));
                const vPtB = add3(scale3(vB, STUD_TO_METER), cross3(omegaB, rBM));
                const vn = dot3(sub3(vPtB, vPtA), n);

                const rAxN = cross3(rAM, n);
                const rBxN = cross3(rBM, n);
                const effInv = invMA + invMB
                    + dot3(cross3(m3MulVec(capBeforeA.evalKin.inertiaInvWorld, rAxN), rAM), n)
                    + dot3(cross3(m3MulVec(capBeforeB.evalKin.inertiaInvWorld, rBxN), rBM), n);

                if (effInv > 1e-6 && vn < -0.08) {
                    const share = 1 / sortedOverlaps.length;
                    const maxJn = Math.max(massA, massB) * 14 * share;
                    const jn = clampNum((-(1 + restitution) * vn / effInv) * share, 0, maxJn);
                    if (jn > 0.5) {
                        const jVec = scale3(n, jn);
                        // Exact Newton's 3rd Law: m_A Δv_A + m_B Δv_B = 0
                        stA.velOff = add3(stA.velOff, scale3(jVec, -invMA * (1 / STUD_TO_METER)));
                        stB.velOff = add3(stB.velOff, scale3(jVec, invMB * (1 / STUD_TO_METER)));
                        stA.angMomOff = sub3(stA.angMomOff, cross3(rAM, jVec));
                        stB.angMomOff = add3(stB.angMomOff, cross3(rBM, jVec));

                        injectCoupledLimbWhip(stA, c.partA, scale3(jVec, -1), c.pt, capBeforeA.evalKin, poseA.LowerTorso.quaternion, massA);
                        injectCoupledLimbWhip(stB, c.partB, jVec, c.pt, capBeforeB.evalKin, poseB.LowerTorso.quaternion, massB);

                        totalContactImpulses += jn;
                        if (jn > peakImpulseNs) peakImpulseNs = jn;
                    }
                }
            }

            // 4-iteration NGS capsule-capsule positional separation (prevents body pass-through!)
            const SLOP = 0.008;
            const PERCENT = 0.86;
            for (let iter = 0; iter < 4; iter++) {
                const capNowA = buildWorldCapsulesFromPose(poseA, massA);
                const capNowB = buildWorldCapsulesFromPose(poseB, massB);
                const stepDet = measurePairCapsuleMaxPenetration(capNowA, capNowB);
                if (stepDet.overlaps.length === 0) break;
                let maxIterPen = 0;
                for (const c of stepDet.overlaps) {
                    const ca = capNowA.capsules[c.capIdxA];
                    const cb = capNowB.capsules[c.capIdxB];
                    const res = closestPointsSegmentSegment(ca.a, ca.b, cb.a, cb.b);
                    const minR = ca.radius + cb.radius;
                    if (res.distSq >= minR * minR) continue;
                    const d = Math.sqrt(Math.max(0, res.distSq));
                    const corrPen = minR - d - SLOP;
                    if (corrPen <= 0) continue;
                    if (corrPen > maxIterPen) maxIterPen = corrPen;
                    let sepN = d > 1e-6 ? scale3(sub3(res.c2, res.c1), 1 / d) : c.normal;
                    // When both are grounded, bias separation horizontally so neither gets driven below floor
                    if (!metaA.airborne && !metaB.airborne && Math.abs(sepN[1]) > 0.35) {
                        const h = [sepN[0], 0, sepN[2]];
                        if (len3(h) > 0.1) sepN = norm3(h);
                    }
                    const disp = Math.min(0.65, corrPen * PERCENT);
                    const corrMag = disp / (invMA + invMB);
                    const dispA = scale3(sepN, -corrMag * invMA);
                    const dispB = scale3(sepN, corrMag * invMB);
                    poseA.LowerTorso.position = add3(poseA.LowerTorso.position, dispA);
                    poseB.LowerTorso.position = add3(poseB.LowerTorso.position, dispB);
                    stA.posOff = add3(stA.posOff, dispA);
                    stB.posOff = add3(stB.posOff, dispB);
                }
                if (maxIterPen < 0.004) break;
            }
        }

        // Strict floor guard after coupled separation so downward slams never sink through y = 0
        for (const [pose, ms] of [[poseA, massScaleA], [poseB, massScaleB]]) {
            const kFloor = computeR15Kinematics(pose, ms);
            const lowestFoot = Math.min(kFloor.leftFootMinY, kFloor.rightFootMinY);
            if (lowestFoot < -0.002) {
                pose.LowerTorso.position[1] += -lowestFoot + 0.002;
                floorGuardsTriggered++;
            }
        }

        const capAfterA = buildWorldCapsulesFromPose(poseA, massA);
        const capAfterB = buildWorldCapsulesFromPose(poseB, massB);
        const afterDet = measurePairCapsuleMaxPenetration(capAfterA, capAfterB);
        if (afterDet.maxPen > maxPenAfter) maxPenAfter = afterDet.maxPen;

        coupledPosesA.push(poseA);
        coupledPosesB.push(poseB);

        const pushRecord = (recList, pose, meta, ms) => {
            const kFinal = computeR15Kinematics(pose, ms);
            const leftF = !meta.airborne && kFinal.leftFootMinY <= 0.18;
            const rightF = !meta.airborne && kFinal.rightFootMinY <= 0.18;
            const leftH = !meta.airborne && (meta.leftHandPinned || kFinal.leftHandMinY <= 0.18);
            const rightH = !meta.airborne && (meta.rightHandPinned || kFinal.rightHandMinY <= 0.18);
            const grounded = leftF || rightF || leftH || rightH;
            const hullPts = [];
            if (leftF) hullPts.push(...kFinal.leftFootCornersXZ);
            if (rightF) hullPts.push(...kFinal.rightFootCornersXZ);
            if (leftH) hullPts.push(...kFinal.leftHandCornersXZ);
            if (rightH) hullPts.push(...kFinal.rightHandCornersXZ);
            recList.push({
                time: meta.time,
                kin: kFinal,
                poses: pose,
                supportPolygon: hullPts.length >= 3 ? convexHullXZ(hullPts) : hullPts,
                grounded,
                teleport: Boolean(meta.teleport),
                contacts: { LeftFoot: leftF, RightFoot: rightF, LeftHand: leftH, RightHand: rightH },
                footPinErr: 0,
            });
        };
        pushRecord(coupledRecordsA, poseA, metaA, massScaleA);
        pushRecord(coupledRecordsB, poseB, metaB, massScaleB);
    }

    const buildOutputAnim = (baseAnim, posesList, frameMeta, recList) => {
        const prevEuler = {};
        const dense = {
            ...baseAnim,
            source: "AnimAi AutoPhysics V5 (Coupled Cascadeur + OpenSim)",
            updatedAt: new Date().toISOString(),
            keyframes: posesList.map((poses, idx) => {
                const isTeleport = Boolean(frameMeta[idx].teleport);
                if (isTeleport) {
                    for (const k of Object.keys(prevEuler)) delete prevEuler[k];
                }
                return {
                    time: frameMeta[idx].time,
                    name: `Phys_${idx}`,
                    airborne: frameMeta[idx].airborne,
                    ...(isTeleport ? { teleport: true } : {}),
                    contacts: recList[idx]?.contacts,
                    poses: R15_PART_NAMES.map((joint) => {
                        const p = poses[joint];
                        const rotDeg = quatToContinuousEulerDeg(p.quaternion, prevEuler[joint] || null);
                        prevEuler[joint] = rotDeg;
                        return {
                            joint,
                            position: [round3(p.position[0]), round3(p.position[1]), round3(p.position[2])],
                            rotationDeg: rotDeg,
                            quaternion: p.quaternion,
                            easingStyle: "Linear",
                            easingDirection: "Out",
                            weight: 1,
                        };
                    }),
                };
            }),
        };
        return bakeMode === "reduced" ? reduceKeyframesCubicV2(dense) : dense;
    };

    const solvedAnimA = buildOutputAnim(resA.solvedAnimation, coupledPosesA, framesA, coupledRecordsA);
    const solvedAnimB = buildOutputAnim(resB.solvedAnimation, coupledPosesB, framesB, coupledRecordsB);

    const interaction = {
        coupled: true,
        contactFrames,
        peakImpulseNs: round2(peakImpulseNs),
        totalImpulseNs: round2(totalContactImpulses),
        maxPenetrationBeforeStuds: round3(maxPenBefore),
        maxPenetrationAfterStuds: round3(maxPenAfter),
        massRatio: round2(massA / massB),
    };

    const physicsReport = {
        ...finalizePhysicsReport({
            fps,
            bakeMode,
            options: resA._internal.options,
            frameDt,
            rawRecords: coupledRecordsA,
            floorPenetrationsPrevented: resA._internal.floorPenetrationsPrevented + floorGuardsTriggered,
            comBalanceCorrectionAvgDeg: resA._internal.comBalanceCorrectionAvgDeg,
            peakSpinRatio: resA._internal.peakSpinRatio,
            midAirFrames: resA._internal.midAirFrames,
        }),
        interaction,
    };

    const targetPhysicsReport = {
        ...finalizePhysicsReport({
            fps,
            bakeMode,
            options: resB._internal.options,
            frameDt,
            rawRecords: coupledRecordsB,
            floorPenetrationsPrevented: resB._internal.floorPenetrationsPrevented + floorGuardsTriggered,
            comBalanceCorrectionAvgDeg: resB._internal.comBalanceCorrectionAvgDeg,
            peakSpinRatio: resB._internal.peakSpinRatio,
            midAirFrames: resB._internal.midAirFrames,
        }),
        interaction,
    };

    return {
        rawAnimation: resA.rawAnimation,
        solvedAnimation: solvedAnimA,
        physicsReport,
        targetRawAnimation: resB.rawAnimation,
        targetSolvedAnimation: solvedAnimB,
        targetPhysicsReport,
        interaction,
    };
}
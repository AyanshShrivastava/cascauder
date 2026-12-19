/**
 * AnimAi AutoPhysics V4 — Real-World Rigid-Body + Aerial Aerodynamics Solver
 * --------------------------------------------------------------------------
 * Upgrades over V3 / Cascadeur-style solvers:
 * 1. Custom per-mood & user-tunable body weight (massKg) scaling segment masses,
 *    3D inertia tensor, spring torque response, impact KE, GRF (Newtons), and drag.
 * 2. True 3-axis principal inertia tensor (Ixx, Iyy, Izz) around dynamic CoM for
 *    authentic axis-specific angular momentum conservation (tuck flips & yaw spins).
 * 3. Pose-dependent aerial aerodynamics: computes dynamic frontal/vertical projected
 *    area A(pose) from world bone spread, then integrates quadratic drag + gravity
 *    via 240 Hz RK2 midpoint shooting so takeoff/landing tangents stay continuous.
 * 4. Mid-air reaction torque (zero-angular-momentum limb coupling / cat-righting)
 *    and aerodynamic airflow drag trail on fast distal limbs (hands, forearms, feet).
 * 5. Smart mid-air move detection (handles one-foot kicks, vaults, flips, spins)
 *    with apex hold float and inverted-safe vestibular head stabilization.
 * 6. Smooth multi-frame takeoff anticipation ramp + kinetic-energy landing cushion
 *    reading true pre-touchdown velocity before spring-damper smoothing.
 * 7. Grounded-only look-ahead anticipation (no pushing off thin air) and coupled
 *    2-pass Foot Pin IK with non-destructive anti-floor-clip guard.
 * 8. Full SI telemetry: effectiveMassKg, weightNewtons, peakGrfNewtons, peakGrfBw,
 *    peakDragNewtons, maxProjectedAreaM2, hangTimeSec, peakAltitudeStuds, peakSpinRatio.
 */

import {
    eulerDegToQuat,
    normalizeAnimation,
    normalizeQuat,
    quatAngleDeg,
    quatToEulerDeg,
    R15_PART_NAMES,
    sampleAnimationAtTime,
    slerpQuat,
} from "./easing.js";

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
    dragCoefficient: 0.95,         // Bluff-body human Cd (pose area scales dynamically)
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
    windVelocity: [0, 0, 0],       // Ambient crosswind in studs/s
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
   Kinematics, Mass-Scaled 3-Axis Inertia Tensor & Aerodynamic Area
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
    };
}

/**
 * True 3-axis diagonal inertia tensor (Ixx pitch, Iyy yaw, Izz roll) around CoM
 * in kg·m² using the parallel-axis theorem and custom character massScale.
 */
function computeInertiaTensor(poses, massScale = 1.0, kinPre = null) {
    const kin = kinPre || computeR15Kinematics(poses, massScale);
    let ixx = 0;
    let iyy = 0;
    let izz = 0;
    for (const name of R15_PART_NAMES) {
        const spec = R15_HIERARCHY[name];
        if (spec.mass <= 0) continue;
        const m = spec.mass * massScale;
        const partCom = add3(kin.worldPos[name], rotateVecByQuat(spec.comLocal, kin.worldQuat[name]));
        const dx = (partCom[0] - kin.com[0]) * STUD_TO_METER;
        const dy = (partCom[1] - kin.com[1]) * STUD_TO_METER;
        const dz = (partCom[2] - kin.com[2]) * STUD_TO_METER;
        const baseI = 0.012 * m * spec.inertiaFactor;
        ixx += m * (dy * dy + dz * dz) + baseI;
        iyy += m * (dx * dx + dz * dz) + baseI * 0.72;
        izz += m * (dx * dx + dy * dy) + baseI;
    }
    return {
        ixx: Math.max(0.2, ixx),
        iyy: Math.max(0.14, iyy),
        izz: Math.max(0.2, izz),
        scalar: Math.max(0.2, (ixx + iyy + izz) / 3),
    };
}

/**
 * Pose-dependent projected aerodynamic area A(pose) in m² orthogonal to airflow direction.
 * Tucked cannonball ~0.32 m² (low drag, fast flip/fall); wide spread ~0.95–1.15 m² (high drag).
 */
function computeProjectedAreaM2(poses, flowDir, kinPre = null) {
    const kin = kinPre || computeR15Kinematics(poses);
    const dir = len3(flowDir) > 1e-5 ? norm3(flowDir) : [0, 1, 0];
    const absD = [Math.abs(dir[0]), Math.abs(dir[1]), Math.abs(dir[2])];

    // Measure limb compactness (arms/legs tucked vs outstretched)
    let limbSpread = 0;
    const spreadParts = ["LeftHand", "RightHand", "LeftFoot", "RightFoot"];
    for (const part of spreadParts) {
        const d = sub3(kin.worldPos[part], kin.com);
        const perpSq = Math.max(0, dot3(d, d) - Math.pow(dot3(d, dir), 2));
        limbSpread += Math.sqrt(perpSq);
    }
    const spreadNorm = clampNum(limbSpread / 8.8, 0.25, 1.35);

    // Weighted torso + limb projected bounding box approximation in m²
    const torsoArea =
        (0.56 * 0.62 * absD[0] +
            0.56 * 0.31 * absD[1] +
            0.62 * 0.31 * absD[2]) * 1.15;
    const verticalBias = absD[1]; // Vertical fall exposes shoulders + arms strongly
    const horizontalBias = 1 - verticalBias;
    const baseHuman = 0.22 + torsoArea + verticalBias * 0.28 + horizontalBias * 0.44;
    return clampNum(baseHuman * (0.58 + 0.48 * spreadNorm), 0.28, 1.28);
}

/**
 * Computes aerodynamic drag force vector in Newtons (world space) opposing relative velocity.
 */
function computeAerodynamicDrag(velStuds, windStuds, areaM2, options) {
    const rho = Math.max(0, options.airDensity ?? 1.225);
    const cd = Math.max(0, options.dragCoefficient ?? 0.95);
    const relStuds = sub3(velStuds, windStuds || [0, 0, 0]);
    const relMs = scale3(relStuds, STUD_TO_METER);
    const speedMs = len3(relMs);
    if (rho < 1e-4 || cd < 1e-4 || speedMs < 1e-4) {
        return { forceN: [0, 0, 0], magnitudeN: 0, accStuds: [0, 0, 0] };
    }
    const massKg = Math.max(20, options.massKg ?? BASE_R15_MASS);
    const magN = 0.5 * rho * cd * areaM2 * speedMs * speedMs;
    const dir = scale3(relMs, -1 / speedMs);
    const forceN = scale3(dir, magN);
    // Clamp aero deceleration to stay numerically stable for extreme stylized densities
    const accMs2 = Math.min(28, magN / massKg);
    const accStuds = scale3(dir, accMs2 / STUD_TO_METER);
    return { forceN, magnitudeN: magN, accStuds };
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
        while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], p) <= 0) {
            lower.pop();
        }
        lower.push(p);
    }
    const upper = [];
    for (let i = sorted.length - 1; i >= 0; i--) {
        const p = sorted[i];
        while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], p) <= 0) {
            upper.pop();
        }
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

/**
 * Inverted-safe vestibular head stabilization: smoothly fades out during flips/aerial spins
 * (>35° torso tilt) so characters never snap their neck backward upside down.
 */
function applyVestibularHeadStabilization(poses, strength, airborne = false, massScale = 1.0) {
    if (strength <= 0.01) return;
    const kin = computeR15Kinematics(poses, massScale);
    const qUpperWorld = kin.worldQuat.UpperTorso;
    const torsoUp = rotateVecByQuat([0, 1, 0], qUpperWorld);
    const uprightDot = clampNum(torsoUp[1], -1, 1);
    // Fade smoothly from full stabilization upright (>0.82) to 0 when tilted past ~55°
    const uprightFade = clampNum((uprightDot - 0.55) / 0.35, 0, 1);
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
   RK2 Shooting Integrator for Aerodynamic Ballistic Flights
   ========================================================================== */

function integrateAeroFlight(p0, v0, dt, steps, areaSamples, options) {
    const g = Math.max(1, options.gravity ?? EARTH_GRAVITY_STUDS);
    const wind = options.windVelocity || [0, 0, 0];
    const subDt = dt / Math.max(1, steps);
    const pts = [[...p0]];
    const vels = [[...v0]];
    let p = [...p0];
    let v = [...v0];

    const accelAt = (vel, area) => {
        const drag = computeAerodynamicDrag(vel, wind, area, options);
        return [drag.accStuds[0], drag.accStuds[1] - g, drag.accStuds[2]];
    };

    for (let i = 1; i <= steps; i++) {
        const areaA = areaSamples[Math.max(0, Math.min(areaSamples.length - 1, i - 1))] ?? 0.65;
        const areaB = areaSamples[Math.max(0, Math.min(areaSamples.length - 1, i))] ?? areaA;
        const a1 = accelAt(v, areaA);
        const vMid = add3(v, scale3(a1, subDt * 0.5));
        const aMid = accelAt(vMid, 0.5 * (areaA + areaB));
        v = add3(v, scale3(aMid, subDt));
        p = add3(p, scale3(vMid, subDt));
        pts.push([...p]);
        vels.push([...v]);
    }
    return { pts, vels };
}

/**
 * Solves initial launch velocity v0 so the RK2 gravity + quadratic drag trajectory
 * matches exact takeoff CoM p0, landing CoM p1, AND preserves at least minApexLift
 * for high heroic/mid-air moves (jump kicks, flips, vaults).
 */
function solveAeroArc(p0, p1, flightSpan, steps, areaSamples, options, minApexLift = 0) {
    const g = Math.max(1, options.gravity ?? EARTH_GRAVITY_STUDS);
    // Vacuum ballistic guess
    let v0 = [
        (p1[0] - p0[0]) / flightSpan,
        (p1[1] - p0[1] + 0.5 * g * flightSpan * flightSpan) / flightSpan,
        (p1[2] - p0[2]) / flightSpan,
    ];

    // Enforce authored mid-air lift smoothly by solving effective gravity if authored jump is higher
    const vacuumApex = (v0[1] * v0[1]) / (2 * Math.max(1, g));
    let effOptions = options;
    if (minApexLift > vacuumApex + 0.25 && flightSpan > 0.12) {
        const requiredG = clampNum((8 * minApexLift) / (flightSpan * flightSpan), 10, 85);
        // Blend slightly toward authored apex while preserving drag physics
        effOptions = { ...options, gravity: Math.max(g * 0.68, Math.min(requiredG, g * 1.45)) };
        const eg = effOptions.gravity;
        v0[1] = (p1[1] - p0[1] + 0.5 * eg * flightSpan * flightSpan) / flightSpan;
    }

    // 5-iteration shooting method to hit exact landing anchor under quadratic air drag
    let best = integrateAeroFlight(p0, v0, flightSpan, steps, areaSamples, effOptions);
    for (let iter = 0; iter < 5; iter++) {
        const pEnd = best.pts[best.pts.length - 1];
        const err = sub3(p1, pEnd);
        if (len3(err) < 0.015) break;
        v0 = add3(v0, scale3(err, 1.05 / Math.max(0.08, flightSpan)));
        best = integrateAeroFlight(p0, v0, flightSpan, steps, areaSamples, effOptions);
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
        let maxErr = -1;
        let bestIdx = -1;
        for (let m = startIdx + 1; m < endIdx; m++) {
            const alpha = clampNum((kfs[m].time - t0) / span, 0, 1);
            let frameErr = 0;
            for (const joint of R15_PART_NAMES) {
                const pA = poseByName[startIdx][joint];
                const pB = poseByName[endIdx][joint];
                const pM = poseByName[m][joint];
                if (!pA || !pB || !pM) continue;
                const qInterp = slerpQuat(pA.quaternion, pB.quaternion, alpha);
                const angErr = quatAngleDeg(pM.quaternion, qInterp);
                const posInterp = lerp3(pA.position, pB.position, alpha);
                const posErrDeg = len3(sub3(pM.position, posInterp)) * 45;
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
    let maxProjectedAreaM2 = 0;
    let peakAltitudeStuds = 0;

    const slideValues = [];
    const comTrajectory = [];
    const frames = [];

    const smoothCom = rawRecords.map((_, idx) => {
        const i0 = Math.max(0, idx - 1);
        const i2 = Math.min(rawRecords.length - 1, idx + 1);
        const c0 = rawRecords[i0].kin.com;
        const c1 = rawRecords[idx].kin.com;
        const c2 = rawRecords[i2].kin.com;
        return [
            0.25 * c0[0] + 0.5 * c1[0] + 0.25 * c2[0],
            0.25 * c0[1] + 0.5 * c1[1] + 0.25 * c2[1],
            0.25 * c0[2] + 0.5 * c1[2] + 0.25 * c2[2],
        ];
    });

    const baseComY = rawRecords[0]?.kin?.com?.[1] ?? 2.3;

    for (let i = 0; i < rawRecords.length; i++) {
        const f = rawRecords[i];
        const prev = rawRecords[Math.max(0, i - 1)];
        const next = rawRecords[Math.min(rawRecords.length - 1, i + 1)];
        const span = Math.max(1e-4, i === 0 || i === rawRecords.length - 1 ? frameDt : frameDt * 2);
        const vel = scale3(sub3(next.kin.com, prev.kin.com), 1 / span);
        const speed = len3(vel);
        if (speed > peakLinearSpeed) peakLinearSpeed = speed;

        const alt = Math.max(0, f.kin.com[1] - baseComY);
        if (alt > peakAltitudeStuds) peakAltitudeStuds = alt;

        if (!f.grounded) airborneFrames++;
        else groundedFrames++;

        // Aerodynamic drag force on this frame using dynamic pose area
        const areaM2 = computeProjectedAreaM2(f.poses, vel, f.kin);
        if (areaM2 > maxProjectedAreaM2) maxProjectedAreaM2 = areaM2;
        const drag = computeAerodynamicDrag(vel, wind, areaM2, options);
        if (drag.magnitudeN > peakDragNewtons) peakDragNewtons = drag.magnitudeN;

        // Acceleration from smoothed CoM with realistic biomechanics ceiling (4.8g instead of 1.45g)
        const acc = rawRecords.length >= 3
            ? (() => {
                const k = Math.max(1, Math.min(rawRecords.length - 2, i));
                const velPrev = scale3(sub3(smoothCom[k], smoothCom[k - 1]), 1 / Math.max(1e-4, frameDt));
                const velNext = scale3(sub3(smoothCom[k + 1], smoothCom[k]), 1 / Math.max(1e-4, frameDt));
                const rawAcc = scale3(sub3(velNext, velPrev), 1 / Math.max(1e-4, frameDt));
                const maxAcc = g * 3.8;
                const aLen = len3(rawAcc);
                const clampedAcc = aLen > maxAcc ? scale3(rawAcc, maxAcc / aLen) : rawAcc;
                const smoothGain = i === 0 || i === rawRecords.length - 1 ? 0.55 : 0.85;
                return scale3(clampedAcc, smoothGain);
            })()
            : [0, 0, 0];

        // True SI Ground Reaction Force: F_grf (N) = massKg * (a_com_ms2 + g_ms2)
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
        if (i > 0) {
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
            areaM2: round3(areaM2),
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

    return {
        solver: "AnimAi-AutoPhysics-V4-Aero",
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
            maxProjectedAreaM2: round3(maxProjectedAreaM2),
            hangTimeSec,
            peakAltitudeStuds: round3(peakAltitudeStuds),
            peakSpinRatio: round2(peakSpinRatio || 1.0),
            midAirFrames: midAirFrames ?? airborneFrames,
        },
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

function buildPoseMapAtTime(animation, t) {
    const sample = sampleAnimationAtTime(animation, t);
    const map = {};
    for (const name of R15_PART_NAMES) {
        const j = sample.joints[name];
        map[name] = j
            ? { position: [...j.position], quaternion: [...j.quaternion] }
            : { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    }
    return map;
}

/**
 * Smart contact detection allowing true mid-air moves (jump kicks, flips, aerial slashes)
 * whenever explicit airborne=true, hips lift clearly, or both feet leave the floor.
 */
function analyzeBlockingContacts(rawAnim, massScale) {
    return rawAnim.keyframes.map((kf) => {
        const poses = buildPoseMapAtTime(rawAnim, kf.time);
        const kin = computeR15Kinematics(poses, massScale);
        const explicitlyAirborne = kf.airborne === true;
        const anyExplicitFoot = kf.contacts?.LeftFoot !== undefined || kf.contacts?.RightFoot !== undefined;
        const bothFeetExplicitOff = kf.contacts?.LeftFoot === false && kf.contacts?.RightFoot === false;
        const hipLift = poses.LowerTorso.position[1];
        const leftFootAuto = !explicitlyAirborne && kin.leftFootMinY <= 0.28;
        const rightFootAuto = !explicitlyAirborne && kin.rightFootMinY <= 0.28;
        const leftFootPinned = kf.contacts?.LeftFoot !== undefined ? kf.contacts.LeftFoot : leftFootAuto;
        const rightFootPinned = kf.contacts?.RightFoot !== undefined ? kf.contacts.RightFoot : rightFootAuto;
        const leftHandPinned = Boolean(kf.contacts?.LeftHand);
        const rightHandPinned = Boolean(kf.contacts?.RightHand);
        const airborne =
            explicitlyAirborne ||
            bothFeetExplicitOff ||
            (!anyExplicitFoot && (
                (kin.leftFootMinY > 0.3 && kin.rightFootMinY > 0.3) ||
                hipLift > 0.65
            ));
        return {
            time: kf.time,
            airborne,
            leftFootPinned: !airborne && leftFootPinned,
            rightFootPinned: !airborne && rightFootPinned,
            leftHandPinned,
            rightHandPinned,
            com: kin.com,
            lowerTorsoPos: poses.LowerTorso.position,
        };
    });
}

/* ==========================================================================
   Pure Diagnostics (Unmodified Playback)
   ========================================================================== */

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
   Main AutoPhysics V4 Solver Pipeline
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

    const fps = Math.max(12, Math.min(60, params.fps ?? 30));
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

    const contactsInfo = analyzeBlockingContacts(rawAnimation, massScale);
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
        const intervalAirborne = options.ballisticArcs && (
            (kfA.airborne && kfB.airborne) ||
            (kfA.airborne && u < 0.9) ||
            (kfB.airborne && u > 0.1)
        );
        const kin = computeR15Kinematics(poses, massScale);
        targetFrames.push({
            time: Math.round(t * 10000) / 10000,
            poses,
            airborne: intervalAirborne,
            leftStrictPin: !intervalAirborne && kfA.leftFootPinned && kfB.leftFootPinned,
            rightStrictPin: !intervalAirborne && kfA.rightFootPinned && kfB.rightFootPinned,
            leftHandPinned: kfA.leftHandPinned || kfB.leftHandPinned,
            rightHandPinned: kfA.rightHandPinned || kfB.rightHandPinned,
            leftRawSole: kin.leftFootSoleCenter,
            rightRawSole: kin.rightFootSoleCenter,
            aeroVel: [0, 0, 0],
            ballisticImpactVy: 0,
        });
    }

    // --- Stage 1b: RK2 Aerodynamic Ballistic Arcs + 3-Axis L=I·ω + Mid-Air Reaction Torque ---
    let peakSpinRatio = 1.0;
    let midAirFrames = 0;
    let fIdx = 0;
    while (fIdx < targetFrames.length) {
        if (!targetFrames[fIdx].airborne) {
            fIdx++;
            continue;
        }
        const flightStart = fIdx;
        while (fIdx + 1 < targetFrames.length && targetFrames[fIdx + 1].airborne) {
            fIdx++;
        }
        const flightEnd = fIdx;
        midAirFrames += flightEnd - flightStart + 1;

        const anchorBefore = Math.max(0, flightStart - 1);
        const anchorAfter = Math.min(targetFrames.length - 1, flightEnd + 1);
        const t0 = targetFrames[anchorBefore].time;
        const t1 = targetFrames[anchorAfter].time;
        const flightSpan = t1 - t0;
        const steps = Math.max(2, anchorAfter - anchorBefore);

        if (flightSpan > 0.04) {
            const kin0 = computeR15Kinematics(targetFrames[anchorBefore].poses, massScale);
            const kin1 = computeR15Kinematics(targetFrames[anchorAfter].poses, massScale);

            // Compute 3-axis inertia tensors & pose-dependent projected aero areas along arc
            const tensors = [];
            const areas = [];
            let meanIxx = 0, meanIyy = 0, meanIzz = 0;
            let maxAuthoredLift = 0;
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

                const approxDir = k > anchorBefore
                    ? sub3(kKin.com, computeR15Kinematics(targetFrames[k - 1].poses, massScale).com)
                    : [0, 1, 0];
                areas.push(computeProjectedAreaM2(targetFrames[k].poses, approxDir, kKin));
            }
            const invN = 1 / Math.max(1, tensors.length);
            meanIxx *= invN;
            meanIyy *= invN;
            meanIzz *= invN;

            // Solve true gravity + quadratic aerodynamic drag trajectory (RK2 shooting method)
            const aeroArc = solveAeroArc(kin0.com, kin1.com, flightSpan, steps, areas, options, maxAuthoredLift);
            // Store true pre-touchdown downward velocity for Stage 2b kinetic-energy cushion
            const landVel = aeroArc.vels[aeroArc.vels.length - 1];
            targetFrames[anchorAfter].ballisticImpactVy = Math.max(0, -landVel[1]);

            // Build cumulative 3-axis angular momentum rate (L = I·ω per pitch/yaw/roll axis!)
            const cumAxisRates = [0];
            const origRootQuat = [];
            for (let k = anchorBefore; k <= anchorAfter; k++) {
                origRootQuat.push([...targetFrames[k].poses.LowerTorso.quaternion]);
            }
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

            // Apply aerodynamic arc, L=I·ω cadence, and mid-air counter-torque (cat-righting)
            for (let k = flightStart; k <= flightEnd; k++) {
                const rel = k - anchorBefore;
                const uF = clampNum((targetFrames[k].time - t0) / flightSpan, 0, 1);
                const env = Math.sin(uF * Math.PI);
                targetFrames[k].aeroVel = aeroArc.vels[rel] ?? [0, 0, 0];

                // 3-axis angular momentum cadence modulation
                if (options.conserveAngularMomentum && tensors.length >= 3 && totalRate > 1e-4) {
                    const tau = cumAxisRates[rel] / totalRate;
                    const tauPos = tau * (origRootQuat.length - 1);
                    const qLo = Math.floor(tauPos);
                    const qHi = Math.min(origRootQuat.length - 1, qLo + 1);
                    targetFrames[k].poses.LowerTorso.quaternion = slerpQuat(
                        origRootQuat[qLo],
                        origRootQuat[qHi],
                        tauPos - qLo
                    );
                }

                // Zero-angular-momentum limb coupling (mid-air kicks/slashes counter-twist torso!)
                if (aerialControl > 0.02 && k > flightStart && k < flightEnd) {
                    let netLimbAngImpulse = [0, 0, 0];
                    const Tcurr = tensors[rel] || { ixx: 6, iyy: 4, izz: 6 };
                    for (const { name, gain } of LIMB_COUPLE_PARTS) {
                        const qPrev = targetFrames[k - 1].poses[name].quaternion;
                        const qNow = targetFrames[k].poses[name].quaternion;
                        const dAng = angularErrorVector(qPrev, qNow);
                        const spec = R15_HIERARCHY[name];
                        const limbI = spec.mass * massScale * 0.14 * spec.inertiaFactor * gain;
                        netLimbAngImpulse = add3(netLimbAngImpulse, scale3(dAng, limbI));
                    }
                    const reaction = [
                        clampNum(-(netLimbAngImpulse[0] / Tcurr.ixx) * aerialControl * 0.48, -0.22, 0.22),
                        clampNum(-(netLimbAngImpulse[1] / Tcurr.iyy) * aerialControl * 0.56, -0.28, 0.28),
                        clampNum(-(netLimbAngImpulse[2] / Tcurr.izz) * aerialControl * 0.42, -0.2, 0.2),
                    ];
                    if (len3(reaction) > 0.004) {
                        targetFrames[k].poses.UpperTorso.quaternion = applyAngularVelocity(
                            targetFrames[k].poses.UpperTorso.quaternion,
                            scale3(reaction, env),
                            1
                        );
                    }
                }

                // Blend CoM onto the exact RK2 gravity+drag ballistic position
                const desiredCom = aeroArc.pts[rel];
                const curKin = computeR15Kinematics(targetFrames[k].poses, massScale);
                const diff = sub3(desiredCom, curKin.com);
                targetFrames[k].poses.LowerTorso.position[0] += clampNum(diff[0] * 0.72 * env, -1.2, 1.2);
                targetFrames[k].poses.LowerTorso.position[1] += clampNum(diff[1] * 0.88 * env, -0.8, 2.2);
                targetFrames[k].poses.LowerTorso.position[2] += clampNum(diff[2] * 0.72 * env, -1.2, 1.2);
            }
        }
        fIdx++;
    }

    // --- Stage 2: Sub-Stepped 240 Hz Mass-Scaled Spring-Damper + Aero Limb Drag Trail ---
    const subSteps = Math.max(4, Math.round(240 / fps));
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

    const runDynamicsPass = (record) => {
        const out = [];
        for (let i = 0; i < targetFrames.length; i++) {
            const curr = targetFrames[i];
            const next = targetFrames[Math.min(targetFrames.length - 1, i + 1)];
            const prev = targetFrames[Math.max(0, i - 1)];
            const estVel = curr.airborne && len3(curr.aeroVel) > 0.1
                ? curr.aeroVel
                : scale3(sub3(next.poses.LowerTorso.position, prev.poses.LowerTorso.position), 1 / Math.max(1e-4, frameDt * 2));
            const relFlow = sub3(estVel, wind);
            const flowSpeedMs = len3(relFlow) * STUD_TO_METER;
            const flowDragFactor = aeroEnabled && flowSpeedMs > 0.9
                ? clampNum(
                    (0.5 * options.airDensity * options.dragCoefficient * flowSpeedMs * flowSpeedMs) / Math.max(25, massKg),
                    0,
                    3.2
                )
                : 0;
            const flowBackDir = flowSpeedMs > 0.05 ? norm3(scale3(relFlow, -1)) : [0, 1, 0];

            for (let s = 0; s < subSteps; s++) {
                const alpha = s / subSteps;
                const tgtRoot = lerp3(curr.poses.LowerTorso.position, next.poses.LowerTorso.position, alpha);
                // Airborne root tracks ballistic RK2 trajectory crisply without smearing apex
                const rootK = curr.airborne
                    ? Math.max(360, options.secondaryStiffness * 2.1)
                    : options.secondaryStiffness * 1.45 * invMassSqrt;
                const rootC = Math.max(
                    options.secondaryDamping * 1.4,
                    2 * Math.sqrt(Math.max(1, rootK)) * (curr.airborne ? 0.92 : 0.74)
                );
                const rootAcc = sub3(scale3(sub3(tgtRoot, dynRootPos), rootK), scale3(dynRootVel, rootC));
                dynRootVel = add3(dynRootVel, scale3(rootAcc, subDt));
                const rSpeed = len3(dynRootVel);
                if (rSpeed > 38) dynRootVel = scale3(dynRootVel, 38 / rSpeed);
                dynRootPos = add3(dynRootPos, scale3(dynRootVel, subDt));

                for (const name of R15_PART_NAMES) {
                    if (name === "HumanoidRootPart") continue;
                    const spec = R15_HIERARCHY[name];
                    let tgtQ = slerpQuat(curr.poses[name].quaternion, next.poses[name].quaternion, alpha);

                    // Grounded-only anticipation wind-up (never push off thin air!)
                    if (!curr.airborne && options.anticipationAmount > 0.01 && i > 0 && i < targetFrames.length - 1) {
                        const lookAhead = angularErrorVector(prev.poses[name].quaternion, next.poses[name].quaternion);
                        const antScale = -options.anticipationAmount * 0.058 * spec.inertiaFactor * Math.sqrt(massScale);
                        if (len3(lookAhead) > 0.12) {
                            tgtQ = applyAngularVelocity(tgtQ, scale3(lookAhead, antScale), 1);
                        }
                    }

                    // Aerodynamic limb drag trail (distal bones lag behind airflow realistically)
                    if (flowDragFactor > 0.04 && DISTAL_AERO_PARTS.includes(name)) {
                        const trailDeg = clampNum(flowDragFactor * spec.dragAreaScale * (curr.airborne ? 4.2 : 1.6), 0, 14);
                        if (trailDeg > 0.3) {
                            const downLocal = [0, -1, 0];
                            const dragAxis = cross3(downLocal, flowBackDir);
                            if (len3(dragAxis) > 0.05) {
                                tgtQ = mulQuat(tgtQ, axisAngleQuat(dragAxis, (trailDeg * Math.PI) / 180));
                            }
                        }
                    }

                    const err = angularErrorVector(dynQuat[name], tgtQ);
                    // Scale rotational stiffness by mass so heavier characters carry authentic inertia
                    const k = (options.secondaryStiffness * spec.stiffnessScale * invMassSqrt) / spec.inertiaFactor;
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
                const frameMap = {};
                for (const name of R15_PART_NAMES) {
                    frameMap[name] = {
                        position: name === "LowerTorso"
                            ? [round3(dynRootPos[0]), round3(dynRootPos[1]), round3(dynRootPos[2])]
                            : [...curr.poses[name].position],
                        quaternion: [...dynQuat[name]],
                    };
                }
                out.push(frameMap);
            }
        }
        return out;
    };

    if (rawAnimation.loop) runDynamicsPass(false);
    const integratedPoses = runDynamicsPass(true);

    // --- Stage 2b: Multi-Frame Takeoff Anticipation + Kinetic-Energy Landing Cushion ---
    const landingCushion = clampNum(options.landingCushion ?? 0.78, 0, 1.3);
    if (integratedPoses.length >= 4) {
        // Smooth multi-frame takeoff crouch ramp (3–5 frames before every launch!)
        if (options.anticipationAmount > 0.04) {
            const rampFrames = Math.max(2, Math.min(6, Math.round(fps * 0.14)));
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
                        integratedPoses[idx].UpperTorso.quaternion = eulerDegToQuat(
                            [uDeg[0] - dip * 24, uDeg[1], uDeg[2]],
                            "XYZ"
                        );
                    }
                }
            }
        }

        // True kinetic-energy landing absorption (reads pre-damped ballistic impactVy!)
        if (landingCushion > 0.01) {
            let cushionOffset = 0;
            let cushionVel = 0;
            let pitchOffsetDeg = 0;
            for (let i = 1; i < integratedPoses.length; i++) {
                const wasAir = targetFrames[i - 1].airborne;
                const isAir = targetFrames[i].airborne;
                if (wasAir && !isAir) {
                    const kinPrev = computeR15Kinematics(integratedPoses[Math.max(0, i - 1)], massScale);
                    const kinNow = computeR15Kinematics(integratedPoses[i], massScale);
                    const dynVy = Math.max(0, -(kinNow.com[1] - kinPrev.com[1]) / Math.max(1e-4, frameDt));
                    const impactVy = Math.max(dynVy, targetFrames[i].ballisticImpactVy || 0);
                    if (impactVy > 0.7) {
                        // Impulse scales with sqrt(KE) = sqrt(m/m0) * v_y
                        const massImpulseGain = Math.sqrt(clampNum(massScale, 0.55, 2.0));
                        const impulse = clampNum(impactVy * 0.48 * landingCushion * massImpulseGain, 0.3, 5.8);
                        cushionVel -= impulse;
                        pitchOffsetDeg = Math.max(
                            pitchOffsetDeg,
                            clampNum(impactVy * 1.25 * landingCushion * massImpulseGain, 0, 18)
                        );
                    }
                }
                const cK = 148 * invMassSqrt;
                const cC = 2 * Math.sqrt(cK) * 0.86;
                const cAcc = -cK * cushionOffset - cC * cushionVel;
                cushionVel += cAcc * frameDt;
                cushionOffset = clampNum(cushionOffset + cushionVel * frameDt, -0.62, 0.08);
                pitchOffsetDeg *= Math.exp(-8.5 * frameDt);

                if (!isAir && Math.abs(cushionOffset) > 0.003) {
                    integratedPoses[i].LowerTorso.position[1] += cushionOffset;
                    const uDeg = quatToEulerDeg(integratedPoses[i].UpperTorso.quaternion);
                    integratedPoses[i].UpperTorso.quaternion = eulerDegToQuat(
                        [uDeg[0] + pitchOffsetDeg, uDeg[1], uDeg[2]],
                        "XYZ"
                    );
                    if (pitchOffsetDeg > 2) {
                        const flare = Math.min(18, pitchOffsetDeg * 0.95);
                        const la = quatToEulerDeg(integratedPoses[i].LeftUpperArm.quaternion);
                        const ra = quatToEulerDeg(integratedPoses[i].RightUpperArm.quaternion);
                        integratedPoses[i].LeftUpperArm.quaternion = eulerDegToQuat([la[0] + flare * 0.4, la[1], la[2] - flare], "XYZ");
                        integratedPoses[i].RightUpperArm.quaternion = eulerDegToQuat([ra[0] + flare * 0.4, ra[1], ra[2] + flare], "XYZ");
                    }
                }
            }
        }
    }

    // --- Stage 3: ZMP Balance + Counter-Torque + Coupled 2-Pass Foot Pin IK + Safe Floor Guard ---
    let floorPenetrationsPrevented = 0;
    let balanceDegSum = 0;
    let balanceSamples = 0;
    let leftAnchorXZ = null;
    let leftAnchorRawStartXZ = null;
    let rightAnchorXZ = null;
    let rightAnchorRawStartXZ = null;
    let prevBalShiftX = 0, prevBalShiftZ = 0;
    let prevBalLeanX = 0, prevBalLeanZ = 0;
    const footLockScale = clampNum(options.footLockStrength ?? 0.96, 0, 1);

    const buildPinEnvelope = (flagKey) => targetFrames.map((tf, idx) => {
        if (!tf[flagKey] || footLockScale <= 0.01) return 0;
        const prev1 = idx > 0 && targetFrames[idx - 1][flagKey];
        const next1 = idx + 1 < targetFrames.length && targetFrames[idx + 1][flagKey];
        if (!prev1 && !next1) return 0.85 * footLockScale;
        if (!prev1 || !next1) return 0.94 * footLockScale;
        return 1.0 * footLockScale;
    });
    const leftPinEnv = buildPinEnvelope("leftStrictPin");
    const rightPinEnv = buildPinEnvelope("rightStrictPin");
    const rawRecords = [];

    for (let i = 0; i < integratedPoses.length; i++) {
        const poses = integratedPoses[i];
        const meta = targetFrames[i];
        const kinPreStage3 = computeR15Kinematics(poses, massScale);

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
            if (rawDelta <= 1.35) return { target: anchorXZ, weight: envWeight };
            const excessFrac = clampNum((rawDelta - 1.35) / 0.75, 0, 1);
            const smoothExcess = excessFrac * excessFrac * (3 - 2 * excessFrac);
            return {
                target: [
                    anchorXZ[0] + (curRawSole[0] - rawStartXZ[0]) * smoothExcess,
                    anchorXZ[1] + (curRawSole[2] - rawStartXZ[1]) * smoothExcess,
                ],
                weight: envWeight * (1 - 0.5 * smoothExcess),
            };
        };

        const leftPin = options.pinFeetHorizontal && options.footIK && !meta.airborne
            ? computeTargetForPin(leftAnchorXZ, leftAnchorRawStartXZ, meta.leftRawSole, leftPinEnv[i])
            : null;
        const rightPin = options.pinFeetHorizontal && options.footIK && !meta.airborne
            ? computeTargetForPin(rightAnchorXZ, rightAnchorRawStartXZ, meta.rightRawSole, rightPinEnv[i])
            : null;

        // 3a. Temporally smoothed CoM / ZMP Balancing + Counter-Balance Arm Torque
        let tgtShiftX = 0, tgtShiftZ = 0, tgtLeanX = 0, tgtLeanZ = 0;
        if (options.autoBalanceCoM && !meta.airborne) {
            const hullPts = [];
            const addAnchoredCorners = (soleXZ, curSole, corners) => {
                const dxS = soleXZ[0] - curSole[0];
                const dzS = soleXZ[1] - curSole[2];
                for (const [cx, cz] of corners) hullPts.push([cx + dxS, cz + dzS]);
            };
            if (leftPin && leftPin.weight > 0.5) addAnchoredCorners(leftPin.target, kinPreStage3.leftFootSoleCenter, kinPreStage3.leftFootCornersXZ);
            else if (meta.leftStrictPin || kinPreStage3.leftFootMinY <= 0.25) hullPts.push(...kinPreStage3.leftFootCornersXZ);
            if (rightPin && rightPin.weight > 0.5) addAnchoredCorners(rightPin.target, kinPreStage3.rightFootSoleCenter, kinPreStage3.rightFootCornersXZ);
            else if (meta.rightStrictPin || kinPreStage3.rightFootMinY <= 0.25) hullPts.push(...kinPreStage3.rightFootCornersXZ);

            if (hullPts.length >= 3) {
                const poly = convexHullXZ(hullPts);
                const [cx, cz] = polygonCentroid(poly);
                const comXZ = [kinPreStage3.com[0], kinPreStage3.com[2]];
                if (!pointInConvexPolygon(comXZ, poly)) {
                    const dx = cx - comXZ[0];
                    const dz = cz - comXZ[1];
                    const dist = Math.hypot(dx, dz);
                    const pullFactor = clampNum(options.balanceStrength * 1.18, 0, 0.94);
                    const shift = Math.min(0.68, dist * pullFactor);
                    const dirLen = Math.max(1e-6, dist);
                    tgtShiftX = (dx / dirLen) * shift;
                    tgtShiftZ = (dz / dirLen) * shift;
                    tgtLeanZ = clampNum(-tgtShiftX * 19, -15, 15);
                    tgtLeanX = clampNum(tgtShiftZ * 19, -15, 15);
                }
            }
        }
        prevBalShiftX = prevBalShiftX * 0.6 + tgtShiftX * 0.4;
        prevBalShiftZ = prevBalShiftZ * 0.6 + tgtShiftZ * 0.4;
        prevBalLeanX = prevBalLeanX * 0.6 + tgtLeanX * 0.4;
        prevBalLeanZ = prevBalLeanZ * 0.6 + tgtLeanZ * 0.4;

        if (Math.hypot(prevBalShiftX, prevBalShiftZ) > 0.005 || Math.hypot(prevBalLeanX, prevBalLeanZ) > 0.15) {
            poses.LowerTorso.position[0] += prevBalShiftX;
            poses.LowerTorso.position[2] += prevBalShiftZ;
            const uDeg = quatToEulerDeg(poses.UpperTorso.quaternion);
            poses.UpperTorso.quaternion = eulerDegToQuat([uDeg[0] + prevBalLeanX, uDeg[1], uDeg[2] + prevBalLeanZ], "XYZ");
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

        // 3b. Coupled 2-Pass Analytical Foot Pin IK
        let framePinErr = 0;
        if (leftPin || rightPin) {
            for (let pass = 0; pass < (leftPin && rightPin ? 2 : 1); pass++) {
                const allowPull = pass === 0;
                if (leftPin) {
                    framePinErr = Math.max(framePinErr, solveWorldFootPinIK(poses, "Left", leftPin.target, 0, leftPin.weight, allowPull, massScale));
                }
                if (rightPin) {
                    framePinErr = Math.max(framePinErr, solveWorldFootPinIK(poses, "Right", rightPin.target, 0, rightPin.weight, allowPull, massScale));
                }
            }
        }

        // 3c. Non-destructive Anti-Floor-Clipping Guard (re-locks opposite foot if pelvis lifts)
        if (options.groundSnap) {
            let lifted = false;
            const kinG = computeR15Kinematics(poses, massScale);
            if (kinG.leftFootMinY < -0.002) {
                const pen = -kinG.leftFootMinY;
                if (leftPin && leftPin.weight > 0.65) {
                    solveWorldFootPinIK(poses, "Left", leftPin.target, pen + 0.002, leftPin.weight, false, massScale);
                } else if (options.footIK && !meta.airborne) {
                    solveLegLiftIK(poses, "Left", pen, massScale);
                }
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
                if (rightPin && rightPin.weight > 0.65) {
                    solveWorldFootPinIK(poses, "Right", rightPin.target, pen + 0.002, rightPin.weight, false, massScale);
                } else if (options.footIK && !meta.airborne) {
                    solveLegLiftIK(poses, "Right", pen, massScale);
                }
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

        // 3d. Inverted-Safe Vestibular Head Stabilization
        if (options.headStabilization > 0.01) {
            applyVestibularHeadStabilization(poses, options.headStabilization, meta.airborne, massScale);
        }

        const finalKin = computeR15Kinematics(poses, massScale);
        const leftF = !meta.airborne && finalKin.leftFootMinY <= 0.18;
        const rightF = !meta.airborne && finalKin.rightFootMinY <= 0.18;
        const leftH = meta.leftHandPinned || finalKin.leftHandPos[1] <= 0.25;
        const rightH = meta.rightHandPinned || finalKin.rightHandPos[1] <= 0.25;
        const grounded = leftF || rightF || leftH || rightH;
        const hullPts = [];
        if (leftF) hullPts.push(...finalKin.leftFootCornersXZ);
        if (rightF) hullPts.push(...finalKin.rightFootCornersXZ);
        if (leftH) hullPts.push([round3(finalKin.leftHandPos[0]), round3(finalKin.leftHandPos[2])]);
        if (rightH) hullPts.push([round3(finalKin.rightHandPos[0]), round3(finalKin.rightHandPos[2])]);
        const supportPolygon = hullPts.length >= 3 ? convexHullXZ(hullPts) : hullPts;
        rawRecords.push({
            time: meta.time,
            kin: finalKin,
            poses,
            supportPolygon,
            grounded,
            contacts: {
                LeftFoot: leftF,
                RightFoot: rightF,
                LeftHand: leftH,
                RightHand: rightH,
            },
            footPinErr: grounded ? framePinErr : 0,
        });
    }

    const comBalanceCorrectionAvgDeg = balanceSamples > 0 ? Math.round((balanceDegSum / balanceSamples) * 10) / 10 : 0;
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
    });

    // --- Stage 4: Bake into Roblox KeyframeSequence (preserving airborne/contact metadata!) ---
    const solvedKeyframes = integratedPoses.map((poses, idx) => {
        const kfPoses = [];
        for (const joint of R15_PART_NAMES) {
            const p = poses[joint];
            kfPoses.push({
                joint,
                position: [round3(p.position[0]), round3(p.position[1]), round3(p.position[2])],
                rotationDeg: quatToEulerDeg(p.quaternion),
                quaternion: p.quaternion,
                easingStyle: "Linear",
                easingDirection: "Out",
                weight: 1,
            });
        }
        return {
            time: targetFrames[idx].time,
            name: `Phys_${idx}`,
            airborne: targetFrames[idx].airborne,
            contacts: rawRecords[idx]?.contacts,
            poses: kfPoses,
        };
    });

    const cleanBaseName = rawAnimation.name.replace(/\s*\[Physics-Solved\]$/i, "").trim() || "Animation";
    const denseSolvedAnimation = {
        id: `phys-${Date.now()}`,
        name: cleanBaseName,
        duration: rawAnimation.duration,
        loop: rawAnimation.loop,
        priority: rawAnimation.priority,
        source: "AnimAi AutoPhysics V4 (Aero)",
        updatedAt: new Date().toISOString(),
        keyframes: solvedKeyframes,
    };

    const solvedAnimation = bakeMode === "reduced"
        ? reduceKeyframesCubicV2(denseSolvedAnimation)
        : denseSolvedAnimation;

    return { rawAnimation, solvedAnimation, physicsReport };
}
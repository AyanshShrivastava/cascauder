import { eulerDegToQuat, normalizeAnimation, normalizeQuat, quatAngleDeg, quatToEulerDeg, R15_PART_NAMES, sampleAnimationAtTime, slerpQuat, } from "./easing.js";
export const R15_HIERARCHY = {
    HumanoidRootPart: {
        name: "HumanoidRootPart",
        parent: null,
        restOffset: [0, 0, 0],
        comLocal: [0, 2.25, 0],
        mass: 2.0,
        inertiaFactor: 1,
        stiffnessScale: 1.5,
        dampingScale: 1.4,
    },
    LowerTorso: {
        name: "LowerTorso",
        parent: "HumanoidRootPart",
        restOffset: [0, 2.25, 0],
        comLocal: [0, 0, 0],
        mass: 11.0,
        inertiaFactor: 1.0,
        stiffnessScale: 1.25,
        dampingScale: 1.15,
    },
    UpperTorso: {
        name: "UpperTorso",
        parent: "LowerTorso",
        restOffset: [0, 0.2, 0],
        comLocal: [0, 0.6, 0],
        mass: 22.5,
        inertiaFactor: 1.15,
        stiffnessScale: 1.05,
        dampingScale: 1.0,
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
    },
};
export const DEFAULT_PHYSICS_OPTIONS = {
    gravity: 38.0,
    autoBalanceCoM: true,
    balanceStrength: 0.65,
    secondaryStiffness: 190,
    secondaryDamping: 16,
    anticipationAmount: 0.25,
    groundSnap: true,
    footIK: true,
    ballisticArcs: true,
    pinFeetHorizontal: true,
    conserveAngularMomentum: true,
    headStabilization: 0.6,
};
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
function clampNum(v, lo, hi) {
    return Math.max(lo, Math.min(hi, v));
}
function mat3ToQuat(xAxis, yAxis, zAxis) {
    const m00 = xAxis[0], m01 = yAxis[0], m02 = zAxis[0];
    const m10 = xAxis[1], m11 = yAxis[1], m12 = zAxis[1];
    const m20 = xAxis[2], m21 = yAxis[2], m22 = zAxis[2];
    const tr = m00 + m11 + m22;
    if (tr > 0) {
        const s = Math.sqrt(tr + 1.0) * 2;
        return normalizeQuat([
            (m21 - m12) / s,
            (m02 - m20) / s,
            (m10 - m01) / s,
            0.25 * s,
        ]);
    }
    if (m00 > m11 && m00 > m22) {
        const s = Math.sqrt(1.0 + m00 - m11 - m22) * 2;
        return normalizeQuat([
            0.25 * s,
            (m01 + m10) / s,
            (m02 + m20) / s,
            (m21 - m12) / s,
        ]);
    }
    if (m11 > m22) {
        const s = Math.sqrt(1.0 + m11 - m00 - m22) * 2;
        return normalizeQuat([
            (m01 + m10) / s,
            0.25 * s,
            (m12 + m21) / s,
            (m02 - m20) / s,
        ]);
    }
    const s = Math.sqrt(1.0 + m22 - m00 - m11) * 2;
    return normalizeQuat([
        (m02 + m20) / s,
        (m12 + m21) / s,
        0.25 * s,
        (m10 - m01) / s,
    ]);
}
function quatShortestArc(fromDir, toDir) {
    const f = norm3(fromDir);
    const t = norm3(toDir);
    const d = dot3(f, t);
    if (d > 0.99999)
        return [0, 0, 0, 1];
    if (d < -0.99999) {
        const ortho = Math.abs(f[0]) < 0.8 ? cross3([1, 0, 0], f) : cross3([0, 0, 1], f);
        const n = norm3(ortho);
        return [n[0], n[1], n[2], 0];
    }
    const c = cross3(f, t);
    return normalizeQuat([c[0], c[1], c[2], 1 + d]);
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
    const w = Math.max(-1, Math.min(1, nq[3]));
    const angle = 2 * Math.acos(w);
    const s = Math.sqrt(Math.max(0, 1 - w * w));
    if (s < 1e-6) {
        return { axis: [1, 0, 0], angle: 0 };
    }
    return { axis: [nq[0] / s, nq[1] / s, nq[2] / s], angle };
}
function angularErrorVector(current, target) {
    let tgt = target;
    const dot = current[0] * tgt[0] +
        current[1] * tgt[1] +
        current[2] * tgt[2] +
        current[3] * tgt[3];
    if (dot < 0) {
        tgt = [-tgt[0], -tgt[1], -tgt[2], -tgt[3]];
    }
    const errQuat = mulQuat(tgt, conjQuat(current));
    const { axis, angle } = quatToAxisAngle(errQuat);
    return scale3(axis, angle);
}
function applyAngularVelocity(q, omega, dt) {
    const mag = len3(omega);
    if (mag < 1e-8)
        return q;
    const dq = axisAngleQuat(scale3(omega, 1 / mag), mag * dt);
    return mulQuat(dq, q);
}
function round3(n) {
    return Math.round(n * 1000) / 1000;
}
const FOOT_CORNERS_LOCAL = [
    [-0.42, -0.21, -0.62],
    [0.42, -0.21, -0.62],
    [0.42, -0.21, 0.44],
    [-0.42, -0.21, 0.44],
];
export function computeR15Kinematics(poses) {
    const worldPos = {};
    const worldQuat = {};
    for (const name of R15_PART_NAMES) {
        const spec = R15_HIERARCHY[name];
        const local = poses[name] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
        const offset = add3(spec.restOffset, local.position);
        if (!spec.parent) {
            worldPos[name] = offset;
            worldQuat[name] = local.quaternion;
        }
        else {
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
        if (spec.mass <= 0)
            continue;
        const partComWorld = add3(worldPos[name], rotateVecByQuat(spec.comLocal, worldQuat[name]));
        comAccum = add3(comAccum, scale3(partComWorld, spec.mass));
        totalMass += spec.mass;
    }
    const com = scale3(comAccum, 1 / Math.max(1e-6, totalMass));
    const footInfo = (footName) => {
        const pos = worldPos[footName];
        const quat = worldQuat[footName];
        let minY = Infinity;
        const cornersXZ = [];
        for (const c of FOOT_CORNERS_LOCAL) {
            const w = add3(pos, rotateVecByQuat(c, quat));
            if (w[1] < minY)
                minY = w[1];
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
function convexHullXZ(points) {
    if (points.length <= 2)
        return points;
    const sorted = [...points].sort((a, b) => a[0] === b[0] ? a[1] - b[1] : a[0] - b[0]);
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
    if (poly.length === 0)
        return [0, 0];
    let sx = 0;
    let sz = 0;
    for (const [x, z] of poly) {
        sx += x;
        sz += z;
    }
    return [sx / poly.length, sz / poly.length];
}
function pointInConvexPolygon(pt, poly) {
    if (poly.length < 3)
        return false;
    let sign = 0;
    for (let i = 0; i < poly.length; i++) {
        const a = poly[i];
        const b = poly[(i + 1) % poly.length];
        const cross = (b[0] - a[0]) * (pt[1] - a[1]) - (b[1] - a[1]) * (pt[0] - a[0]);
        if (Math.abs(cross) < 1e-6)
            continue;
        const s = Math.sign(cross);
        if (sign === 0)
            sign = s;
        else if (s !== sign)
            return false;
    }
    return true;
}
/**
 * Analytical 2-bone leg IK adjusting hip & knee local rotations so ankle reaches target world height/point.
 */
function solveLegLiftIK(poses, side, deltaY) {
    if (deltaY <= 0.002)
        return false;
    const upperName = `${side}UpperLeg`;
    const lowerName = `${side}LowerLeg`;
    const footName = `${side}Foot`;
    const kin = computeR15Kinematics(poses);
    const hipPos = kin.worldPos[upperName];
    const anklePos = kin.worldPos[footName];
    const L1 = 0.96;
    const L2 = 0.88;
    const targetAnkle = [anklePos[0], anklePos[1] + deltaY, anklePos[2]];
    const toTarget = sub3(targetAnkle, hipPos);
    const dist = Math.max(0.2, Math.min(L1 + L2 - 0.01, len3(toTarget)));
    // Compute desired knee bend angle via Law of Cosines
    const cosKnee = Math.max(-0.98, Math.min(0.98, (L1 * L1 + L2 * L2 - dist * dist) / (2 * L1 * L2)));
    const kneeInterior = Math.acos(cosKnee);
    const kneeBendRad = -(Math.PI - kneeInterior); // Negative X bends shin backward naturally
    const cosHipLift = Math.max(-0.98, Math.min(0.98, (L1 * L1 + dist * dist - L2 * L2) / (2 * L1 * dist)));
    const hipForwardLift = Math.acos(cosHipLift);
    const curUpper = poses[upperName] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const curLower = poses[lowerName] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const curFoot = poses[footName] ?? { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    const curUpperDeg = quatToEulerDeg(curUpper.quaternion);
    const curLowerDeg = quatToEulerDeg(curLower.quaternion);
    const desiredLowerX = Math.min(-4, (kneeBendRad * 180) / Math.PI);
    const blendKnee = Math.max(Math.min(curLowerDeg[0], desiredLowerX), -115);
    const liftDeg = Math.min(55, (hipForwardLift * 180) / Math.PI * 0.75 + deltaY * 14);
    poses[upperName] = {
        position: curUpper.position,
        quaternion: eulerDegToQuat([curUpperDeg[0] + liftDeg, curUpperDeg[1], curUpperDeg[2]], "XYZ"),
    };
    poses[lowerName] = {
        position: curLower.position,
        quaternion: eulerDegToQuat([blendKnee, curLowerDeg[1], curLowerDeg[2]], "XYZ"),
    };
    // Keep foot level with floor
    const curFootDeg = quatToEulerDeg(curFoot.quaternion);
    poses[footName] = {
        position: curFoot.position,
        quaternion: eulerDegToQuat([-liftDeg * 0.25, curFootDeg[1], curFootDeg[2]], "XYZ"),
    };
    return true;
}
function computeMomentOfInertia(poses) {
    const kin = computeR15Kinematics(poses);
    let inertia = 0;
    for (const name of R15_PART_NAMES) {
        const spec = R15_HIERARCHY[name];
        if (spec.mass <= 0)
            continue;
        const partCom = add3(kin.worldPos[name], rotateVecByQuat(spec.comLocal, kin.worldQuat[name]));
        const d = sub3(partCom, kin.com);
        inertia += spec.mass * (dot3(d, d) + 0.08 * spec.inertiaFactor);
    }
    return Math.max(1e-3, inertia);
}
/**
 * Full 3D analytical 2-bone leg IK locking the foot sole to a world-space ground anchor (X, targetY, Z)
 * while keeping the knee pole natural and preventing hyperextension.
 */
function solveWorldFootPinIK(poses, side, targetSoleXZ, targetSoleY = 0, blendWeight = 1.0, pullPelvisForReach = true) {
    if (blendWeight <= 0.001)
        return 0;
    const upperName = `${side}UpperLeg`;
    const lowerName = `${side}LowerLeg`;
    const footName = `${side}Foot`;
    const L1 = 0.96;
    const L2 = 0.88;
    const maxD = L1 + L2 - 0.015;
    const minD = 0.3;
    let kin = computeR15Kinematics(poses);
    const curSole = side === "Left" ? kin.leftFootSoleCenter : kin.rightFootSoleCenter;
    const curFootWorldQuat = kin.worldQuat[footName];
    const qLowerTorsoWorld = kin.worldQuat.LowerTorso;
    // Flat-floor level foot orientation preserving current facing yaw around world Y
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
    // Pull pelvis gently if pinned target would exceed comfortable leg reach
    if (pullPelvisForReach) {
        const hipWorld0 = kin.worldPos[upperName];
        const diff0 = sub3(targetAnkleWorld, hipWorld0);
        const d0 = len3(diff0);
        if (d0 > maxD) {
            const excess = Math.min(0.45, d0 - maxD + 0.01);
            const pull = scale3(norm3(diff0), excess * 0.72 * blendWeight);
            poses.LowerTorso.position = [
                poses.LowerTorso.position[0] + pull[0],
                poses.LowerTorso.position[1] + pull[1],
                poses.LowerTorso.position[2] + pull[2],
            ];
            kin = computeR15Kinematics(poses);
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
    const kneeInterior = Math.acos(cosKnee);
    const kneeFlexRad = -(Math.PI - kneeInterior); // Negative X bends shin backward naturally
    const cosAlpha = clampNum((L1 * L1 + dist * dist - L2 * L2) / (2 * L1 * dist), -0.992, 0.992);
    const alphaHip = Math.acos(cosAlpha);
    // Knee pole hint in LowerTorso local space: forward (-Z) with slight anatomical splay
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
    if (len3(xAxisRaw) < 1e-4) {
        xAxisRaw = [1, 0, 0];
    }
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
    const afterKin = computeR15Kinematics(poses);
    const afterSole = side === "Left" ? afterKin.leftFootSoleCenter : afterKin.rightFootSoleCenter;
    return Math.hypot(afterSole[0] - targetSoleXZ[0], afterSole[2] - targetSoleXZ[1]);
}
/**
 * Vestibular-ocular head stabilization: counter-rotates Head pitch/roll toward level world up [0,1,0]
 * while preserving the character's authored head gaze yaw.
 */
function applyVestibularHeadStabilization(poses, strength) {
    if (strength <= 0.01)
        return;
    const kin = computeR15Kinematics(poses);
    const qUpperWorld = kin.worldQuat.UpperTorso;
    const qHeadLocal = poses.Head?.quaternion ?? [0, 0, 0, 1];
    const qHeadWorld = mulQuat(qUpperWorld, qHeadLocal);
    const headUp = rotateVecByQuat([0, 1, 0], qHeadWorld);
    const qLevel = quatShortestArc(headUp, [0, 1, 0]);
    const stabilizedWorld = slerpQuat(qHeadWorld, mulQuat(qLevel, qHeadWorld), clampNum(strength * 0.58, 0, 0.72));
    poses.Head = {
        position: poses.Head?.position ?? [0, 0, 0],
        quaternion: mulQuat(conjQuat(qUpperWorld), stabilizedWorld),
    };
}
/**
 * Smart multi-joint Douglas-Peucker keyframe reducer emitting Roblox CubicV2 keyframes.
 * Keeps all 16 R15 bone tracks per retained keyframe so Roblox Studio import remains complete.
 */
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
        for (const p of kf.poses)
            m[p.joint] = p;
        return m;
    });
    const keep = new Set([0, kfs.length - 1]);
    const markSegment = (startIdx, endIdx) => {
        if (endIdx - startIdx <= 1)
            return;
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
                if (!pA || !pB || !pM)
                    continue;
                const qInterp = slerpQuat(pA.quaternion, pB.quaternion, alpha);
                const angErr = quatAngleDeg(pM.quaternion, qInterp);
                const posInterp = lerp3(pA.position, pB.position, alpha);
                const posErrDeg = len3(sub3(pM.position, posInterp)) * 45;
                const e = Math.max(angErr, posErrDeg);
                if (e > frameErr)
                    frameErr = e;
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
function finalizePhysicsReport(params) {
    const { fps, bakeMode, options, frameDt, rawRecords, floorPenetrationsPrevented, comBalanceCorrectionAvgDeg } = params;
    let peakLinearSpeed = 0;
    let peakAngularSpeed = 0;
    let airborneFrames = 0;
    let groundedFrames = 0;
    let stableZmpGroundedFrames = 0;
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
    for (let i = 0; i < rawRecords.length; i++) {
        const f = rawRecords[i];
        const prev = rawRecords[Math.max(0, i - 1)];
        const next = rawRecords[Math.min(rawRecords.length - 1, i + 1)];
        const span = Math.max(1e-4, i === 0 || i === rawRecords.length - 1 ? frameDt : frameDt * 2);
        const vel = scale3(sub3(next.kin.com, prev.kin.com), 1 / span);
        const speed = len3(vel);
        if (speed > peakLinearSpeed)
            peakLinearSpeed = speed;
        if (!f.grounded)
            airborneFrames++;
        else
            groundedFrames++;
        const acc = rawRecords.length >= 3
            ? (() => {
                const k = Math.max(1, Math.min(rawRecords.length - 2, i));
                const velPrev = scale3(sub3(smoothCom[k], smoothCom[k - 1]), 1 / Math.max(1e-4, frameDt));
                const velNext = scale3(sub3(smoothCom[k + 1], smoothCom[k]), 1 / Math.max(1e-4, frameDt));
                const rawAcc = scale3(sub3(velNext, velPrev), 1 / Math.max(1e-4, frameDt));
                // Clamp discretization spikes at takeoff/landing contacts so ZMP stays physically bounded
                const maxAcc = options.gravity * 1.35;
                const aLen = len3(rawAcc);
                const clampedAcc = aLen > maxAcc ? scale3(rawAcc, maxAcc / aLen) : rawAcc;
                const smoothGain = i === 0 || i === rawRecords.length - 1 ? 0.5 : 0.72;
                return scale3(clampedAcc, smoothGain);
            })()
            : [0, 0, 0];
        const zmp = [
            round3(f.kin.com[0] - (f.kin.com[1] / Math.max(1, options.gravity)) * acc[0]),
            round3(f.kin.com[2] - (f.kin.com[1] / Math.max(1, options.gravity)) * acc[2]),
        ];
        const inSupportPolygon = f.grounded &&
            f.supportPolygon.length >= 3 &&
            pointInConvexPolygon(zmp, f.supportPolygon);
        if (f.grounded && inSupportPolygon) {
            stableZmpGroundedFrames++;
        }
        let footSlide = 0;
        if (i > 0) {
            for (const name of R15_PART_NAMES) {
                const ang = quatAngleDeg(prev.poses[name].quaternion, f.poses[name].quaternion);
                const degSec = ang / Math.max(1e-4, frameDt);
                if (degSec > peakAngularSpeed)
                    peakAngularSpeed = degSec;
            }
            if (prev.contacts.LeftFoot && f.contacts.LeftFoot) {
                const sL = Math.hypot(f.kin.leftFootSoleCenter[0] - prev.kin.leftFootSoleCenter[0], f.kin.leftFootSoleCenter[2] - prev.kin.leftFootSoleCenter[2]);
                if (sL > footSlide)
                    footSlide = sL;
            }
            if (prev.contacts.RightFoot && f.contacts.RightFoot) {
                const sR = Math.hypot(f.kin.rightFootSoleCenter[0] - prev.kin.rightFootSoleCenter[0], f.kin.rightFootSoleCenter[2] - prev.kin.rightFootSoleCenter[2]);
                if (sR > footSlide)
                    footSlide = sR;
            }
            if (prev.grounded && f.grounded) {
                slideValues.push(footSlide);
            }
        }
        const footSlideRounded = round3(footSlide);
        comTrajectory.push(f.kin.com);
        frames.push({
            time: f.time,
            com: f.kin.com,
            comVelocity: [round3(vel[0]), round3(vel[1]), round3(vel[2])],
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
    // ZMP stability is biomechanically defined over grounded stance frames (not airborne flight).
    const zmpStabilityPct = groundedFrames > 0
        ? Math.round((stableZmpGroundedFrames / groundedFrames) * 1000) / 10
        : null;
    return {
        solver: "Cascadeur-R15-ZMP-Verlet-v2",
        fps,
        bakeMode,
        groundY: 0,
        gravity: options.gravity,
        options,
        comTrajectory,
        supportPolygon: frames[0]?.supportPolygon ?? [],
        footSlideStuds: {
            maxStuds: maxFootSlideStuds,
            avgStuds: avgFootSlideStuds,
        },
        frames,
        momentum: {
            peakLinearSpeed: round3(peakLinearSpeed),
            peakAngularSpeed: Math.round(peakAngularSpeed * 10) / 10,
            airborneFrames,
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
function analyzeBlockingContacts(rawAnim) {
    return rawAnim.keyframes.map((kf) => {
        const poses = buildPoseMapAtTime(rawAnim, kf.time);
        const kin = computeR15Kinematics(poses);
        const explicitlyAirborne = kf.airborne === true;
        const anyExplicitFoot = kf.contacts?.LeftFoot !== undefined || kf.contacts?.RightFoot !== undefined;
        const leftFootAuto = !explicitlyAirborne && kin.leftFootMinY <= 0.26;
        const rightFootAuto = !explicitlyAirborne && kin.rightFootMinY <= 0.26;
        const leftFootPinned = kf.contacts?.LeftFoot !== undefined ? kf.contacts.LeftFoot : leftFootAuto;
        const rightFootPinned = kf.contacts?.RightFoot !== undefined ? kf.contacts.RightFoot : rightFootAuto;
        const leftHandPinned = Boolean(kf.contacts?.LeftHand);
        const rightHandPinned = Boolean(kf.contacts?.RightHand);
        const airborne = explicitlyAirborne ||
            (!anyExplicitFoot &&
                kin.leftFootMinY > 0.35 &&
                kin.rightFootMinY > 0.35);
        return {
            time: kf.time,
            airborne,
            leftFootPinned,
            rightFootPinned,
            leftHandPinned,
            rightHandPinned,
            com: kin.com,
            lowerTorsoPos: poses.LowerTorso.position,
        };
    });
}
/**
 * Pure physics diagnostics (CoM, ZMP, support polygon, contacts, foot slide, momentum) without modifying keyframes.
 */
export function analyzeAnimationPhysics(animation, fps = 30, optionsPartial) {
    const options = { ...DEFAULT_PHYSICS_OPTIONS, ...optionsPartial };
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
        const kin = computeR15Kinematics(map);
        const leftF = kin.leftFootMinY <= 0.18;
        const rightF = kin.rightFootMinY <= 0.18;
        const leftH = kin.leftHandPos[1] <= 0.28;
        const rightH = kin.rightHandPos[1] <= 0.28;
        const hullPts = [];
        if (leftF)
            hullPts.push(...kin.leftFootCornersXZ);
        if (rightF)
            hullPts.push(...kin.rightFootCornersXZ);
        if (leftH)
            hullPts.push([round3(kin.leftHandPos[0]), round3(kin.leftHandPos[2])]);
        if (rightH)
            hullPts.push([round3(kin.rightHandPos[0]), round3(kin.rightHandPos[2])]);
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
    });
}
/**
 * Real-World Physics Integration Solver V2:
 * Connects sparse basic R15 blocking poses via contiguous Ballistic Gravity arcs, airborne Angular Momentum Conservation (L=Iw),
 * Zero-Moment-Point CoM balancing, 240Hz quaternion spring-damper dynamics, world-target 2-bone Foot Pin IK,
 * vestibular head stabilization, and optional CubicV2 smart keyframe reduction.
 */
export function solvePhysicsAnimation(params) {
    const options = {
        ...DEFAULT_PHYSICS_OPTIONS,
        ...(params.physics ?? {}),
    };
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
    const contactsInfo = analyzeBlockingContacts(rawAnimation);
    const frameCount = Math.max(3, Math.round(rawAnimation.duration * fps) + 1);
    const frameDt = rawAnimation.duration / (frameCount - 1);
    // --- Stage 1: Sample Raw Targets + Identify Grounded Stances & Contiguous Airborne Flights ---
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
        const u = Math.max(0, Math.min(1, (t - kfA.time) / span));
        const intervalAirborne = options.ballisticArcs &&
            ((kfA.airborne && kfB.airborne) ||
                (kfA.airborne && u < 0.9) ||
                (kfB.airborne && u > 0.1));
        const kin = computeR15Kinematics(poses);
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
        });
    }
    // Stage 1b: Continuous Ballistic Parabola + Angular Momentum Conservation (L = I*w) per Airborne Span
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
        const anchorBefore = Math.max(0, flightStart - 1);
        const anchorAfter = Math.min(targetFrames.length - 1, flightEnd + 1);
        const t0 = targetFrames[anchorBefore].time;
        const t1 = targetFrames[anchorAfter].time;
        const flightSpan = t1 - t0;
        if (flightSpan > 0.04) {
            const kin0 = computeR15Kinematics(targetFrames[anchorBefore].poses);
            const kin1 = computeR15Kinematics(targetFrames[anchorAfter].poses);
            // Measure moment of inertia along the airborne arc for L = I * omega conservation
            const spanLen = anchorAfter - anchorBefore + 1;
            const inertias = [];
            let meanInertia = 0;
            for (let k = anchorBefore; k <= anchorAfter; k++) {
                const iner = computeMomentOfInertia(targetFrames[k].poses);
                inertias.push(iner);
                meanInertia += iner;
            }
            meanInertia /= Math.max(1, inertias.length);
            const cumRates = [0];
            if (options.conserveAngularMomentum && spanLen >= 3) {
                for (let idx = 1; idx < inertias.length; idx++) {
                    const avgRatio = clampNum(meanInertia / (0.5 * (inertias[idx - 1] + inertias[idx])), 0.58, 1.68);
                    cumRates.push(cumRates[idx - 1] + avgRatio);
                }
            }
            const origRootPos = [];
            const origRootQuat = [];
            for (let k = anchorBefore; k <= anchorAfter; k++) {
                origRootPos.push([...targetFrames[k].poses.LowerTorso.position]);
                origRootQuat.push([...targetFrames[k].poses.LowerTorso.quaternion]);
            }
            const totalRate = cumRates[cumRates.length - 1] || 1;
            // Measure already-authored apex lift so we don't double-add gravity on top of keyed jumps
            let maxAuthoredLift = 0;
            for (let k = flightStart; k <= flightEnd; k++) {
                const uF = clampNum((targetFrames[k].time - t0) / flightSpan, 0, 1);
                const linY = kin0.com[1] + (kin1.com[1] - kin0.com[1]) * uF;
                const kKin = computeR15Kinematics(targetFrames[k].poses);
                maxAuthoredLift = Math.max(maxAuthoredLift, kKin.com[1] - linY);
            }
            const physicalApex = Math.min(2.8, 0.5 * options.gravity * flightSpan * flightSpan * 0.25);
            const targetApex = Math.max(maxAuthoredLift, physicalApex * 0.88);
            const parabolaCoeff = 4 * targetApex;
            for (let k = flightStart; k <= flightEnd; k++) {
                const rel = k - anchorBefore;
                const uF = clampNum((targetFrames[k].time - t0) / flightSpan, 0, 1);
                // Conserve L = I * omega by modulating body rotation cadence through tucked/extended poses
                if (options.conserveAngularMomentum && spanLen >= 3 && totalRate > 1e-4) {
                    const tau = cumRates[rel] / totalRate;
                    const tauPos = tau * (origRootQuat.length - 1);
                    const qLo = Math.floor(tauPos);
                    const qHi = Math.min(origRootQuat.length - 1, qLo + 1);
                    const qFrac = tauPos - qLo;
                    targetFrames[k].poses.LowerTorso.quaternion = slerpQuat(origRootQuat[qLo], origRootQuat[qHi], qFrac);
                }
                // True parabolic projectile Y curve matching target apex without double-counting authored lift
                const linearComY = kin0.com[1] + (kin1.com[1] - kin0.com[1]) * uF;
                const env = Math.sin(uF * Math.PI); // Smooth zero-velocity blend at takeoff & landing
                const desiredComY = linearComY + parabolaCoeff * uF * (1 - uF);
                const linearComX = kin0.com[0] + (kin1.com[0] - kin0.com[0]) * uF;
                const linearComZ = kin0.com[2] + (kin1.com[2] - kin0.com[2]) * uF;
                const currentKin = computeR15Kinematics(targetFrames[k].poses);
                const yAdjust = (desiredComY - currentKin.com[1]) * env * 0.72;
                targetFrames[k].poses.LowerTorso.position[1] += clampNum(yAdjust, -0.45, 1.45);
                const xBlend = (linearComX - currentKin.com[0]) * 0.35 * env;
                const zBlend = (linearComZ - currentKin.com[2]) * 0.35 * env;
                targetFrames[k].poses.LowerTorso.position[0] += xBlend;
                targetFrames[k].poses.LowerTorso.position[2] += zBlend;
            }
        }
        fIdx++;
    }
    // --- Stage 2: Sub-Stepped 240 Hz Rigid-Body Quaternion Spring-Damper Dynamics ---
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
    const runDynamicsPass = (record) => {
        const out = [];
        for (let i = 0; i < targetFrames.length; i++) {
            const curr = targetFrames[i];
            const next = targetFrames[Math.min(targetFrames.length - 1, i + 1)];
            const prev = targetFrames[Math.max(0, i - 1)];
            for (let s = 0; s < subSteps; s++) {
                const alpha = s / subSteps;
                const tgtRoot = add3(scale3(curr.poses.LowerTorso.position, 1 - alpha), scale3(next.poses.LowerTorso.position, alpha));
                const rootK = options.secondaryStiffness * 1.45;
                const rootC = Math.max(options.secondaryDamping * 1.4, 2 * Math.sqrt(Math.max(1, rootK)) * 0.72);
                const rootAcc = sub3(scale3(sub3(tgtRoot, dynRootPos), rootK), scale3(dynRootVel, rootC));
                dynRootVel = add3(dynRootVel, scale3(rootAcc, subDt));
                const rSpeed = len3(dynRootVel);
                if (rSpeed > 28) dynRootVel = scale3(dynRootVel, 28 / rSpeed);
                dynRootPos = add3(dynRootPos, scale3(dynRootVel, subDt));
                for (const name of R15_PART_NAMES) {
                    if (name === "HumanoidRootPart")
                        continue;
                    const spec = R15_HIERARCHY[name];
                    let tgtQ = slerpQuat(curr.poses[name].quaternion, next.poses[name].quaternion, alpha);
                    if (options.anticipationAmount > 0.01 && i > 0 && i < targetFrames.length - 1) {
                        const lookAhead = angularErrorVector(prev.poses[name].quaternion, next.poses[name].quaternion);
                        const antScale = -options.anticipationAmount * 0.06 * spec.inertiaFactor;
                        if (len3(lookAhead) > 0.12) {
                            tgtQ = applyAngularVelocity(tgtQ, scale3(lookAhead, antScale), 1);
                        }
                    }
                    const err = angularErrorVector(dynQuat[name], tgtQ);
                    const k = (options.secondaryStiffness * spec.stiffnessScale) / spec.inertiaFactor;
                    // Enforce minimum damping ratio (zeta >= 0.62) so aggressive combat moods stay snappy without exploding
                    const c = Math.max(options.secondaryDamping * spec.dampingScale, 2 * Math.sqrt(Math.max(1, k)) * 0.62);
                    const angAcc = sub3(scale3(err, k), scale3(dynAngVel[name], c));
                    dynAngVel[name] = add3(dynAngVel[name], scale3(angAcc, subDt));
                    const wLen = len3(dynAngVel[name]);
                    if (wLen > 24) dynAngVel[name] = scale3(dynAngVel[name], 24 / wLen);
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
    if (rawAnimation.loop) {
        runDynamicsPass(false);
    }
    const integratedPoses = runDynamicsPass(true);
    // --- Stage 3: ZMP CoM Balance + Zero-Slide 2-Bone Leg IK + Ground Clamp + Head Stabilization ---
    let floorPenetrationsPrevented = 0;
    let balanceDegSum = 0;
    let balanceSamples = 0;
    let leftAnchorXZ = null;
    let leftAnchorRawStartXZ = null;
    let rightAnchorXZ = null;
    let rightAnchorRawStartXZ = null;
    let prevBalShiftX = 0;
    let prevBalShiftZ = 0;
    let prevBalLeanX = 0;
    let prevBalLeanZ = 0;
    // Smooth 2-frame contact entry/exit envelopes so foot-pin IK never snaps knees on touchdown/liftoff
    const buildPinEnvelope = (flagKey) => targetFrames.map((tf, idx) => {
        if (!tf[flagKey]) return 0;
        const prev1 = idx > 0 && targetFrames[idx - 1][flagKey];
        const next1 = idx + 1 < targetFrames.length && targetFrames[idx + 1][flagKey];
        if (!prev1 && !next1) return 0.75;
        if (!prev1 || !next1) return 0.9;
        return 1.0;
    });
    const leftPinEnv = buildPinEnvelope("leftStrictPin");
    const rightPinEnv = buildPinEnvelope("rightStrictPin");
    const rawRecords = [];
    for (let i = 0; i < integratedPoses.length; i++) {
        const poses = integratedPoses[i];
        const meta = targetFrames[i];
        // Capture continuous stance plant anchors BEFORE CoM pelvis shift so feet don't skate with ZMP shift
        const kinPreStage3 = computeR15Kinematics(poses);
        if (meta.leftStrictPin) {
            if (!leftAnchorXZ || !leftAnchorRawStartXZ) {
                leftAnchorXZ = [kinPreStage3.leftFootSoleCenter[0], kinPreStage3.leftFootSoleCenter[2]];
                leftAnchorRawStartXZ = [meta.leftRawSole[0], meta.leftRawSole[2]];
            }
        }
        else {
            leftAnchorXZ = null;
            leftAnchorRawStartXZ = null;
        }
        if (meta.rightStrictPin) {
            if (!rightAnchorXZ || !rightAnchorRawStartXZ) {
                rightAnchorXZ = [kinPreStage3.rightFootSoleCenter[0], kinPreStage3.rightFootSoleCenter[2]];
                rightAnchorRawStartXZ = [meta.rightRawSole[0], meta.rightRawSole[2]];
            }
        }
        else {
            rightAnchorXZ = null;
            rightAnchorRawStartXZ = null;
        }
        const computeTargetForPin = (anchorXZ, rawStartXZ, curRawSole, envWeight) => {
            if (!anchorXZ || !rawStartXZ || envWeight <= 0.01)
                return null;
            const rawDelta = Math.hypot(curRawSole[0] - rawStartXZ[0], curRawSole[2] - rawStartXZ[1]);
            if (rawDelta <= 1.15) {
                return { target: anchorXZ, weight: envWeight };
            }
            const excessFrac = clampNum((rawDelta - 1.15) / 0.7, 0, 1);
            const smoothExcess = excessFrac * excessFrac * (3 - 2 * excessFrac);
            const weight = envWeight * (1 - 0.65 * smoothExcess);
            return {
                target: [
                    anchorXZ[0] + (curRawSole[0] - rawStartXZ[0]) * smoothExcess,
                    anchorXZ[1] + (curRawSole[2] - rawStartXZ[1]) * smoothExcess,
                ],
                weight,
            };
        };
        const leftPin = options.pinFeetHorizontal && options.footIK && !meta.airborne
            ? computeTargetForPin(leftAnchorXZ, leftAnchorRawStartXZ, meta.leftRawSole, leftPinEnv[i])
            : null;
        const rightPin = options.pinFeetHorizontal && options.footIK && !meta.airborne
            ? computeTargetForPin(rightAnchorXZ, rightAnchorRawStartXZ, meta.rightRawSole, rightPinEnv[i])
            : null;
        // 3a. Temporally smoothed CoM / ZMP Balancing using true planted foot anchors when pinned
        let tgtShiftX = 0;
        let tgtShiftZ = 0;
        let tgtLeanX = 0;
        let tgtLeanZ = 0;
        if (options.autoBalanceCoM && !meta.airborne) {
            const hullPts = [];
            const addAnchoredCorners = (soleXZ, curSole, corners) => {
                const dxS = soleXZ[0] - curSole[0];
                const dzS = soleXZ[1] - curSole[2];
                for (const [cx, cz] of corners) {
                    hullPts.push([cx + dxS, cz + dzS]);
                }
            };
            if (leftPin && leftPin.weight > 0.5) {
                addAnchoredCorners(leftPin.target, kinPreStage3.leftFootSoleCenter, kinPreStage3.leftFootCornersXZ);
            }
            else if (meta.leftStrictPin || kinPreStage3.leftFootMinY <= 0.25) {
                hullPts.push(...kinPreStage3.leftFootCornersXZ);
            }
            if (rightPin && rightPin.weight > 0.5) {
                addAnchoredCorners(rightPin.target, kinPreStage3.rightFootSoleCenter, kinPreStage3.rightFootCornersXZ);
            }
            else if (meta.rightStrictPin || kinPreStage3.rightFootMinY <= 0.25) {
                hullPts.push(...kinPreStage3.rightFootCornersXZ);
            }
            if (hullPts.length >= 3) {
                const poly = convexHullXZ(hullPts);
                const [cx, cz] = polygonCentroid(poly);
                const comXZ = [kinPreStage3.com[0], kinPreStage3.com[2]];
                if (!pointInConvexPolygon(comXZ, poly)) {
                    const dx = cx - comXZ[0];
                    const dz = cz - comXZ[1];
                    const dist = Math.hypot(dx, dz);
                    const pullFactor = clampNum(options.balanceStrength * 1.15, 0, 0.92);
                    const shift = Math.min(0.65, dist * pullFactor);
                    const dirLen = Math.max(1e-6, dist);
                    tgtShiftX = (dx / dirLen) * shift;
                    tgtShiftZ = (dz / dirLen) * shift;
                    tgtLeanZ = clampNum(-tgtShiftX * 18, -14, 14);
                    tgtLeanX = clampNum(tgtShiftZ * 18, -14, 14);
                }
            }
        }
        prevBalShiftX = prevBalShiftX * 0.62 + tgtShiftX * 0.38;
        prevBalShiftZ = prevBalShiftZ * 0.62 + tgtShiftZ * 0.38;
        prevBalLeanX = prevBalLeanX * 0.62 + tgtLeanX * 0.38;
        prevBalLeanZ = prevBalLeanZ * 0.62 + tgtLeanZ * 0.38;
        if (Math.hypot(prevBalShiftX, prevBalShiftZ) > 0.005 || Math.hypot(prevBalLeanX, prevBalLeanZ) > 0.15) {
            poses.LowerTorso.position[0] += prevBalShiftX;
            poses.LowerTorso.position[2] += prevBalShiftZ;
            const uDeg = quatToEulerDeg(poses.UpperTorso.quaternion);
            poses.UpperTorso.quaternion = eulerDegToQuat([uDeg[0] + prevBalLeanX, uDeg[1], uDeg[2] + prevBalLeanZ], "XYZ");
            balanceDegSum += Math.hypot(prevBalLeanX, prevBalLeanZ);
            balanceSamples++;
        }
        // 3b. World-Target 2-Bone Analytical Foot Pin IK eliminating horizontal foot sliding during planted stances
        let framePinErr = 0;
        if (leftPin || rightPin) {
            if (leftPin) {
                framePinErr = Math.max(framePinErr, solveWorldFootPinIK(poses, "Left", leftPin.target, 0, leftPin.weight, true));
            }
            if (rightPin) {
                framePinErr = Math.max(framePinErr, solveWorldFootPinIK(poses, "Right", rightPin.target, 0, rightPin.weight, true));
            }
            // Second refinement pass on Left after Right pelvis reach pull
            if (leftPin && rightPin) {
                framePinErr = Math.max(framePinErr, solveWorldFootPinIK(poses, "Left", leftPin.target, 0, leftPin.weight, false));
            }
        }
        // 3c. Solid Floor Ground Contact & Anti-Floor-Clipping Guard (preserve pinned feet XZ!)
        if (options.groundSnap) {
            const kinGround = computeR15Kinematics(poses);
            if (kinGround.leftFootMinY < -0.002) {
                const pen = -kinGround.leftFootMinY;
                if (leftPin && leftPin.weight > 0.75) {
                    solveWorldFootPinIK(poses, "Left", leftPin.target, pen + 0.002, leftPin.weight, false);
                }
                else if (options.footIK && !meta.airborne) {
                    solveLegLiftIK(poses, "Left", pen);
                }
                const recheck = computeR15Kinematics(poses);
                if (recheck.leftFootMinY < -0.001) {
                    poses.LowerTorso.position[1] += -recheck.leftFootMinY + 0.002;
                }
                floorPenetrationsPrevented++;
            }
            const kinGroundR = computeR15Kinematics(poses);
            if (kinGroundR.rightFootMinY < -0.002) {
                const pen = -kinGroundR.rightFootMinY;
                if (rightPin && rightPin.weight > 0.75) {
                    solveWorldFootPinIK(poses, "Right", rightPin.target, pen + 0.002, rightPin.weight, false);
                }
                else if (options.footIK && !meta.airborne) {
                    solveLegLiftIK(poses, "Right", pen);
                }
                const recheck = computeR15Kinematics(poses);
                if (recheck.rightFootMinY < -0.001) {
                    poses.LowerTorso.position[1] += -recheck.rightFootMinY + 0.002;
                }
                floorPenetrationsPrevented++;
            }
        }
        // 3d. Vestibular Head Stabilization
        if (options.headStabilization > 0.01) {
            applyVestibularHeadStabilization(poses, options.headStabilization);
        }
        const finalKin = computeR15Kinematics(poses);
        const leftF = !meta.airborne && finalKin.leftFootMinY <= 0.18;
        const rightF = !meta.airborne && finalKin.rightFootMinY <= 0.18;
        const leftH = meta.leftHandPinned || finalKin.leftHandPos[1] <= 0.25;
        const rightH = meta.rightHandPinned || finalKin.rightHandPos[1] <= 0.25;
        const grounded = leftF || rightF || leftH || rightH;
        const hullPts = [];
        if (leftF)
            hullPts.push(...finalKin.leftFootCornersXZ);
        if (rightF)
            hullPts.push(...finalKin.rightFootCornersXZ);
        if (leftH)
            hullPts.push([round3(finalKin.leftHandPos[0]), round3(finalKin.leftHandPos[2])]);
        if (rightH)
            hullPts.push([round3(finalKin.rightHandPos[0]), round3(finalKin.rightHandPos[2])]);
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
    });
    // --- Stage 4: Bake Physics Frames into Exact Roblox KeyframeSequence (Dense or Smart CubicV2) ---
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
        source: "Cascadeur R15 Physics Solver V2",
        updatedAt: new Date().toISOString(),
        keyframes: solvedKeyframes,
    };
    const solvedAnimation = bakeMode === "reduced"
        ? reduceKeyframesCubicV2(denseSolvedAnimation)
        : denseSolvedAnimation;
    return { rawAnimation, solvedAnimation, physicsReport };
}
//# sourceMappingURL=physics-solver.js.map
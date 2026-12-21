const DEG2RAD = Math.PI / 180;
const RAD2DEG = 180 / Math.PI;
export const R15_PART_NAMES = [
    "HumanoidRootPart",
    "LowerTorso",
    "UpperTorso",
    "Head",
    "LeftUpperArm",
    "LeftLowerArm",
    "LeftHand",
    "RightUpperArm",
    "RightLowerArm",
    "RightHand",
    "LeftUpperLeg",
    "LeftLowerLeg",
    "LeftFoot",
    "RightUpperLeg",
    "RightLowerLeg",
    "RightFoot",
];
const JOINT_TO_PART_ALIAS = {
    root: "LowerTorso",
    waist: "UpperTorso",
    neck: "Head",
    leftshoulder: "LeftUpperArm",
    leftelbow: "LeftLowerArm",
    leftwrist: "LeftHand",
    rightshoulder: "RightUpperArm",
    rightelbow: "RightLowerArm",
    rightwrist: "RightHand",
    lefthip: "LeftUpperLeg",
    leftknee: "LeftLowerLeg",
    leftankle: "LeftFoot",
    righthip: "RightUpperLeg",
    rightknee: "RightLowerLeg",
    rightankle: "RightFoot",
};
const CANONICAL_PART_LOOKUP = Object.fromEntries(R15_PART_NAMES.map((p) => [p.toLowerCase(), p]));
export function normalizeJointName(raw) {
    const key = raw.trim().toLowerCase().replace(/[\s_-]+/g, "");
    return CANONICAL_PART_LOOKUP[key] ?? JOINT_TO_PART_ALIAS[key] ?? raw.trim();
}
export function eulerDegToQuat(deg, order = "XYZ") {
    const x = deg[0] * DEG2RAD * 0.5;
    const y = deg[1] * DEG2RAD * 0.5;
    const z = deg[2] * DEG2RAD * 0.5;
    const c1 = Math.cos(x);
    const c2 = Math.cos(y);
    const c3 = Math.cos(z);
    const s1 = Math.sin(x);
    const s2 = Math.sin(y);
    const s3 = Math.sin(z);
    if (order === "YXZ") {
        return normalizeQuat([
            s1 * c2 * c3 + c1 * s2 * s3,
            c1 * s2 * c3 - s1 * c2 * s3,
            c1 * c2 * s3 - s1 * s2 * c3,
            c1 * c2 * c3 + s1 * s2 * s3,
        ]);
    }
    // XYZ intrinsic (matches Roblox CFrame.Angles(rx, ry, rz))
    return normalizeQuat([
        s1 * c2 * c3 + c1 * s2 * s3,
        c1 * s2 * c3 - s1 * c2 * s3,
        c1 * c2 * s3 + s1 * s2 * c3,
        c1 * c2 * c3 - s1 * s2 * s3,
    ]);
}
export function quatToEulerDeg(q, order = "XYZ") {
    const [x, y, z, w] = normalizeQuat(q);
    const m11 = 1 - 2 * (y * y + z * z);
    const m12 = 2 * (x * y - z * w);
    const m13 = 2 * (x * z + y * w);
    const m21 = 2 * (x * y + z * w);
    const m22 = 1 - 2 * (x * x + z * z);
    const m23 = 2 * (y * z - x * w);
    const m31 = 2 * (x * z - y * w);
    const m32 = 2 * (y * z + x * w);
    const m33 = 1 - 2 * (x * x + y * y);

    let rx = 0;
    let ry = 0;
    let rz = 0;
    if (order === "YXZ") {
        const clamped = Math.max(-1, Math.min(1, -m23));
        rx = Math.asin(clamped);
        if (Math.abs(clamped) < 0.9999999) {
            ry = Math.atan2(m13, m33);
            rz = Math.atan2(m21, m22);
        } else {
            ry = Math.atan2(-m31, m11);
            rz = 0;
        }
    } else {
        const clamped = Math.max(-1, Math.min(1, m13));
        ry = Math.asin(clamped);
        if (Math.abs(clamped) < 0.9999999) {
            rx = Math.atan2(-m23, m33);
            rz = Math.atan2(-m12, m11);
        } else {
            rx = Math.atan2(m32, m22);
            rz = 0;
        }
    }
    return [
        Math.round(rx * RAD2DEG * 100) / 100,
        Math.round(ry * RAD2DEG * 100) / 100,
        Math.round(rz * RAD2DEG * 100) / 100,
    ];
}

export function quatToContinuousEulerDeg(q, prevEuler = null) {
    const rawXYZ = quatToEulerDeg(q, "XYZ");
    const rawYXZ = quatToEulerDeg(q, "YXZ");
    if (!prevEuler) {
        return Math.abs(rawYXZ[1]) > Math.abs(rawXYZ[1]) ? rawYXZ : rawXYZ;
    }
    const unwrap = (raw) => {
        const out = [raw[0], raw[1], raw[2]];
        for (let i = 0; i < 3; i++) {
            const p = prevEuler[i] ?? 0;
            let diff = out[i] - p;
            while (diff > 180) {
                out[i] -= 360;
                diff -= 360;
            }
            while (diff < -180) {
                out[i] += 360;
                diff += 360;
            }
        }
        return out;
    };
    const candXYZ = unwrap(rawXYZ);
    const candYXZ = unwrap(rawYXZ);
    const distSqXYZ =
        (candXYZ[0] - prevEuler[0]) ** 2 +
        (candXYZ[1] - prevEuler[1]) ** 2 +
        (candXYZ[2] - prevEuler[2]) ** 2;
    const distSqYXZ =
        (candYXZ[0] - prevEuler[0]) ** 2 +
        (candYXZ[1] - prevEuler[1]) ** 2 +
        (candYXZ[2] - prevEuler[2]) ** 2;
    const best = distSqYXZ <= distSqXYZ ? candYXZ : candXYZ;
    return [
        Math.round(best[0] * 100) / 100,
        Math.round(best[1] * 100) / 100,
        Math.round(best[2] * 100) / 100,
    ];
}
export function normalizeQuat(q) {
    const len = Math.hypot(q[0], q[1], q[2], q[3]);
    if (len < 1e-12)
        return [0, 0, 0, 1];
    return [q[0] / len, q[1] / len, q[2] / len, q[3] / len];
}
export function slerpQuat(a, b, t) {
    const qa = normalizeQuat(a);
    let qb = normalizeQuat(b);
    let dot = qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3];
    if (dot < 0) {
        qb = [-qb[0], -qb[1], -qb[2], -qb[3]];
        dot = -dot;
    }
    if (dot > 0.9995) {
        return normalizeQuat([
            qa[0] + (qb[0] - qa[0]) * t,
            qa[1] + (qb[1] - qa[1]) * t,
            qa[2] + (qb[2] - qa[2]) * t,
            qa[3] + (qb[3] - qa[3]) * t,
        ]);
    }
    const theta0 = Math.acos(Math.max(-1, Math.min(1, dot)));
    const sin0 = Math.sin(theta0);
    const theta = theta0 * t;
    const s0 = Math.sin(theta0 - theta) / sin0;
    const s1 = Math.sin(theta) / sin0;
    return normalizeQuat([
        qa[0] * s0 + qb[0] * s1,
        qa[1] * s0 + qb[1] * s1,
        qa[2] * s0 + qb[2] * s1,
        qa[3] * s0 + qb[3] * s1,
    ]);
}
export function quatAngleDeg(a, b) {
    const qa = normalizeQuat(a);
    const qb = normalizeQuat(b);
    const dot = Math.min(1, Math.abs(qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3]));
    return 2 * Math.acos(dot) * RAD2DEG;
}
function easeInByStyle(t, style) {
    switch (style) {
        case "Linear":
            return t;
        case "Constant":
            return t >= 1 ? 1 : 0;
        case "Sine":
            return 1 - Math.cos((t * Math.PI) / 2);
        case "Quad":
            return t * t;
        case "Cubic":
        case "CubicV2":
            return t * t * t;
        case "Quart":
            return t * t * t * t;
        case "Quint":
            return t * t * t * t * t;
        case "Exponential":
            return t === 0 ? 0 : Math.pow(2, 10 * t - 10);
        case "Circular":
            return 1 - Math.sqrt(Math.max(0, 1 - t * t));
        case "Back": {
            const c1 = 1.70158;
            const c3 = c1 + 1;
            return c3 * t * t * t - c1 * t * t;
        }
        case "Elastic": {
            if (t === 0 || t === 1)
                return t;
            const c4 = (2 * Math.PI) / 3;
            return -Math.pow(2, 10 * t - 10) * Math.sin((t * 10 - 10.75) * c4);
        }
        case "Bounce":
            return 1 - bounceOut(1 - t);
    }
}
function bounceOut(t) {
    const n1 = 7.5625;
    const d1 = 2.75;
    if (t < 1 / d1) {
        return n1 * t * t;
    }
    else if (t < 2 / d1) {
        const u = t - 1.5 / d1;
        return n1 * u * u + 0.75;
    }
    else if (t < 2.5 / d1) {
        const u = t - 2.25 / d1;
        return n1 * u * u + 0.9375;
    }
    else {
        const u = t - 2.625 / d1;
        return n1 * u * u + 0.984375;
    }
}
function easeOutByStyle(t, style) {
    if (style === "Linear")
        return t;
    if (style === "Constant")
        return t >= 1 ? 1 : 0;
    if (style === "Bounce")
        return bounceOut(t);
    return 1 - easeInByStyle(1 - t, style);
}
/**
 * Evaluates Roblox Pose.EasingStyle + Pose.EasingDirection over alpha in [0, 1].
 * Preserves the well-known Roblox legacy `PoseEasingStyle.Cubic` In/Out direction reversal.
 */
export function evalRobloxEasing(alpha, style = "Linear", direction = "Out") {
    const t = Math.max(0, Math.min(1, alpha));
    if (style === "Linear")
        return t;
    if (style === "Constant")
        return t >= 1 ? 1 : 0;
    let effectiveDir = direction;
    if (style === "Cubic") {
        if (direction === "In")
            effectiveDir = "Out";
        else if (direction === "Out")
            effectiveDir = "In";
    }
    if (effectiveDir === "In") {
        return easeInByStyle(t, style);
    }
    if (effectiveDir === "Out") {
        return easeOutByStyle(t, style);
    }
    // InOut
    if (t < 0.5) {
        return 0.5 * easeInByStyle(t * 2, style);
    }
    return 0.5 + 0.5 * easeOutByStyle((t - 0.5) * 2, style);
}
export function normalizePose(input) {
    const joint = normalizeJointName(input.joint);
    const position = input.position
        ? [input.position[0], input.position[1], input.position[2]]
        : [0, 0, 0];
    let quaternion;
    let rotationDeg;
    if (input.quaternion) {
        quaternion = normalizeQuat(input.quaternion);
        rotationDeg = quatToEulerDeg(quaternion);
    }
    else if (input.rotationRad) {
        const deg = [
            input.rotationRad[0] * RAD2DEG,
            input.rotationRad[1] * RAD2DEG,
            input.rotationRad[2] * RAD2DEG,
        ];
        quaternion = eulerDegToQuat(deg, input.eulerOrder ?? "XYZ");
        rotationDeg = deg;
    }
    else {
        const deg = input.rotationDeg
            ? [input.rotationDeg[0], input.rotationDeg[1], input.rotationDeg[2]]
            : [0, 0, 0];
        quaternion = eulerDegToQuat(deg, input.eulerOrder ?? "XYZ");
        rotationDeg = deg;
    }
    return {
        joint,
        position,
        rotationDeg,
        quaternion,
        easingStyle: input.easingStyle ?? "Linear",
        easingDirection: input.easingDirection ?? "Out",
        weight: input.weight ?? 1,
    };
}
export function normalizeAnimation(params) {
    const sortedKeyframes = [...params.keyframes]
        .sort((a, b) => a.time - b.time)
        .map((kf, idx) => ({
        time: Math.round(kf.time * 10000) / 10000,
        name: kf.name?.trim() || `KF_${idx}`,
        ...(kf.contacts ? { contacts: kf.contacts } : {}),
        ...(kf.airborne !== undefined ? { airborne: kf.airborne } : {}),
        ...(kf.teleport === true ? { teleport: true } : {}),
        poses: kf.poses
            .map((p) => normalizePose(p))
            .filter((p) => p.weight > 0),
    }));
    const maxKfTime = sortedKeyframes.length > 0
        ? sortedKeyframes[sortedKeyframes.length - 1].time
        : 1;
    const duration = Math.max(0.05, params.duration ?? (maxKfTime > 0 ? maxKfTime : 1));
    return {
        id: params.id,
        name: params.name.trim(),
        duration,
        loop: params.loop ?? true,
        priority: params.priority ?? "Action",
        source: params.source ?? "studio",
        updatedAt: params.updatedAt ?? new Date().toISOString(),
        keyframes: sortedKeyframes,
    };
}
const TRACK_CACHE = new WeakMap();

function getCompiledTracks(animation) {
    let tracks = TRACK_CACHE.get(animation);
    if (tracks) return tracks;
    tracks = new Map();
    const kfs = animation.keyframes || [];
    for (let i = 0; i < kfs.length; i++) {
        const kf = kfs[i];
        const poses = kf.poses || [];
        for (let j = 0; j < poses.length; j++) {
            const rawPose = poses[j];
            const pose = (rawPose && Array.isArray(rawPose.quaternion) && Array.isArray(rawPose.position))
                ? rawPose
                : normalizePose(rawPose);
            if (pose.weight <= 0) continue;
            let track = tracks.get(pose.joint);
            if (!track) {
                track = [];
                tracks.set(pose.joint, track);
            }
            track.push({ time: kf.time, name: kf.name, teleport: kf.teleport === true, pose });
        }
    }
    TRACK_CACHE.set(animation, tracks);
    return tracks;
}

export function sampleSinglePass(animation, wrappedTime) {
    const tracks = getCompiledTracks(animation);
    const out = {};
    for (const [joint, track] of tracks.entries()) {
        const n = track.length;
        if (n === 0) continue;
        if (n === 1 || wrappedTime <= track[0].time) {
            const first = track[0];
            out[joint] = {
                joint,
                position: [...first.pose.position],
                rotationDeg: [...first.pose.rotationDeg],
                quaternion: [...first.pose.quaternion],
                activeSegment: null,
            };
            continue;
        }
        const last = track[n - 1];
        if (wrappedTime >= last.time) {
            out[joint] = {
                joint,
                position: [...last.pose.position],
                rotationDeg: [...last.pose.rotationDeg],
                quaternion: [...last.pose.quaternion],
                activeSegment: null,
            };
            continue;
        }
        // Binary search O(log n)
        let lo = 0;
        let hi = n - 2;
        while (lo <= hi) {
            const mid = (lo + hi) >> 1;
            if (track[mid + 1].time < wrappedTime) lo = mid + 1;
            else if (track[mid].time > wrappedTime) hi = mid - 1;
            else { lo = mid; break; }
        }
        const prev = track[lo];
        const next = track[lo + 1];
        if (next.teleport && wrappedTime < next.time - 1e-6) {
            out[joint] = {
                joint,
                position: [...prev.pose.position],
                rotationDeg: prev.pose.rotationDeg ? [...prev.pose.rotationDeg] : null,
                quaternion: [...prev.pose.quaternion],
                activeSegment: null,
            };
            continue;
        }
        if (next.teleport) {
            out[joint] = {
                joint,
                position: [...next.pose.position],
                rotationDeg: next.pose.rotationDeg ? [...next.pose.rotationDeg] : null,
                quaternion: [...next.pose.quaternion],
                activeSegment: null,
            };
            continue;
        }
        const span = Math.max(1e-6, next.time - prev.time);
        const rawAlpha = Math.max(0, Math.min(1, (wrappedTime - prev.time) / span));
        const easedAlpha = prev.pose.easingStyle === "Linear"
            ? rawAlpha
            : evalRobloxEasing(rawAlpha, prev.pose.easingStyle, prev.pose.easingDirection);
        let pos;
        const pPrev = lo > 0 && !track[lo].teleport ? track[lo - 1].pose.position : prev.pose.position;
        const pNext = lo + 2 < n && !track[lo + 2].teleport ? track[lo + 2].pose.position : next.pose.position;
        if (prev.pose.easingStyle === "Linear" && lo > 0 && lo + 2 < n && span <= 0.05 && n >= 16) {
            // Smooth Catmull-Rom spline on dense tracks for fluid ultra-slow-motion (0.1x/0.25x) arcs without sparse blocking overshoot
            const t = easedAlpha;
            const t2 = t * t;
            const t3 = t2 * t;
            const p0 = pPrev;
            const p1 = prev.pose.position;
            const p2 = next.pose.position;
            const p3 = pNext;
            pos = [
                round3(0.5 * ((2 * p1[0]) + (-p0[0] + p2[0]) * t + (2 * p0[0] - 5 * p1[0] + 4 * p2[0] - p3[0]) * t2 + (-p0[0] + 3 * p1[0] - 3 * p2[0] + p3[0]) * t3)),
                round3(0.5 * ((2 * p1[1]) + (-p0[1] + p2[1]) * t + (2 * p0[1] - 5 * p1[1] + 4 * p2[1] - p3[1]) * t2 + (-p0[1] + 3 * p1[1] - 3 * p2[1] + p3[1]) * t3)),
                round3(0.5 * ((2 * p1[2]) + (-p0[2] + p2[2]) * t + (2 * p0[2] - 5 * p1[2] + 4 * p2[2] - p3[2]) * t2 + (-p0[2] + 3 * p1[2] - 3 * p2[2] + p3[2]) * t3)),
            ];
        } else {
            pos = [
                round3(prev.pose.position[0] + (next.pose.position[0] - prev.pose.position[0]) * easedAlpha),
                round3(prev.pose.position[1] + (next.pose.position[1] - prev.pose.position[1]) * easedAlpha),
                round3(prev.pose.position[2] + (next.pose.position[2] - prev.pose.position[2]) * easedAlpha),
            ];
        }
        const quat = slerpQuat(prev.pose.quaternion, next.pose.quaternion, easedAlpha);
        out[joint] = {
            joint,
            position: pos,
            rotationDeg: null, // Computed lazily when requested
            quaternion: quat,
            activeSegment: null,
        };
    }
    return out;
}

/**
 * High-speed sampling path for the real-time 60fps Three.js loop.
 * Uses WeakMap track cache + binary search and skips unnecessary Euler & finite-difference work.
 */
export function samplePoseFast(animation, timestamp) {
    const wrappedTime = wrapTimestamp(timestamp, animation.duration, animation.loop);
    return {
        timestamp: Math.round(timestamp * 10000) / 10000,
        wrappedTime,
        joints: sampleSinglePass(animation, wrappedTime),
    };
}

export function wrapTimestamp(timestamp, duration, loop) {
    if (!Number.isFinite(duration) || duration <= 0)
        return 0;
    if (loop) {
        const mod = ((timestamp % duration) + duration) % duration;
        return Math.round(mod * 10000) / 10000;
    }
    return Math.max(0, Math.min(duration, Math.round(timestamp * 10000) / 10000));
}

export function sampleAnimationAtTime(animation, timestamp) {
    const wrappedTime = wrapTimestamp(timestamp, animation.duration, animation.loop);
    const center = sampleSinglePass(animation, wrappedTime);
    const dt = Math.min(0.016, animation.duration * 0.05);
    const tBefore = wrapTimestamp(wrappedTime - dt, animation.duration, animation.loop);
    const tAfter = wrapTimestamp(wrappedTime + dt, animation.duration, animation.loop);
    const before = sampleSinglePass(animation, tBefore);
    const after = sampleSinglePass(animation, tAfter);
    const elapsed = Math.max(1e-4, dt * 2);
    const joints = {};
    for (const [jointName, pose] of Object.entries(center)) {
        const qA = before[jointName]?.quaternion ?? pose.quaternion;
        const qB = after[jointName]?.quaternion ?? pose.quaternion;
        const angVel = Math.round((quatAngleDeg(qA, qB) / elapsed) * 10) / 10;
        joints[jointName] = {
            ...pose,
            rotationDeg: pose.rotationDeg ?? quatToEulerDeg(pose.quaternion),
            angularVelocityDegPerSec: angVel,
        };
    }
    const activeKeyframeTimes = animation.keyframes
        .filter((k) => Math.abs(k.time - wrappedTime) <= 0.025)
        .map((k) => k.time);
    return {
        timestamp: Math.round(timestamp * 10000) / 10000,
        wrappedTime,
        joints,
        activeKeyframeTimes,
    };
}
function round3(n) {
    return Math.round(n * 1000) / 1000;
}
function round4(n) {
    return Math.round(n * 10000) / 10000;
}
//# sourceMappingURL=easing.js.map
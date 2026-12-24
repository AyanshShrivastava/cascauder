import type {
  EasingDirection,
  EasingStyle,
  JointSampleDetail,
  KeyframeInput,
  NormalizedKeyframe,
  NormalizedPose,
  PoseInput,
  SampledFrameData,
  SyncedAnimation,
} from "../types.js";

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
] as const;

const JOINT_TO_PART_ALIAS: Record<string, string> = {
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

const CANONICAL_PART_LOOKUP: Record<string, string> = Object.fromEntries(
  R15_PART_NAMES.map((p) => [p.toLowerCase(), p])
);

export function normalizeJointName(raw: string): string {
  const key = raw.trim().toLowerCase().replace(/[\s_-]+/g, "");
  return CANONICAL_PART_LOOKUP[key] ?? JOINT_TO_PART_ALIAS[key] ?? raw.trim();
}

export function eulerDegToQuat(
  deg: [number, number, number],
  order: "XYZ" | "YXZ" = "XYZ"
): [number, number, number, number] {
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

export function quatToEulerDeg(
  q: [number, number, number, number]
): [number, number, number] {
  const [x, y, z, w] = normalizeQuat(q);
  // Extract XYZ Euler matching Three.js Matrix4 / Roblox CFrame:ToEulerAnglesXYZ()
  const m11 = 1 - 2 * (y * y + z * z);
  const m12 = 2 * (x * y - z * w);
  const m13 = 2 * (x * z + y * w);
  const m22 = 1 - 2 * (x * x + z * z);
  const m23 = 2 * (y * z - x * w);
  const m32 = 2 * (y * z + x * w);
  const m33 = 1 - 2 * (x * x + y * y);

  const clamped = Math.max(-1, Math.min(1, m13));
  const ry = Math.asin(clamped);
  let rx = 0;
  let rz = 0;
  if (Math.abs(clamped) < 0.9999999) {
    rx = Math.atan2(-m23, m33);
    rz = Math.atan2(-m12, m11);
  } else {
    rx = Math.atan2(m32, m22);
    rz = 0;
  }
  return [
    Math.round(rx * RAD2DEG * 100) / 100,
    Math.round(ry * RAD2DEG * 100) / 100,
    Math.round(rz * RAD2DEG * 100) / 100,
  ];
}

export function quatToContinuousEulerDeg(
  q: [number, number, number, number],
  prevEuler?: [number, number, number] | null
): [number, number, number] {
  const raw = quatToEulerDeg(q);
  if (!prevEuler) return raw;
  const out: [number, number, number] = [raw[0], raw[1], raw[2]];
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
  return [
    Math.round(out[0] * 100) / 100,
    Math.round(out[1] * 100) / 100,
    Math.round(out[2] * 100) / 100,
  ];
}

export function normalizeQuat(
  q: [number, number, number, number]
): [number, number, number, number] {
  const len = Math.hypot(q[0], q[1], q[2], q[3]);
  if (len < 1e-12) return [0, 0, 0, 1];
  return [q[0] / len, q[1] / len, q[2] / len, q[3] / len];
}

export function slerpQuat(
  a: [number, number, number, number],
  b: [number, number, number, number],
  t: number
): [number, number, number, number] {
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

export function quatAngleDeg(
  a: [number, number, number, number],
  b: [number, number, number, number]
): number {
  const qa = normalizeQuat(a);
  const qb = normalizeQuat(b);
  const dot = Math.min(
    1,
    Math.abs(qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3])
  );
  return 2 * Math.acos(dot) * RAD2DEG;
}

function easeInByStyle(t: number, style: EasingStyle): number {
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
      if (t === 0 || t === 1) return t;
      const c4 = (2 * Math.PI) / 3;
      return -Math.pow(2, 10 * t - 10) * Math.sin((t * 10 - 10.75) * c4);
    }
    case "Bounce":
      return 1 - bounceOut(1 - t);
  }
}

function bounceOut(t: number): number {
  const n1 = 7.5625;
  const d1 = 2.75;
  if (t < 1 / d1) {
    return n1 * t * t;
  } else if (t < 2 / d1) {
    const u = t - 1.5 / d1;
    return n1 * u * u + 0.75;
  } else if (t < 2.5 / d1) {
    const u = t - 2.25 / d1;
    return n1 * u * u + 0.9375;
  } else {
    const u = t - 2.625 / d1;
    return n1 * u * u + 0.984375;
  }
}

function easeOutByStyle(t: number, style: EasingStyle): number {
  if (style === "Linear") return t;
  if (style === "Constant") return t >= 1 ? 1 : 0;
  if (style === "Bounce") return bounceOut(t);
  return 1 - easeInByStyle(1 - t, style);
}

/**
 * Evaluates Roblox Pose.EasingStyle + Pose.EasingDirection over alpha in [0, 1].
 * Preserves the well-known Roblox legacy `PoseEasingStyle.Cubic` In/Out direction reversal.
 */
export function evalRobloxEasing(
  alpha: number,
  style: EasingStyle = "Linear",
  direction: EasingDirection = "Out"
): number {
  const t = Math.max(0, Math.min(1, alpha));
  if (style === "Linear") return t;
  if (style === "Constant") return t >= 1 ? 1 : 0;

  let effectiveDir: EasingDirection = direction;
  if (style === "Cubic") {
    if (direction === "In") effectiveDir = "Out";
    else if (direction === "Out") effectiveDir = "In";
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

export function normalizePose(input: PoseInput): NormalizedPose {
  const joint = normalizeJointName(input.joint);
  const position: [number, number, number] = input.position
    ? [input.position[0], input.position[1], input.position[2]]
    : [0, 0, 0];

  let quaternion: [number, number, number, number];
  let rotationDeg: [number, number, number];

  if (input.quaternion) {
    const q: [number, number, number, number] = [
      input.quaternion[0],
      input.quaternion[1],
      input.quaternion[2],
      input.quaternion[3],
    ];
    quaternion = normalizeQuat(q);
    rotationDeg = quatToEulerDeg(quaternion);
  } else if (input.rotationRad) {
    const deg: [number, number, number] = [
      input.rotationRad[0] * RAD2DEG,
      input.rotationRad[1] * RAD2DEG,
      input.rotationRad[2] * RAD2DEG,
    ];
    quaternion = eulerDegToQuat(deg, input.eulerOrder ?? "XYZ");
    rotationDeg = deg;
  } else {
    const deg: [number, number, number] = input.rotationDeg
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

export function normalizeAnimation(params: {
  id: string;
  name: string;
  duration?: number;
  loop?: boolean;
  priority?: string;
  source?: string;
  keyframes: KeyframeInput[];
  updatedAt?: string;
}): SyncedAnimation {
  const sortedKeyframes: NormalizedKeyframe[] = [...params.keyframes]
    .sort((a, b) => a.time - b.time)
    .map((kf, idx) => ({
      time: Math.round(kf.time * 10000) / 10000,
      name: kf.name?.trim() || `KF_${idx}`,
      ...(kf.contacts ? { contacts: kf.contacts } : {}),
      ...(kf.airborne !== undefined ? { airborne: kf.airborne } : {}),
      poses: kf.poses
        .map((p) => normalizePose(p))
        .filter((p) => p.weight > 0),
    }));

  const maxKfTime =
    sortedKeyframes.length > 0
      ? sortedKeyframes[sortedKeyframes.length - 1].time
      : 1;
  const duration = Math.max(
    0.05,
    params.duration ?? (maxKfTime > 0 ? maxKfTime : 1)
  );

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

export function sampleSinglePass(
  animation: SyncedAnimation,
  wrappedTime: number
): Record<string, Omit<JointSampleDetail, "angularVelocityDegPerSec">> {
  const tracks = new Map<
    string,
    Array<{ time: number; name: string; pose: NormalizedPose }>
  >();

  for (const kf of animation.keyframes) {
    for (const pose of kf.poses) {
      if (pose.weight <= 0) continue;
      let track = tracks.get(pose.joint);
      if (!track) {
        track = [];
        tracks.set(pose.joint, track);
      }
      track.push({ time: kf.time, name: kf.name, pose });
    }
  }

  const out: Record<string, Omit<JointSampleDetail, "angularVelocityDegPerSec">> = {};

  for (const [joint, track] of tracks.entries()) {
    if (track.length === 0) continue;

    if (track.length === 1 || wrappedTime <= track[0].time) {
      const first = track[0];
      out[joint] = {
        joint,
        position: [...first.pose.position] as [number, number, number],
        rotationDeg: [...first.pose.rotationDeg] as [number, number, number],
        quaternion: [...first.pose.quaternion] as [number, number, number, number],
        activeSegment: null,
      };
      continue;
    }

    const last = track[track.length - 1];
    if (wrappedTime >= last.time) {
      out[joint] = {
        joint,
        position: [...last.pose.position] as [number, number, number],
        rotationDeg: [...last.pose.rotationDeg] as [number, number, number],
        quaternion: [...last.pose.quaternion] as [number, number, number, number],
        activeSegment: null,
      };
      continue;
    }

    let prevIdx = 0;
    for (let i = 0; i < track.length - 1; i++) {
      if (track[i].time <= wrappedTime && track[i + 1].time >= wrappedTime) {
        prevIdx = i;
        break;
      }
    }

    const prev = track[prevIdx];
    const next = track[prevIdx + 1];
    const span = Math.max(1e-6, next.time - prev.time);
    const rawAlpha = Math.max(0, Math.min(1, (wrappedTime - prev.time) / span));
    const easedAlpha = evalRobloxEasing(
      rawAlpha,
      prev.pose.easingStyle,
      prev.pose.easingDirection
    );

    const pos: [number, number, number] = [
      round3(prev.pose.position[0] + (next.pose.position[0] - prev.pose.position[0]) * easedAlpha),
      round3(prev.pose.position[1] + (next.pose.position[1] - prev.pose.position[1]) * easedAlpha),
      round3(prev.pose.position[2] + (next.pose.position[2] - prev.pose.position[2]) * easedAlpha),
    ];

    const quat = slerpQuat(prev.pose.quaternion, next.pose.quaternion, easedAlpha);
    const deg = quatToEulerDeg(quat);

    out[joint] = {
      joint,
      position: pos,
      rotationDeg: deg,
      quaternion: quat,
      activeSegment: {
        prevKeyframeTime: prev.time,
        prevKeyframeName: prev.name,
        nextKeyframeTime: next.time,
        nextKeyframeName: next.name,
        rawAlpha: round4(rawAlpha),
        easedAlpha: round4(easedAlpha),
        easingStyle: prev.pose.easingStyle,
        easingDirection: prev.pose.easingDirection,
        startRotationDeg: [...prev.pose.rotationDeg] as [number, number, number],
        endRotationDeg: [...next.pose.rotationDeg] as [number, number, number],
        ...(prev.pose.easingStyle === "Cubic"
          ? {
              quirkNote:
                "Legacy PoseEasingStyle.Cubic swaps In/Out direction relative to CubicV2 in Roblox.",
            }
          : {}),
      },
    };
  }

  return out;
}

export function wrapTimestamp(
  timestamp: number,
  duration: number,
  loop: boolean
): number {
  if (duration <= 0) return 0;
  if (loop) {
    const mod = ((timestamp % duration) + duration) % duration;
    return Math.round(mod * 10000) / 10000;
  }
  return Math.max(0, Math.min(duration, Math.round(timestamp * 10000) / 10000));
}

export function sampleAnimationAtTime(
  animation: SyncedAnimation,
  timestamp: number
): SampledFrameData {
  const wrappedTime = wrapTimestamp(
    timestamp,
    animation.duration,
    animation.loop
  );
  const center = sampleSinglePass(animation, wrappedTime);

  const dt = Math.min(0.016, animation.duration * 0.05);
  const tBefore = wrapTimestamp(
    wrappedTime - dt,
    animation.duration,
    animation.loop
  );
  const tAfter = wrapTimestamp(
    wrappedTime + dt,
    animation.duration,
    animation.loop
  );
  const before = sampleSinglePass(animation, tBefore);
  const after = sampleSinglePass(animation, tAfter);
  const elapsed = Math.max(1e-4, dt * 2);

  const joints: Record<string, JointSampleDetail> = {};
  for (const [jointName, pose] of Object.entries(center)) {
    const qA = before[jointName]?.quaternion ?? pose.quaternion;
    const qB = after[jointName]?.quaternion ?? pose.quaternion;
    const angVel = Math.round((quatAngleDeg(qA, qB) / elapsed) * 10) / 10;
    joints[jointName] = {
      ...pose,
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

function round3(n: number): number {
  return Math.round(n * 1000) / 1000;
}

function round4(n: number): number {
  return Math.round(n * 10000) / 10000;
}

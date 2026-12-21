/**
 * AnimAi — Spec-Compliant Binary & ASCII FBX 7.4 Skeletal Animation Exporter
 * --------------------------------------------------------------------------
 * Exports a 16-bone Roblox R15 skeletal animation (baked from the
 * Cascadeur physics solver) in true scale (1 stud = 28 cm / 0.28 m) to:
 *   1. Binary FBX 7.4 (`generateFbxBinary` / `generateFbx`) — accepted directly
 *      by Blender (`io_scene_fbx`), Roblox Studio, Unity, Unreal Engine, Maya,
 *      and Three.js `FBXLoader`.
 *   2. ASCII FBX 7.4 (`generateFbxAscii`) — human-readable text representation
 *      sharing identical hierarchy, scale, axis, timing, and teleport data.
 *
 * NOTE: Exports an animation-only skeleton (`AnimAiExportType: AnimationOnlySkeleton`).
 * No skinned character mesh (`Geometry` / `Deformer`) is emitted.
 *
 * Zero external dependencies — runs 100% client-side in the browser and Node.js.
 */

import { R15_HIERARCHY, STUD_TO_METER } from "./physics-solver.js";
import {
  R15_PART_NAMES,
  eulerDegToQuat,
  quatAngleDeg,
  quatToContinuousEulerDeg,
  sampleSinglePass,
} from "./easing.js";

// Standard FBX internal time unit: 46,186,158,000 ticks per second
export const FBX_TICKS_PER_SECOND = 46186158000n;
// Standard FBX UnitScaleFactor = 1 means 1.0 FBX scene unit = 1 cm.
// 1 Roblox stud = 0.28 m = 28 cm.
export const STUD_TO_CM = Math.round(STUD_TO_METER * 100);

const FBX_TIME_MODE_BY_FPS = {
  120: 1,
  100: 2,
  60: 3,
  50: 4,
  48: 5,
  30: 6,
  96: 12,
  72: 13,
  24: 11,
};

const INTERP_CUBIC = 4;
const INTERP_CONSTANT = 2;

const FBX_BINARY_HEADER_MAGIC = "Kaydara FBX Binary  \x00\x1a\x00";
const FBX_FOOT_ID = new Uint8Array([
  0xfa, 0xbc, 0xab, 0x09, 0xd0, 0xc8, 0xd4, 0x66,
  0xb1, 0x76, 0xfb, 0x83, 0x1c, 0xf7, 0x26, 0x7e,
]);
const FBX_FOOTER_TAIL = new Uint8Array([
  0xf8, 0x5a, 0x8c, 0x6a, 0xde, 0xf5, 0xd9, 0x7e,
  0xec, 0xe9, 0x0c, 0xe3, 0x75, 0x8f, 0x29, 0x0b,
]);

function toFbxTicksBigInt(seconds) {
  const scaled = Math.round(Math.max(0, seconds) * Number(FBX_TICKS_PER_SECOND));
  return BigInt(scaled);
}

function fmt(num, digits = 5) {
  const n = Number(num);
  if (!Number.isFinite(n) || Math.abs(n) < 1e-6) return "0";
  return Number(n.toFixed(digits)).toString();
}

function safeName(raw) {
  return (
    String(raw || "AnimAi_Animation")
      .replace(/["\\\r\n:]/g, " ")
      .trim()
      .slice(0, 64) || "AnimAi_Animation"
  );
}

function validateAndExtractAnimation(animation, options = {}) {
  if (options.includeMesh === true) {
    throw new Error(
      "Skinned mesh export is not supported: AnimAi exports an AnimationOnlySkeleton FBX."
    );
  }
  if (!animation || typeof animation !== "object") {
    throw new Error("FBX export failed: animation object is missing.");
  }
  const keyframes = Array.isArray(animation.keyframes) ? animation.keyframes : null;
  if (!keyframes || keyframes.length === 0) {
    throw new Error("FBX export failed: animation contains no keyframes.");
  }

  const fpsNum = Number(options.fps ?? animation.fps ?? 30);
  if (!Number.isFinite(fpsNum) || fpsNum <= 0) {
    throw new Error("FBX export failed: FPS must be a positive finite number.");
  }
  const fps = Math.max(12, Math.min(240, Math.round(fpsNum)));

  const durationNum = Number(animation.duration);
  if (!Number.isFinite(durationNum) || durationNum <= 0) {
    throw new Error("FBX export failed: animation duration must be a positive finite number.");
  }

  let hasAnyJointPose = false;
  let prevT = -Infinity;
  for (let i = 0; i < keyframes.length; i++) {
    const kf = keyframes[i];
    const t = Number(kf?.time);
    if (!Number.isFinite(t) || t < 0) {
      throw new Error(`FBX export failed: keyframe ${i} has invalid time (${kf?.time}).`);
    }
    if (t < prevT - 1e-6) {
      throw new Error(
        `FBX export failed: keyframes must be sorted chronologically (frame ${i} t=${t} < ${prevT}).`
      );
    }
    prevT = t;

    const poses = Array.isArray(kf?.poses) ? kf.poses : [];
    if (poses.length > 0) hasAnyJointPose = true;
    for (let j = 0; j < poses.length; j++) {
      const p = poses[j];
      if (p?.position) {
        for (let k = 0; k < 3; k++) {
          if (!Number.isFinite(Number(p.position[k]))) {
            throw new Error(
              `FBX export failed: non-finite position on frame ${i} (${p.joint || "joint"}).`
            );
          }
        }
      }
      if (p?.rotationDeg) {
        for (let k = 0; k < 3; k++) {
          if (!Number.isFinite(Number(p.rotationDeg[k]))) {
            throw new Error(
              `FBX export failed: non-finite rotationDeg on frame ${i} (${p.joint || "joint"}).`
            );
          }
        }
      }
      if (p?.quaternion) {
        let sq = 0;
        for (let k = 0; k < 4; k++) {
          const v = Number(p.quaternion[k]);
          if (!Number.isFinite(v)) {
            throw new Error(
              `FBX export failed: non-finite quaternion on frame ${i} (${p.joint || "joint"}).`
            );
          }
          sq += v * v;
        }
        if (sq < 1e-8) {
          throw new Error(
            `FBX export failed: degenerate zero quaternion on frame ${i} (${p.joint || "joint"}).`
          );
        }
      }
    }
  }

  if (!hasAnyJointPose) {
    throw new Error("FBX export failed: keyframes contain no joint pose data.");
  }

  return { fps, duration: durationNum, keyframes };
}

function buildFbxSceneData(animation, options = {}) {
  const { fps, duration, keyframes } = validateAndExtractAnimation(animation, options);
  const animName = safeName(options.name || animation.name || "AnimAi_Animation");

  let nextId = 100000000;
  const uid = () => ++nextId;

  const now = new Date();
  const timestamp = `${now.getUTCFullYear()}-${String(now.getUTCMonth() + 1).padStart(2, "0")}-${String(
    now.getUTCDate()
  ).padStart(2, "0")} ${String(now.getUTCHours()).padStart(2, "0")}:${String(
    now.getUTCMinutes()
  ).padStart(2, "0")}:${String(now.getUTCSeconds()).padStart(2, "0")}:000`;

  const stopTimeTicks = toFbxTicksBigInt(duration);
  const rootSceneId = 0;

  const fbxTimeMode = FBX_TIME_MODE_BY_FPS[fps] ?? 14; // 14 = CustomFrameRate
  const customFrameRate = fps;

  // 16 R15 bone models + nodeAttributes
  const boneMeta = [];
  const boneByName = {};
  for (const jointName of R15_PART_NAMES) {
    const spec = R15_HIERARCHY[jointName];
    const restStuds = spec?.restOffset ?? [0, 0, 0];
    const restOffsetCm = [
      restStuds[0] * STUD_TO_CM,
      restStuds[1] * STUD_TO_CM,
      restStuds[2] * STUD_TO_CM,
    ];
    const meta = {
      name: jointName,
      parent: spec?.parent ?? null,
      restOffsetStuds: restStuds,
      restOffsetCm,
      modelId: uid(),
      attrId: uid(),
    };
    boneMeta.push(meta);
    boneByName[jointName] = meta;
  }

  const stackId = uid();
  const layerId = uid();

  // Timeline samples:
  // If the input animation is already dense (e.g. from the solver >= 12 fps), we use keyframes directly.
  // Otherwise, we resample at fps rate to produce perfectly spaced curves, while preserving exact teleport discontinuity keys.
  const isPreBaked =
    options.resample === false ||
    (options.resample !== true &&
      keyframes.length >= Math.max(3, Math.round(duration * fps * 0.7)) &&
      keyframes.every((kf, i) => i === 0 || kf.time > keyframes[i - 1].time));

  let timelineSamples = [];
  if (isPreBaked) {
    timelineSamples = keyframes.map((kf) => ({
      time: Number(kf.time),
      teleport: Boolean(kf.teleport),
      poses: kf.poses || [],
    }));
  } else {
    const totalFrames = Math.max(2, Math.round(duration * fps) + 1);
    const dt = duration / Math.max(1, totalFrames - 1);
    for (let i = 0; i < totalFrames; i++) {
      const t = Math.min(duration, i * dt);
      const sampledMap = sampleSinglePass(animation, t);
      const matchingKf = keyframes.find((k) => Math.abs(k.time - t) <= dt * 0.45);
      const poses = Object.entries(sampledMap).map(([joint, data]) => ({
        joint,
        position: data.position,
        quaternion: data.quaternion,
        rotationDeg: data.rotationDeg,
      }));
      timelineSamples.push({
        time: t,
        teleport: Boolean(matchingKf?.teleport),
        poses,
      });
    }
  }

  // Ensure first keyframe at 0 and last at duration
  if (timelineSamples[0].time > 1e-5) {
    timelineSamples.unshift({ time: 0, teleport: false, poses: keyframes[0].poses || [] });
  }
  if (timelineSamples[timelineSamples.length - 1].time < duration - 1e-5) {
    timelineSamples.push({
      time: duration,
      teleport: false,
      poses: keyframes[keyframes.length - 1].poses || [],
    });
  }

  const sampleTicks = timelineSamples.map((s) => toFbxTicksBigInt(s.time));

  // Build interpolation flags: Constant hold immediately before a teleport keyframe; Cubic elsewhere
  const attrFlags = [];
  const attrDataFloat = [];
  const attrRefCounts = [];
  for (let i = 0; i < timelineSamples.length; i++) {
    const nextSample = timelineSamples[i + 1];
    const isPreTeleport = nextSample && nextSample.teleport === true;
    const flag = isPreTeleport ? INTERP_CONSTANT : INTERP_CUBIC;
    attrFlags.push(flag);
    attrDataFloat.push(0, 0, 0, 0); // Flat tangents default
    attrRefCounts.push(1);
  }

  // Build per-joint animation tracks
  const curveNodes = [];
  const curves = [];
  const animConnections = [];

  for (const meta of boneMeta) {
    const jointName = meta.name;
    const [rxRestCm, ryRestCm, rzRestCm] = meta.restOffsetCm;

    const tx = [];
    const ty = [];
    const tz = [];
    const rotX = [];
    const rotY = [];
    const rotZ = [];

    let hasTranslationDelta = false;
    let hasRotationDelta = false;
    let prevEuler = null;

    for (let si = 0; si < timelineSamples.length; si++) {
      const s = timelineSamples[si];
      const pose = (s.poses || []).find((p) => p.joint === jointName);
      if (s.teleport) {
        prevEuler = null; // Reset spin accumulator across teleport discontinuity
      }

      const posStuds = pose?.position ?? [0, 0, 0];
      const posCm = [
        Number(posStuds[0] || 0) * STUD_TO_CM,
        Number(posStuds[1] || 0) * STUD_TO_CM,
        Number(posStuds[2] || 0) * STUD_TO_CM,
      ];
      if (Math.abs(posCm[0]) > 1e-3 || Math.abs(posCm[1]) > 1e-3 || Math.abs(posCm[2]) > 1e-3) {
        hasTranslationDelta = true;
      }
      tx.push(rxRestCm + posCm[0]);
      ty.push(ryRestCm + posCm[1]);
      tz.push(rzRestCm + posCm[2]);

      let euler;
      if (pose?.rotationDeg && pose?.quaternion) {
        const qFromEuler = eulerDegToQuat(pose.rotationDeg);
        const matchesQuat = quatAngleDeg(qFromEuler, pose.quaternion) < 1.5;
        const rawEuler = [
          Number(pose.rotationDeg[0]),
          Number(pose.rotationDeg[1]),
          Number(pose.rotationDeg[2]),
        ];
        if (matchesQuat) {
          const isExplicitMultiTurn =
            Math.abs(rawEuler[0]) > 180.5 ||
            Math.abs(rawEuler[1]) > 180.5 ||
            Math.abs(rawEuler[2]) > 180.5;
          if (isExplicitMultiTurn || !prevEuler) {
            euler = rawEuler;
          } else {
            const candidate = quatToContinuousEulerDeg(pose.quaternion, prevEuler);
            const rawDist =
              (rawEuler[0] - prevEuler[0]) ** 2 +
              (rawEuler[1] - prevEuler[1]) ** 2 +
              (rawEuler[2] - prevEuler[2]) ** 2;
            const contDist =
              (candidate[0] - prevEuler[0]) ** 2 +
              (candidate[1] - prevEuler[1]) ** 2 +
              (candidate[2] - prevEuler[2]) ** 2;
            euler = rawDist <= contDist + 1e-2 ? rawEuler : candidate;
          }
        } else {
          euler = quatToContinuousEulerDeg(pose.quaternion, prevEuler);
        }
      } else if (pose?.quaternion) {
        euler = quatToContinuousEulerDeg(pose.quaternion, prevEuler);
      } else if (pose?.rotationDeg) {
        euler = [
          Number(pose.rotationDeg[0]),
          Number(pose.rotationDeg[1]),
          Number(pose.rotationDeg[2]),
        ];
      } else {
        euler = [0, 0, 0];
      }

      if (
        Math.abs(euler[0]) > 1e-3 ||
        Math.abs(euler[1]) > 1e-3 ||
        Math.abs(euler[2]) > 1e-3
      ) {
        hasRotationDelta = true;
      }

      prevEuler = euler;
      rotX.push(euler[0]);
      rotY.push(euler[1]);
      rotZ.push(euler[2]);
    }

    const addCurveSet = (channelName, propName, defaults, axes) => {
      const nodeId = uid();
      curveNodes.push({
        id: nodeId,
        channelName,
        defaults,
        modelId: meta.modelId,
        jointName,
        propName,
      });
      animConnections.push({ type: "OO", from: nodeId, to: layerId, comment: `AnimCurveNode::${channelName}, AnimLayer::BaseLayer` });
      animConnections.push({ type: "OP", from: nodeId, to: meta.modelId, prop: propName, comment: `AnimCurveNode::${channelName}, Model::${jointName}` });

      for (const [axisLabel, values, defVal] of axes) {
        const curveId = uid();
        curves.push({
          id: curveId,
          defaultVal: defVal,
          keyTimes: sampleTicks,
          keyValues: values,
          attrFlags,
          attrDataFloat,
          attrRefCounts,
        });
        animConnections.push({ type: "OP", from: curveId, to: nodeId, prop: `d|${axisLabel}` });
      }
    };

    if (hasTranslationDelta || jointName === "HumanoidRootPart" || jointName === "LowerTorso") {
      addCurveSet("T", "Lcl Translation", meta.restOffsetCm, [
        ["X", tx, rxRestCm],
        ["Y", ty, ryRestCm],
        ["Z", tz, rzRestCm],
      ]);
    }

    if (hasRotationDelta || jointName === "HumanoidRootPart" || jointName === "LowerTorso") {
      addCurveSet("R", "Lcl Rotation", [0, 0, 0], [
        ["X", rotX, 0],
        ["Y", rotY, 0],
        ["Z", rotZ, 0],
      ]);
    }
  }

  return {
    animName,
    fps,
    duration,
    keyframeCount: keyframes.length,
    sampleCount: timelineSamples.length,
    fbxTimeMode,
    customFrameRate,
    now,
    timestamp,
    stopTimeTicks,
    rootSceneId,
    stackId,
    layerId,
    boneMeta,
    boneByName,
    curveNodes,
    curves,
    animConnections,
  };
}

/* =========================================================================
   1. Binary FBX 7.4 Encoder (Accepted natively by Blender, Roblox, Unity, Unreal)
   ========================================================================= */

class BinaryBufferWriter {
  constructor(initialCapacity = 65536) {
    this.buffer = new Uint8Array(initialCapacity);
    this.view = new DataView(this.buffer.buffer);
    this.pos = 0;
  }

  ensure(extra) {
    if (this.pos + extra > this.buffer.byteLength) {
      let cap = Math.max(this.buffer.byteLength * 2, this.pos + extra + 65536);
      const next = new Uint8Array(cap);
      next.set(this.buffer.subarray(0, this.pos));
      this.buffer = next;
      this.view = new DataView(this.buffer.buffer);
    }
  }

  writeUint8(val) {
    this.ensure(1);
    this.view.setUint8(this.pos, val);
    this.pos += 1;
  }

  writeInt16(val) {
    this.ensure(2);
    this.view.setInt16(this.pos, val, true);
    this.pos += 2;
  }

  writeInt32(val) {
    this.ensure(4);
    this.view.setInt32(this.pos, val, true);
    this.pos += 4;
  }

  writeUint32(val) {
    this.ensure(4);
    this.view.setUint32(this.pos, val, true);
    this.pos += 4;
  }

  writeInt64(val) {
    this.ensure(8);
    this.view.setBigInt64(this.pos, BigInt(val), true);
    this.pos += 8;
  }

  writeFloat32(val) {
    this.ensure(4);
    this.view.setFloat32(this.pos, val, true);
    this.pos += 4;
  }

  writeFloat64(val) {
    this.ensure(8);
    this.view.setFloat64(this.pos, val, true);
    this.pos += 8;
  }

  writeBytes(bytes) {
    this.ensure(bytes.length);
    this.buffer.set(bytes, this.pos);
    this.pos += bytes.length;
  }

  writeZeros(count) {
    this.ensure(count);
    this.buffer.fill(0, this.pos, this.pos + count);
    this.pos += count;
  }

  writeAscii(str) {
    this.ensure(str.length);
    for (let i = 0; i < str.length; i++) {
      this.buffer[this.pos++] = str.charCodeAt(i) & 0xff;
    }
  }

  patchUint32(offset, val) {
    this.view.setUint32(offset, val, true);
  }

  toUint8Array() {
    return this.buffer.subarray(0, this.pos);
  }
}

const pBool = (v) => ({ type: "C", value: Boolean(v) });
const pI16 = (v) => ({ type: "Y", value: Number(v) });
const pI32 = (v) => ({ type: "I", value: Number(v) });
const pF32 = (v) => ({ type: "F", value: Number(v) });
const pF64 = (v) => ({ type: "D", value: Number(v) });
const pI64 = (v) => ({ type: "L", value: BigInt(v) });
const pStr = (s) => ({ type: "S", value: String(s) });
const pRaw = (bytes) => ({ type: "R", value: bytes });
const pI32Arr = (arr) => ({ type: "i", value: arr });
const pF32Arr = (arr) => ({ type: "f", value: arr });
const pF64Arr = (arr) => ({ type: "d", value: arr });
const pI64Arr = (arr) => ({ type: "l", value: arr });

function writeProperty(w, prop) {
  w.writeAscii(prop.type);
  switch (prop.type) {
    case "C":
      w.writeUint8(prop.value ? 1 : 0);
      break;
    case "Y":
      w.writeInt16(prop.value);
      break;
    case "I":
      w.writeInt32(prop.value);
      break;
    case "F":
      w.writeFloat32(prop.value);
      break;
    case "D":
      w.writeFloat64(prop.value);
      break;
    case "L":
      w.writeInt64(prop.value);
      break;
    case "S": {
      const bytes = new TextEncoder().encode(prop.value);
      w.writeUint32(bytes.length);
      w.writeBytes(bytes);
      break;
    }
    case "R": {
      w.writeUint32(prop.value.length);
      w.writeBytes(prop.value);
      break;
    }
    case "i": {
      const len = prop.value.length;
      w.writeUint32(len);
      w.writeUint32(0); // uncompressed
      w.writeUint32(len * 4);
      for (let i = 0; i < len; i++) w.writeInt32(prop.value[i]);
      break;
    }
    case "f": {
      const len = prop.value.length;
      w.writeUint32(len);
      w.writeUint32(0);
      w.writeUint32(len * 4);
      for (let i = 0; i < len; i++) w.writeFloat32(prop.value[i]);
      break;
    }
    case "l": {
      const len = prop.value.length;
      w.writeUint32(len);
      w.writeUint32(0);
      w.writeUint32(len * 8);
      for (let i = 0; i < len; i++) w.writeInt64(prop.value[i]);
      break;
    }
    default:
      throw new Error(`Unsupported FBX property type: ${prop.type}`);
  }
}

function writeNode(w, name, props = [], children = null) {
  const headerPos = w.pos;
  w.writeUint32(0); // endOffset placeholder
  w.writeUint32(props.length);
  w.writeUint32(0); // propertyListLen placeholder
  const nameBytes = new TextEncoder().encode(name);
  w.writeUint8(nameBytes.length);
  w.writeBytes(nameBytes);

  const propsStart = w.pos;
  for (let i = 0; i < props.length; i++) {
    writeProperty(w, props[i]);
  }
  const propListLen = w.pos - propsStart;
  w.patchUint32(headerPos + 8, propListLen);

  const hasBlock = Array.isArray(children);
  if (hasBlock) {
    for (let i = 0; i < children.length; i++) {
      const c = children[i];
      writeNode(w, c.name, c.props || [], c.children ?? null);
    }
    // 13-byte null sentinel terminating nested block
    w.writeZeros(13);
  }

  w.patchUint32(headerPos, w.pos);
}

function fbxPropNode(propName, type1, type2, flag, ...values) {
  const props = [pStr(propName), pStr(type1), pStr(type2), pStr(flag)];
  for (const v of values) {
    if (typeof v === "string") props.push(pStr(v));
    else if (type1 === "KTime") props.push(pI64(v));
    else if (type1 === "int" || type1 === "enum" || type1 === "bool" || type1 === "Integer")
      props.push(pI32(v));
    else props.push(pF64(v));
  }
  return { name: "P", props };
}

function fbxBinName(name, cls) {
  return `${name}\x00\x01${cls}`;
}

/**
 * Generates a Binary FBX 7.4 Uint8Array document compatible with Blender,
 * Roblox Studio, Unity, Unreal Engine, Maya, and Three.js FBXLoader.
 */
export function generateFbxBinary(animation, options = {}) {
  const d = buildFbxSceneData(animation, options);
  const w = new BinaryBufferWriter(65536);

  // 27-byte Binary FBX 7.4 header
  w.writeAscii(FBX_BINARY_HEADER_MAGIC);
  w.writeUint32(7400);

  const creatorName = "AnimAi R15 Studio (Binary FBX 7.4)";

  // 1. FBXHeaderExtension
  writeNode(w, "FBXHeaderExtension", [], [
    { name: "FBXHeaderVersion", props: [pI32(1003)] },
    { name: "FBXVersion", props: [pI32(7400)] },
    { name: "EncryptionType", props: [pI32(0)] },
    {
      name: "CreationTimeStamp",
      props: [],
      children: [
        { name: "Version", props: [pI32(1000)] },
        { name: "Year", props: [pI32(d.now.getUTCFullYear())] },
        { name: "Month", props: [pI32(d.now.getUTCMonth() + 1)] },
        { name: "Day", props: [pI32(d.now.getUTCDate())] },
        { name: "Hour", props: [pI32(d.now.getUTCHours())] },
        { name: "Minute", props: [pI32(d.now.getUTCMinutes())] },
        { name: "Second", props: [pI32(d.now.getUTCSeconds())] },
        { name: "Millisecond", props: [pI32(d.now.getUTCMilliseconds())] },
      ],
    },
    { name: "Creator", props: [pStr(creatorName)] },
    {
      name: "SceneInfo",
      props: [pStr(fbxBinName("GlobalInfo", "SceneInfo")), pStr("UserData")],
      children: [
        { name: "Type", props: [pStr("UserData")] },
        { name: "Version", props: [pI32(100)] },
        {
          name: "MetaData",
          props: [],
          children: [
            { name: "Version", props: [pI32(100)] },
            { name: "Title", props: [pStr(d.animName)] },
            { name: "Subject", props: [pStr("AnimationOnlySkeleton")] },
            { name: "Author", props: [pStr("AnimAi")] },
          ],
        },
        {
          name: "Properties70",
          props: [],
          children: [
            fbxPropNode("DocumentUrl", "KString", "Url", "", "/AnimAi.fbx"),
            fbxPropNode("SrcDocumentUrl", "KString", "Url", "", "/AnimAi.fbx"),
            fbxPropNode("AnimAiExportType", "KString", "", "", "AnimationOnlySkeleton"),
          ],
        },
      ],
    },
  ]);

  // 2. FileId, CreationTime, Creator
  writeNode(
    w,
    "FileId",
    [pRaw(new Uint8Array([0x28, 0xb3, 0x2a, 0xeb, 0xb6, 0x24, 0xcc, 0xc2, 0xbf, 0xc8, 0xb0, 0x2a, 0xa9, 0x2b, 0xfc, 0xf1]))]
  );
  writeNode(w, "CreationTime", [pStr(d.timestamp)]);
  writeNode(w, "Creator", [pStr(creatorName)]);

  // 3. GlobalSettings (+Y Up, -Z Forward, Right-Handed, 1 unit = 1 cm)
  writeNode(w, "GlobalSettings", [], [
    { name: "Version", props: [pI32(1000)] },
    {
      name: "Properties70",
      props: [],
      children: [
        fbxPropNode("UpAxis", "int", "Integer", "", 1),
        fbxPropNode("UpAxisSign", "int", "Integer", "", 1),
        fbxPropNode("FrontAxis", "int", "Integer", "", 2),
        fbxPropNode("FrontAxisSign", "int", "Integer", "", -1),
        fbxPropNode("CoordAxis", "int", "Integer", "", 0),
        fbxPropNode("CoordAxisSign", "int", "Integer", "", -1),
        fbxPropNode("OriginalUpAxis", "int", "Integer", "", 1),
        fbxPropNode("OriginalUpAxisSign", "int", "Integer", "", 1),
        fbxPropNode("UnitScaleFactor", "double", "Number", "", 1),
        fbxPropNode("OriginalUnitScaleFactor", "double", "Number", "", 1),
        fbxPropNode("AmbientColor", "ColorRGB", "Color", "", 0, 0, 0),
        fbxPropNode("DefaultCamera", "KString", "", "", "Producer Perspective"),
        fbxPropNode("TimeMode", "enum", "", "", d.fbxTimeMode),
        fbxPropNode("TimeProtocol", "enum", "", "", 2),
        fbxPropNode("SnapOnFrameMode", "enum", "", "", 0),
        fbxPropNode("TimeSpanStart", "KTime", "Time", "", 0n),
        fbxPropNode("TimeSpanStop", "KTime", "Time", "", d.stopTimeTicks),
        fbxPropNode("CustomFrameRate", "double", "Number", "", d.customFrameRate),
        fbxPropNode("AnimAiExportType", "KString", "", "", "AnimationOnlySkeleton"),
        fbxPropNode("AnimAiStudToCm", "double", "Number", "", STUD_TO_CM),
      ],
    },
  ]);

  // 4. Documents
  writeNode(w, "Documents", [], [
    { name: "Count", props: [pI32(1)] },
    {
      name: "Document",
      props: [pI64(10000), pStr(""), pStr("Scene")],
      children: [
        {
          name: "Properties70",
          props: [],
          children: [
            { name: "P", props: [pStr("SourceObject"), pStr("object"), pStr(""), pStr("")] },
            fbxPropNode("ActiveAnimStackName", "KString", "", "", d.animName),
          ],
        },
        { name: "RootNode", props: [pI64(0)] },
      ],
    },
  ]);

  // 5. References
  writeNode(w, "References", [], []);

  // 6. Definitions
  const defCount =
    1 + d.boneMeta.length * 2 + 2 + d.curveNodes.length + d.curves.length;
  writeNode(w, "Definitions", [], [
    { name: "Version", props: [pI32(100)] },
    { name: "Count", props: [pI32(defCount)] },
    { name: "ObjectType", props: [pStr("GlobalSettings")], children: [{ name: "Count", props: [pI32(1)] }] },
    { name: "ObjectType", props: [pStr("NodeAttribute")], children: [{ name: "Count", props: [pI32(d.boneMeta.length)] }] },
    { name: "ObjectType", props: [pStr("Model")], children: [{ name: "Count", props: [pI32(d.boneMeta.length)] }] },
    { name: "ObjectType", props: [pStr("AnimationStack")], children: [{ name: "Count", props: [pI32(1)] }] },
    { name: "ObjectType", props: [pStr("AnimationLayer")], children: [{ name: "Count", props: [pI32(1)] }] },
    { name: "ObjectType", props: [pStr("AnimationCurveNode")], children: [{ name: "Count", props: [pI32(d.curveNodes.length)] }] },
    { name: "ObjectType", props: [pStr("AnimationCurve")], children: [{ name: "Count", props: [pI32(d.curves.length)] }] },
  ]);

  // 7. Objects
  const objectChildren = [];
  for (const meta of d.boneMeta) {
    objectChildren.push({
      name: "NodeAttribute",
      props: [pI64(meta.attrId), pStr(fbxBinName(meta.name, "NodeAttribute")), pStr("LimbNode")],
      children: [{ name: "TypeFlags", props: [pStr("Skeleton")] }],
    });
  }
  for (const meta of d.boneMeta) {
    const [rx, ry, rz] = meta.restOffsetCm;
    objectChildren.push({
      name: "Model",
      props: [pI64(meta.modelId), pStr(fbxBinName(meta.name, "Model")), pStr("LimbNode")],
      children: [
        { name: "Version", props: [pI32(232)] },
        {
          name: "Properties70",
          props: [],
          children: [
            fbxPropNode("RotationActive", "bool", "", "", 1),
            fbxPropNode("RotationOrder", "enum", "", "", 0),
            fbxPropNode("InheritType", "enum", "", "", 1),
            fbxPropNode("Lcl Translation", "Lcl Translation", "", "A+", rx, ry, rz),
            fbxPropNode("Lcl Rotation", "Lcl Rotation", "", "A+", 0, 0, 0),
            fbxPropNode("Lcl Scaling", "Lcl Scaling", "", "A+", 1, 1, 1),
          ],
        },
        { name: "Shading", props: [pBool(true)] },
        { name: "Culling", props: [pStr("CullingOff")] },
      ],
    });
  }

  objectChildren.push({
    name: "AnimationStack",
    props: [pI64(d.stackId), pStr(fbxBinName(d.animName, "AnimStack")), pStr("")],
    children: [
      {
        name: "Properties70",
        props: [],
        children: [
          fbxPropNode("LocalStart", "KTime", "Time", "", 0n),
          fbxPropNode("LocalStop", "KTime", "Time", "", d.stopTimeTicks),
          fbxPropNode("ReferenceStart", "KTime", "Time", "", 0n),
          fbxPropNode("ReferenceStop", "KTime", "Time", "", d.stopTimeTicks),
        ],
      },
    ],
  });

  objectChildren.push({
    name: "AnimationLayer",
    props: [pI64(d.layerId), pStr(fbxBinName("BaseLayer", "AnimLayer")), pStr("")],
    children: [],
  });

  for (const cn of d.curveNodes) {
    objectChildren.push({
      name: "AnimationCurveNode",
      props: [pI64(cn.id), pStr(fbxBinName(cn.channelName, "AnimCurveNode")), pStr("")],
      children: [
        {
          name: "Properties70",
          props: [],
          children: [
            fbxPropNode("d|X", "Number", "", "A", cn.defaults[0]),
            fbxPropNode("d|Y", "Number", "", "A", cn.defaults[1]),
            fbxPropNode("d|Z", "Number", "", "A", cn.defaults[2]),
          ],
        },
      ],
    });
  }

  for (const cv of d.curves) {
    objectChildren.push({
      name: "AnimationCurve",
      props: [pI64(cv.id), pStr(fbxBinName("", "AnimCurve")), pStr("")],
      children: [
        { name: "Default", props: [pF64(cv.defaultVal)] },
        { name: "KeyVer", props: [pI32(4009)] },
        { name: "KeyTime", props: [pI64Arr(cv.keyTimes)] },
        { name: "KeyValueFloat", props: [pF32Arr(cv.keyValues)] },
        { name: "KeyAttrFlags", props: [pI32Arr(cv.attrFlags)] },
        { name: "KeyAttrDataFloat", props: [pF32Arr(cv.attrDataFloat)] },
        { name: "KeyAttrRefCount", props: [pI32Arr(cv.attrRefCounts)] },
      ],
    });
  }

  writeNode(w, "Objects", [], objectChildren);

  // 8. Connections
  const connChildren = [];
  for (const meta of d.boneMeta) {
    const parentId = meta.parent ? d.boneByName[meta.parent].modelId : d.rootSceneId;
    connChildren.push({ name: "C", props: [pStr("OO"), pI64(meta.modelId), pI64(parentId)] });
    connChildren.push({ name: "C", props: [pStr("OO"), pI64(meta.attrId), pI64(meta.modelId)] });
  }
  connChildren.push({ name: "C", props: [pStr("OO"), pI64(d.layerId), pI64(d.stackId)] });
  for (const c of d.animConnections) {
    if (c.type === "OO") {
      connChildren.push({ name: "C", props: [pStr("OO"), pI64(c.from), pI64(c.to)] });
    } else {
      connChildren.push({ name: "C", props: [pStr("OP"), pI64(c.from), pI64(c.to), pStr(c.prop)] });
    }
  }
  writeNode(w, "Connections", [], connChildren);

  // 9. Takes
  writeNode(w, "Takes", [], [
    { name: "Current", props: [pStr(d.animName)] },
    {
      name: "Take",
      props: [pStr(d.animName)],
      children: [
        { name: "FileName", props: [pStr(`${d.animName.replace(/\s+/g, "_")}.tak`)] },
        { name: "LocalTime", props: [pI64(0n), pI64(d.stopTimeTicks)] },
        { name: "ReferenceTime", props: [pI64(0n), pI64(d.stopTimeTicks)] },
      ],
    },
  ]);

  // Root-level 13-byte null sentinel
  w.writeZeros(13);

  // Standard Blender / Kaydara Binary FBX 7.4 Footer
  w.writeBytes(FBX_FOOT_ID);
  const padLen = (16 - (w.pos % 16)) % 16 || 16;
  w.writeZeros(padLen);
  w.writeUint32(0); // magic 4 bytes
  w.writeUint32(7400);
  w.writeZeros(120);
  w.writeBytes(FBX_FOOTER_TAIL);

  return w.toUint8Array();
}

/* =========================================================================
   2. ASCII FBX 7.4 Generator (Human-readable text matching exact scene data)
   ========================================================================= */

export function generateFbxAscii(animation, options = {}) {
  const d = buildFbxSceneData(animation, options);

  const curveNodeBlocks = d.curveNodes.map(
    (cn) => `\tAnimationCurveNode: ${cn.id}, "AnimCurveNode::${cn.channelName}", "" {
\t\tProperties70:  {
\t\t\tP: "d|X", "Number", "", "A",${fmt(cn.defaults[0], 4)}
\t\t\tP: "d|Y", "Number", "", "A",${fmt(cn.defaults[1], 4)}
\t\t\tP: "d|Z", "Number", "", "A",${fmt(cn.defaults[2], 4)}
\t\t}
\t}`
  );

  const curveBlocks = d.curves.map((cv) => {
    const nKeys = cv.keyTimes.length;
    const nFlags = cv.attrFlags.length;
    return `\tAnimationCurve: ${cv.id}, "AnimCurve::", "" {
\t\tDefault: ${fmt(cv.defaultVal, 4)}
\t\tKeyVer: 4009
\t\tKeyTime: *${nKeys} {
\t\t\ta: ${cv.keyTimes.map((t) => t.toString()).join(",")}
\t\t}
\t\tKeyValueFloat: *${nKeys} {
\t\t\ta: ${cv.keyValues.map((v) => fmt(v, 4)).join(",")}
\t\t}
\t\tKeyAttrFlags: *${nFlags} {
\t\t\ta: ${cv.attrFlags.join(",")}
\t\t}
\t\tKeyAttrDataFloat: *${cv.attrDataFloat.length} {
\t\t\ta: ${cv.attrDataFloat.map((v) => fmt(v, 2)).join(",")}
\t\t}
\t\tKeyAttrRefCount: *${cv.attrRefCounts.length} {
\t\t\ta: ${cv.attrRefCounts.join(",")}
\t\t}
\t}`;
  });

  const nodeAttrBlocks = d.boneMeta.map(
    (m) => `\tNodeAttribute: ${m.attrId}, "NodeAttribute::${m.name}", "LimbNode" {
\t\tTypeFlags: "Skeleton"
\t}`
  );

  const modelBlocks = d.boneMeta.map(
    (m) => `\tModel: ${m.modelId}, "Model::${m.name}", "LimbNode" {
\t\tVersion: 232
\t\tProperties70:  {
\t\t\tP: "RotationActive", "bool", "", "",1
\t\t\tP: "RotationOrder", "enum", "", "",0
\t\t\tP: "InheritType", "enum", "", "",1
\t\t\tP: "Lcl Translation", "Lcl Translation", "", "A+",${fmt(m.restOffsetCm[0])},${fmt(m.restOffsetCm[1])},${fmt(m.restOffsetCm[2])}
\t\t\tP: "Lcl Rotation", "Lcl Rotation", "", "A+",0,0,0
\t\t\tP: "Lcl Scaling", "Lcl Scaling", "", "A+",1,1,1
\t\t}
\t\tShading: Y
\t\tCulling: "CullingOff"
\t}`
  );

  const hierarchyConnections = [];
  for (const meta of d.boneMeta) {
    const parentId = meta.parent ? d.boneByName[meta.parent].modelId : d.rootSceneId;
    hierarchyConnections.push(`\tC: "OO",${meta.modelId},${parentId}`);
    hierarchyConnections.push(`\tC: "OO",${meta.attrId},${meta.modelId}`);
  }

  const animConnLines = [];
  for (const c of d.animConnections) {
    if (c.type === "OO") {
      animConnLines.push(`\tC: "OO",${c.from},${c.to}`);
    } else {
      animConnLines.push(`\tC: "OP",${c.from},${c.to}, "${c.prop}"`);
    }
  }

  const stopTicksStr = d.stopTimeTicks.toString();

  const fbxLines = [
    `; FBX 7.4.0 project file generated by AnimAi`,
    `; Created: ${d.timestamp}`,
    `; AnimAi Studio: Cascadeur & OpenSim Physics R15 Exporter`,
    `; Unit: 1 cm (1 Roblox stud = ${STUD_TO_CM} cm / 0.28 m)`,
    `; Axis: +Y Up, -Z Forward (Right-Handed)`,
    `; Mode: AnimationOnlySkeleton`,
    ``,
    `FBXHeaderExtension:  {`,
    `\tFBXHeaderVersion: 1003`,
    `\tFBXVersion: 7400`,
    `\tEncryptionType: 0`,
    `\tCreationTimeStamp:  {`,
    `\t\tVersion: 1000`,
    `\t\tYear: ${d.now.getUTCFullYear()}`,
    `\t\tMonth: ${d.now.getUTCMonth() + 1}`,
    `\t\tDay: ${d.now.getUTCDate()}`,
    `\t\tHour: ${d.now.getUTCHours()}`,
    `\t\tMinute: ${d.now.getUTCMinutes()}`,
    `\t\tSecond: ${d.now.getUTCSeconds()}`,
    `\t\tMillisecond: ${d.now.getUTCMilliseconds()}`,
    `\t}`,
    `\tCreator: "AnimAi R15 Studio"`,
    `}`,
    ``,
    `GlobalSettings:  {`,
    `\tVersion: 1000`,
    `\tProperties70:  {`,
    `\t\tP: "UpAxis", "int", "Integer", "",1`,
    `\t\tP: "UpAxisSign", "int", "Integer", "",1`,
    `\t\tP: "FrontAxis", "int", "Integer", "",2`,
    `\t\tP: "FrontAxisSign", "int", "Integer", "",-1`,
    `\t\tP: "CoordAxis", "int", "Integer", "",0`,
    `\t\tP: "CoordAxisSign", "int", "Integer", "",-1`,
    `\t\tP: "OriginalUpAxis", "int", "Integer", "",1`,
    `\t\tP: "OriginalUpAxisSign", "int", "Integer", "",1`,
    `\t\tP: "UnitScaleFactor", "double", "Number", "",1`,
    `\t\tP: "OriginalUnitScaleFactor", "double", "Number", "",1`,
    `\t\tP: "TimeMode", "enum", "", "",${d.fbxTimeMode}`,
    `\t\tP: "CustomFrameRate", "double", "Number", "",${d.customFrameRate}`,
    `\t\tP: "TimeSpanStart", "KTime", "Time", "",0`,
    `\t\tP: "TimeSpanStop", "KTime", "Time", "",${stopTicksStr}`,
    `\t\tP: "AnimAiExportType", "KString", "", "", "AnimationOnlySkeleton"`,
    `\t}`,
    `}`,
    ``,
    `Documents:  {`,
    `\tCount: 1`,
    `\tDocument: 10000, "", "Scene" {`,
    `\t\tProperties70:  {`,
    `\t\t\tP: "SourceObject", "object", "", ""`,
    `\t\t\tP: "ActiveAnimStackName", "KString", "", "", "${d.animName}"`,
    `\t\t}`,
    `\t\tRootNode: 0`,
    `\t}`,
    `}`,
    ``,
    `References:  {`,
    `}`,
    ``,
    `Definitions:  {`,
    `\tVersion: 100`,
    `\tCount: ${1 + d.boneMeta.length * 2 + 2 + curveNodeBlocks.length + curveBlocks.length}`,
    `\tObjectType: "GlobalSettings" { Count: 1 }`,
    `\tObjectType: "NodeAttribute" { Count: ${d.boneMeta.length} }`,
    `\tObjectType: "Model" { Count: ${d.boneMeta.length} }`,
    `\tObjectType: "AnimationStack" { Count: 1 }`,
    `\tObjectType: "AnimationLayer" { Count: 1 }`,
    `\tObjectType: "AnimationCurveNode" { Count: ${curveNodeBlocks.length} }`,
    `\tObjectType: "AnimationCurve" { Count: ${curveBlocks.length} }`,
    `}`,
    ``,
    `Objects:  {`,
    nodeAttrBlocks.join("\n"),
    modelBlocks.join("\n"),
    `\tAnimationStack: ${d.stackId}, "AnimStack::${d.animName}", "" {`,
    `\t\tProperties70:  {`,
    `\t\t\tP: "LocalStart", "KTime", "Time", "",0`,
    `\t\t\tP: "LocalStop", "KTime", "Time", "",${stopTicksStr}`,
    `\t\t\tP: "ReferenceStart", "KTime", "Time", "",0`,
    `\t\t\tP: "ReferenceStop", "KTime", "Time", "",${stopTicksStr}`,
    `\t\t}`,
    `\t}`,
    `\tAnimationLayer: ${d.layerId}, "AnimLayer::BaseLayer", "" {`,
    `\t}`,
    curveNodeBlocks.join("\n"),
    curveBlocks.join("\n"),
    `}`,
    ``,
    `Connections:  {`,
    hierarchyConnections.join("\n"),
    `\tC: "OO",${d.layerId},${d.stackId}`,
    animConnLines.join("\n"),
    `}`,
    ``,
    `Takes:  {`,
    `\tCurrent: "${d.animName}"`,
    `\tTake: "${d.animName}" {`,
    `\t\tFileName: "${d.animName.replace(/\s+/g, "_")}.tak"`,
    `\t\tLocalTime: 0,${stopTicksStr}`,
    `\t\tReferenceTime: 0,${stopTicksStr}`,
    `\t}`,
    `}`,
    ``,
  ];

  return fbxLines.join("\n");
}

export function generateFbx(animation, options = {}) {
  const format = options.format === "ascii" ? "ascii" : "binary";
  const fpsNum = Number(options.fps ?? animation?.fps ?? 30);
  const fps = Number.isFinite(fpsNum) && fpsNum > 0 ? Math.max(12, Math.min(240, Math.round(fpsNum))) : 30;
  const duration = Number(animation?.duration) || 0;
  if (format === "ascii") {
    const text = generateFbxAscii(animation, options);
    return {
      format: "ascii",
      exportType: "AnimationOnlySkeleton",
      bytes: new TextEncoder().encode(text),
      text,
      boneCount: R15_PART_NAMES.length,
      fps,
      duration,
    };
  }
  const bytes = generateFbxBinary(animation, options);
  return {
    format: "binary",
    exportType: "AnimationOnlySkeleton",
    bytes,
    boneCount: R15_PART_NAMES.length,
    fps,
    duration,
  };
}

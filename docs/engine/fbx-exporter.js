/**
 * AnimAi — Spec-Compliant ASCII FBX 7.4 Skeletal Animation Exporter
 * -----------------------------------------------------------------
 * Exports a full 16-bone Roblox R15 skeletal animation (baked from the
 * Cascadeur physics solver) to a valid .fbx file compatible with
 * Roblox Studio, Blender, Unity, Unreal Engine, and Maya.
 *
 * Zero external dependencies — runs 100% client-side in the browser.
 */

import { R15_HIERARCHY } from "./physics-solver.js";
import { R15_PART_NAMES, quatToEulerDeg } from "./easing.js";

// Standard FBX internal time unit: 46,186,158,000 ticks per second
const FBX_TICKS_PER_SECOND = 46186158000n;

function toFbxTime(seconds) {
  return BigInt(Math.round(Math.max(0, seconds) * Number(FBX_TICKS_PER_SECOND))).toString();
}

function fmt(num, digits = 5) {
  const n = Number(num);
  if (!Number.isFinite(n) || Math.abs(n) < 1e-6) return "0";
  return Number(n.toFixed(digits)).toString();
}

function safeName(raw) {
  return String(raw || "AnimAi_Animation")
    .replace(/["\\\r\n:]/g, " ")
    .trim()
    .slice(0, 64) || "AnimAi_Animation";
}

/**
 * Generates an ASCII FBX 7.4 document string from a normalized SyncedAnimation.
 */
export function generateFbxAscii(animation, options = {}) {
  const animName = safeName(options.name || animation?.name || "AnimAi_Animation");
  const fps = Math.max(12, Math.min(240, Math.round(Number(options.fps || 30))));
  const duration = Math.max(0.05, Number(animation?.duration || 1.0));
  const keyframes = Array.isArray(animation?.keyframes) ? animation.keyframes : [];

  // Deterministic unique numeric IDs
  let nextId = 100000000;
  const uid = () => ++nextId;

  const now = new Date();
  const timestamp = `${now.getUTCFullYear()}-${String(now.getUTCMonth() + 1).padStart(2, "0")}-${String(
    now.getUTCDate()
  ).padStart(2, "0")} ${String(now.getUTCHours()).padStart(2, "0")}:${String(
    now.getUTCMinutes()
  ).padStart(2, "0")}:${String(now.getUTCSeconds()).padStart(2, "0")}:000`;

  const stopTimeTicks = toFbxTime(duration);
  const rootSceneId = 0;

  // Allocate bone model + nodeAttribute IDs
  const boneMeta = {};
  for (const jointName of R15_PART_NAMES) {
    const spec = R15_HIERARCHY[jointName];
    boneMeta[jointName] = {
      name: jointName,
      parent: spec?.parent ?? null,
      restOffset: spec?.restOffset ?? [0, 0, 0],
      modelId: uid(),
      attrId: uid(),
    };
  }

  const stackId = uid();
  const layerId = uid();

  // Extract per-joint tracks from keyframes
  const times = keyframes.map((kf) => Number(kf.time || 0));
  const timeTicks = times.map(toFbxTime);
  const keyCount = times.length;
  const fbxTimeMode = fps === 60 ? 3 : fps === 24 ? 11 : fps === 30 ? 6 : 14;

  // Precompute pose lookups per keyframe
  const kfPoseMaps = keyframes.map((kf) => {
    const map = {};
    for (const p of kf.poses || []) {
      map[p.joint] = p;
    }
    return map;
  });

  // Build AnimationCurveNodes & AnimationCurves for every bone
  const curveNodeBlocks = [];
  const curveBlocks = [];
  const animConnections = [];

  for (const jointName of R15_PART_NAMES) {
    const meta = boneMeta[jointName];
    const [rxRest, ryRest, rzRest] = meta.restOffset;

    const tx = [];
    const ty = [];
    const tz = [];
    const rotX = [];
    const rotY = [];
    const rotZ = [];

    let hasTranslationDelta = false;
    let hasRotationDelta = false;

    for (let i = 0; i < keyCount; i++) {
      const pose = kfPoseMaps[i][jointName];
      const pos = pose?.position ?? [0, 0, 0];
      const euler = pose?.rotationDeg
        ? pose.rotationDeg
        : pose?.quaternion
          ? quatToEulerDeg(pose.quaternion)
          : [0, 0, 0];

      if (Math.abs(pos[0]) > 1e-4 || Math.abs(pos[1]) > 1e-4 || Math.abs(pos[2]) > 1e-4) {
        hasTranslationDelta = true;
      }
      if (Math.abs(euler[0]) > 1e-3 || Math.abs(euler[1]) > 1e-3 || Math.abs(euler[2]) > 1e-3) {
        hasRotationDelta = true;
      }

      tx.push(fmt(rxRest + pos[0]));
      ty.push(fmt(ryRest + pos[1]));
      tz.push(fmt(rzRest + pos[2]));

      // Unwrap Euler angles across adjacent frames so Blender/Unity/Roblox curves never flip 360°
      const unwrap = (cur, prev) => {
        if (prev === null) return cur;
        let d = cur - prev;
        while (d > 180) { cur -= 360; d -= 360; }
        while (d < -180) { cur += 360; d += 360; }
        return cur;
      };
      const prevRx = i > 0 ? Number(rotX[i - 1]) : null;
      const prevRy = i > 0 ? Number(rotY[i - 1]) : null;
      const prevRz = i > 0 ? Number(rotZ[i - 1]) : null;
      rotX.push(fmt(unwrap(euler[0], prevRx), 4));
      rotY.push(fmt(unwrap(euler[1], prevRy), 4));
      rotZ.push(fmt(unwrap(euler[2], prevRz), 4));
    }

    const emitCurveSet = (channelName, propName, defaults, axes) => {
      const nodeId = uid();
      curveNodeBlocks.push(`\tAnimationCurveNode: ${nodeId}, "AnimCurveNode::${channelName}", "" {
\t\tProperties70:  {
\t\t\tP: "d|X", "Number", "", "A",${fmt(defaults[0], 4)}
\t\t\tP: "d|Y", "Number", "", "A",${fmt(defaults[1], 4)}
\t\t\tP: "d|Z", "Number", "", "A",${fmt(defaults[2], 4)}
\t\t}
\t}`);
      animConnections.push(`\t;AnimCurveNode::${channelName}, AnimLayer::BaseLayer`);
      animConnections.push(`\tC: "OO",${nodeId},${layerId}`);
      animConnections.push(`\t;AnimCurveNode::${channelName}, Model::${jointName}`);
      animConnections.push(`\tC: "OP",${nodeId},${meta.modelId}, "${propName}"`);

      for (const [axisLabel, values, defVal] of axes) {
        const curveId = uid();
        curveBlocks.push(`\tAnimationCurve: ${curveId}, "AnimCurve::", "" {
\t\tDefault: ${fmt(defVal, 4)}
\t\tKeyVer: 4009
\t\tKeyTime: *${keyCount} {
\t\t\ta: ${timeTicks.join(",")}
\t\t}
\t\tKeyValueFloat: *${keyCount} {
\t\t\ta: ${values.join(",")}
\t\t}
\t\tKeyAttrFlags: *1 {
\t\t\ta: 4
\t\t}
\t\tKeyAttrDataFloat: *4 {
\t\t\ta: 0,0,0,0
\t\t}
\t\tKeyAttrRefCount: *1 {
\t\t\ta: ${keyCount}
\t\t}
\t}`);
        animConnections.push(`\tC: "OP",${curveId},${nodeId}, "d|${axisLabel}"`);
      }
    };

    if (hasTranslationDelta || jointName === "HumanoidRootPart" || jointName === "LowerTorso") {
      emitCurveSet("T", "Lcl Translation", meta.restOffset, [
        ["X", tx, rxRest],
        ["Y", ty, ryRest],
        ["Z", tz, rzRest],
      ]);
    }

    if (hasRotationDelta || jointName === "HumanoidRootPart") {
      emitCurveSet("R", "Lcl Rotation", [0, 0, 0], [
        ["X", rotX, 0],
        ["Y", rotY, 0],
        ["Z", rotZ, 0],
      ]);
    }
  }

  // Model & NodeAttribute blocks
  const nodeAttrBlocks = [];
  const modelBlocks = [];
  const hierarchyConnections = [];

  for (const jointName of R15_PART_NAMES) {
    const meta = boneMeta[jointName];
    const [rx, ry, rz] = meta.restOffset;

    nodeAttrBlocks.push(`\tNodeAttribute: ${meta.attrId}, "NodeAttribute::${jointName}", "LimbNode" {
\t\tTypeFlags: "Skeleton"
\t}`);

    modelBlocks.push(`\tModel: ${meta.modelId}, "Model::${jointName}", "LimbNode" {
\t\tVersion: 232
\t\tProperties70:  {
\t\t\tP: "RotationActive", "bool", "", "",1
\t\t\tP: "InheritType", "enum", "", "",1
\t\t\tP: "Lcl Translation", "Lcl Translation", "", "A+",${fmt(rx)},${fmt(ry)},${fmt(rz)}
\t\t\tP: "Lcl Rotation", "Lcl Rotation", "", "A+",0,0,0
\t\t\tP: "Lcl Scaling", "Lcl Scaling", "", "A+",1,1,1
\t\t}
\t\tShading: Y
\t\tCulling: "CullingOff"
\t}`);

    const parentId = meta.parent ? boneMeta[meta.parent].modelId : rootSceneId;
    hierarchyConnections.push(`\tC: "OO",${meta.modelId},${parentId}`);
    hierarchyConnections.push(`\tC: "OO",${meta.attrId},${meta.modelId}`);
  }

  const fbxLines = [
    `; FBX 7.4.0 project file`,
    `; Generated by AnimAi — Powered by Cascauder R15 Physics Solver`,
    `; Animation: ${animName} | Duration: ${duration.toFixed(3)}s | FPS: ${fps} | Keyframes: ${keyCount}`,
    `; ------------------------------------------------------------------------`,
    ``,
    `FBXHeaderExtension:  {`,
    `\tFBXHeaderVersion: 1003`,
    `\tFBXVersion: 7400`,
    `\tCreationTimeStamp:  {`,
    `\t\tVersion: 1000`,
    `\t\tYear: ${now.getUTCFullYear()}`,
    `\t\tMonth: ${now.getUTCMonth() + 1}`,
    `\t\tDay: ${now.getUTCDate()}`,
    `\t\tHour: ${now.getUTCHours()}`,
    `\t\tMinute: ${now.getUTCMinutes()}`,
    `\t\tSecond: ${now.getUTCSeconds()}`,
    `\t\tMillisecond: ${now.getUTCMilliseconds()}`,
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
    `\t\tP: "FrontAxisSign", "int", "Integer", "",1`,
    `\t\tP: "CoordAxis", "int", "Integer", "",0`,
    `\t\tP: "CoordAxisSign", "int", "Integer", "",1`,
    `\t\tP: "OriginalUpAxis", "int", "Integer", "",1`,
    `\t\tP: "OriginalUpAxisSign", "int", "Integer", "",1`,
    `\t\tP: "UnitScaleFactor", "double", "Number", "",1`,
    `\t\tP: "TimeMode", "enum", "", "",${fbxTimeMode}`,
    `\t\tP: "CustomFrameRate", "double", "Number", "",${fps}`,
    `\t\tP: "TimeSpanStart", "KTime", "Time", "",0`,
    `\t\tP: "TimeSpanStop", "KTime", "Time", "",${stopTimeTicks}`,
    `\t}`,
    `}`,
    ``,
    `Documents:  {`,
    `\tCount: 1`,
    `\tDocument: 10000, "", "Scene" {`,
    `\t\tProperties70:  {`,
    `\t\t\tP: "SourceObject", "object", "", ""`,
    `\t\t\tP: "ActiveAnimStackName", "KString", "", "", "${animName}"`,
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
    `\tCount: ${1 + R15_PART_NAMES.length * 2 + 2 + curveNodeBlocks.length + curveBlocks.length}`,
    `\tObjectType: "GlobalSettings" { Count: 1 }`,
    `\tObjectType: "NodeAttribute" { Count: ${R15_PART_NAMES.length} }`,
    `\tObjectType: "Model" { Count: ${R15_PART_NAMES.length} }`,
    `\tObjectType: "AnimationStack" { Count: 1 }`,
    `\tObjectType: "AnimationLayer" { Count: 1 }`,
    `\tObjectType: "AnimationCurveNode" { Count: ${curveNodeBlocks.length} }`,
    `\tObjectType: "AnimationCurve" { Count: ${curveBlocks.length} }`,
    `}`,
    ``,
    `Objects:  {`,
    nodeAttrBlocks.join("\n"),
    modelBlocks.join("\n"),
    `\tAnimationStack: ${stackId}, "AnimStack::${animName}", "" {`,
    `\t\tProperties70:  {`,
    `\t\t\tP: "LocalStart", "KTime", "Time", "",0`,
    `\t\t\tP: "LocalStop", "KTime", "Time", "",${stopTimeTicks}`,
    `\t\t\tP: "ReferenceStart", "KTime", "Time", "",0`,
    `\t\t\tP: "ReferenceStop", "KTime", "Time", "",${stopTimeTicks}`,
    `\t\t}`,
    `\t}`,
    `\tAnimationLayer: ${layerId}, "AnimLayer::BaseLayer", "" {`,
    `\t}`,
    curveNodeBlocks.join("\n"),
    curveBlocks.join("\n"),
    `}`,
    ``,
    `Connections:  {`,
    hierarchyConnections.join("\n"),
    `\tC: "OO",${layerId},${stackId}`,
    animConnections.join("\n"),
    `}`,
    ``,
    `Takes:  {`,
    `\tCurrent: "${animName}"`,
    `\tTake: "${animName}" {`,
    `\t\tFileName: "${animName.replace(/\s+/g, "_")}.tak"`,
    `\t\tLocalTime: 0,${stopTimeTicks}`,
    `\t\tReferenceTime: 0,${stopTimeTicks}`,
    `\t}`,
    `}`,
    ``,
  ];

  return fbxLines.join("\n");
}

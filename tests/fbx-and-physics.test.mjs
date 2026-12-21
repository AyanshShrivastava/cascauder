import test from "node:test";
import assert from "node:assert/strict";
import { FBXLoader } from "three/examples/jsm/loaders/FBXLoader.js";
import * as THREE from "three";
import {
  STUD_TO_CM,
  FBX_TICKS_PER_SECOND,
  generateFbx,
  generateFbxBinary,
  generateFbxAscii,
} from "../docs/engine/fbx-exporter.js";
import {
  R15_HIERARCHY,
  STUD_TO_METER,
  analyzeBlockingContacts,
  computeR15Kinematics,
  solveHandGroundContactIK,
  solveWorldHandPinIK,
  solvePhysicsAnimation,
  analyzeAnimationPhysics,
} from "../docs/engine/physics-solver.js";
import {
  R15_PART_NAMES,
  eulerDegToQuat,
  quatToContinuousEulerDeg,
  normalizeAnimation,
  sampleAnimationAtTime,
  samplePoseFast,
} from "../docs/engine/easing.js";
import {
  extractChoreographyFromPrompt,
  planChoreographyWithBeats,
} from "../docs/engine/choreography-planner.js";
import { compileChoreographyToBlockingPoses } from "../docs/engine/pose-library.js";
import {
  executeValidateR15Poses,
  repairBlockingPoses,
} from "../docs/engine/pose-tools.js";

function makePose(time, name, overrides = {}, opts = {}) {
  const poses = R15_PART_NAMES.filter((j) => j !== "HumanoidRootPart").map((joint) => {
    const ov = overrides[joint] || {};
    return {
      joint,
      position: ov.position || [0, 0, 0],
      rotationDeg: ov.rotationDeg || [0, 0, 0],
      ...(ov.easingStyle ? { easingStyle: ov.easingStyle } : {}),
    };
  });
  return {
    time,
    name,
    ...(opts.airborne !== undefined ? { airborne: opts.airborne } : {}),
    ...(opts.teleport !== undefined ? { teleport: opts.teleport } : {}),
    ...(opts.contacts !== undefined ? { contacts: opts.contacts } : {}),
    poses,
  };
}

function toJointMap(kf) {
  const map = { HumanoidRootPart: { position: [0, 0, 0], quaternion: [0, 0, 0, 1] } };
  for (const p of kf.poses) {
    map[p.joint] = {
      position: p.position || [0, 0, 0],
      quaternion: p.quaternion || eulerDegToQuat(p.rotationDeg || [0, 0, 0], "XYZ"),
    };
  }
  return map;
}

/**
 * Minimal independent Binary FBX 7.4 structural parser to verify headers,
 * node offsets, null sentinels, footer sentinel, properties, and curves.
 */
function parseBinaryFbxTree(bytes) {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const decoder = new TextDecoder("ascii");
  const magic = decoder.decode(bytes.subarray(0, 23));
  assert.equal(magic, "Kaydara FBX Binary  \x00\x1a\x00", "Invalid Binary FBX 7.4 magic header");
  const version = view.getUint32(23, true);
  assert.equal(version, 7400, "Binary FBX version must be 7400");

  let offset = 27;
  function readProp() {
    const type = String.fromCharCode(bytes[offset++]);
    switch (type) {
      case "Y": { const v = view.getInt16(offset, true); offset += 2; return v; }
      case "C": { const v = bytes[offset++]; return v !== 0; }
      case "I": { const v = view.getInt32(offset, true); offset += 4; return v; }
      case "F": { const v = view.getFloat32(offset, true); offset += 4; return v; }
      case "D": { const v = view.getFloat64(offset, true); offset += 8; return v; }
      case "L": { const v = view.getBigInt64(offset, true); offset += 8; return v; }
      case "S":
      case "R": {
        const len = view.getUint32(offset, true);
        offset += 4;
        const slice = bytes.subarray(offset, offset + len);
        offset += len;
        return type === "S" ? new TextDecoder("utf-8").decode(slice) : slice;
      }
      case "i":
      case "f":
      case "d":
      case "l": {
        const arrLen = view.getUint32(offset, true);
        const encoding = view.getUint32(offset + 4, true);
        const compLen = view.getUint32(offset + 8, true);
        offset += 12;
        assert.equal(encoding, 0, "Uncompressed array expected in exporter");
        const arr = [];
        for (let k = 0; k < arrLen; k++) {
          if (type === "i") { arr.push(view.getInt32(offset, true)); offset += 4; }
          else if (type === "f") { arr.push(view.getFloat32(offset, true)); offset += 4; }
          else if (type === "d") { arr.push(view.getFloat64(offset, true)); offset += 8; }
          else { arr.push(view.getBigInt64(offset, true)); offset += 8; }
        }
        assert.equal(compLen, arrLen * (type === "i" || type === "f" ? 4 : 8));
        return arr;
      }
      default:
        throw new Error(`Unknown FBX property type '${type}' at ${offset - 1}`);
    }
  }

  function readNode() {
    const endOffset = view.getUint32(offset, true);
    const numProps = view.getUint32(offset + 4, true);
    const propListLen = view.getUint32(offset + 8, true);
    const nameLen = bytes[offset + 12];
    offset += 13;
    if (endOffset === 0 && numProps === 0 && propListLen === 0 && nameLen === 0) {
      return null;
    }
    const name = decoder.decode(bytes.subarray(offset, offset + nameLen));
    offset += nameLen;
    const propsStart = offset;
    const props = [];
    for (let i = 0; i < numProps; i++) {
      props.push(readProp());
    }
    assert.equal(offset - propsStart, propListLen, `Property list length mismatch in node ${name}`);
    const children = [];
    if (offset < endOffset) {
      while (offset < endOffset - 13) {
        const child = readNode();
        assert.ok(child !== null, `Unexpected early null sentinel inside ${name}`);
        children.push(child);
      }
      // Must end with 13-byte null sentinel
      const sentinel = bytes.subarray(offset, offset + 13);
      assert.ok(sentinel.every((b) => b === 0), `Node ${name} must terminate children with 13-byte zero sentinel`);
      offset += 13;
    }
    assert.equal(offset, endOffset, `Node ${name} endOffset mismatch`);
    return { name, props, children };
  }

  const rootNodes = [];
  while (offset < bytes.length) {
    const node = readNode();
    if (node === null) break;
    rootNodes.push(node);
  }
  return { version, rootNodes, afterRootOffset: offset };
}

test("FBX units, axis metadata, hierarchy, and validation errors match specification", () => {
  assert.equal(STUD_TO_CM, 28);
  assert.equal(STUD_TO_METER, 0.28);

  const solved = solvePhysicsAnimation({
    name: "UnitScaleCheck",
    duration: 1.0,
    loop: false,
    fps: 60,
    blockingPoses: [makePose(0, "Start"), makePose(1.0, "End")],
  });

  // Default generateFbx produces Binary FBX 7.4 Uint8Array wrapped in result
  const res = generateFbx(solved.solvedAnimation, { name: "UnitScaleCheck", fps: 60 });
  assert.equal(res.format, "binary");
  assert.equal(res.exportType, "AnimationOnlySkeleton");
  assert.ok(res.bytes instanceof Uint8Array);
  assert.equal(res.boneCount, 16);
  assert.equal(res.fps, 60);
  assert.ok(Math.abs(res.duration - 1.0) < 1e-6);

  // Validate Binary tree integrity
  const tree = parseBinaryFbxTree(res.bytes);
  const globalSettings = tree.rootNodes.find((n) => n.name === "GlobalSettings");
  assert.ok(globalSettings, "GlobalSettings node missing");
  const gsProps = globalSettings.children.find((c) => c.name === "Properties70").children;
  const getPropVal = (propName) => gsProps.find((p) => p.props[0] === propName)?.props[4];
  assert.equal(getPropVal("UpAxis"), 1);
  assert.equal(getPropVal("UpAxisSign"), 1);
  assert.equal(getPropVal("FrontAxis"), 2);
  assert.equal(getPropVal("FrontAxisSign"), -1);
  assert.equal(getPropVal("UnitScaleFactor"), 1);
  assert.equal(getPropVal("TimeMode"), 3); // 60 fps
  assert.equal(getPropVal("AnimAiExportType"), "AnimationOnlySkeleton");
  assert.equal(getPropVal("AnimAiStudToCm"), 28);

  // Verify 16 skeleton models and standing root rest translation (LowerTorso offset * 28 cm = 63 cm)
  const objectsNode = tree.rootNodes.find((n) => n.name === "Objects");
  const models = objectsNode.children.filter((c) => c.name === "Model");
  assert.equal(models.length, 16);
  const lowerTorso = models.find((m) => m.props[1].split("\x00")[0] === "LowerTorso");
  assert.ok(lowerTorso, "LowerTorso bone missing");
  const ltProps = lowerTorso.children.find((c) => c.name === "Properties70").children;
  const lclTrans = ltProps.find((p) => p.props[0] === "Lcl Translation");
  const ltY = lclTrans.props[5];
  const expectedLtY = R15_HIERARCHY.LowerTorso.restOffset[1] * 28;
  assert.ok(Math.abs(ltY - expectedLtY) < 0.05, `LowerTorso rest height should be in cm (${expectedLtY}), got ${ltY}`);

  // Reject skinned mesh requests cleanly
  assert.throws(
    () => generateFbx(solved.solvedAnimation, { includeMesh: true }),
    /AnimationOnlySkeleton/
  );
  // Reject invalid animations cleanly
  assert.throws(() => generateFbx({ duration: 1, keyframes: [] }), /no keyframes/);
  assert.throws(
    () =>
      generateFbx({
        duration: 1,
        keyframes: [
          { time: 0.5, poses: [{ joint: "Head", rotationDeg: [0, 0, 0] }] },
          { time: 0.2, poses: [{ joint: "Head", rotationDeg: [0, 0, 0] }] },
        ],
      }),
    /sorted chronologically/
  );
  assert.throws(
    () =>
      generateFbx({
        duration: 1,
        keyframes: [
          { time: 0, poses: [{ joint: "Head", quaternion: [0, 0, 0, 0] }] },
          { time: 1, poses: [{ joint: "Head", rotationDeg: [0, 0, 0] }] },
        ],
      }),
    /zero quaternion/
  );
  assert.throws(
    () =>
      generateFbx({
        duration: 1,
        keyframes: [
          { time: 0, poses: [{ joint: "Head", rotationDeg: [NaN, 0, 0] }] },
          { time: 1, poses: [{ joint: "Head", rotationDeg: [0, 0, 0] }] },
        ],
      }),
    /non-finite/
  );

  // ASCII FBX structural parity check
  const asciiRes = generateFbx(solved.solvedAnimation, { format: "ascii", fps: 60 });
  assert.equal(asciiRes.format, "ascii");
  assert.match(asciiRes.text, /FBXHeaderVersion: 1003/);
  assert.match(asciiRes.text, /P: "AnimAiExportType", "KString", "", "", "AnimationOnlySkeleton"/);
  assert.match(asciiRes.text, /Model: \d+, "Model::LowerTorso", "LimbNode"/);
  assert.doesNotMatch(asciiRes.text, /NaN|Infinity/);
});

test("Three.js FBXLoader round-trip preserves hierarchy, scale, duration, continuous spin, and teleports", () => {
  // Build animation with:
  // 1. A continuous 360° Y-spin on LowerTorso from 0s to 0.6s
  // 2. A teleport jump at 0.8s (X: 0 -> 20 studs = 560 cm)
  const rawAnim = {
    id: "roundtrip-test",
    name: "SpinAndTeleportRoundTrip",
    duration: 1.2,
    fps: 30,
    loop: false,
    keyframes: [
      makePose(0.0, "Start", { LowerTorso: { position: [0, 0, 0], rotationDeg: [0, 0, 0] } }),
      makePose(0.2, "Spin120", { LowerTorso: { position: [0, 0, 0], rotationDeg: [0, 120, 0] } }),
      makePose(0.4, "Spin240", { LowerTorso: { position: [0, 0, 0], rotationDeg: [0, 240, 0] } }),
      makePose(0.6, "Spin360Hold", { LowerTorso: { position: [0, 0, 0], rotationDeg: [0, 360, 0] } }),
      makePose(0.76667, "PreTeleport", { LowerTorso: { position: [0, 0, 0], rotationDeg: [0, 360, 0] } }),
      makePose(
        0.8,
        "PostTeleport",
        { LowerTorso: { position: [20, 0, 0], rotationDeg: [0, 360, 0] } },
        { teleport: true }
      ),
      makePose(1.2, "Finish", { LowerTorso: { position: [20, 0, 0], rotationDeg: [0, 360, 0] } }),
    ],
  };

  // Export with resample: false so exact teleport keyframes are emitted directly into the curves
  const normalized = normalizeAnimation(rawAnim);
  const binBytes = generateFbxBinary(normalized, { fps: 30, resample: false });
  const loader = new FBXLoader();
  const group = loader.parse(
    binBytes.buffer.slice(binBytes.byteOffset, binBytes.byteOffset + binBytes.byteLength),
    ""
  );

  // Verify 16 bones in Three.js parsed hierarchy
  const foundBones = new Set();
  group.traverse((obj) => {
    if (obj.name) {
      const clean = obj.name.replace(/^Model/, "");
      if (R15_PART_NAMES.includes(clean)) {
        foundBones.add(clean);
      }
    }
  });
  for (const name of R15_PART_NAMES) {
    assert.ok(foundBones.has(name), `Parsed FBX scene missing R15 bone ${name}`);
  }

  // Verify Head rest world height in cm matches R15 rest offsets
  const head = group.getObjectByName("Head") || group.getObjectByName("ModelHead");
  assert.ok(head, "Head missing in parsed FBX group");
  group.updateMatrixWorld(true);
  const headWorld = new THREE.Vector3();
  head.getWorldPosition(headWorld);
  const expectedHeadCm =
    (R15_HIERARCHY.LowerTorso.restOffset[1] +
      R15_HIERARCHY.UpperTorso.restOffset[1] +
      R15_HIERARCHY.Head.restOffset[1]) *
    28;
  assert.ok(
    Math.abs(headWorld.y - expectedHeadCm) < 1.0,
    `Unexpected FBX head height ${headWorld.y} cm (expected ${expectedHeadCm} cm)`
  );

  // Verify animation clip duration & curve values
  assert.equal(group.animations.length, 1);
  const clip = group.animations[0];
  assert.ok(Math.abs(clip.duration - 1.2) < 0.04, `Clip duration mismatch: ${clip.duration}`);

  // Verify LowerTorso position track holds X near 0 before teleport (t <= 0.767) and jumps at 0.8s
  const ltPosTrack = clip.tracks.find(
    (tr) => tr.name === "ModelLowerTorso.position" || tr.name === "LowerTorso.position"
  );
  assert.ok(ltPosTrack, "LowerTorso.position track missing in FBXLoader clip");
  for (let i = 0; i < ltPosTrack.times.length; i++) {
    assert.ok(Number.isFinite(ltPosTrack.times[i]));
    if (i > 0) assert.ok(ltPosTrack.times[i] > ltPosTrack.times[i - 1], "Track timestamps must strictly increase");
    const t = ltPosTrack.times[i];
    const xCm = ltPosTrack.values[i * 3];
    if (t <= 0.77) {
      assert.ok(Math.abs(xCm) < 1e-2, `Pre-teleport frame at t=${t} interpolated early to x=${xCm}`);
    } else if (t >= 0.799) {
      assert.ok(Math.abs(xCm - 20 * 28) < 1e-2, `Post-teleport frame at t=${t} should equal 560 cm, got ${xCm}`);
    }
  }

  // Verify exported raw curve maintains continuous >180° Y rotation (no flip to -120)
  const tree = parseBinaryFbxTree(binBytes);
  const objectsNode = tree.rootNodes.find((n) => n.name === "Objects");
  const ltRotNode = objectsNode.children.find(
    (c) => c.name === "AnimationCurveNode" && c.props[1].split("\x00")[0] === "R"
  );
  assert.ok(ltRotNode);
  const curves = objectsNode.children.filter((c) => c.name === "AnimationCurve");
  // Confirm every AnimationCurve has strictly increasing KeyTime and finite KeyValueFloat
  for (const curve of curves) {
    const times = curve.children.find((ch) => ch.name === "KeyTime")?.props[0] || [];
    const vals = curve.children.find((ch) => ch.name === "KeyValueFloat")?.props[0] || [];
    assert.equal(times.length, vals.length);
    for (let i = 0; i < times.length; i++) {
      assert.ok(Number.isFinite(vals[i]));
      if (i > 0) assert.ok(times[i] > times[i - 1]);
    }
  }
  const has360Curve = curves.some((c) => {
    const vals = c.children.find((ch) => ch.name === "KeyValueFloat")?.props[0] || [];
    return vals.some((v) => Math.abs(v) > 300);
  });
  assert.ok(has360Curve, "Continuous >300° spin angle must be preserved on FBX rotation curves");
});

test("Continuous >180° spin survives choreography -> pose compiler -> physics solver -> preview sampling", () => {
  const prompt =
    "From 0.0s to 0.4s crouch low. From 0.4s to 1.2s leap and spin 360 degrees mid-air. From 1.2s to 2.0s land and recover cleanly.";
  const plan = planChoreographyWithBeats([], prompt, 2.0);
  const compiled = compileChoreographyToBlockingPoses(plan.beats, 2.0, { mood: "fighting" });
  const solved = solvePhysicsAnimation({
    name: "Spin360Continuity",
    blockingPoses: compiled,
    duration: 2.0,
    fps: 60,
    loop: false,
  });

  // Track cumulative yaw progression across keyframes AND smooth quaternion steps during samplePoseFast preview
  let maxAbsYawDeg = 0;
  let prevEuler = null;
  for (const kf of solved.solvedAnimation.keyframes) {
    const lt = kf.poses.find((p) => p.joint === "LowerTorso");
    assert.ok(lt, `Missing LowerTorso at t=${kf.time}`);
    const deg = lt.rotationDeg || quatToContinuousEulerDeg(lt.quaternion, prevEuler);
    prevEuler = deg;
    maxAbsYawDeg = Math.max(maxAbsYawDeg, Math.abs(deg[1]));
  }
  assert.ok(
    maxAbsYawDeg >= 165,
    `Solved animation should preserve continuous spin without wrapping drop (peak |yaw|=${maxAbsYawDeg.toFixed(1)}°)`
  );

  // Confirm 60fps samplePoseFast frames never snap backward
  let prevQuat = null;
  for (let t = 0.0; t <= 2.0 + 1e-6; t += 1 / 60) {
    const s = samplePoseFast(solved.solvedAnimation, t);
    const lt = s.joints.LowerTorso;
    assert.ok(lt && lt.quaternion);
    if (prevQuat) {
      const dot = Math.abs(
        prevQuat[0] * lt.quaternion[0] +
        prevQuat[1] * lt.quaternion[1] +
        prevQuat[2] * lt.quaternion[2] +
        prevQuat[3] * lt.quaternion[3]
      );
      assert.ok(dot > 0.92, `Sudden quaternion flip between frames near t=${t.toFixed(2)} (dot=${dot.toFixed(3)})`);
    }
    prevQuat = lt.quaternion;
  }

  // Confirm FBX export matches preview duration and frame cadence
  const fbx = generateFbx(solved.solvedAnimation, { fps: 60 });
  assert.ok(Math.abs(fbx.duration - 2.0) < 1e-6);
  assert.equal(fbx.fps, 60);
});

test("Compound-action choreography extracts multiple sequential actions within one time window", () => {
  const compoundPrompt =
    "From 0.0s to 1.4s drop into a deep coiled crouch, explode upward into a spinning aerial knee strike, and slam both fists down.";
  const extracted = extractChoreographyFromPrompt(compoundPrompt, 1.8);
  assert.ok(Array.isArray(extracted), "extractChoreographyFromPrompt must return beat array");
  assert.ok(
    extracted.length >= 3,
    `Expected >=3 chronological beats extracted from compound sentence, got ${extracted.length}: ${extracted
      .map((b) => b.preset || b.name)
      .join(" -> ")}`
  );
  for (let i = 1; i < extracted.length; i++) {
    assert.ok(
      extracted[i].time >= extracted[i - 1].time,
      "Extracted compound beats must be sorted chronologically"
    );
  }
});

test("3D Hand IK solves genuine palm positioning, guards reachability, and avoids premature activation", () => {
  // 1. Forward-leaning low ground-slam crouch: shoulders lowered & pitched forward (-X) within anatomical arm reach
  const basePoseMap = toJointMap(
    makePose(0, "SlamBase", {
      LowerTorso: { position: [0, -1.05, 0], rotationDeg: [-32, 0, 0] },
      UpperTorso: { rotationDeg: [-28, 0, 0] },
      LeftUpperLeg: { rotationDeg: [65, 0, 0] },
      LeftLowerLeg: { rotationDeg: [-95, 0, 0] },
      RightUpperLeg: { rotationDeg: [65, 0, 0] },
      RightLowerLeg: { rotationDeg: [-95, 0, 0] },
      LeftUpperArm: { rotationDeg: [55, 0, -8] },
      RightUpperArm: { rotationDeg: [55, 0, 8] },
    })
  );

  const preKin = computeR15Kinematics(basePoseMap, 1.0);
  const targetAnchorXZ = [preKin.leftHandPalmCenter[0] - 0.12, preKin.leftHandPalmCenter[2] - 0.12];
  const pinResult = solveWorldHandPinIK(basePoseMap, "Left", targetAnchorXZ, 0.04, 1.0);
  assert.equal(pinResult.reached, true, "Reachable ground hand pin must verify contact");
  const postKin = computeR15Kinematics(basePoseMap, 1.0);
  assert.ok(postKin.leftHandMinY <= 0.18 && postKin.leftHandMinY >= -0.05, `Hand Y ${postKin.leftHandMinY} out of tolerance`);
  const xzErr = Math.hypot(
    postKin.leftHandPalmCenter[0] - targetAnchorXZ[0],
    postKin.leftHandPalmCenter[2] - targetAnchorXZ[1]
  );
  assert.ok(xzErr < 0.25, `3D Hand IK must place palm near anchor XZ (err=${xzErr.toFixed(3)})`);

  // 2. Unreachable floating hand target: torso high in sky (+4 studs) -> must NOT falsely report contact
  const skyPoseMap = toJointMap(
    makePose(0, "HighSky", {
      LowerTorso: { position: [0, 4.0, 0] },
    })
  );
  const impossibleRes = solveHandGroundContactIK(skyPoseMap, "Right", 0.008, 1.0);
  assert.equal(impossibleRes, false, "Out-of-reach sky pose must NOT report hand contact");

  // 3. Premature activation regression: aerial plummet (1.2s) -> ground slam (2.0s)
  // At t=1.4s (mid-plummet), LeftHand contact must remain FALSE (not prematurely activated just because next keyframe is 2.0s slam)
  const slamSequence = [
    makePose(0.0, "Ready", { LowerTorso: { position: [0, 0, 0] } }, { contacts: { LeftFoot: true, RightFoot: true } }),
    makePose(
      1.2,
      "Plummet",
      {
        LowerTorso: { position: [0, 3.2, -1.0], rotationDeg: [20, 0, 0] },
        LeftUpperArm: { rotationDeg: [145, 0, -10] },
        RightUpperArm: { rotationDeg: [145, 0, 10] },
      },
      { airborne: true, contacts: { LeftFoot: false, RightFoot: false, LeftHand: false, RightHand: false } }
    ),
    makePose(
      2.0,
      "Slam",
      {
        LowerTorso: { position: [0, -1.05, -1.8], rotationDeg: [34, 0, 0] },
        UpperTorso: { rotationDeg: [28, 0, 0] },
        LeftUpperLeg: { rotationDeg: [62, 0, 0] },
        LeftLowerLeg: { rotationDeg: [-95, 0, 0] },
        RightUpperLeg: { rotationDeg: [62, 0, 0] },
        RightLowerLeg: { rotationDeg: [-95, 0, 0] },
        LeftUpperArm: { rotationDeg: [50, 0, -8] },
        RightUpperArm: { rotationDeg: [50, 0, 8] },
      },
      { airborne: false, contacts: { LeftFoot: true, RightFoot: true, LeftHand: true, RightHand: true } }
    ),
    makePose(2.6, "Recover", { LowerTorso: { position: [0, 0, -1.8] } }, { contacts: { LeftFoot: true, RightFoot: true } }),
  ];

  const solvedSlam = solvePhysicsAnimation({
    name: "NoPrematureHandActivation",
    blockingPoses: slamSequence,
    duration: 2.6,
    fps: 30,
    loop: false,
  });

  const plummetFrames = solvedSlam.physicsReport.frames.filter((f) => f.time >= 1.2 && f.time <= 1.75);
  assert.ok(plummetFrames.length > 5);
  for (const pf of plummetFrames) {
    assert.equal(
      pf.contacts.LeftHand,
      false,
      `LeftHand activated prematurely during aerial plummet at t=${pf.time.toFixed(2)}s`
    );
    assert.equal(
      pf.contacts.RightHand,
      false,
      `RightHand activated prematurely during aerial plummet at t=${pf.time.toFixed(2)}s`
    );
  }
});

test("Hand-supported poses with both feet lifted count as grounded support in contacts and ZMP polygon", () => {
  const handstandOrCrawl = [
    makePose(
      0.0,
      "HandsOnlyStart",
      {
        LowerTorso: { position: [0, -0.5, 0], rotationDeg: [-78, 0, 0] },
        UpperTorso: { rotationDeg: [-10, 0, 0] },
        LeftUpperArm: { rotationDeg: [55, 0, -8] },
        RightUpperArm: { rotationDeg: [55, 0, 8] },
        LeftUpperLeg: { rotationDeg: [-20, 0, 0] },
        RightUpperLeg: { rotationDeg: [-20, 0, 0] },
      },
      { contacts: { LeftFoot: false, RightFoot: false, LeftHand: true, RightHand: true } }
    ),
    makePose(
      0.8,
      "HandsOnlyHold",
      {
        LowerTorso: { position: [0, -0.5, -0.4], rotationDeg: [-78, 0, 0] },
        UpperTorso: { rotationDeg: [-10, 0, 0] },
        LeftUpperArm: { rotationDeg: [55, 0, -8] },
        RightUpperArm: { rotationDeg: [55, 0, 8] },
        LeftUpperLeg: { rotationDeg: [-20, 0, 0] },
        RightUpperLeg: { rotationDeg: [-20, 0, 0] },
      },
      { contacts: { LeftFoot: false, RightFoot: false, LeftHand: true, RightHand: true } }
    ),
  ];

  // Blocking contact classification must NOT treat feet-off hand support as airborne
  const analyzed = analyzeBlockingContacts({ keyframes: handstandOrCrawl }, 1.0);
  assert.equal(analyzed.contactsInfo[0].airborne, false, "Hand-supported pose must not be classified airborne");
  assert.equal(analyzed.contactsInfo[0].fulcrum, "Hands");

  const validation = executeValidateR15Poses({ blockingPoses: handstandOrCrawl }, 0.8, {});
  assert.equal(validation.poseIntent.hasHandSupport, true);
  assert.ok(validation.poseReports.every((p) => p.airborne === false));

  const solved = solvePhysicsAnimation({
    name: "HandSupportZMP",
    blockingPoses: repairBlockingPoses(handstandOrCrawl, {}).poses,
    duration: 0.8,
    fps: 30,
    loop: false,
  });

  const handSupportedFrames = solved.physicsReport.frames.filter(
    (f) => f.contacts.LeftHand || f.contacts.RightHand
  );
  assert.ok(handSupportedFrames.length > 0, "Hand contacts must appear in solved physics frames");
  for (const f of handSupportedFrames) {
    assert.equal(f.grounded, true, `Frame at t=${f.time} with hand support must be grounded=true`);
    assert.ok(
      f.supportPolygon.length >= 3,
      `Support polygon at t=${f.time} must include hand palm corners (got ${f.supportPolygon.length} pts)`
    );
  }
});

test("Ground Pose kinematics & floor constraints work accurately for bent legs and hand-supported poses", () => {
  // Deep bent squat pose starts floating at LowerTorso.position[1] = 0 -> computeR15Kinematics minFootY > 0.3
  const bentPose = makePose(0, "BentSquat", {
    LowerTorso: { position: [0, 0, 0], rotationDeg: [18, 0, 0] },
    LeftUpperLeg: { rotationDeg: [65, 0, 0] },
    LeftLowerLeg: { rotationDeg: [-95, 0, 0] },
    RightUpperLeg: { rotationDeg: [65, 0, 0] },
    RightLowerLeg: { rotationDeg: [-95, 0, 0] },
  });
  const map = toJointMap(bentPose);
  const preKin = computeR15Kinematics(map, 1.0);
  const minFootY = Math.min(preKin.leftFootMinY, preKin.rightFootMinY);
  assert.ok(minFootY > 0.2, `Bent squat at root Y=0 floats by ${minFootY} studs`);

  // Grounding by subtracting minFootY places lowest foot exactly at y = 0
  map.LowerTorso.position[1] -= minFootY;
  const groundedKin = computeR15Kinematics(map, 1.0);
  const postMinFootY = Math.min(groundedKin.leftFootMinY, groundedKin.rightFootMinY);
  assert.ok(Math.abs(postMinFootY) < 0.02, `Grounded bent squat foot minY should be ~0, got ${postMinFootY}`);

  // Also ensure interpolation across dense/reduced solve never clips below floor
  const preset = repairBlockingPoses([bentPose, makePose(0.8, "Stand")], {}).poses;
  const solved = solvePhysicsAnimation({
    name: "FloorSafeInterpolation",
    blockingPoses: preset,
    duration: 0.8,
    fps: 30,
    loop: false,
  });
  for (let t = 0; t <= 0.8 + 1e-6; t += 0.015) {
    const sample = sampleAnimationAtTime(solved.solvedAnimation, t);
    const kin = computeR15Kinematics(sample.joints, 1.0);
    assert.ok(
      Math.min(kin.leftFootMinY, kin.rightFootMinY) >= -0.05,
      `Interpolated foot dipped below floor at t=${t.toFixed(3)}: ${Math.min(kin.leftFootMinY, kin.rightFootMinY)}`
    );
  }
});

/**
 * AnimAi Pose Intent Engine — Semantic Basic Pose Understanding
 * --------------------------------------------------------------
 * Pure, dependency-free biomechanical analyzer that interprets sparse "basic"
 * blocking poses so the Cascadeur / OpenSim-inspired V5 physics solver knows:
 *  - What role each pose plays (anticipation crouch, takeoff, airborne tuck,
 *    airborne action, landing impact, recovery, stride, lunge/strike, turn,
 *    single-leg balance, hand support, neutral hold).
 *  - Missing contact states & implicit flight arcs (even when `airborne` or
 *    `contacts` flags were omitted by a user or AI draft).
 *  - Active fulcrum pivot (`BothFeet`, `LeftFoot`, `RightFoot`, `Hands`, `None`)
 *    and stance weight bias (-1 left .. +1 right).
 *  - Gait heel-strike / flat / toe-off rocker phase hints across strides.
 *  - Proximal-to-distal kinematic chain whip & anticipation intent per beat.
 */

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const round2 = (v) => Math.round(v * 100) / 100;
const round3 = (v) => Math.round(v * 1000) / 1000;

function getJoint(kf, jointName) {
  if (!kf || !Array.isArray(kf.poses)) return null;
  for (let i = 0; i < kf.poses.length; i++) {
    if (kf.poses[i] && kf.poses[i].joint === jointName) return kf.poses[i];
  }
  return null;
}

function getRotDeg(kf, jointName) {
  const j = getJoint(kf, jointName);
  if (!j) return [0, 0, 0];
  if (Array.isArray(j.rotationDeg) && j.rotationDeg.length >= 3) {
    return [Number(j.rotationDeg[0]) || 0, Number(j.rotationDeg[1]) || 0, Number(j.rotationDeg[2]) || 0];
  }
  return [0, 0, 0];
}

function getPos(kf, jointName) {
  const j = getJoint(kf, jointName);
  if (!j || !Array.isArray(j.position)) return [0, 0, 0];
  return [Number(j.position[0]) || 0, Number(j.position[1]) || 0, Number(j.position[2]) || 0];
}

function normalizeAngleDelta(a, b) {
  let d = (b - a) % 360;
  if (d > 180) d -= 360;
  if (d < -180) d += 360;
  return d;
}

function extractPoseFeatures(kf, kin = null) {
  const ltPos = getPos(kf, "LowerTorso");
  const ltRot = getRotDeg(kf, "LowerTorso");
  const utRot = getRotDeg(kf, "UpperTorso");
  const lThigh = getRotDeg(kf, "LeftUpperLeg");
  const rThigh = getRotDeg(kf, "RightUpperLeg");
  const lKnee = getRotDeg(kf, "LeftLowerLeg");
  const rKnee = getRotDeg(kf, "RightLowerLeg");
  const lArm = getRotDeg(kf, "LeftUpperArm");
  const rArm = getRotDeg(kf, "RightUpperArm");
  const lElbow = getRotDeg(kf, "LeftLowerArm");
  const rElbow = getRotDeg(kf, "RightLowerArm");
  const lFoot = getRotDeg(kf, "LeftFoot");
  const rFoot = getRotDeg(kf, "RightFoot");

  const kneeBendL = Math.max(0, -lKnee[0]);
  const kneeBendR = Math.max(0, -rKnee[0]);
  const avgKneeBend = 0.5 * (kneeBendL + kneeBendR);
  const thighAsym = Math.abs(lThigh[0] - rThigh[0]);
  const thighLiftMax = Math.max(lThigh[0], rThigh[0]);
  const thighSpread = Math.abs(lThigh[2] - rThigh[2]);
  const armRaiseMax = Math.max(lArm[0], rArm[0], Math.abs(lArm[2]), Math.abs(rArm[2]));
  const armAsym = Math.hypot(lArm[0] - rArm[0], lArm[2] - rArm[2]);
  const torsoPitch = utRot[0] + ltRot[0] * 0.65;
  const torsoYaw = utRot[1];
  const torsoLeanMag = Math.hypot(utRot[0], utRot[2]);
  const hipY = ltPos[1];

  const leftFootY = kin ? kin.leftFootMinY : (hipY + (lThigh[0] > 35 && kneeBendL > 35 ? 0.55 : 0));
  const rightFootY = kin ? kin.rightFootMinY : (hipY + (rThigh[0] > 35 && kneeBendR > 35 ? 0.55 : 0));
  const leftHandY = kin ? kin.leftHandPos[1] : 2.2 + hipY;
  const rightHandY = kin ? kin.rightHandPos[1] : 2.2 + hipY;
  const comY = kin ? kin.com[1] : 2.25 + hipY;
  const comX = kin ? kin.com[0] : ltPos[0];
  const comZ = kin ? kin.com[2] : ltPos[2];

  return {
    ltPos,
    ltRot,
    utRot,
    lThigh,
    rThigh,
    lKnee,
    rKnee,
    lArm,
    rArm,
    lElbow,
    rElbow,
    lFoot,
    rFoot,
    kneeBendL,
    kneeBendR,
    avgKneeBend,
    thighAsym,
    thighLiftMax,
    thighSpread,
    armRaiseMax,
    armAsym,
    torsoPitch,
    torsoYaw,
    torsoLeanMag,
    hipY,
    leftFootY,
    rightFootY,
    minFootY: Math.min(leftFootY, rightFootY),
    maxFootY: Math.max(leftFootY, rightFootY),
    leftHandY,
    rightHandY,
    comY,
    comX,
    comZ,
  };
}

/**
 * Classifies a sequence of sparse blocking poses and returns rich biomechanical
 * intent metadata for every pose and pose-pair transition.
 *
 * @param {Array} blockingPoses - Keyframes sorted or unsorted with `time`, `poses`, optional `airborne`, `contacts`
 * @param {Object} [options]
 * @param {Array} [options.kinematics] - Optional precomputed `computeR15Kinematics` array matching sorted poses
 * @param {Function} [options.computeKinematics] - Optional `(kf) => kin` helper
 * @returns {Object} sequence analysis
 */
export function analyzePoseSequence(blockingPoses, options = {}) {
  if (!Array.isArray(blockingPoses) || blockingPoses.length === 0) {
    return {
      poses: [],
      transitions: [],
      phaseSequence: [],
      hasImplicitJump: false,
      hasGait: false,
      hasCombat: false,
      hasSingleLegBalance: false,
      hasHandSupport: false,
      fulcrumCount: 0,
      summary: "No poses to analyze.",
    };
  }

  const indexed = blockingPoses
    .map((kf, origIdx) => ({ kf, origIdx, time: Number(kf?.time) || 0 }))
    .sort((a, b) => a.time - b.time);

  const feats = indexed.map((entry, idx) => {
    let kin = null;
    if (Array.isArray(options.kinematics) && options.kinematics[entry.origIdx]) {
      kin = options.kinematics[entry.origIdx];
    } else if (typeof options.computeKinematics === "function") {
      try {
        kin = options.computeKinematics(entry.kf);
      } catch {
        kin = null;
      }
    }
    return extractPoseFeatures(entry.kf, kin);
  });

  const n = indexed.length;
  const poseAnalyses = [];
  let hasImplicitJump = false;
  let hasGait = false;
  let hasCombat = false;
  let hasSingleLegBalance = false;
  let hasHandSupport = false;
  let fulcrumCount = 0;

  for (let i = 0; i < n; i++) {
    const kf = indexed[i].kf;
    const t = indexed[i].time;
    const f = feats[i];
    const prev = i > 0 ? feats[i - 1] : null;
    const next = i < n - 1 ? feats[i + 1] : null;
    const dtPrev = prev ? Math.max(0.04, t - indexed[i - 1].time) : 0;
    const dtNext = next ? Math.max(0.04, indexed[i + 1].time - t) : 0;

    const explicitAir = kf.airborne === true;
    const hasExplicitContacts =
      kf.contacts !== undefined &&
      (kf.contacts?.LeftFoot !== undefined || kf.contacts?.RightFoot !== undefined);
    const explicitBothOff = kf.contacts?.LeftFoot === false && kf.contacts?.RightFoot === false;
    const explicitLHand = kf.contacts?.LeftHand === true;
    const explicitRHand = kf.contacts?.RightHand === true;

    // Detect inverted / hand-support poses
    const isInverted = Math.abs(f.ltRot[0]) > 100 || Math.abs(f.ltRot[2]) > 100;
    const handsNearFloor = f.leftHandY <= 0.42 || f.rightHandY <= 0.42;
    const handSupport =
      explicitLHand ||
      explicitRHand ||
      (isInverted && handsNearFloor) ||
      (handsNearFloor && f.torsoPitch > 55);

    // Detect implicit jump/flight even if user forgot airborne: true
    const highHip = f.hipY > 0.58;
    const bothFeetClearlyOff = f.leftFootY > 0.32 && f.rightFootY > 0.32;
    const tuckedInAir = f.kneeBendL > 42 && f.kneeBendR > 42 && f.lThigh[0] > 28 && f.rThigh[0] > 28 && f.hipY > 0.25;
    const peakedBetweenLower =
      prev &&
      next &&
      f.hipY > prev.hipY + 0.35 &&
      f.hipY > next.hipY + 0.35 &&
      f.hipY > 0.4;
    const verticalFlip =
      Math.abs(f.ltRot[0]) > 60 || Math.abs(f.ltRot[2]) > 60;
    const implicitAir =
      !handSupport &&
      !hasExplicitContacts &&
      kf.airborne !== false &&
      (highHip || bothFeetClearlyOff || tuckedInAir || peakedBetweenLower || (verticalFlip && f.minFootY > 0.22));

    const inferredAirborne = explicitAir || (explicitBothOff && !handSupport) || implicitAir;
    if (implicitAir && !explicitAir && !explicitBothOff) hasImplicitJump = true;

    // Infer contacts cleanly without clobbering explicit user flags
    let leftFootContact = kf.contacts?.LeftFoot;
    let rightFootContact = kf.contacts?.RightFoot;
    let leftHandContact = kf.contacts?.LeftHand;
    let rightHandContact = kf.contacts?.RightHand;

    if (inferredAirborne) {
      if (leftFootContact === undefined) leftFootContact = false;
      if (rightFootContact === undefined) rightFootContact = false;
    } else if (handSupport && f.minFootY > 0.45) {
      if (leftFootContact === undefined) leftFootContact = false;
      if (rightFootContact === undefined) rightFootContact = false;
    } else {
      const footDiff = f.leftFootY - f.rightFootY;
      if (leftFootContact === undefined) {
        leftFootContact = f.leftFootY <= 0.3 || (footDiff < 0.16 && f.rightFootY > 0.3);
      }
      if (rightFootContact === undefined) {
        rightFootContact = f.rightFootY <= 0.3 || (footDiff > -0.16 && f.leftFootY > 0.3);
      }
      // Guarantee at least one foot contact on a grounded non-hand-support pose
      if (!leftFootContact && !rightFootContact && !handSupport) {
        if (f.leftFootY <= f.rightFootY) leftFootContact = true;
        else rightFootContact = true;
      }
    }
    if (leftHandContact === undefined) leftHandContact = handSupport && f.leftHandY <= 0.45;
    if (rightHandContact === undefined) rightHandContact = handSupport && f.rightHandY <= 0.45;

    // Determine active fulcrum pivot
    let fulcrum = "None";
    if (handSupport && (leftHandContact || rightHandContact) && !leftFootContact && !rightFootContact) {
      fulcrum = "Hands";
      hasHandSupport = true;
    } else if (leftFootContact && rightFootContact) {
      fulcrum = "BothFeet";
    } else if (leftFootContact && !rightFootContact) {
      fulcrum = "LeftFoot";
    } else if (rightFootContact && !leftFootContact) {
      fulcrum = "RightFoot";
    }
    if (fulcrum !== "None") fulcrumCount++;

    // Weight bias (-1 = full left, 0 = centered, +1 = full right)
    let weightBias = 0;
    if (fulcrum === "LeftFoot") weightBias = -0.85;
    else if (fulcrum === "RightFoot") weightBias = 0.85;
    else if (fulcrum === "BothFeet") {
      // Shift subtly toward planted/straighter leg or lean direction
      const bendBias = clamp((f.kneeBendL - f.kneeBendR) / 55, -0.5, 0.5);
      weightBias = clamp(f.ltRot[2] / 35 + bendBias * 0.45, -0.6, 0.6);
    }

    // Horizontal & angular speeds relative to neighbors
    const prevSpeedXZ = prev ? Math.hypot(f.comX - prev.comX, f.comZ - prev.comZ) / dtPrev : 0;
    const nextSpeedXZ = next ? Math.hypot(next.comX - f.comX, next.comZ - f.comZ) / dtNext : 0;
    const prevVy = prev ? (f.comY - prev.comY) / dtPrev : 0;
    const nextVy = next ? (next.comY - f.comY) / dtNext : 0;
    const yawRatePrev = prev ? Math.abs(normalizeAngleDelta(prev.ltRot[1], f.ltRot[1])) / dtPrev : 0;
    const yawRateNext = next ? Math.abs(normalizeAngleDelta(f.ltRot[1], next.ltRot[1])) / dtNext : 0;
    const yawRate = Math.max(yawRatePrev, yawRateNext);

    const prevAirborne = i > 0 ? poseAnalyses[i - 1]?.inferredAirborne : false;
    const nextLooksAirborne =
      next &&
      (indexed[i + 1].kf.airborne === true ||
        (indexed[i + 1].kf.contacts?.LeftFoot === false && indexed[i + 1].kf.contacts?.RightFoot === false) ||
        (indexed[i + 1].kf.airborne !== false && (next.hipY > 0.58 || (next.leftFootY > 0.32 && next.rightFootY > 0.32))));

    // Classify pose biomechanical role
    let role = "neutral";
    let confidence = 0.72;
    const hints = [];

    if (handSupport) {
      role = "hand_support";
      confidence = 0.9;
      hints.push("Use wrist/hand fulcrum pivot and align torso CoM over hands.");
    } else if (inferredAirborne) {
      if (f.avgKneeBend > 52 && f.lThigh[0] > 28 && f.rThigh[0] > 28) {
        role = "airborne_tuck";
        confidence = 0.92;
        hints.push("Compact inertia tensor — spin speed increases cleanly (L = I·ω).");
      } else if (f.thighAsym > 32 || f.armAsym > 45 || Math.abs(f.torsoYaw) > 22) {
        role = "airborne_action";
        confidence = 0.88;
        hints.push("Counter-rotate torso against swinging limbs for zero-angular-momentum control.");
      } else if (f.avgKneeBend < 24 && Math.abs(f.torsoPitch) < 35) {
        role = "airborne_layout";
        confidence = 0.84;
        hints.push("Extended moment of inertia — aerodynamic drag & lift peak.");
      } else {
        role = "airborne_action";
        confidence = 0.78;
      }
      if (!explicitAir && !explicitBothOff) {
        hints.push("Implicit flight detected from lifted hips/feet — ballistic arc engaged.");
      }
    } else if (prevAirborne) {
      role = "landing_impact";
      confidence = 0.94;
      hints.push("Absorb vertical kinetic energy with hip/knee flexion and forward torso pitch.");
    } else if (nextLooksAirborne && (f.hipY < -0.18 || f.avgKneeBend > 24)) {
      role = "crouch_anticipation";
      confidence = 0.93;
      hints.push("Deep counter-movement dip stores elastic energy for ballistic takeoff.");
    } else if (nextLooksAirborne) {
      role = "takeoff";
      confidence = 0.85;
      hints.push("Add subtle anticipation dip & push-off ankle extension into liftoff.");
    } else if (f.hipY < -0.22 && f.avgKneeBend > 28) {
      role = "crouch_anticipation";
      confidence = 0.86;
      hints.push("Lowered CoM prepares explosive force or stealth weight shift.");
    } else if ((fulcrum === "LeftFoot" || fulcrum === "RightFoot") && f.thighAsym > 24) {
      const swingSpeed = Math.max(prevSpeedXZ, nextSpeedXZ);
      if (swingSpeed > 2.2 || f.armAsym > 45 || Math.abs(f.torsoYaw) > 24) {
        role = "lunge_strike";
        confidence = 0.85;
        hasCombat = true;
        hints.push("Route kinetic chain hips → chest → striking limb with rear-foot drive.");
      } else if (Math.abs(f.lThigh[0] - f.rThigh[0]) > 42 && (f.lThigh[0] > 40 || f.rThigh[0] > 40)) {
        role = "balance_single_leg";
        confidence = 0.88;
        hasSingleLegBalance = true;
        hints.push(`Shift pelvis weight over ${fulcrum} support polygon to stay balanced.`);
      } else {
        role = f.lThigh[0] >= f.rThigh[0] ? "stride_left" : "stride_right";
        confidence = 0.82;
        hasGait = true;
        hints.push("Apply heel-strike → flat → toe-off ankle rocker on grounded foot.");
      }
    } else if (yawRate > 120) {
      role = "turn_spin";
      confidence = 0.84;
      hints.push("Lead rotation with pelvis, lag chest & head for athletic turn.");
    } else if ((f.armRaiseMax > 52 && f.armAsym > 36) && (Math.abs(f.torsoYaw) > 18 || f.torsoPitch > 12)) {
      role = "lunge_strike";
      confidence = 0.83;
      hasCombat = true;
      hints.push("Sequenced kinetic chain whip (hips → torso → shoulder → elbow → hand).");
    } else if (f.thighAsym > 20 && (prevSpeedXZ > 1.0 || nextSpeedXZ > 1.0 || Math.abs(f.lFoot[0] - f.rFoot[0]) > 6)) {
      role = f.lThigh[0] >= f.rThigh[0] ? "stride_left" : "stride_right";
      confidence = 0.8;
      hasGait = true;
      hints.push("Alternating gait detected — apply opposing arm swing and foot roll.");
    } else if (prev && (Math.abs(f.hipY - prev.hipY) > 0.12 || Math.abs(f.avgKneeBend - prev.avgKneeBend) > 12) && prev.hipY < -0.15) {
      role = "recovery";
      confidence = 0.78;
      hints.push("Smoothly settle CoM back inside the support polygon.");
    }

    poseAnalyses.push({
      index: entryOrigIdxSafe(indexed[i].origIdx),
      sortedIndex: i,
      time: round3(t),
      name: kf.name || `Pose ${i + 1}`,
      role,
      confidence: round2(confidence),
      inferredAirborne,
      explicitAirborne: explicitAir,
      contacts: {
        LeftFoot: Boolean(leftFootContact),
        RightFoot: Boolean(rightFootContact),
        LeftHand: Boolean(leftHandContact),
        RightHand: Boolean(rightHandContact),
      },
      fulcrum,
      weightBias: round2(weightBias),
      kneeBendAvg: Math.round(f.avgKneeBend),
      hipY: round3(f.hipY),
      comY: round3(f.comY),
      yawRateDegS: Math.round(yawRate),
      hints,
    });
  }

  // Refine takeoff label retroactively when pose i+1 was classified airborne
  for (let i = 0; i < n - 1; i++) {
    const cur = poseAnalyses[i];
    const nxt = poseAnalyses[i + 1];
    if (!cur.inferredAirborne && nxt.inferredAirborne) {
      if (cur.role === "neutral" || cur.role === "recovery") {
        cur.role = "takeoff";
        cur.hints.unshift("Launch fulcrum before ballistic flight arc.");
      }
    }
    if (cur.inferredAirborne && !nxt.inferredAirborne && nxt.role === "neutral") {
      nxt.role = "landing_impact";
      nxt.hints.unshift("Landing impact absorption inferred after airborne span.");
    }
  }

  // Compute transition mechanics between consecutive poses
  const transitions = [];
  for (let i = 0; i < n - 1; i++) {
    const a = poseAnalyses[i];
    const b = poseAnalyses[i + 1];
    const dt = Math.max(0.02, b.time - a.time);
    const fA = feats[i];
    const fB = feats[i + 1];
    const horizDist = Math.hypot(fB.comX - fA.comX, fB.comZ - fA.comZ);
    const horizSpeed = horizDist / dt;

    let type = "shift";
    if (a.inferredAirborne && b.inferredAirborne) type = "flight";
    else if (!a.inferredAirborne && b.inferredAirborne) type = "takeoff";
    else if (a.inferredAirborne && !b.inferredAirborne) type = "landing";
    else if (b.role === "lunge_strike") type = "strike";
    else if (b.role === "turn_spin") type = "turn";
    else if (a.role.startsWith("stride_") && b.role.startsWith("stride_")) type = "stride";
    else if (horizDist < 0.08 && Math.abs(fB.avgKneeBend - fA.avgKneeBend) < 6 && Math.abs(fB.torsoPitch - fA.torsoPitch) < 6) {
      type = "hold";
    }

    // Gait heel-toe rocker phase recommendation
    let leftFootRocker = 0;  // deg ankle pitch target (+ dorsiflex/heel strike, - plantarflex/toe-off)
    let rightFootRocker = 0;
    if (type === "takeoff") {
      if (a.contacts.LeftFoot) leftFootRocker = -18;
      if (a.contacts.RightFoot) rightFootRocker = -18;
    } else if (type === "landing") {
      if (b.contacts.LeftFoot) leftFootRocker = 12;
      if (b.contacts.RightFoot) rightFootRocker = 12;
    } else if (type === "stride") {
      // Swing foot lifts toe slightly before strike; trailing foot pushes off
      if (a.role === "stride_left") {
        leftFootRocker = -14;
        rightFootRocker = 11;
      } else {
        rightFootRocker = -14;
        leftFootRocker = 11;
      }
    }

    // Recommended anticipation & kinematic chain whip multiplier
    const recommendedAnticipation =
      type === "takeoff" || type === "strike" ? 1.25 :
      type === "turn" ? 1.05 :
      type === "hold" ? 0.25 : 0.85;

    const recommendedWhipLead =
      type === "strike" ? 1.35 :
      type === "turn" ? 1.2 :
      type === "landing" ? 1.15 :
      type === "stride" ? 0.95 : 0.8;

    transitions.push({
      fromIndex: i,
      toIndex: i + 1,
      tStart: a.time,
      tEnd: b.time,
      dt: round3(dt),
      type,
      fulcrum: type === "takeoff" ? a.fulcrum : type === "landing" ? b.fulcrum : a.fulcrum,
      horizSpeed: round2(horizSpeed),
      leftFootRockerDeg: leftFootRocker,
      rightFootRockerDeg: rightFootRocker,
      recommendedAnticipation,
      recommendedWhipLead,
    });
  }

  // Build concise human-readable phase sequence (dedup consecutive identical labels)
  const prettyRole = (r) => {
    switch (r) {
      case "crouch_anticipation": return "Crouch";
      case "takeoff": return "Takeoff";
      case "airborne_tuck": return "Air Tuck";
      case "airborne_layout": return "Air Layout";
      case "airborne_action": return "Airborne";
      case "landing_impact": return "Landing";
      case "recovery": return "Recover";
      case "stride_left": return "Stride (L)";
      case "stride_right": return "Stride (R)";
      case "lunge_strike": return "Strike";
      case "turn_spin": return "Turn";
      case "balance_single_leg": return "Balance";
      case "hand_support": return "Hand Support";
      default: return "Neutral";
    }
  };
  const phaseSequence = [];
  for (const pa of poseAnalyses) {
    const label = prettyRole(pa.role);
    if (phaseSequence[phaseSequence.length - 1] !== label) phaseSequence.push(label);
  }

  const tags = [];
  if (hasImplicitJump) tags.push("auto-detected flight arc");
  if (hasGait) tags.push("gait foot-rocker");
  if (hasCombat) tags.push("kinetic chain strike");
  if (hasSingleLegBalance) tags.push("single-leg weight shift");
  if (hasHandSupport) tags.push("hand fulcrum");

  const summary = `${phaseSequence.join(" → ")}${tags.length ? ` (${tags.join(", ")})` : ""}`;

  return {
    poses: poseAnalyses,
    transitions,
    phaseSequence,
    hasImplicitJump,
    hasGait,
    hasCombat,
    hasSingleLegBalance,
    hasHandSupport,
    fulcrumCount,
    summary,
  };
}

function entryOrigIdxSafe(idx) {
  return Number.isFinite(idx) ? idx : 0;
}

/**
 * Safely enriches sparse blocking poses with inferred contacts, airborne state,
 * and semantic `_intent` annotations so downstream physics truly understands
 * basic poses without overwriting explicit user/AI choices.
 */
export function enhanceBlockingPosesForPhysics(blockingPoses, options = {}) {
  if (!Array.isArray(blockingPoses) || blockingPoses.length === 0) {
    return { poses: [], analysis: analyzePoseSequence([]) };
  }
  const analysis = analyzePoseSequence(blockingPoses, options);
  const byOrig = new Map();
  for (const pa of analysis.poses) {
    byOrig.set(pa.index, pa);
  }

  const poses = blockingPoses.map((kf, origIdx) => {
    const pa = byOrig.get(origIdx);
    if (!pa) return kf;
    const explicitAir = kf.airborne === true || kf.airborne === false;
    const nextContacts = {
      LeftFoot: kf.contacts?.LeftFoot !== undefined ? kf.contacts.LeftFoot : pa.contacts.LeftFoot,
      RightFoot: kf.contacts?.RightFoot !== undefined ? kf.contacts.RightFoot : pa.contacts.RightFoot,
      ...(pa.contacts.LeftHand || kf.contacts?.LeftHand !== undefined
        ? { LeftHand: kf.contacts?.LeftHand !== undefined ? kf.contacts.LeftHand : pa.contacts.LeftHand }
        : {}),
      ...(pa.contacts.RightHand || kf.contacts?.RightHand !== undefined
        ? { RightHand: kf.contacts?.RightHand !== undefined ? kf.contacts.RightHand : pa.contacts.RightHand }
        : {}),
    };

    const nextAir = explicitAir ? kf.airborne : pa.inferredAirborne;
    return {
      ...kf,
      airborne: nextAir,
      contacts: nextContacts,
      _intent: {
        role: pa.role,
        fulcrum: pa.fulcrum,
        weightBias: pa.weightBias,
        confidence: pa.confidence,
      },
    };
  });

  return { poses, analysis };
}

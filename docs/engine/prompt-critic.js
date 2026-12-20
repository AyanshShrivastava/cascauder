/**
 * AnimAi Prompt-Aware Pose Critic & Auto-Polisher
 * -----------------------------------------------
 * Deterministic, generalizable semantic verifier that inspects ANY drafted
 * Roblox R15 blocking pose sequence (from a tiny 3B model, `gemini-3.1-flash-lite`,
 * or `gemini-helium`) against the user's natural-language prompt and timing windows.
 *
 * It fixes the exact failure modes weak models exhibit in one-shot generation:
 * - Floating early during grounded anticipation/crouch windows
 * - Timid silhouettes (shallow crouch, weak knee tuck, low jump apex, flat torso)
 * - Missing iconic sub-poses (overhead clasped fists, wide-legged ground slam)
 * - Flat axial twist during spinning/twisting aerial strikes
 * - Slumped, off-axis, or floating final recovery stances
 *
 * Crucially, it only reinforces cues that are explicitly present in the prompt
 * AND missing/weak in the pose, leaving already-strong poses untouched.
 */

import { eulerDegToQuat, R15_PART_NAMES } from "./easing.js";
import { computeR15Kinematics } from "./physics-solver.js";
import { ARM_SUBPOSES, LEG_SUBPOSES } from "./pose-library.js";

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const round2 = (v) => Math.round(v * 100) / 100;
const JOINTS_NO_ROOT = R15_PART_NAMES.filter((j) => j !== "HumanoidRootPart");

/* ==========================================================================
   1. Time-Window Parsing
   ========================================================================== */

export function extractTimeWindows(prompt, duration = 2.0) {
  const safeDur = Math.max(0.4, Number(duration) || 2.0);
  const text = String(prompt || "").trim();
  if (!text) return [{ start: 0, end: safeDur, text: "" }];

  const windows = [];
  // Matches: "From 0.0s to 0.5s, ...", "0.5s-1.2s: ...", "Between 1.2s and 2.0s ..."
  const re =
    /(?:from|between)?\s*(\d+(?:\.\d+)?)\s*s?\s*(?:to|and|-|–|—)\s*(\d+(?:\.\d+)?)\s*s?\s*[,:;]?\s*([^.;!?\n]+(?:[.!?](?!\s*(?:from|between|\d+(?:\.\d+)?\s*s?\s*(?:to|and|-|–|—)))[^.;!?\n]*)*)/gi;

  let m;
  while ((m = re.exec(text)) !== null) {
    const start = clamp(parseFloat(m[1]), 0, safeDur);
    const end = clamp(parseFloat(m[2]), 0, safeDur);
    const clause = String(m[3] || "").trim();
    if (end > start && clause.length >= 3) {
      windows.push({ start, end, text: clause });
    }
  }

  if (windows.length === 0) {
    return [{ start: 0, end: safeDur, text }];
  }
  windows.sort((a, b) => a.start - b.start);
  return windows;
}

export function detectBeatCues(text) {
  const s = String(text || "");
  return {
    crouchCoil: /\b(crouch|coil|coiled|anticipation|squat|duck|drop\s+low|low\s+stance)\b/i.test(s),
    armsPulledBack:
      /\b(arms?\s+pulled\s+back|pull(ed|s|ing)?\s+(both\s+)?arms?\s+back|draw(n|s|ing)?\s+arms?\s+back|arms?\s+back|elbows?\s+back)\b/i.test(s),
    aerial:
      /\b(jump|leap|high[- ]flying|mid[- ]air|airborne|soar|vault|explode\s+upward|launch\s+up|apex|flying\s+knee|flying\s+kick|plummet|flip|somersault)\b/i.test(s),
    launchUp: /\b(explode\s+upward|launch\s+up|takeoff|take[- ]off|spring\s+up|leap\s+up)\b/i.test(s),
    plummet: /\b(plummet|heavy\s+gravity|dive\s+down|crashing\s+down|slam\s+downward|descend)\b/i.test(s),
    spinTwist: /\b(spin|spinning|360|twist|twisting|rotate|whirl|tornado|pirouette)\b/i.test(s),
    flyingKnee: /\b(flying\s+knee|knee\s+strike|driving\s+knee|knee\s+up)\b/i.test(s),
    kick: /\b(flying\s+kick|side\s+kick|roundhouse|jump\s+kick|kick)\b/i.test(s),
    flip: /\b(backflip|frontflip|somersault|flip)\b/i.test(s),
    overheadClasped:
      /\b(clasped\s+fists?|overhead|high\s+above\s+(their|the|his|her)?\s*head|above\s+(their|the|his|her)?\s*head|raise(s|d|ing)?\s+both\s+(clasped\s+)?(fists?|arms?|hands?)|both\s+fists?\s+high)\b/i.test(s),
    groundSlam:
      /\b(slam|smash|pound|crush|hammer)\b.{0,35}\b(ground|floor|earth|fists?|hands?)\b|\bground\s+slam\b|\bfist\s+slam\b|\bboth\s+fists?\s+into\s+the\s+ground\b/i.test(s),
    wideStance: /\b(wide[- ]legged|wide\s+stance|spread\s+legs?|wide\s+landing|planted\s+wide)\b/i.test(s),
    deepKneeBend: /\b(deep\s+knee\s+bend|heavy\s+shock|absorb(ing)?\s+the\s+(heavy\s+)?shock|deep\s+landing)\b/i.test(s),
    readyRecover:
      /\b(recover|recovery|ready\s+fighting|fighting\s+stance|balanced[,\s]+ready|guard\s+stance|combat\s+stance|return\s+to\s+a?\s*stance)\b/i.test(s),
    punch: /\b(jab|cross|punch|uppercut|hook)\b/i.test(s),
    slash: /\b(slash|cleave|sword\s+swing|blade\s+swing)\b/i.test(s),
  };
}

function isGroundedCue(cues) {
  return Boolean(
    cues.crouchCoil || cues.groundSlam || cues.deepKneeBend || cues.readyRecover
  );
}

/* ==========================================================================
   2. Pose Map Helpers
   ========================================================================== */

function getJoint(kf, joint) {
  if (!Array.isArray(kf.poses)) kf.poses = [];
  let entry = kf.poses.find((p) => p.joint === joint);
  if (!entry) {
    entry = { joint, position: [0, 0, 0], rotationDeg: [0, 0, 0] };
    kf.poses.push(entry);
  }
  if (!Array.isArray(entry.position) || entry.position.length < 3) {
    entry.position = [0, 0, 0];
  }
  if (!Array.isArray(entry.rotationDeg) || entry.rotationDeg.length < 3) {
    entry.rotationDeg = [0, 0, 0];
  }
  return entry;
}

function applySubPose(kf, subPose) {
  if (!subPose) return;
  for (const [joint, rot] of Object.entries(subPose)) {
    const entry = getJoint(kf, joint);
    entry.rotationDeg = [rot[0], rot[1], rot[2]];
  }
}

function ensureAllJoints(kf) {
  for (const j of JOINTS_NO_ROOT) getJoint(kf, j);
}

function buildKinMap(kf) {
  const map = { HumanoidRootPart: { position: [0, 0, 0], quaternion: [0, 0, 0, 1] } };
  for (const p of kf.poses || []) {
    map[p.joint] = {
      position: p.position || [0, 0, 0],
      quaternion: eulerDegToQuat(p.rotationDeg || [0, 0, 0], "XYZ"),
    };
  }
  return map;
}

function seatGrounded(kf, massScale = 1.0) {
  const kin = computeR15Kinematics(buildKinMap(kf), massScale);
  const minFootY = Math.min(kin.leftFootMinY, kin.rightFootMinY);
  if (Number.isFinite(minFootY) && Math.abs(minFootY) > 0.02) {
    const lt = getJoint(kf, "LowerTorso");
    lt.position[1] = round2(clamp(lt.position[1] - minFootY + 0.01, -1.25, 0.35));
    return true;
  }
  return false;
}

function cloneKeyframe(kf) {
  return {
    ...kf,
    contacts: kf.contacts ? { ...kf.contacts } : undefined,
    poses: (kf.poses || []).map((p) => ({
      ...p,
      position: Array.isArray(p.position) ? [...p.position] : [0, 0, 0],
      rotationDeg: Array.isArray(p.rotationDeg) ? [...p.rotationDeg] : [0, 0, 0],
    })),
  };
}

function pickPrimaryWindow(t, windows, kf = null) {
  if (!windows.length) return { start: 0, end: 1, text: "", cues: detectBeatCues("") };

  const containing = windows.filter((w) => t >= w.start - 0.03 && t <= w.end + 0.03);
  if (containing.length === 1) return containing[0];
  if (containing.length > 1) {
    const kfName = String(kf?.name || "");
    const looksAerialName = /\b(plummet|dive|air|mid[-_ ]?air|fall|apex|launch|leap|fly|jump|spin|overhead|clasp)\b/i.test(kfName);
    const looksGroundedName = /\b(crouch|coil|slam|ground|land|shock|recover|ready|guard|stance)\b/i.test(kfName);

    if (looksAerialName && !looksGroundedName) {
      const airWin = containing.find((w) => w.cues.aerial || w.cues.plummet || w.cues.overheadClasped);
      if (airWin) return airWin;
    }
    if (looksGroundedName && !looksAerialName) {
      const grdWin = containing.find((w) => isGroundedCue(w.cues) && !w.cues.aerial);
      if (grdWin) return grdWin;
    }

    // Prefer a grounded window on boundaries when the pose name is ambiguous
    // so crouch/slam finishes stay planted instead of floating early.
    const groundedBoundary = containing.find(
      (w) => isGroundedCue(w.cues) && !w.cues.aerial
    );
    if (groundedBoundary) return groundedBoundary;
    // Otherwise prefer the window whose midpoint is closest
    return containing.sort(
      (a, b) =>
        Math.abs(t - (a.start + a.end) * 0.5) -
        Math.abs(t - (b.start + b.end) * 0.5)
    )[0];
  }

  // Fallback to closest window
  let best = windows[0];
  let bestDist = Infinity;
  for (const w of windows) {
    const d = t < w.start ? w.start - t : t > w.end ? t - w.end : 0;
    if (d < bestDist) {
      bestDist = d;
      best = w;
    }
  }
  return best;
}

function makeBlankGroundedPose(time, name) {
  const kf = {
    time: round2(time),
    name,
    airborne: false,
    contacts: { LeftFoot: true, RightFoot: true },
    poses: [],
  };
  ensureAllJoints(kf);
  applySubPose(kf, ARM_SUBPOSES.guard);
  applySubPose(kf, LEG_SUBPOSES.ready);
  return kf;
}

/* ==========================================================================
   3. Main Prompt-Aware Critic & Auto-Polisher
   ========================================================================== */

export function auditAndPolishPosesForPrompt(
  blockingPoses,
  prompt,
  duration = 2.0,
  physicsOpts = {}
) {
  if (!Array.isArray(blockingPoses) || blockingPoses.length === 0) {
    return { poses: [], auditNotes: [], correctionsApplied: 0, windows: [] };
  }

  const safeDur = Math.max(0.4, Number(duration) || blockingPoses[blockingPoses.length - 1]?.time || 2.0);
  const massScale = (physicsOpts.massKg ?? 72) / 72;
  const maxAirH = Number.isFinite(physicsOpts.maxAirHeight) ? physicsOpts.maxAirHeight : 4.2;

  const rawWindows = extractTimeWindows(prompt, safeDur);
  const windows = rawWindows.map((w) => ({ ...w, cues: detectBeatCues(w.text) }));
  const hasExplicitWindows =
    windows.length > 1 ||
    (windows.length === 1 && (windows[0].start > 0.05 || windows[0].end < safeDur - 0.05));
  const globalCues = detectBeatCues(prompt);

  const poses = blockingPoses
    .map(cloneKeyframe)
    .sort((a, b) => (Number(a.time) || 0) - (Number(b.time) || 0));

  for (const kf of poses) ensureAllJoints(kf);

  const auditNotes = [];
  let correctionsApplied = 0;

  // Ensure every explicit time window has at least one representative keyframe
  if (hasExplicitWindows) {
    for (let wi = 0; wi < windows.length; wi++) {
      const w = windows[wi];
      const hasBeatInside = poses.some(
        (kf) => kf.time >= w.start - 0.06 && kf.time <= w.end + 0.06
      );
      if (!hasBeatInside && poses.length < 12) {
        const midT = round2((w.start + w.end) * 0.5);
        const inserted = makeBlankGroundedPose(midT, `Beat_W${wi + 1}`);
        if (w.cues.aerial && !isGroundedCue(w.cues)) {
          inserted.airborne = true;
          inserted.contacts = { LeftFoot: false, RightFoot: false };
          getJoint(inserted, "LowerTorso").position[1] = 2.4;
        }
        poses.push(inserted);
        auditNotes.push(`Added missing keyframe at ${midT}s for window "${w.text.slice(0, 40)}"`);
        correctionsApplied++;
      }
    }
    poses.sort((a, b) => a.time - b.time);

    // For crucial aerial windows that span >= 0.55s and ask for overhead/plummet/spin,
    // verify a keyframe lands solidly inside (not only at start boundary)
    for (const w of windows) {
      const span = w.end - w.start;
      if (span >= 0.55 && (w.cues.overheadClasped || w.cues.flyingKnee)) {
        const insideStrict = poses.some(
          (kf) => kf.time > w.start + 0.08 && kf.time < w.end - 0.04
        );
        if (!insideStrict && poses.length < 12) {
          const midT = round2(w.start + span * 0.55);
          const inserted = makeBlankGroundedPose(
            midT,
            w.cues.overheadClasped ? "Overhead_Dive" : "Aerial_Strike"
          );
          inserted.airborne = true;
          inserted.contacts = { LeftFoot: false, RightFoot: false };
          getJoint(inserted, "LowerTorso").position[1] = w.cues.plummet ? 2.25 : 2.95;
          poses.push(inserted);
          auditNotes.push(`Inserted mid-window aerial pose at ${midT}s`);
          correctionsApplied++;
        }
      }
    }
    poses.sort((a, b) => a.time - b.time);
  }

  // Evaluate and polish each keyframe against its active window cues
  let appliedSpinApex = poses.some(
    (p) =>
      p.airborne &&
      Math.abs(getJoint(p, "LowerTorso").rotationDeg[1]) +
        Math.abs(getJoint(p, "UpperTorso").rotationDeg[1]) >=
        45
  );
  let aerialWindowCount = 0;

  for (let i = 0; i < poses.length; i++) {
    const kf = poses[i];
    const isFirst = i === 0;
    const isLast = i === poses.length - 1;
    const w = pickPrimaryWindow(kf.time, windows, kf);
    const cues = hasExplicitWindows ? w.cues : {};
    const lt = getJoint(kf, "LowerTorso");
    const ut = getJoint(kf, "UpperTorso");
    const hd = getJoint(kf, "Head");
    const la = getJoint(kf, "LeftUpperArm");
    const ra = getJoint(kf, "RightUpperArm");
    const ll = getJoint(kf, "LeftUpperLeg");
    const rl = getJoint(kf, "RightUpperLeg");
    const lKnee = getJoint(kf, "LeftLowerLeg");
    const rKnee = getJoint(kf, "RightLowerLeg");

    // Helper flags for this keyframe
    const localGroundedOnly =
      hasExplicitWindows &&
      isGroundedCue(cues) &&
      !cues.aerial &&
      !cues.plummet;
    const localOverhead =
      cues.overheadClasped ||
      (!hasExplicitWindows && globalCues.overheadClasped && kf.airborne);
    const localPlummet = cues.plummet;
    const localFlyingKnee =
      cues.flyingKnee && (!localOverhead || kf.time <= (w.start + w.end) * 0.55);
    const localSpin = cues.spinTwist;
    const localCrouch = cues.crouchCoil && !cues.groundSlam;
    const localArmsBack = cues.armsPulledBack;
    const localSlam = cues.groundSlam;
    const localWide = cues.wideStance || localSlam;
    const localDeepKnee = cues.deepKneeBend || localSlam;
    const localReady =
      (isLast && (globalCues.readyRecover || cues.readyRecover)) ||
      (cues.readyRecover && !cues.aerial && !cues.crouchCoil && !cues.groundSlam);

    // 1. Prevent weak-model early floating during grounded anticipation/slam/recover windows
    if (localGroundedOnly && (kf.airborne || lt.position[1] > 0.25)) {
      kf.airborne = false;
      kf.contacts = { LeftFoot: true, RightFoot: true };
      lt.position[1] = Math.min(lt.position[1], -0.2);
      auditNotes.push(`${kf.name} (${kf.time}s): Grounded pose during "${w.text.slice(0, 32)}"`);
      correctionsApplied++;
    }

    // 2. Ready/Balanced fighting stance on opening or closing beat
    if (localReady && isLast) {
      kf.airborne = false;
      kf.contacts = { LeftFoot: true, RightFoot: true };
      const needsFix =
        Math.abs(lt.rotationDeg[0]) > 18 ||
        Math.abs(ut.rotationDeg[0]) > 24 ||
        Math.abs(ut.rotationDeg[2]) > 16 ||
        la.rotationDeg[0] < 22 ||
        ra.rotationDeg[0] < 22 ||
        lt.position[1] < -0.55 ||
        lt.position[1] > 0.2;
      if (needsFix) {
        lt.rotationDeg = [-6, -16, 0];
        ut.rotationDeg = [-10, 14, -2];
        hd.rotationDeg = [10, 4, 0];
        applySubPose(kf, ARM_SUBPOSES.guard);
        applySubPose(kf, LEG_SUBPOSES.ready);
        lt.position[1] = -0.22;
        auditNotes.push(`${kf.name} (${kf.time}s): Squared final ready fighting stance`);
        correctionsApplied++;
      }
      seatGrounded(kf, massScale);
      continue;
    }

    // 3. Deep coiled crouch anticipation (with optional arms pulled back)
    if (localCrouch && !kf.airborne && !localSlam) {
      let fixed = false;
      // Only deepen crouch if this is not already the neutral opening frame at t=0
      const shouldDeepen = !isFirst || !hasExplicitWindows || /drop|deep|coil/i.test(w.text) && poses.filter((p) => p.time <= w.end + 0.04).length === 1;
      if (shouldDeepen) {
        if (lKnee.rotationDeg[0] > -58 || rKnee.rotationDeg[0] > -58) {
          applySubPose(kf, LEG_SUBPOSES.deep_crouch);
          lt.position[1] = Math.min(lt.position[1], -0.72);
          fixed = true;
        }
        if (ut.rotationDeg[0] > -22) {
          ut.rotationDeg[0] = -30;
          hd.rotationDeg[0] = 26;
          fixed = true;
        }
        if (localArmsBack && (la.rotationDeg[0] > -22 || ra.rotationDeg[0] > -22)) {
          applySubPose(kf, ARM_SUBPOSES.pulled_back);
          fixed = true;
        }
      }
      if (fixed) {
        auditNotes.push(`${kf.name} (${kf.time}s): Deepened coiled crouch${localArmsBack ? " with arms pulled back" : ""}`);
        correctionsApplied++;
      }
    }

    // 4. Aerial beats (explode upward / flying knee / spin / overhead dive)
    const isStrictlyInsideAerial =
      hasExplicitWindows &&
      cues.aerial &&
      !localGroundedOnly &&
      kf.time > w.start + 0.04;

    if (isStrictlyInsideAerial && !kf.airborne) {
      kf.airborne = true;
      kf.contacts = { LeftFoot: false, RightFoot: false };
      auditNotes.push(`${kf.name} (${kf.time}s): Marked airborne for "${w.text.slice(0, 32)}"`);
      correctionsApplied++;
    }

    if (kf.airborne) {
      aerialWindowCount++;
      const minAirY = localPlummet ? 1.35 : 2.15;
      if (lt.position[1] < minAirY) {
        lt.position[1] = round2(
          clamp(localPlummet ? 1.95 : Math.max(2.75, minAirY), minAirY, maxAirH)
        );
        auditNotes.push(`${kf.name} (${kf.time}s): Lifted aerial hipY to ${lt.position[1]}`);
        correctionsApplied++;
      }
      if (lt.position[1] > maxAirH) {
        lt.position[1] = maxAirH;
        correctionsApplied++;
      }

      // Flying knee silhouette enforcement
      if (localFlyingKnee) {
        const rightRaised = rl.rotationDeg[0] >= 70 && rKnee.rotationDeg[0] <= -90;
        const leftRaised = ll.rotationDeg[0] >= 70 && lKnee.rotationDeg[0] <= -90;
        if (!rightRaised && !leftRaised) {
          const preferLeft = ll.rotationDeg[0] > rl.rotationDeg[0] + 10;
          applySubPose(kf, preferLeft ? LEG_SUBPOSES.flying_knee_left : LEG_SUBPOSES.flying_knee_right);
          if (!localOverhead) applySubPose(kf, ARM_SUBPOSES.knee_strike_drive);
          if (lt.position[1] < 2.65) lt.position[1] = 2.95;
          auditNotes.push(`${kf.name} (${kf.time}s): Reinforced high-flying knee strike`);
          correctionsApplied++;
        }
      }

      // Mid-air spinning / twisting torso torque (only inject on apex if no aerial beat spins yet)
      if (localSpin && !appliedSpinApex) {
        const totalTwist = Math.abs(lt.rotationDeg[1]) + Math.abs(ut.rotationDeg[1]);
        const isHighestInWindow = !poses.some(
          (other) =>
            other !== kf &&
            other.airborne &&
            other.time >= w.start - 0.03 &&
            other.time <= w.end + 0.03 &&
            getJoint(other, "LowerTorso").position[1] > lt.position[1] + 0.1
        );
        if (totalTwist < 42 && isHighestInWindow) {
          lt.rotationDeg[1] = 135;
          ut.rotationDeg[1] = 44;
          hd.rotationDeg[1] = -28;
          appliedSpinApex = true;
          auditNotes.push(`${kf.name} (${kf.time}s): Added mid-air spinning torso twist`);
          correctionsApplied++;
        }
      }

      // Both clasped fists high above head (airborne wind-up / plummet)
      if (localOverhead) {
        if (la.rotationDeg[0] < 132 || ra.rotationDeg[0] < 132) {
          applySubPose(kf, ARM_SUBPOSES.overhead_clasped);
          auditNotes.push(`${kf.name} (${kf.time}s): Raised both clasped fists overhead`);
          correctionsApplied++;
        }
        // Keep downward momentum crisp when plummeting (negative torso rx = forward lean)
        if (localPlummet && ut.rotationDeg[0] > -10 && kf.time >= (w.start + w.end) * 0.5) {
          ut.rotationDeg[0] = -22;
          lt.rotationDeg[0] = -16;
          hd.rotationDeg[0] = 16;
          correctionsApplied++;
        }
      }
    }

    // 5. Ground fist slam + wide-legged deep shock absorption
    if (localSlam) {
      let fixed = false;
      kf.airborne = false;
      if (localWide && (ll.rotationDeg[2] > -22 || rl.rotationDeg[2] < 22)) {
        applySubPose(kf, LEG_SUBPOSES.wide_slam);
        fixed = true;
      }
      if (localDeepKnee && (lKnee.rotationDeg[0] > -68 || rKnee.rotationDeg[0] > -68)) {
        lKnee.rotationDeg[0] = Math.min(lKnee.rotationDeg[0], -84);
        rKnee.rotationDeg[0] = Math.min(rKnee.rotationDeg[0], -84);
        ll.rotationDeg[0] = Math.max(ll.rotationDeg[0], 50);
        rl.rotationDeg[0] = Math.max(rl.rotationDeg[0], 50);
        fixed = true;
      }
      if (ut.rotationDeg[0] > -34) {
        lt.rotationDeg[0] = Math.min(lt.rotationDeg[0], -22);
        ut.rotationDeg[0] = -44;
        hd.rotationDeg[0] = 34;
        fixed = true;
      }
      // Ensure both arms drive down into the ground
      if (la.rotationDeg[0] < 45 || la.rotationDeg[0] > 115 || ra.rotationDeg[0] < 45 || ra.rotationDeg[0] > 115) {
        applySubPose(kf, ARM_SUBPOSES.slam_ground);
        fixed = true;
      }
      kf.contacts = {
        LeftFoot: true,
        RightFoot: true,
        LeftHand: true,
        RightHand: true,
      };
      if (lt.position[1] > -0.65) {
        lt.position[1] = -0.9;
        fixed = true;
      }
      if (fixed) {
        auditNotes.push(`${kf.name} (${kf.time}s): Enforced wide-legged two-fist ground slam`);
        correctionsApplied++;
      }
    } else if (localWide && !kf.airborne) {
      if (ll.rotationDeg[2] > -22 || rl.rotationDeg[2] < 22) {
        ll.rotationDeg[2] = Math.min(ll.rotationDeg[2], -26);
        rl.rotationDeg[2] = Math.max(rl.rotationDeg[2], 26);
        auditNotes.push(`${kf.name} (${kf.time}s): Widened landing stance`);
        correctionsApplied++;
      }
    } else if (localDeepKnee && !kf.airborne) {
      if (lKnee.rotationDeg[0] > -64 || rKnee.rotationDeg[0] > -64) {
        lKnee.rotationDeg[0] = Math.min(lKnee.rotationDeg[0], -76);
        rKnee.rotationDeg[0] = Math.min(rKnee.rotationDeg[0], -76);
        auditNotes.push(`${kf.name} (${kf.time}s): Deepened shock-absorbing knee bend`);
        correctionsApplied++;
      }
    }

    // 6. Keep every grounded pose cleanly seated on y = 0 via exact FK
    if (!kf.airborne) {
      seatGrounded(kf, massScale);
    }
  }

  // Global sanity check: if the prompt asked for a spin and no aerial beat spun yet
  if (globalCues.spinTwist && !appliedSpinApex && aerialWindowCount > 0) {
    const airBeats = poses.filter((p) => p.airborne);
    if (airBeats.length > 0) {
      const apex = airBeats.reduce((a, b) =>
        getJoint(b, "LowerTorso").position[1] > getJoint(a, "LowerTorso").position[1] ? b : a
      );
      getJoint(apex, "LowerTorso").rotationDeg[1] = 135;
      getJoint(apex, "UpperTorso").rotationDeg[1] = 44;
      getJoint(apex, "Head").rotationDeg[1] = -28;
      auditNotes.push(`${apex.name} (${apex.time}s): Added global mid-air spin twist`);
      correctionsApplied++;
    }
  }

  // Enforce strict monotonic timestamps
  for (let i = 1; i < poses.length; i++) {
    if (poses[i].time <= poses[i - 1].time) {
      poses[i].time = round2(Math.min(safeDur, poses[i - 1].time + 0.08));
    }
  }

  return {
    poses,
    auditNotes,
    correctionsApplied,
    windows: windows.map(({ start, end, text }) => ({ start, end, text })),
  };
}

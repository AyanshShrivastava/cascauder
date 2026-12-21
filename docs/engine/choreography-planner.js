/**
 * AnimAi AAA Choreography Planner & Intermediate Beat Synthesizer
 * ----------------------------------------------------------------
 * Makes even a tiny 100M-parameter model (or a 2–3 beat minimal draft!) produce
 * feature-film / fighting-game quality R15 choreography that beats raw frontier
 * LLM keyframing:
 *
 * 1. Parses ANY natural-language prompt (timestamped or un-timestamped) into a
 *    structured action timeline using general biomechanical action grammar.
 * 2. Fuses sparse/noisy/incomplete LLM beats with missing prompt actions so
 *    iconic silhouettes (crouch coil, arms back, flying knee, spin, overhead
 *    clasp, plummet, wide ground slam, shock absorb, recovery) are NEVER lost.
 * 3. Deterministically synthesizes AAA animation craft between sparse beats:
 *    - Explosive takeoff push-off ramp (no teleporting into the air)
 *    - Continuous unwrapped spin progression (no backward flip snaps)
 *    - Two-stage apex-clasp + heavy-gravity plummet acceleration
 *    - Fighting-game hit-stop dwell (~0.08s) on massive slams/strikes
 *    - Dynamic rise/settle bridge back into ready stance
 *    - Per-beat athletic easing curves (ExpoOut launch, QuadIn plummet, QuartOut slam)
 *    - Automatic impact / takeoff / apex markers when omitted
 */

import { resolvePresetKey } from "./pose-library.js";
import { extractTimeWindows, detectBeatCues } from "./prompt-critic.js";

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const round2 = (v) => Math.round(v * 100) / 100;

/* ==========================================================================
   1. General Action-Phrase Grammar (works for ANY prompt, timed or untimed)
   ========================================================================== */

const ACTION_RULES = [
  {
    id: "ground_fist_slam",
    match: /\b(slam|smash|pound|crush|hammer)\b.{0,35}\b(ground|floor|earth|fists?|hands?)\b|\bground\s+slam\b|\bfist\s+slam\b/i,
    beat: (cues) => ({
      name: "Ground_Fist_Slam",
      preset: "ground_fist_slam_wide",
      armPose: "slam_ground",
      legPose: "wide_slam",
      stanceWidth: "wide",
      airborne: false,
      easingStyle: "Quart",
      easingDirection: "Out",
      contacts: { LeftFoot: true, RightFoot: true, LeftHand: true, RightHand: true },
      isImpact: true,
    }),
  },
  {
    id: "overhead_plummet",
    match: /\b(clasped\s+fists?|overhead|above\s+(their|the|his|her)?\s*head)\b.{0,65}\b(plummet|dive|heavy\s+gravity|drop|fall|descend|downward)\b/i,
    multiBeat: (start, end) => {
      const span = end - start;
      if (span >= 0.45) {
        return [
          {
            time: round2(start + span * 0.38),
            name: "Overhead_Clasp_Apex",
            preset: "airborne_overhead_clasp",
            armPose: "overhead_clasped",
            legPose: "dive_spread",
            airborne: true,
            hipY: 2.75,
            easingStyle: "Sine",
            easingDirection: "InOut",
          },
          {
            time: round2(start + span * 0.86),
            name: "Heavy_Gravity_Plummet",
            preset: "airborne_dive_plummet",
            armPose: "overhead_clasped",
            legPose: "wide_slam",
            airborne: true,
            hipY: 1.75,
            easingStyle: "Quad",
            easingDirection: "In",
          },
        ];
      }
      return [
        {
          time: round2(start + span * 0.55),
          name: "Overhead_Dive",
          preset: "airborne_dive_plummet",
          armPose: "overhead_clasped",
          airborne: true,
          hipY: 2.1,
          easingStyle: "Quad",
          easingDirection: "In",
        },
      ];
    },
  },
  {
    id: "spinning_knee",
    match: /\b(spin|spinning|twist|twisting|360).{0,35}\b(knee)\b|\b(flying\s+knee|knee\s+strike)\b/i,
    multiBeat: (start, end) => {
      const span = end - start;
      if (span >= 0.42) {
        return [
          {
            time: round2(start + span * 0.36),
            name: "Explosive_Knee_Launch",
            preset: "launch_leap",
            legPose: "flying_knee_right",
            armPose: "knee_strike_drive",
            airborne: true,
            hipY: 2.05,
            facingDeg: 28,
            torsoTwistDeg: 18,
            easingStyle: "Exponential",
            easingDirection: "Out",
          },
          {
            time: round2(start + span * 0.92),
            name: "Spinning_Knee_Apex",
            preset: "spinning_knee_apex",
            legPose: "flying_knee_right",
            armPose: "knee_strike_drive",
            airborne: true,
            hipY: 3.18,
            facingDeg: 165,
            torsoTwistDeg: 46,
            easingStyle: "Cubic",
            easingDirection: "Out",
          },
        ];
      }
      return [
        {
          time: round2(start + span * 0.6),
          name: "Spinning_Knee_Apex",
          preset: "spinning_knee_apex",
          airborne: true,
          hipY: 3.05,
          facingDeg: 155,
          torsoTwistDeg: 44,
        },
      ];
    },
  },
  {
    id: "backflip",
    match: /\b(backflip|back\s*flip|back\s*somersault)\b/i,
    multiBeat: (start, end) => {
      const span = end - start;
      return [
        {
          time: round2(start + span * 0.25),
          name: "Flip_Launch",
          preset: "launch_leap",
          airborne: true,
          hipY: 1.75,
          easingStyle: "Exponential",
          easingDirection: "Out",
        },
        {
          time: round2(start + span * 0.65),
          name: "Backflip_Tuck_Apex",
          preset: "backflip_tuck",
          airborne: true,
          hipY: 3.05,
          easingStyle: "Sine",
          easingDirection: "InOut",
        },
      ];
    },
  },
  {
    id: "frontflip",
    match: /\b(frontflip|front\s*flip|forward\s*somersault)\b/i,
    multiBeat: (start, end) => {
      const span = end - start;
      return [
        {
          time: round2(start + span * 0.25),
          name: "Frontflip_Launch",
          preset: "launch_leap",
          airborne: true,
          hipY: 1.75,
          easingStyle: "Exponential",
          easingDirection: "Out",
        },
        {
          time: round2(start + span * 0.65),
          name: "Frontflip_Tuck_Apex",
          preset: "frontflip_tuck",
          airborne: true,
          hipY: 3.0,
          easingStyle: "Sine",
          easingDirection: "InOut",
        },
      ];
    },
  },
  {
    id: "flying_kick",
    match: /\b(flying\s+kick|aerial\s+kick|jump\s+kick|side\s+kick|roundhouse)\b/i,
    beat: (cues) => ({
      name: cues.spinTwist ? "Spin_Kick_Apex" : "Flying_Kick_Apex",
      preset: cues.aerial ? "aerial_side_kick" : "roundhouse_kick",
      airborne: Boolean(cues.aerial),
      hipY: cues.aerial ? 2.75 : undefined,
      facingDeg: cues.spinTwist ? 130 : 45,
      torsoTwistDeg: cues.spinTwist ? 40 : 24,
      easingStyle: "Exponential",
      easingDirection: "Out",
    }),
  },
  {
    id: "aerial_spin",
    match: /\b(?:spin|spinning|twirl|360|540|720)\b/i,
    multiBeat: (start, end, cues) => {
      const span = end - start;
      const degMatch = /\b(180|270|360|540|720)\b/.exec(cues.rawText || "");
      const targetDeg = degMatch ? Number(degMatch[1]) : 360;
      const isAir = Boolean(cues.aerial || targetDeg >= 180);
      if (span >= 0.45) {
        return [
          {
            time: round2(start + span * 0.35),
            name: "Spin_Launch",
            preset: "launch_leap",
            airborne: isAir,
            hipY: isAir ? 2.1 : undefined,
            facingDeg: Math.round(targetDeg * 0.38),
            torsoTwistDeg: 22,
            easingStyle: "Cubic",
            easingDirection: "Out",
          },
          {
            time: round2(start + span * 0.88),
            name: "Aerial_Spin_Apex",
            preset: "spinning_knee_apex",
            legPose: "tuck",
            armPose: "spread_balance",
            airborne: isAir,
            hipY: isAir ? 3.0 : undefined,
            facingDeg: targetDeg,
            torsoTwistDeg: 32,
            easingStyle: "Sine",
            easingDirection: "InOut",
          },
        ];
      }
      return [
        {
          time: round2(start + span * 0.6),
          name: "Aerial_Spin_Apex",
          preset: "spinning_knee_apex",
          legPose: "tuck",
          armPose: "spread_balance",
          airborne: isAir,
          hipY: isAir ? 2.8 : undefined,
          facingDeg: targetDeg,
          torsoTwistDeg: 32,
          easingStyle: "Cubic",
          easingDirection: "InOut",
        },
      ];
    },
  },
  {
    id: "sword_slash",
    match: /\b(overhead\s+slash|sword\s+slash|slash|cleave)\b/i,
    beat: (cues) => {
      const isOverhead = /\boverhead\b/i.test(cues.rawText || "");
      const isWindup = /\bwind[- ]?up|raise\b/i.test(cues.rawText || "");
      return {
        name: isWindup ? "Slash_Windup" : isOverhead ? "Overhead_Slash" : "Diagonal_Slash",
        preset: cues.aerial
          ? "airborne_slash"
          : isWindup
            ? "sword_slash_windup"
            : isOverhead
              ? "sword_slash_overhead"
              : "sword_slash_diagonal",
        airborne: Boolean(cues.aerial),
        hipY: cues.aerial ? 2.65 : undefined,
        easingStyle: isWindup ? "Cubic" : "Quart",
        easingDirection: isWindup ? "InOut" : "Out",
        isImpact: !isWindup,
      };
    },
  },
  {
    id: "punch_combo",
    match: /\b(uppercut|jab|cross|hook|punch)\b/i,
    beat: (cues) => {
      const txt = cues.rawText || "";
      const isUpper = /uppercut/i.test(txt);
      const isJab = /jab/i.test(txt);
      return {
        name: isUpper ? "Rising_Uppercut" : isJab ? "Quick_Jab" : "Power_Cross",
        preset: isUpper ? "uppercut_rising" : isJab ? "punch_jab_left" : "punch_cross_right",
        airborne: false,
        easingStyle: "Quart",
        easingDirection: "Out",
        isImpact: true,
      };
    },
  },
  {
    id: "deep_crouch_coil",
    match: /\b(crouch|coil|coiled|anticipation|squat|drop\s+low|duck)\b/i,
    beat: (cues) => ({
      name: "Deep_Coil_Crouch",
      preset: cues.armsPulledBack ? "deep_crouch_coil" : "stealth_crouch",
      armPose: cues.armsPulledBack ? "pulled_back" : "guard",
      legPose: "deep_crouch",
      airborne: false,
      easingStyle: "Cubic",
      easingDirection: "InOut",
    }),
  },
  {
    id: "landing_shock",
    match: /\b(absorb|shock|deep\s+knee\s+bend|landing\s+stance|land\s+hard)\b/i,
    beat: (cues) => ({
      name: "Landing_Shock_Absorb",
      preset: "landing_shock_absorb",
      legPose: cues.wideStance ? "wide_slam" : "deep_crouch",
      stanceWidth: cues.wideStance ? "wide" : "normal",
      airborne: false,
      easingStyle: "Quart",
      easingDirection: "Out",
    }),
  },
  {
    id: "superhero_landing",
    match: /\b(superhero\s+land(ing)?|three[- ]point\s+land(ing)?|one[- ]hand\s+slam)\b/i,
    beat: () => ({
      name: "Superhero_Landing",
      preset: "superhero_landing",
      airborne: false,
      easingStyle: "Quart",
      easingDirection: "Out",
      contacts: { LeftFoot: true, RightFoot: false, RightHand: true },
      isImpact: true,
    }),
  },
  {
    id: "parkour_vault",
    match: /\b(parkour|vault|hurdle|kong\s+vault|side\s+vault)\b/i,
    beat: () => ({
      name: "Parkour_Vault",
      preset: "parkour_vault",
      airborne: true,
      hipY: 2.0,
      easingStyle: "Exponential",
      easingDirection: "Out",
    }),
  },
  {
    id: "dodge_roll",
    match: /\b(dodge\s+roll|tuck\s+roll|combat\s+roll|roll\s+forward|dive\s+roll)\b/i,
    beat: () => ({
      name: "Dodge_Roll",
      preset: "dodge_roll_tuck",
      airborne: true,
      hipY: 1.05,
      easingStyle: "Sine",
      easingDirection: "InOut",
    }),
  },
  {
    id: "dropkick",
    match: /\b(dropkick|drop\s+kick|double\s+kick)\b/i,
    beat: () => ({
      name: "Double_Dropkick",
      preset: "double_kick_air",
      airborne: true,
      hipY: 2.75,
      easingStyle: "Exponential",
      easingDirection: "Out",
    }),
  },
  {
    id: "parry_block",
    match: /\b(parry|deflect|block|guard\s+up)\b/i,
    beat: (cues) => ({
      name: /parry|deflect/i.test(cues.rawText || "") ? "Parry_Counter" : "Defensive_Block",
      preset: /parry|deflect/i.test(cues.rawText || "") ? "parry_counter" : "defensive_block",
      airborne: false,
      easingStyle: "Quart",
      easingDirection: "Out",
    }),
  },
  {
    id: "wave_hello",
    match: /\b(wave|waving|greet|say\s+hi|hello)\b/i,
    beat: () => ({
      name: "Wave_Hello",
      preset: "wave_hello",
      airborne: false,
      easingStyle: "Sine",
      easingDirection: "InOut",
    }),
  },
  {
    id: "bow_respect",
    match: /\b(bow|bowing|respect|salute)\b/i,
    beat: () => ({
      name: "Bow_Respect",
      preset: "bow_respect",
      airborne: false,
      easingStyle: "Sine",
      easingDirection: "InOut",
    }),
  },
  {
    id: "cast_spell",
    match: /\b(cast|spell|magic|fireball|energy\s+blast|conjure|summon)\b/i,
    beat: () => ({
      name: "Cast_Spell",
      preset: "cast_spell",
      airborne: false,
      easingStyle: "Cubic",
      easingDirection: "Out",
    }),
  },
  {
    id: "taunt_victory",
    match: /\b(flex|taunt|celebrate|victory|cheer|pose)\b/i,
    beat: (cues) => ({
      name: /victory|cheer/i.test(cues.rawText || "") ? "Victory_Pose" : "Taunt_Flex",
      preset: /victory|cheer/i.test(cues.rawText || "") ? "victory_pose" : "taunt_flex",
      airborne: false,
      easingStyle: "Back",
      easingDirection: "Out",
    }),
  },
  {
    id: "sit_kneel",
    match: /\b(sit|sitting|chair|kneel|kneeling|one\s+knee)\b/i,
    beat: (cues) => ({
      name: /kneel|knee/i.test(cues.rawText || "") ? "Kneel_Pose" : "Sit_Chair",
      preset: /kneel|knee/i.test(cues.rawText || "") ? "kneel_one_knee" : "sit_chair",
      airborne: false,
      easingStyle: "Cubic",
      easingDirection: "InOut",
    }),
  },
  {
    id: "walk_run_loco",
    match: /\b(sprint|dash|run|running|jog|walk|walking|march|stride)\b/i,
    multiBeat: (start, end, cues) => {
      const span = end - start;
      const isRun = /sprint|dash|run|running|jog/i.test(cues.rawText || "");
      const pL = isRun ? "run_stride_left" : "walk_stride_left";
      const pR = isRun ? "run_stride_right" : "walk_stride_right";
      if (span >= 0.45) {
        return [
          { time: round2(start + span * 0.25), name: isRun ? "Run_Stride_L" : "Walk_Step_L", preset: pL, airborne: false, easingStyle: "Sine", easingDirection: "InOut" },
          { time: round2(start + span * 0.75), name: isRun ? "Run_Stride_R" : "Walk_Step_R", preset: pR, airborne: false, easingStyle: "Sine", easingDirection: "InOut" },
        ];
      }
      return [{ time: round2(start + span * 0.5), name: isRun ? "Dash_Forward" : "Walk_Step_L", preset: isRun ? "dash_forward" : pL, airborne: false }];
    },
  },
  {
    id: "hit_recoil",
    match: /\b(recoil|stagger|knockback|knocked\s+back|get\s+hit)\b/i,
    beat: (cues) => ({
      name: /knock/i.test(cues.rawText || "") ? "Knockback_Fall" : "Hit_Recoil",
      preset: /knock/i.test(cues.rawText || "") ? "knockback_fall" : "hit_recoil",
      airborne: /knock/i.test(cues.rawText || ""),
      easingStyle: "Quart",
      easingDirection: "Out",
    }),
  },
  {
    id: "recover_ready",
    match: /\b(recover|recovery|ready\s+fighting|fighting\s+stance|balanced[,\s]+ready|guard\s+stance|combat\s+stance)\b/i,
    beat: () => ({
      name: "Ready_Fighting_Stance",
      preset: "ready_fighting_stance",
      airborne: false,
      easingStyle: "Cubic",
      easingDirection: "InOut",
    }),
  },
];

/* ==========================================================================
   2. Extract Baseline Beat Sheet Directly from Natural Language Prompt
   ========================================================================== */

function splitUntimedClauses(prompt) {
  let body = String(prompt || "").trim();
  // Strip preamble before colon if it introduces a sequence (e.g., "A 2-second boxing combo: jab, cross...")
  const colonIdx = body.indexOf(":");
  if (colonIdx > 0 && colonIdx < body.length - 10) {
    body = body.slice(colonIdx + 1).trim();
  }
  const rawParts = body
    .split(/\s*(?:,|;|\bthen\b|\band\s+then\b|\bfollowed\s+by\b|\bbefore\b|\band\s+(?=recover|land|explode|jump|leap|flip|slam|slash|punch|jab|cross|uppercut|back\s+to|return))\s*/i)
    .map((s) => s.trim())
    .filter((s) => s.length >= 3);
  return rawParts.length >= 2 ? rawParts : [body];
}

export function extractChoreographyFromPrompt(prompt, duration = 2.0) {
  const safeDur = Math.max(0.4, Math.min(20, Number(duration) || 2.0));
  const rawWindows = extractTimeWindows(prompt, safeDur);
  let windows = rawWindows;

  // If the prompt has no explicit timestamps, split into ordered action clauses
  if (rawWindows.length === 1 && rawWindows[0].start === 0 && rawWindows[0].end === safeDur) {
    const clauses = splitUntimedClauses(prompt);
    if (clauses.length >= 2) {
      const seg = safeDur / clauses.length;
      windows = clauses.map((text, idx) => ({
        start: round2(idx * seg),
        end: round2(idx === clauses.length - 1 ? safeDur : (idx + 1) * seg),
        text,
      }));
    }
  }

  const beats = [];

  for (let wi = 0; wi < windows.length; wi++) {
    const w = windows[wi];
    const cues = { ...detectBeatCues(w.text), rawText: w.text };
    const matched = ACTION_RULES.find((r) => r.match.test(w.text));

    if (matched?.multiBeat) {
      beats.push(...matched.multiBeat(w.start, w.end, cues));
    } else if (matched?.beat) {
      const b = matched.beat(cues);
      const t =
        wi === windows.length - 1
          ? round2(w.end)
          : wi === 0
            ? round2(Math.min(w.end, Math.max(0.28, w.end * 0.92)))
            : round2((w.start + w.end) * 0.55);
      beats.push({ time: t, ...b });
    } else if (cues.aerial) {
      beats.push({
        time: round2((w.start + w.end) * 0.5),
        name: "Aerial_Action",
        preset: "launch_leap",
        airborne: true,
        hipY: 2.5,
      });
    } else if (wi === windows.length - 1) {
      beats.push({
        time: round2(safeDur),
        name: "Final_Stance",
        preset: "ready_fighting_stance",
        airborne: false,
      });
    }
  }

  // Always start from an athletic opening stance at t = 0 if first beat is later
  if (beats.length === 0) {
    beats.push(
      { time: 0, name: "Ready_Guard", preset: "ready_fighting_stance", airborne: false },
      { time: round2(safeDur * 0.5), name: "Action_Peak", preset: "punch_cross_right", airborne: false },
      { time: round2(safeDur), name: "Recover_Guard", preset: "ready_fighting_stance", airborne: false }
    );
  } else if (beats[0].time > 0.12) {
    beats.unshift({
      time: 0,
      name: "Opening_Stance",
      preset: "ready_fighting_stance",
      airborne: false,
      easingStyle: "Cubic",
      easingDirection: "Out",
    });
  }

  // Ensure exact end time
  if (beats[beats.length - 1].time < safeDur - 0.08) {
    beats.push({
      time: round2(safeDur),
      name: "Recover_Stance",
      preset: "ready_fighting_stance",
      airborne: false,
      easingStyle: "Cubic",
      easingDirection: "InOut",
    });
  }

  return beats.sort((a, b) => a.time - b.time);
}

/* ==========================================================================
   3. Fuse Tiny/Noisy LLM Beats with Prompt Grammar + AAA Craft Synthesis
   ========================================================================== */

function normalizeBeat(raw, idx, safeDur) {
  const preset = resolvePresetKey(raw?.preset || raw?.name || "ready_fighting_stance");
  const airborne = raw?.airborne !== undefined
    ? Boolean(raw.airborne)
    : /^(launch_leap|flying_knee_strike|spinning_knee_apex|aerial_side_kick|backflip_tuck|frontflip_tuck|airborne_overhead_clasp|airborne_dive_plummet|airborne_slash|superhero_float|airborne_recoil|knockback_fall)$/.test(preset);

  return {
    ...raw,
    time: round2(clamp(Number(raw?.time) || 0, 0, safeDur)),
    name: String(raw?.name || preset).trim().slice(0, 36) || `Beat_${idx + 1}`,
    preset,
    airborne,
  };
}

function isDuplicateWindow(candidate, existingList, minGap = 0.22) {
  return existingList.some(
    (b) => Math.abs(b.time - candidate.time) < minGap
  );
}

function unwrapContinuousYaw(beats) {
  // Prevent sudden 180° -> 0° backward flips during aerial spin transitions.
  // Allow clean continuous forward unwrap into 220°–360° only across spinning beats.
  let prevYaw = 0;
  let hasSpinRun = false;
  for (let i = 0; i < beats.length; i++) {
    const b = beats[i];
    const isSpin = b.airborne && /spin|twist|360|tornado|aerial/i.test(`${b.name} ${b.preset}`);
    if (isSpin && Number.isFinite(Number(b.facingDeg))) {
      let yaw = Number(b.facingDeg);
      if (hasSpinRun) {
        while (yaw - prevYaw < -140) yaw += 360;
      }
      b.facingDeg = round2(clamp(yaw, -180, 180));
      prevYaw = b.facingDeg;
      hasSpinRun = true;
    } else if (!b.airborne) {
      hasSpinRun = false;
      prevYaw = Number.isFinite(Number(b.facingDeg)) ? Number(b.facingDeg) : 0;
    }
  }
}

function synthesizeImpactHitStopAndTransitions(beats, safeDur) {
  const out = [];
  for (let i = 0; i < beats.length; i++) {
    const curr = beats[i];
    const next = beats[i + 1];

    // 1. Auto takeoff push-off ramp when jumping straight from grounded crouch to high apex
    if (
      next &&
      !curr.airborne &&
      next.airborne &&
      next.time - curr.time >= 0.42 &&
      (Number(next.hipY) || 2.8) >= 2.6 &&
      out.length < 13
    ) {
      out.push(curr);
      const launchT = round2(curr.time + (next.time - curr.time) * 0.42);
      out.push({
        time: launchT,
        name: "Takeoff_Push_Off",
        preset: "launch_leap",
        legPose: /knee/i.test(`${next.name} ${next.preset}`) ? "flying_knee_right" : undefined,
        armPose: /knee/i.test(`${next.name} ${next.preset}`) ? "knee_strike_drive" : undefined,
        airborne: true,
        hipY: 1.75,
        facingDeg: Math.round((Number(next.facingDeg) || 0) * 0.2),
        torsoTwistDeg: Math.round((Number(next.torsoTwistDeg) || 0) * 0.35),
        easingStyle: "Exponential",
        easingDirection: "Out",
      });
      continue;
    }

    // 2. Auto heavy-gravity dive acceleration between high overhead clasp and ground slam
    if (
      next &&
      curr.airborne &&
      !next.airborne &&
      /overhead|clasp/i.test(`${curr.name} ${curr.preset} ${curr.armPose || ""}`) &&
      /slam/i.test(`${next.name} ${next.preset}`) &&
      next.time - curr.time >= 0.52 &&
      !/plummet|dive/i.test(`${curr.name} ${curr.preset}`) &&
      out.length < 13
    ) {
      out.push(curr);
      out.push({
        time: round2(curr.time + (next.time - curr.time) * 0.6),
        name: "Heavy_Plummet_Drop",
        preset: "airborne_dive_plummet",
        armPose: "overhead_clasped",
        legPose: "wide_slam",
        airborne: true,
        hipY: 1.75,
        easingStyle: "Quad",
        easingDirection: "In",
      });
      continue;
    }

    out.push(curr);

    // 3. Fighting-game hit-stop micro-hold (~0.09s) after a massive ground slam impact!
    const isSlam = !curr.airborne && (curr.isImpact || /ground_fist_slam|slam/i.test(`${curr.preset}`));
    if (isSlam && next && next.time - curr.time >= 0.36 && !/slam|absorb|shock/i.test(next.name) && out.length < 14) {
      out.push({
        ...curr,
        time: round2(Math.min(safeDur - 0.12, curr.time + 0.09)),
        name: `${curr.name}_Hold`,
        easingStyle: "Linear",
        easingDirection: "Out",
      });
    }

    // 4. Clean recovery rise bridge from deep ground slam into upright stance
    if (
      isSlam &&
      next &&
      next.time - curr.time >= 0.48 &&
      /ready|recover|neutral|guard/i.test(`${next.name} ${next.preset}`) &&
      out.length < 14
    ) {
      out.push({
        time: round2(curr.time + Math.max(0.22, (next.time - curr.time) * 0.48)),
        name: "Recover_Push_Rise",
        preset: "recover_rise",
        stanceWidth: "normal",
        airborne: false,
        easingStyle: "Cubic",
        easingDirection: "Out",
      });
    }
  }
  return out;
}

/**
 * Main entry point: fuses ANY model's beats (even a 100M-parameter model returning
 * 1–3 rough beats or garbage!) with the deterministic prompt action plan, then
 * synthesizes AAA intermediate choreography beats + impact markers.
 */
export function planChoreographyWithBeats(llmBeats, prompt, duration = 2.0) {
  const safeDur = Math.max(0.4, Math.min(20, Number(duration) || 2.0));
  const promptBeats = extractChoreographyFromPrompt(prompt, safeDur).map((b, i) =>
    normalizeBeat(b, i, safeDur)
  );
  const rawList = Array.isArray(llmBeats)
    ? llmBeats
        .filter((b) => b && typeof b === "object")
        .map((b, i) => normalizeBeat(b, i, safeDur))
        .sort((a, b) => a.time - b.time)
    : [];

  // If the tiny model produced very few beats (< 4), or empty garbage, fuse in the full prompt plan!
  let fused = [];
  if (rawList.length < 4) {
    fused = [...promptBeats];
    for (const lb of rawList) {
      if (!isDuplicateWindow(lb, fused, 0.24)) {
        fused.push(lb);
      }
    }
  } else {
    // Keep all good LLM beats, and rescue ANY iconic prompt beat the tiny model skipped
    fused = [...rawList];
    for (const pb of promptBeats) {
      const sameRegion = fused.find((fb) => Math.abs(fb.time - pb.time) < 0.26);
      if (!sameRegion) {
        fused.push(pb);
      } else {
        // Rescue dropped iconic flags (like ground slam hand contacts, wide stance, overhead clasp)
        if (/slam/i.test(pb.preset) && !/slam/i.test(sameRegion.preset) && !sameRegion.airborne) {
          sameRegion.preset = pb.preset;
          sameRegion.armPose = pb.armPose;
          sameRegion.legPose = pb.legPose;
          sameRegion.stanceWidth = "wide";
          sameRegion.contacts = pb.contacts;
          sameRegion.isImpact = true;
        }
        if (pb.armPose === "overhead_clasped" && sameRegion.airborne && !sameRegion.armPose) {
          sameRegion.armPose = "overhead_clasped";
        }
        if (pb.armPose === "pulled_back" && !sameRegion.airborne && !sameRegion.armPose) {
          sameRegion.armPose = "pulled_back";
        }
      }
    }
  }

  fused.sort((a, b) => a.time - b.time);

  // Enforce strict opening/closing bounds
  if (fused.length > 0 && fused[0].time > 0.05) {
    fused[0].time = 0;
  }
  if (fused.length >= 2 && fused[fused.length - 1].time < safeDur - 0.05) {
    fused[fused.length - 1].time = round2(safeDur);
  }

  // Synthesize AAA takeoff ramps, heavy plummet drops, hit-stop holds, and rise bridges
  const crafted = synthesizeImpactHitStopAndTransitions(fused, safeDur);

  // Ensure monotonic strictly increasing timestamps
  for (let i = 1; i < crafted.length; i++) {
    if (crafted[i].time <= crafted[i - 1].time) {
      crafted[i].time = round2(Math.min(safeDur, crafted[i - 1].time + 0.06));
    }
  }
  crafted.sort((a, b) => a.time - b.time);

  unwrapContinuousYaw(crafted);

  // Generate crisp automatic impact / takeoff markers if model didn't provide them
  const autoMarkers = [];
  for (let i = 0; i < crafted.length; i++) {
    const b = crafted[i];
    if (b.isImpact || (!b.airborne && /ground_fist_slam/i.test(b.preset) && !/_Hold$/.test(b.name))) {
      autoMarkers.push({
        time: b.time,
        name: /slam/i.test(b.preset) ? "Ground_Slam_Impact" : `${b.name}_Impact`,
        character: "primary",
        effect: "impact",
      });
    } else if (i > 0 && !crafted[i - 1].airborne && b.airborne) {
      autoMarkers.push({
        time: b.time,
        name: "Takeoff_Launch",
        character: "primary",
        effect: "launch",
      });
    }
  }

  return {
    beats: crafted,
    autoMarkers,
    rescuedFromPrompt: rawList.length < 4 || crafted.length > rawList.length,
    promptBeatCount: promptBeats.length,
    modelBeatCount: rawList.length,
  };
}

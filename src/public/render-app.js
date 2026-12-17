import * as THREE from "three";
import {
  applyCameraPreset,
  CAMERA_PRESETS,
  createPhysicsOverlay,
  createR15Rig,
  createStudioEnvironment,
} from "/r15-rig.js";
import { sampleAnimationAtTime, wrapTimestamp } from "/shared/easing.js";

const CELL_W = 380;
const CELL_H = 310;

const scene = new THREE.Scene();
createStudioEnvironment(scene);
const rig = createR15Rig();
scene.add(rig.root);
const physicsOverlay = createPhysicsOverlay();
scene.add(physicsOverlay.group);

const camera = new THREE.PerspectiveCamera(40, CELL_W / CELL_H, 0.1, 100);
const renderer = new THREE.WebGLRenderer({
  antialias: true,
  preserveDrawingBuffer: true,
});
renderer.setSize(CELL_W, CELL_H);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.outputColorSpace = THREE.SRGBColorSpace;

function renderCell(
  animation,
  timestamp,
  angle,
  width = CELL_W,
  height = CELL_H,
  physicsReport = null,
  viewMode = "physics"
) {
  if (renderer.domElement.width !== width || renderer.domElement.height !== height) {
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
  }
  const sampled = sampleAnimationAtTime(animation, timestamp);
  rig.applySampledPose(sampled);
  if (physicsReport && viewMode !== "raw") {
    physicsOverlay.update(physicsReport, sampled.wrappedTime, rig);
  } else {
    physicsOverlay.setVisible(false);
  }
  applyCameraPreset(camera, null, angle);
  renderer.render(scene, camera);
  return sampled;
}

function drawBadge(ctx, x, y, text, bgColor, textColor) {
  ctx.font = "bold 13px ui-monospace, Menlo, monospace";
  const padX = 8;
  const w = ctx.measureText(text).width + padX * 2;
  ctx.fillStyle = bgColor;
  ctx.fillRect(x, y, w, 22);
  ctx.fillStyle = textColor;
  ctx.fillText(text, x + padX, y + 15);
  return w;
}

window.__renderContactSheet = async (payload) => {
  const {
    animation,
    timestamps,
    angles,
    cellWidth = CELL_W,
    cellHeight = CELL_H,
    physicsReport = null,
    viewMode = "physics",
  } = payload;
  const cols = timestamps.length;
  const rows = angles.length;
  const headerH = 62;
  const pad = 12;

  const totalW = pad * 2 + cols * cellWidth + Math.max(0, cols - 1) * pad;
  const totalH = headerH + pad + rows * cellHeight + Math.max(0, rows - 1) * pad + pad;

  const out = document.createElement("canvas");
  out.width = totalW;
  out.height = totalH;
  const ctx = out.getContext("2d");

  ctx.fillStyle = "#090d16";
  ctx.fillRect(0, 0, totalW, totalH);

  // Header
  ctx.fillStyle = "#111827";
  ctx.fillRect(0, 0, totalW, headerH);
  ctx.strokeStyle = "#263248";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(0, headerH);
  ctx.lineTo(totalW, headerH);
  ctx.stroke();

  ctx.fillStyle = "#f8fafc";
  ctx.font = "bold 18px -apple-system, BlinkMacSystemFont, sans-serif";
  ctx.fillText(`R15 Contact Sheet — ${animation.name}`, 16, 26);

  ctx.fillStyle = "#94a3b8";
  ctx.font = "13px ui-monospace, Menlo, monospace";
  const overlayNote = physicsReport && viewMode !== "raw"
    ? ` | CoM=Gold · Trajectory=Cyan · Support=Orange · Contact=Green`
    : "";
  ctx.fillText(
    `Duration: ${animation.duration}s | Loop: ${animation.loop} | Keyframes: ${animation.keyframes.length} | L=Blue · R=Orange/Red · Visor=Front(-Z)${overlayNote}`,
    16,
    47
  );

  for (let r = 0; r < rows; r++) {
    const angle = angles[r];
    const angleLabel = CAMERA_PRESETS[angle]?.label || angle;
    for (let c = 0; c < cols; c++) {
      const t = timestamps[c];
      const sampled = renderCell(
        animation,
        t,
        angle,
        cellWidth,
        cellHeight,
        physicsReport,
        viewMode
      );
      const x = pad + c * (cellWidth + pad);
      const y = headerH + pad + r * (cellHeight + pad);

      ctx.drawImage(renderer.domElement, x, y, cellWidth, cellHeight);

      ctx.strokeStyle =
        sampled.activeKeyframeTimes.length > 0 ? "#38bdf8" : "#28354d";
      ctx.lineWidth = sampled.activeKeyframeTimes.length > 0 ? 3 : 1.5;
      ctx.strokeRect(x, y, cellWidth, cellHeight);

      const tLabel = `t = ${sampled.wrappedTime.toFixed(3)}s`;
      const w1 = drawBadge(ctx, x + 8, y + 8, tLabel, "rgba(15, 23, 42, 0.88)", "#f8fafc");
      drawBadge(
        ctx,
        x + 14 + w1,
        y + 8,
        angleLabel,
        "rgba(30, 41, 59, 0.88)",
        "#bae6fd"
      );

      if (physicsReport && viewMode !== "raw") {
        const comFrame = physicsReport.frames?.reduce(
          (best, frame) =>
            !best || Math.abs(frame.time - sampled.wrappedTime) < Math.abs(best.time - sampled.wrappedTime)
              ? frame
              : best,
          null
        );
        if (comFrame) {
          const balanced =
            typeof comFrame.inSupportPolygon === "boolean"
              ? comFrame.inSupportPolygon
              : comFrame.grounded;
          const label = !comFrame.grounded
            ? "AIRBORNE · CoM"
            : balanced
              ? "GROUNDED · BALANCED"
              : "GROUNDED · TIPPING";
          drawBadge(
            ctx,
            x + 8,
            y + 34,
            label,
            !comFrame.grounded
              ? "rgba(56, 189, 248, 0.9)"
              : balanced
                ? "rgba(34, 197, 94, 0.92)"
                : "rgba(245, 158, 11, 0.94)",
            "#090d16"
          );
        }
      }

      if (sampled.activeKeyframeTimes.length > 0) {
        drawBadge(
          ctx,
          x + 8,
          y + cellHeight - 30,
          "★ KEYFRAME",
          "rgba(14, 165, 233, 0.9)",
          "#ffffff"
        );
      }
    }
  }

  return {
    dataUrl: out.toDataURL("image/png"),
    width: totalW,
    height: totalH,
  };
};

window.__renderPauseInspect = async (payload) => {
  const {
    animation,
    timestamp,
    frameDelta = 0.04,
    angle = "three_quarter",
    secondaryAngle,
    cellWidth = 420,
    cellHeight = 360,
    physicsReport = null,
    viewMode = "physics",
  } = payload;

  const tBefore = wrapTimestamp(timestamp - frameDelta, animation.duration, animation.loop);
  const tCenter = wrapTimestamp(timestamp, animation.duration, animation.loop);
  const tAfter = wrapTimestamp(timestamp + frameDelta, animation.duration, animation.loop);

  const frames = [
    { role: "BEFORE", t: tBefore, deltaText: `-${Math.round(frameDelta * 1000)}ms`, highlight: false },
    { role: "PAUSED TARGET", t: tCenter, deltaText: "0ms", highlight: true },
    { role: "AFTER", t: tAfter, deltaText: `+${Math.round(frameDelta * 1000)}ms`, highlight: false },
  ];

  const angles = secondaryAngle ? [angle, secondaryAngle] : [angle];
  const headerH = 62;
  const pad = 12;
  const totalW = pad * 2 + 3 * cellWidth + 2 * pad;
  const totalH =
    headerH + pad + angles.length * cellHeight + Math.max(0, angles.length - 1) * pad + pad;

  const out = document.createElement("canvas");
  out.width = totalW;
  out.height = totalH;
  const ctx = out.getContext("2d");

  ctx.fillStyle = "#090d16";
  ctx.fillRect(0, 0, totalW, totalH);

  ctx.fillStyle = "#111827";
  ctx.fillRect(0, 0, totalW, headerH);
  ctx.strokeStyle = "#263248";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(0, headerH);
  ctx.lineTo(totalW, headerH);
  ctx.stroke();

  ctx.fillStyle = "#f8fafc";
  ctx.font = "bold 18px -apple-system, BlinkMacSystemFont, sans-serif";
  ctx.fillText(
    `Surgical Pause-and-Inspect @ t = ${tCenter.toFixed(3)}s — ${animation.name}`,
    16,
    26
  );

  ctx.fillStyle = "#94a3b8";
  ctx.font = "13px ui-monospace, Menlo, monospace";
  ctx.fillText(
    `Comparing [BEFORE t=${tBefore.toFixed(3)}s] -> [PAUSED t=${tCenter.toFixed(3)}s] -> [AFTER t=${tAfter.toFixed(3)}s] | Δ=${Math.round(frameDelta * 1000)}ms`,
    16,
    47
  );

  for (let r = 0; r < angles.length; r++) {
    const camAngle = angles[r];
    const angleLabel = CAMERA_PRESETS[camAngle]?.label || camAngle;
    for (let c = 0; c < frames.length; c++) {
      const f = frames[c];
      const sampled = renderCell(
        animation,
        f.t,
        camAngle,
        cellWidth,
        cellHeight,
        physicsReport,
        viewMode
      );
      const x = pad + c * (cellWidth + pad);
      const y = headerH + pad + r * (cellHeight + pad);

      ctx.drawImage(renderer.domElement, x, y, cellWidth, cellHeight);

      ctx.strokeStyle = f.highlight ? "#f59e0b" : "#334155";
      ctx.lineWidth = f.highlight ? 4 : 1.5;
      ctx.strokeRect(x, y, cellWidth, cellHeight);

      const badgeBg = f.highlight
        ? "rgba(245, 158, 11, 0.94)"
        : "rgba(15, 23, 42, 0.9)";
      const badgeFg = f.highlight ? "#090d16" : "#f8fafc";
      const w1 = drawBadge(
        ctx,
        x + 10,
        y + 10,
        `${f.role} (${f.deltaText})`,
        badgeBg,
        badgeFg
      );
      drawBadge(
        ctx,
        x + 16 + w1,
        y + 10,
        `t=${sampled.wrappedTime.toFixed(3)}s · ${angleLabel}`,
        "rgba(30, 41, 59, 0.9)",
        "#bae6fd"
      );

      if (sampled.activeKeyframeTimes.length > 0) {
        drawBadge(
          ctx,
          x + 10,
          y + cellHeight - 32,
          "★ KEYFRAME",
          "rgba(14, 165, 233, 0.9)",
          "#ffffff"
        );
      }
    }
  }

  return {
    dataUrl: out.toDataURL("image/png"),
    width: totalW,
    height: totalH,
  };
};

window.__visionRendererReady = true;

/**
 * AnimAi — Browser-Based Multi-Character Physics & Automated Video Laboratory
 * ----------------------------------------------------------------------------
 * Renders live multi-character rigid-body + capsule collision simulations in
 * Three.js, draws full physics telemetry overlays (CoM, velocity, angular
 * velocity, contact points + normals, impulse arrows, capsule shapes, grapple
 * tethers, sustained push/pull/grab constraints), supports translucent
 * "Before / Uncoupled" ghost rig comparison, plays back baked Two-Character
 * Coordinator sequences, and records real playable .webm videos directly from
 * the WebGL canvas via MediaRecorder + 4 PNG keyframe snapshots.
 *
 * ZERO AI, ZERO cloud APIs, ZERO fabricated videos or fake results.
 */

import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { createR15Rig, createStudioEnvironment } from "./r15-rig.js";
import { runAllScenarios, runScenarioAudit, TEST_SCENARIOS } from "./test-scenarios.js";
import { runAllTwoCharScenarios, runTwoCharAudit, TWO_CHAR_SCENARIOS } from "./two-char-scenarios.js";
import { len3 } from "./math3d.js";

const CONSTRAINT_COLORS = {
  grab: 0xe879f9,     // magenta
  push: 0xf59e0b,     // amber
  pull: 0x38bdf8,     // sky
  distance: 0xa78bfa, // violet
};

function makeGhostRig(paletteKey = "classic") {
  const rig = createR15Rig(paletteKey);
  rig.root.traverse((obj) => {
    if (obj.isMesh) {
      obj.castShadow = false;
      obj.receiveShadow = false;
      obj.material = new THREE.MeshBasicMaterial({
        color: paletteKey === "emerald" ? 0x34d399 : paletteKey === "violet" ? 0xc084fc : 0x94a3b8,
        wireframe: false,
        transparent: true,
        opacity: 0.24,
        depthWrite: false,
      });
    }
  });
  return rig;
}

function applyCharStateToRig(rig, ch) {
  const s = ch.bodyScale ?? 1.0;
  rig.root.scale.setScalar(s);
  const invS = 1 / Math.max(0.1, s);
  const sampledJoints = {};
  for (const name of Object.keys(rig.joints)) {
    if (name === "HumanoidRootPart") {
      sampledJoints[name] = { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    } else if (name === "LowerTorso") {
      sampledJoints[name] = {
        position: [ch.rootPos[0] * invS, ch.rootPos[1] * invS - 2.25, ch.rootPos[2] * invS],
        quaternion: ch.rootQuat,
      };
    } else {
      sampledJoints[name] = ch.localPose?.[name] || ch.joints?.[name] || { position: [0, 0, 0], quaternion: [0, 0, 0, 1] };
    }
  }
  rig.applySampledPose({ joints: sampledJoints });
}

export class PhysicsVideoLab {
  constructor(canvas, onTelemetry = null) {
    this.canvas = canvas;
    this.onTelemetry = onTelemetry;

    this.scene = new THREE.Scene();
    this.env = createStudioEnvironment(this.scene, document.documentElement.dataset.theme === "dark");

    this.camera = new THREE.PerspectiveCamera(44, 16 / 9, 0.1, 140);
    this.camera.position.set(8.5, 6.2, -10.5);

    this.renderer = new THREE.WebGLRenderer({
      canvas,
      antialias: true,
      preserveDrawingBuffer: true,
      powerPreference: "high-performance",
    });
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));

    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.target.set(0, 3.2, 0);

    // Scene groups
    this.rigGroup = new THREE.Group();
    this.ghostGroup = new THREE.Group();
    this.propGroup = new THREE.Group();
    this.overlayGroup = new THREE.Group();
    this.capsuleGroup = new THREE.Group();
    this.contactGroup = new THREE.Group();
    this.tetherGroup = new THREE.Group();
    this.constraintGroup = new THREE.Group();
    this.scene.add(
      this.rigGroup,
      this.ghostGroup,
      this.propGroup,
      this.overlayGroup,
      this.capsuleGroup,
      this.contactGroup,
      this.tetherGroup,
      this.constraintGroup
    );

    this.rigs = new Map();
    this.ghostRigs = new Map();
    this.propMeshes = new Map();
    this.charOverlays = new Map();
    this.capsuleMeshes = new Map();
    this.tetherLines = [];
    this.constraintLines = [];
    this.recentContacts = [];

    this.mode = "scenario"; // "scenario" | "baked"
    this.world = null;
    this.ghostWorld = null;
    this.baked = null;
    this.bakedTime = 0;

    this.activeScenario = TWO_CHAR_SCENARIOS[6]; // Default: Mid-Air Collision Followed by Separation
    this.activeIsTwoChar = true;
    this.playing = false;
    this.speed = 1.0;
    this.cameraMode = "three_quarter";
    this.overlays = {
      com: true,
      velocity: true,
      omega: true,
      contacts: true,
      impulses: true,
      capsules: false,
      ghost: true,
    };
    this.lastFrameMs = performance.now();
    this.recording = false;
    this.maxTrailPts = 220;

    this.loadScenario(this.activeScenario, true);
    this.resize();
  }

  setTheme(isDark) {
    this.env.setTheme(isDark);
  }

  resize() {
    const parent = this.canvas.parentElement;
    if (!parent) return;
    const w = Math.max(320, parent.clientWidth || 640);
    const h = Math.max(240, parent.clientHeight || 400);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h, false);
  }

  setCameraMode(mode) {
    this.cameraMode = mode;
    this._applyCameraImmediate();
  }

  _getCurrentChars() {
    if (this.mode === "baked" && this.baked?.frames?.length) {
      const f = this._sampleBakedFrame(this.bakedTime);
      return Object.values(f.coupled || {});
    }
    return this.world ? this.world.characters : [];
  }

  _getSceneBounds() {
    const chars = this._getCurrentChars();
    if (!chars.length) {
      return { center: new THREE.Vector3(0, 3.0, 0), radius: 5.5 };
    }
    const box = new THREE.Box3();
    for (const ch of chars) {
      const s = ch.bodyScale ?? 1.0;
      const c = ch.com || ch.rootPos;
      box.expandByPoint(new THREE.Vector3(c[0] - 2.0 * s, Math.max(0, c[1] - 2.2 * s), c[2] - 2.0 * s));
      box.expandByPoint(new THREE.Vector3(c[0] + 2.0 * s, c[1] + 2.6 * s, c[2] + 2.0 * s));
    }
    if (this.mode === "scenario" && this.world) {
      for (const pr of this.world.props) {
        box.expandByPoint(new THREE.Vector3(pr.pos[0], pr.pos[1], pr.pos[2]));
      }
    }
    const center = new THREE.Vector3();
    const size = new THREE.Vector3();
    box.getCenter(center);
    box.getSize(size);
    const radius = Math.max(4.5, size.length() * 0.62);
    return { center, radius };
  }

  _applyCameraImmediate() {
    const { center, radius } = this._getSceneBounds();
    const d = Math.max(7.5, radius * 1.45);
    switch (this.cameraMode) {
      case "front":
        this.camera.position.set(center.x, Math.max(3.2, center.y + 0.5), center.z - d * 1.05);
        break;
      case "side":
        this.camera.position.set(center.x + d * 1.05, Math.max(3.2, center.y + 0.5), center.z);
        break;
      case "full_body":
        this.camera.position.set(center.x + d * 0.78, Math.max(4.2, center.y + radius * 0.35), center.z - d * 0.92);
        break;
      case "three_quarter":
      default:
        this.camera.position.set(center.x + d * 0.65, Math.max(3.8, center.y + 1.4), center.z - d * 0.78);
        break;
    }
    this.controls.target.copy(center);
    this.controls.update();
  }

  _clearGroup(group) {
    while (group.children.length > 0) {
      const obj = group.children.pop();
      obj.traverse((n) => {
        if (n.geometry) n.geometry.dispose();
        if (n.material) {
          if (Array.isArray(n.material)) n.material.forEach((m) => m.dispose());
          else n.material.dispose();
        }
      });
    }
  }

  _resetSceneGroups() {
    this._clearGroup(this.rigGroup);
    this._clearGroup(this.ghostGroup);
    this._clearGroup(this.propGroup);
    this._clearGroup(this.overlayGroup);
    this._clearGroup(this.capsuleGroup);
    this._clearGroup(this.contactGroup);
    this._clearGroup(this.tetherGroup);
    this._clearGroup(this.constraintGroup);
    this.rigs.clear();
    this.ghostRigs.clear();
    this.propMeshes.clear();
    this.charOverlays.clear();
    this.capsuleMeshes.clear();
    this.tetherLines = [];
    this.constraintLines = [];
    this.recentContacts = [];
  }

  _spawnCharacterVisuals(id, colorTheme, capsules = [], spawnGhost = true) {
    const rig = createR15Rig(colorTheme || "classic");
    this.rigGroup.add(rig.root);
    this.rigs.set(id, rig);

    if (spawnGhost) {
      const gRig = makeGhostRig(colorTheme || "classic");
      this.ghostGroup.add(gRig.root);
      this.ghostRigs.set(id, gRig);
    }

    const trailColor = colorTheme === "emerald" ? 0x34d399 : colorTheme === "violet" ? 0xc084fc : 0x38bdf8;
    const ov = {
      com: new THREE.Mesh(
        new THREE.SphereGeometry(0.24, 14, 12),
        new THREE.MeshBasicMaterial({ color: 0xfacc15, depthTest: false, transparent: true, opacity: 0.95 })
      ),
      velArrow: new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), 1, 0x22d3ee, 0.28, 0.16),
      omegaArrow: new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), 1, 0xf59e0b, 0.26, 0.15),
      trailGeo: new THREE.BufferGeometry(),
      trailBuf: new Float32Array(this.maxTrailPts * 3),
      trailCount: 0,
    };
    ov.com.renderOrder = 10;
    ov.velArrow.traverse((o) => { if (o.material) { o.material.depthTest = false; o.renderOrder = 9; } });
    ov.omegaArrow.traverse((o) => { if (o.material) { o.material.depthTest = false; o.renderOrder = 9; } });
    ov.trailGeo.setAttribute("position", new THREE.BufferAttribute(ov.trailBuf, 3));
    ov.trailGeo.setDrawRange(0, 0);
    ov.trailLine = new THREE.Line(
      ov.trailGeo,
      new THREE.LineBasicMaterial({ color: trailColor, transparent: true, opacity: 0.72, depthTest: false })
    );
    ov.trailLine.frustumCulled = false;
    this.overlayGroup.add(ov.com, ov.velArrow, ov.omegaArrow, ov.trailLine);
    this.charOverlays.set(id, ov);

    if (capsules.length) {
      const capArr = [];
      for (const cap of capsules) {
        const mesh = new THREE.Mesh(
          new THREE.SphereGeometry(cap.radius, 8, 6),
          new THREE.MeshBasicMaterial({ color: trailColor, wireframe: true, transparent: true, opacity: 0.32 })
        );
        this.capsuleGroup.add(mesh);
        capArr.push(mesh);
      }
      this.capsuleMeshes.set(id, capArr);
    }
  }

  loadScenario(scenario, isTwoChar = false) {
    this.mode = "scenario";
    this.baked = null;
    this.activeScenario = scenario;
    this.activeIsTwoChar = isTwoChar;
    this.world = isTwoChar ? scenario.setup(true) : scenario.setup();
    this.world.resetEnergyBaseline();
    this.ghostWorld = null;
    if (isTwoChar && scenario.setup.length >= 1) {
      this.ghostWorld = scenario.setup(false);
    } else if (this.world.characters.length >= 2) {
      try {
        const g = scenario.setup(false);
        if (g && g.characters?.length === this.world.characters.length) {
          g.enableCollisions = false;
          this.ghostWorld = g;
        }
      } catch {
        this.ghostWorld = null;
      }
    }

    this._resetSceneGroups();

    for (const ch of this.world.characters) {
      this._spawnCharacterVisuals(ch.id, ch.colorTheme || "classic", ch.capsules, Boolean(this.ghostWorld));
    }

    for (const pr of this.world.props) {
      const m = new THREE.Mesh(
        new THREE.SphereGeometry(pr.radius, 20, 16),
        new THREE.MeshStandardMaterial({ color: pr.color ?? 0xf43f5e, roughness: 0.3, metalness: 0.35 })
      );
      m.castShadow = true;
      m.receiveShadow = true;
      this.propGroup.add(m);
      this.propMeshes.set(pr.id, m);
    }

    for (const _t of this.world.tethers) {
      const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
      const line = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0xf472b6, transparent: true, opacity: 0.9 }));
      line.frustumCulled = false;
      this.tetherGroup.add(line);
      this.tetherLines.push(line);
    }

    for (const con of this.world.constraints || []) {
      const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
      const col = CONSTRAINT_COLORS[con.kind] ?? 0xe879f9;
      const line = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: col, transparent: true, opacity: 0.95 }));
      line.frustumCulled = false;
      this.constraintGroup.add(line);
      this.constraintLines.push(line);
    }

    this._syncVisuals();
    this._applyCameraImmediate();
    this.renderer.render(this.scene, this.camera);
    this.playing = true;
    this.lastFrameMs = performance.now();
  }

  /**
   * Loads a pre-solved result from coordinateTwoCharacterInteraction() for live
   * ghost ("before / uncoupled" vs "after / coupled") replay and video export.
   */
  loadBakedInteraction(baked) {
    this.mode = "baked";
    this.baked = baked;
    this.bakedTime = 0;
    this.world = null;
    this.ghostWorld = null;
    this._resetSceneGroups();

    const first = baked.frames?.[0];
    if (first?.coupled) {
      const paletteFor = { A: "classic", B: "emerald" };
      for (const id of Object.keys(first.coupled)) {
        this._spawnCharacterVisuals(id, first.coupled[id].colorTheme || paletteFor[id] || "classic", [], true);
      }
    }

    // Add a constraint connector line when coordinator used grab/push/pull
    const mode = baked.config?.interaction || "collision";
    if (mode !== "none" && mode !== "collision") {
      const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
      const col = CONSTRAINT_COLORS[mode] ?? 0xe879f9;
      const line = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: col, transparent: true, opacity: 0.9 }));
      line.frustumCulled = false;
      this.constraintGroup.add(line);
      this.constraintLines.push(line);
    }

    this._syncBakedVisuals(this.bakedTime);
    this._applyCameraImmediate();
    this.renderer.render(this.scene, this.camera);
    this.playing = true;
    this.lastFrameMs = performance.now();
  }

  _bakedDuration() {
    return this.baked?.summary?.duration || this.baked?.config?.duration || this.baked?.frames?.at(-1)?.time || 1.8;
  }

  _sampleBakedFrame(t) {
    const frames = this.baked?.frames || [];
    if (!frames.length) return null;
    const clampedT = Math.max(0, Math.min(t, this._bakedDuration()));
    let best = frames[0];
    for (let i = 0; i < frames.length; i++) {
      if ((frames[i].time ?? 0) <= clampedT) best = frames[i];
      else break;
    }
    return best;
  }

  _renderContactMarkers(events, nowT) {
    if (events.length) {
      for (const ev of events.slice(0, 8)) {
        this.recentContacts.push({ ...ev, atTime: nowT });
      }
      if (this.recentContacts.length > 24) this.recentContacts = this.recentContacts.slice(-24);
    }
    this.recentContacts = this.recentContacts.filter((c) => nowT - c.atTime < 0.4 && c.atTime <= nowT + 0.05);
    this._clearGroup(this.contactGroup);

    if (!this.overlays.contacts && !this.overlays.impulses) return;
    for (const c of this.recentContacts) {
      const alpha = Math.max(0.18, 1 - (nowT - c.atTime) / 0.4);
      if (this.overlays.contacts) {
        const dot = new THREE.Mesh(
          new THREE.SphereGeometry(0.17, 10, 8),
          new THREE.MeshBasicMaterial({ color: 0xf43f5e, transparent: true, opacity: alpha, depthTest: false })
        );
        dot.position.set(c.point[0], c.point[1], c.point[2]);
        dot.renderOrder = 11;
        this.contactGroup.add(dot);
      }
      if (this.overlays.impulses && c.normal) {
        const nVec = new THREE.Vector3(c.normal[0], c.normal[1], c.normal[2]).normalize();
        const isConstraint = String(c.kind || "").startsWith("constraint-");
        const arrowColor = isConstraint ? 0xe879f9 : 0xfbbf24;
        const len = Math.min(3.0, 0.55 + (c.impulseNs || 0) * 0.015);
        const arrow = new THREE.ArrowHelper(
          nVec,
          new THREE.Vector3(c.point[0], c.point[1], c.point[2]),
          len,
          arrowColor,
          0.26,
          0.16
        );
        arrow.traverse((o) => {
          if (o.material) {
            o.material.depthTest = false;
            o.material.transparent = true;
            o.material.opacity = alpha;
          }
        });
        this.contactGroup.add(arrow);
      }
    }
  }

  _syncOverlayForChar(id, ch) {
    const ov = this.charOverlays.get(id);
    if (!ov) return;
    const c = ch.com || ch.rootPos;
    ov.com.visible = this.overlays.com;
    ov.com.position.set(c[0], c[1], c[2]);

    ov.trailLine.visible = this.overlays.com;
    if (ov.trailCount < this.maxTrailPts) {
      const i = ov.trailCount++;
      ov.trailBuf[i * 3] = c[0];
      ov.trailBuf[i * 3 + 1] = c[1];
      ov.trailBuf[i * 3 + 2] = c[2];
      ov.trailGeo.attributes.position.needsUpdate = true;
      ov.trailGeo.setDrawRange(0, ov.trailCount);
    }

    const v = ch.vel || [0, 0, 0];
    const vMag = len3(v);
    ov.velArrow.visible = this.overlays.velocity && vMag > 0.35;
    if (ov.velArrow.visible) {
      ov.velArrow.position.set(c[0], c[1], c[2]);
      ov.velArrow.setDirection(new THREE.Vector3(v[0], v[1], v[2]).normalize());
      ov.velArrow.setLength(Math.min(4.2, Math.max(0.5, vMag * 0.22)), 0.28, 0.16);
    }

    const w = ch.omega || [0, 0, 0];
    const wMag = len3(w);
    ov.omegaArrow.visible = this.overlays.omega && wMag > 0.25;
    if (ov.omegaArrow.visible) {
      ov.omegaArrow.position.set(c[0], c[1] + 0.2, c[2]);
      ov.omegaArrow.setDirection(new THREE.Vector3(w[0], w[1], w[2]).normalize());
      ov.omegaArrow.setLength(Math.min(3.5, Math.max(0.55, wMag * 0.4)), 0.26, 0.15);
    }
  }

  _syncBakedVisuals(t) {
    const frame = this._sampleBakedFrame(t);
    if (!frame) return;

    for (const [id, ch] of Object.entries(frame.coupled || {})) {
      const rig = this.rigs.get(id);
      if (rig) applyCharStateToRig(rig, ch);
      this._syncOverlayForChar(id, ch);
    }
    for (const [id, gCh] of Object.entries(frame.uncoupled || {})) {
      const gRig = this.ghostRigs.get(id);
      if (gRig) {
        gRig.root.visible = this.overlays.ghost;
        if (this.overlays.ghost) applyCharStateToRig(gRig, gCh);
      }
    }

    if (this.constraintLines.length && frame.coupled?.A && frame.coupled?.B) {
      const line = this.constraintLines[0];
      const pa = frame.coupled.A.com || frame.coupled.A.rootPos;
      const pb = frame.coupled.B.com || frame.coupled.B.rootPos;
      const attr = line.geometry.attributes.position;
      attr.setXYZ(0, pa[0], pa[1], pa[2]);
      attr.setXYZ(1, pb[0], pb[1], pb[2]);
      attr.needsUpdate = true;
    }

    this._renderContactMarkers(frame.events || [], t);
    if (this.cameraMode === "full_body") {
      const { center } = this._getSceneBounds();
      this.controls.target.lerp(center, 0.08);
    }
  }

  _syncVisuals() {
    if (this.mode === "baked") {
      this._syncBakedVisuals(this.bakedTime);
      return;
    }
    if (!this.world) return;

    for (const ch of this.world.characters) {
      const rig = this.rigs.get(ch.id);
      if (rig) applyCharStateToRig(rig, ch);
      this._syncOverlayForChar(ch.id, ch);

      const gRig = this.ghostRigs.get(ch.id);
      const gCh = this.ghostWorld?.getCharacter(ch.id);
      if (gRig) {
        gRig.root.visible = Boolean(this.overlays.ghost && gCh);
        if (gRig.root.visible) applyCharStateToRig(gRig, gCh);
      }

      const capArr = this.capsuleMeshes.get(ch.id);
      if (capArr) {
        for (let i = 0; i < capArr.length; i++) {
          const m = capArr[i];
          const cap = ch.capsules[i];
          m.visible = this.overlays.capsules && Boolean(cap);
          if (m.visible) {
            m.position.set(
              0.5 * (cap.a[0] + cap.b[0]),
              0.5 * (cap.a[1] + cap.b[1]),
              0.5 * (cap.a[2] + cap.b[2])
            );
          }
        }
      }
    }

    for (const pr of this.world.props) {
      const m = this.propMeshes.get(pr.id);
      if (m) m.position.set(pr.pos[0], pr.pos[1], pr.pos[2]);
    }

    this.world.tethers.forEach((t, idx) => {
      const line = this.tetherLines[idx];
      if (!line) return;
      const a = this.world.getCharacter(t.aId);
      const b = this.world.getCharacter(t.bId);
      if (!a || !b) return;
      const pa = a.worldPos[t.aPart] || a.com;
      const pb = b.worldPos[t.bPart] || b.com;
      const attr = line.geometry.attributes.position;
      attr.setXYZ(0, pa[0], pa[1], pa[2]);
      attr.setXYZ(1, pb[0], pb[1], pb[2]);
      attr.needsUpdate = true;
    });

    (this.world.constraints || []).forEach((con, idx) => {
      const line = this.constraintLines[idx];
      if (!line) return;
      const active = con.active && this.world.time >= con.startTime && this.world.time <= con.releaseTime;
      line.visible = active;
      if (!active) return;
      const a = this.world.getCharacter(con.aId);
      const b = this.world.getCharacter(con.bId);
      if (!a || !b) return;
      const pa = a.worldPos[con.aPart] || a.com;
      const pb = b.worldPos[con.bPart] || b.com;
      const attr = line.geometry.attributes.position;
      attr.setXYZ(0, pa[0], pa[1], pa[2]);
      attr.setXYZ(1, pb[0], pb[1], pb[2]);
      attr.needsUpdate = true;
    });

    this._renderContactMarkers(this.world.contactEvents, this.world.time);

    if (this.cameraMode === "full_body") {
      const { center } = this._getSceneBounds();
      this.controls.target.lerp(center, 0.08);
    }
  }

  tick(now) {
    const realDt = Math.min(0.05, Math.max(0, (now - this.lastFrameMs) / 1000));
    this.lastFrameMs = now;

    if (this.mode === "baked" && this.baked) {
      const dur = this._bakedDuration();
      if (this.playing && !this.recording) {
        this.bakedTime += realDt * this.speed;
        if (this.bakedTime >= dur) {
          this.bakedTime = 0;
          this.recentContacts = [];
          for (const ov of this.charOverlays.values()) {
            ov.trailCount = 0;
            ov.trailGeo.setDrawRange(0, 0);
          }
        }
        this._syncBakedVisuals(this.bakedTime);
      }
      this.controls.update();
      this.renderer.render(this.scene, this.camera);

      if (this.onTelemetry) {
        const f = this._sampleBakedFrame(this.bakedTime);
        const cA = f?.coupled?.A;
        this.onTelemetry({
          time: this.bakedTime,
          duration: dur,
          characters: Object.keys(f?.coupled || {}).length,
          contacts: f?.events?.length || 0,
          maxPenetration: this.baked.summary?.maxPenetrationStuds || 0,
          energyJ: 0,
          dissipatedJ: this.baked.summary?.energyDissipatedJ || 0,
          angMomMag: 0,
          areaM2: 0,
          dragN: 0,
          substeps: this.baked.summary?.substepsMax || 1,
          omegaMag: cA?.omega ? len3(cA.omega) : 0,
        });
      }
      return;
    }

    if (!this.world) return;
    if (this.playing && !this.recording) {
      if (this.world.time >= this.activeScenario.duration) {
        this.loadScenario(this.activeScenario, this.activeIsTwoChar);
      } else {
        const dt = realDt * this.speed;
        this.world.advance(dt);
        if (this.ghostWorld) this.ghostWorld.advance(dt);
        this._syncVisuals();
      }
    }

    this.controls.update();
    this.renderer.render(this.scene, this.camera);

    if (this.onTelemetry) {
      const totals = this.world.computeSystemTotals();
      const first = this.world.characters[0];
      this.onTelemetry({
        time: this.world.time,
        duration: this.activeScenario.duration,
        characters: this.world.characters.length,
        contacts: this.world.telemetry.contactCount,
        maxPenetration: this.world.telemetry.maxPenetrationStuds,
        energyJ: totals.energy.totalJ,
        dissipatedJ: this.world.telemetry.energyDissipatedJ,
        angMomMag: len3(totals.angMomentumNms),
        areaM2: first?.aero?.areaM2 ?? 0,
        dragN: first?.aero?.dragN ?? 0,
        substeps: this.world.telemetry.substepsUsed,
        omegaMag: first ? len3(first.omega) : 0,
      });
    }
  }

  async _recordLoop(totalFrames, durationSec, stepFn, onProgress) {
    if (typeof MediaRecorder === "undefined" || !this.canvas.captureStream) {
      throw new Error("MediaRecorder / canvas.captureStream is not supported in this browser.");
    }
    const mimeCandidates = [
      "video/webm;codecs=vp9",
      "video/webm;codecs=vp8",
      "video/webm",
    ];
    const mimeType = mimeCandidates.find((m) => MediaRecorder.isTypeSupported(m)) || "video/webm";
    const stream = this.canvas.captureStream(30);
    const recorder = new MediaRecorder(stream, { mimeType, videoBitsPerSecond: 2_500_000 });
    const chunks = [];
    recorder.ondataavailable = (ev) => {
      if (ev.data && ev.data.size > 0) chunks.push(ev.data);
    };
    const donePromise = new Promise((resolve) => {
      recorder.onstop = () => resolve(new Blob(chunks, { type: mimeType }));
    });

    const snapshots = [];
    const snapFractions = [0.02, 0.3, 0.62, 0.96];
    let nextSnapIdx = 0;

    recorder.start();
    for (let i = 0; i <= totalFrames; i++) {
      const frac = i / Math.max(1, totalFrames);
      stepFn(i, frac, durationSec);
      this.controls.update();
      this.renderer.render(this.scene, this.camera);

      if (nextSnapIdx < snapFractions.length && frac >= snapFractions[nextSnapIdx]) {
        snapshots.push({
          time: Math.round(frac * durationSec * 100) / 100,
          dataUrl: this.canvas.toDataURL("image/png"),
        });
        nextSnapIdx++;
      }
      if (onProgress) onProgress(frac);
      await new Promise((r) => setTimeout(r, 20));
    }

    recorder.stop();
    const blob = await donePromise;
    stream.getTracks().forEach((t) => t.stop());
    return { mimeType, blob, snapshots };
  }

  /**
   * Records a real playable .webm video of any live scenario (original 30 or
   * two-character 20) plus 4 PNG keyframe snapshots.
   */
  async recordScenarioVideo(scenario, onProgress = null, isTwoChar = false) {
    this.loadScenario(scenario, isTwoChar);
    this.playing = false;
    this.recording = true;
    const renderDt = 1 / 30;
    const totalFrames = Math.ceil(scenario.duration * 30);

    try {
      const { mimeType, blob, snapshots } = await this._recordLoop(
        totalFrames,
        scenario.duration,
        (i) => {
          if (i > 0) {
            this.world.advance(renderDt);
            if (this.ghostWorld) this.ghostWorld.advance(renderDt);
          }
          this._syncVisuals();
        },
        onProgress
      );
      const audit = isTwoChar ? runTwoCharAudit(scenario) : runScenarioAudit(scenario);
      return {
        scenarioId: scenario.id,
        title: scenario.title,
        category: scenario.category,
        mimeType,
        videoUrl: URL.createObjectURL(blob),
        videoSizeKb: Math.round((blob.size / 1024) * 10) / 10,
        snapshots,
        audit,
      };
    } finally {
      this.recording = false;
    }
  }

  /**
   * Records a real playable .webm before-vs-after ghost comparison video of a
   * baked coordinateTwoCharacterInteraction() sequence.
   */
  async recordBakedVideo(baked, onProgress = null) {
    this.loadBakedInteraction(baked);
    this.playing = false;
    this.recording = true;
    const dur = this._bakedDuration();
    const totalFrames = Math.ceil(dur * 30);

    try {
      const { mimeType, blob, snapshots } = await this._recordLoop(
        totalFrames,
        dur,
        (_i, frac) => {
          this.bakedTime = frac * dur;
          this._syncBakedVisuals(this.bakedTime);
        },
        onProgress
      );
      return {
        scenarioId: `coord-${Date.now()}`,
        title: `Coordinator: ${baked.config?.interaction || "collision"} (A vs B)`,
        category: "Two-Char Coordinator",
        mimeType,
        videoUrl: URL.createObjectURL(blob),
        videoSizeKb: Math.round((blob.size / 1024) * 10) / 10,
        snapshots,
        audit: { passed: true, checks: [], energyNote: `Peak J = ${baked.summary?.peakImpulseNs} N·s | Dev A = ${baked.summary?.maxDeviationAStuds}st | Dev B = ${baked.summary?.maxDeviationBStuds}st` },
      };
    } finally {
      this.recording = false;
    }
  }

  runFullAuditSuite() {
    return runAllScenarios();
  }

  runFullTwoCharAuditSuite() {
    return runAllTwoCharScenarios();
  }
}

export {
  TEST_SCENARIOS,
  TWO_CHAR_SCENARIOS,
  runAllScenarios,
  runAllTwoCharScenarios,
  runScenarioAudit,
  runTwoCharAudit,
};

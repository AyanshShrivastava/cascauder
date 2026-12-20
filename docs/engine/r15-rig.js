import * as THREE from "three";

function makeFloorMarkerTexture() {
  const c = document.createElement("canvas");
  c.width = 512;
  c.height = 512;
  const ctx = c.getContext("2d");
  ctx.clearRect(0, 0, 512, 512);

  // Subtle compass circle
  ctx.strokeStyle = "rgba(148, 163, 184, 0.38)";
  ctx.lineWidth = 4;
  ctx.beginPath();
  ctx.arc(256, 256, 190, 0, Math.PI * 2);
  ctx.stroke();

  // Forward (-Z maps to top of plane when rotated -PI/2 on X) arrow
  ctx.fillStyle = "rgba(250, 204, 21, 0.94)";
  ctx.beginPath();
  ctx.moveTo(256, 52);
  ctx.lineTo(286, 110);
  ctx.lineTo(267, 110);
  ctx.lineTo(267, 170);
  ctx.lineTo(245, 170);
  ctx.lineTo(245, 110);
  ctx.lineTo(226, 110);
  ctx.closePath();
  ctx.fill();

  ctx.font = "bold 22px ui-monospace, Menlo, monospace";
  ctx.textAlign = "center";
  ctx.fillStyle = "#fde047";
  ctx.fillText("FRONT", 256, 36);

  // Left (-X) & Right (+X) floor labels
  ctx.fillStyle = "#38bdf8";
  ctx.fillText("L", 92, 264);

  ctx.fillStyle = "#fb923c";
  ctx.fillText("R", 420, 264);

  const tex = new THREE.CanvasTexture(c);
  tex.anisotropy = 4;
  return tex;
}

export function createStudioEnvironment(scene, isDark = false) {
  scene.background = new THREE.Color(isDark ? 0x0f1522 : 0xf4f6fa);

  const hemi = new THREE.HemisphereLight(
    isDark ? 0xe2e8f0 : 0xffffff,
    isDark ? 0x1e293b : 0xdbe3ee,
    isDark ? 0.95 : 1.15
  );
  scene.add(hemi);

  const keyLight = new THREE.DirectionalLight(0xffffff, isDark ? 1.45 : 1.25);
  keyLight.position.set(6, 12, -8);
  keyLight.castShadow = true;
  keyLight.shadow.mapSize.set(1024, 1024);
  keyLight.shadow.camera.near = 1;
  keyLight.shadow.camera.far = 35;
  const d = 6;
  keyLight.shadow.camera.left = -d;
  keyLight.shadow.camera.right = d;
  keyLight.shadow.camera.top = d;
  keyLight.shadow.camera.bottom = -d;
  keyLight.shadow.bias = -0.0005;
  scene.add(keyLight);

  const rimLight = new THREE.DirectionalLight(isDark ? 0x93c5fd : 0xcbd5e1, isDark ? 0.55 : 0.45);
  rimLight.position.set(-6, 5, 7);
  scene.add(rimLight);

  // Solid ground plane for shadow & floor-clipping visibility
  const groundMat = new THREE.MeshStandardMaterial({
    color: isDark ? 0x162033 : 0xe9edf3,
    roughness: 0.94,
    metalness: 0.03,
  });
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(24, 24), groundMat);
  ground.rotation.x = -Math.PI / 2;
  ground.receiveShadow = true;
  scene.add(ground);

  const gridDark = new THREE.GridHelper(16, 16, 0x475569, 0x263248);
  gridDark.position.y = 0.004;
  gridDark.visible = isDark;
  scene.add(gridDark);

  const gridLight = new THREE.GridHelper(16, 16, 0xb8c4d4, 0xd8e0ea);
  gridLight.position.y = 0.004;
  gridLight.visible = !isDark;
  scene.add(gridLight);

  const markerPlane = new THREE.Mesh(
    new THREE.PlaneGeometry(5.8, 5.8),
    new THREE.MeshBasicMaterial({
      map: makeFloorMarkerTexture(),
      transparent: true,
      depthWrite: false,
      opacity: isDark ? 0.95 : 0.72,
    })
  );
  markerPlane.rotation.x = -Math.PI / 2;
  markerPlane.position.y = 0.01;
  scene.add(markerPlane);

  return {
    setTheme(nextDark) {
      scene.background.setHex(nextDark ? 0x0f1522 : 0xf4f6fa);
      hemi.color.setHex(nextDark ? 0xe2e8f0 : 0xffffff);
      hemi.groundColor.setHex(nextDark ? 0x1e293b : 0xdbe3ee);
      hemi.intensity = nextDark ? 0.95 : 1.15;
      keyLight.intensity = nextDark ? 1.45 : 1.25;
      rimLight.color.setHex(nextDark ? 0x93c5fd : 0xcbd5e1);
      rimLight.intensity = nextDark ? 0.55 : 0.45;
      groundMat.color.setHex(nextDark ? 0x162033 : 0xe9edf3);
      gridDark.visible = nextDark;
      gridLight.visible = !nextDark;
      markerPlane.material.opacity = nextDark ? 0.95 : 0.72;
    },
  };
}

function makePartMaterial(colorHex) {
  return new THREE.MeshStandardMaterial({
    color: colorHex,
    roughness: 0.45,
    metalness: 0.12,
  });
}

function addBoxMesh(parent, size, offset, colorHex, edgeColor = 0x0b101b) {
  const geo = new THREE.BoxGeometry(size[0], size[1], size[2]);
  const mesh = new THREE.Mesh(geo, makePartMaterial(colorHex));
  mesh.position.set(offset[0], offset[1], offset[2]);
  mesh.castShadow = true;
  mesh.receiveShadow = true;

  const edges = new THREE.LineSegments(
    new THREE.EdgesGeometry(geo),
    new THREE.LineBasicMaterial({ color: edgeColor, transparent: true, opacity: 0.45 })
  );
  mesh.add(edges);
  parent.add(mesh);
  return mesh;
}

function addJointOrb(parent, radius = 0.14) {
  const orb = new THREE.Mesh(
    new THREE.SphereGeometry(radius, 12, 10),
    new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.5, metalness: 0.4 })
  );
  parent.add(orb);
  return orb;
}

/**
 * Builds a properly proportioned Roblox R15 rig (standing ~4.8 studs tall, feet flush at y = 0).
 * Color-coded Left (blue/cyan) vs Right (orange/crimson) + bright visor (-Z forward) for vision clarity.
 */
const RIG_PALETTES = {
  classic: {
    lowerTorso: 0x64748b, upperTorso: 0x94a3b8, chest: 0xe2e8f0, head: 0xe2e8f0, visor: 0x22d3ee, visorEmissive: 0x06b6d4,
    lUpperArm: 0x38bdf8, lLowerArm: 0x0284c7, lHand: 0xbae6fd,
    rUpperArm: 0xfb923c, rLowerArm: 0xea580c, rHand: 0xfed7aa,
    lUpperLeg: 0x3b82f6, lLowerLeg: 0x1d4ed8, lFoot: 0x93c5fd,
    rUpperLeg: 0xf43f5e, rLowerLeg: 0xbe123c, rFoot: 0xfda4af,
  },
  emerald: {
    lowerTorso: 0x3f6212, upperTorso: 0x65a30d, chest: 0xecfccb, head: 0xe2e8f0, visor: 0x34d399, visorEmissive: 0x059669,
    lUpperArm: 0x10b981, lLowerArm: 0x047857, lHand: 0xa7f3d0,
    rUpperArm: 0xfacc15, rLowerArm: 0xca8a04, rHand: 0xfef08a,
    lUpperLeg: 0x14b8a6, lLowerLeg: 0x0f766e, lFoot: 0x99f6e4,
    rUpperLeg: 0x84cc16, rLowerLeg: 0x4d7c0f, rFoot: 0xd9f99d,
  },
  violet: {
    lowerTorso: 0x4c1d95, upperTorso: 0x7c3aed, chest: 0xede9fe, head: 0xe2e8f0, visor: 0xe879f9, visorEmissive: 0xc026d3,
    lUpperArm: 0xa855f7, lLowerArm: 0x7e22ce, lHand: 0xe9d5ff,
    rUpperArm: 0xf472b6, rLowerArm: 0xdb2777, rHand: 0xfbcfe8,
    lUpperLeg: 0x6366f1, lLowerLeg: 0x4338ca, lFoot: 0xc7d2fe,
    rUpperLeg: 0xec4899, rLowerLeg: 0xbe185d, rFoot: 0xf9a8d4,
  },
};

export function createR15Rig(paletteKey = "classic") {
  const pal = typeof paletteKey === "string"
    ? (RIG_PALETTES[paletteKey] || RIG_PALETTES.classic)
    : { ...RIG_PALETTES.classic, ...paletteKey };
  const root = new THREE.Group();
  const joints = {};

  function makeJoint(name, parent, restPos) {
    const g = new THREE.Group();
    g.name = name;
    g.position.set(restPos[0], restPos[1], restPos[2]);
    g.userData.restPos = [...restPos];
    parent.add(g);
    joints[name] = g;
    return g;
  }

  const humanoidRootPart = makeJoint("HumanoidRootPart", root, [0, 0, 0]);
  const lowerTorso = makeJoint("LowerTorso", humanoidRootPart, [0, 2.25, 0]);
  addBoxMesh(lowerTorso, [1.8, 0.4, 1.0], [0, 0, 0], pal.lowerTorso);

  const upperTorso = makeJoint("UpperTorso", lowerTorso, [0, 0.2, 0]);
  addJointOrb(upperTorso, 0.18);
  addBoxMesh(upperTorso, [2.0, 1.2, 1.0], [0, 0.6, 0], pal.upperTorso);
  // Front chest indicator stripe (-Z)
  addBoxMesh(upperTorso, [1.1, 0.22, 0.08], [0, 0.72, -0.52], pal.chest);

  const head = makeJoint("Head", upperTorso, [0, 1.2, 0]);
  addJointOrb(head, 0.16);
  addBoxMesh(head, [1.12, 1.08, 1.12], [0, 0.54, 0], pal.head);
  // Glowing front visor (-Z) + eyes so facing direction is unmistakable
  const visor = new THREE.Mesh(
    new THREE.BoxGeometry(0.86, 0.28, 0.12),
    new THREE.MeshStandardMaterial({
      color: pal.visor,
      emissive: pal.visorEmissive,
      emissiveIntensity: 0.75,
      roughness: 0.2,
    })
  );
  visor.position.set(0, 0.6, -0.56);
  head.add(visor);

  // Left Arm (-X)
  const leftUpperArm = makeJoint("LeftUpperArm", upperTorso, [-1.45, 1.0, 0]);
  addJointOrb(leftUpperArm, 0.17);
  addBoxMesh(leftUpperArm, [0.84, 0.9, 0.84], [0, -0.45, 0], pal.lUpperArm);

  const leftLowerArm = makeJoint("LeftLowerArm", leftUpperArm, [0, -0.9, 0]);
  addJointOrb(leftLowerArm, 0.14);
  addBoxMesh(leftLowerArm, [0.76, 0.84, 0.76], [0, -0.42, 0], pal.lLowerArm);

  const leftHand = makeJoint("LeftHand", leftLowerArm, [0, -0.84, 0]);
  addJointOrb(leftHand, 0.12);
  addBoxMesh(leftHand, [0.72, 0.36, 0.72], [0, -0.18, 0], pal.lHand);

  // Right Arm (+X)
  const rightUpperArm = makeJoint("RightUpperArm", upperTorso, [1.45, 1.0, 0]);
  addJointOrb(rightUpperArm, 0.17);
  addBoxMesh(rightUpperArm, [0.84, 0.9, 0.84], [0, -0.45, 0], pal.rUpperArm);

  const rightLowerArm = makeJoint("RightLowerArm", rightUpperArm, [0, -0.9, 0]);
  addJointOrb(rightLowerArm, 0.14);
  addBoxMesh(rightLowerArm, [0.76, 0.84, 0.76], [0, -0.42, 0], pal.rLowerArm);

  const rightHand = makeJoint("RightHand", rightLowerArm, [0, -0.84, 0]);
  addJointOrb(rightHand, 0.12);
  addBoxMesh(rightHand, [0.72, 0.36, 0.72], [0, -0.18, 0], pal.rHand);

  // Left Leg (-X)
  const leftUpperLeg = makeJoint("LeftUpperLeg", lowerTorso, [-0.48, -0.2, 0]);
  addJointOrb(leftUpperLeg, 0.16);
  addBoxMesh(leftUpperLeg, [0.88, 0.96, 0.88], [0, -0.48, 0], pal.lUpperLeg);

  const leftLowerLeg = makeJoint("LeftLowerLeg", leftUpperLeg, [0, -0.96, 0]);
  addJointOrb(leftLowerLeg, 0.14);
  addBoxMesh(leftLowerLeg, [0.82, 0.88, 0.82], [0, -0.44, 0], pal.lLowerLeg);

  const leftFoot = makeJoint("LeftFoot", leftLowerLeg, [0, -0.88, 0]);
  addJointOrb(leftFoot, 0.12);
  addBoxMesh(leftFoot, [0.84, 0.21, 1.06], [0, -0.105, -0.09], pal.lFoot);

  // Right Leg (+X)
  const rightUpperLeg = makeJoint("RightUpperLeg", lowerTorso, [0.48, -0.2, 0]);
  addJointOrb(rightUpperLeg, 0.16);
  addBoxMesh(rightUpperLeg, [0.88, 0.96, 0.88], [0, -0.48, 0], pal.rUpperLeg);

  const rightLowerLeg = makeJoint("RightLowerLeg", rightUpperLeg, [0, -0.96, 0]);
  addJointOrb(rightLowerLeg, 0.14);
  addBoxMesh(rightLowerLeg, [0.82, 0.88, 0.82], [0, -0.44, 0], pal.rLowerLeg);

  const rightFoot = makeJoint("RightFoot", rightLowerLeg, [0, -0.88, 0]);
  addJointOrb(rightFoot, 0.12);
  addBoxMesh(rightFoot, [0.84, 0.21, 1.06], [0, -0.105, -0.09], pal.rFoot);

  return {
    root,
    joints,
    applySampledPose(sampledFrame) {
      for (const [name, group] of Object.entries(joints)) {
        const rest = group.userData.restPos;
        const sample = sampledFrame?.joints?.[name];
        if (sample) {
          group.position.set(
            rest[0] + sample.position[0],
            rest[1] + sample.position[1],
            rest[2] + sample.position[2]
          );
          group.quaternion.set(
            sample.quaternion[0],
            sample.quaternion[1],
            sample.quaternion[2],
            sample.quaternion[3]
          );
        } else {
          group.position.set(rest[0], rest[1], rest[2]);
          group.quaternion.set(0, 0, 0, 1);
        }
      }
    },
  };
}

// ---------------------------------------------------------------------------
// Cascadeur-style physics overlays: CoM sphere, plumb line, CoM trajectory,
// support polygon footprint, and ground-contact rings for feet / hands.
// ---------------------------------------------------------------------------

const OVERLAY_COLORS = {
  com: 0xfacc15,
  comGlow: 0xfde047,
  plumb: 0xfde047,
  trajectory: 0x38bdf8,
  trajectoryGround: 0x0ea5e9,
  supportFill: 0xfb923c,
  supportEdge: 0xfdba74,
  contactOn: 0x22c55e,
  contactOff: 0x475569,
  zmpBalanced: 0x22c55e,
  zmpOutside: 0xf59e0b,
  zmpAirborne: 0xef4444,
  velocity: 0x22d3ee,
  grf: 0x10b981,
  drag: 0xa855f7,
  lift: 0x38bdf8,
};

function pointInPolygon(point, polygon) {
  if (!Array.isArray(polygon) || polygon.length < 3) return false;
  const [x, z] = point;
  let inside = false;
  for (let i = 0, j = polygon.length - 1; i < polygon.length; j = i++) {
    const xi = polygon[i][0];
    const zi = polygon[i][1];
    const xj = polygon[j][0];
    const zj = polygon[j][1];
    const intersect =
      zi > z !== zj > z &&
      x < ((xj - xi) * (z - zi)) / (zj - zi + 1e-12) + xi;
    if (intersect) inside = !inside;
  }
  return inside;
}

const CONTACT_JOINTS = ["LeftFoot", "RightFoot", "LeftHand", "RightHand"];
const TRAJECTORY_MAX_POINTS = 2400;

export function createPhysicsOverlay() {
  const group = new THREE.Group();
  group.name = "PhysicsOverlay";
  group.visible = false;

  // CoM glowing sphere (drawn on top of the rig mesh so it is never hidden inside the torso)
  const comSphere = new THREE.Mesh(
    new THREE.SphereGeometry(0.23, 20, 16),
    new THREE.MeshBasicMaterial({
      color: OVERLAY_COLORS.com,
      depthTest: false,
      depthWrite: false,
      transparent: true,
    })
  );
  const comGlow = new THREE.Mesh(
    new THREE.SphereGeometry(0.44, 20, 16),
    new THREE.MeshBasicMaterial({
      color: OVERLAY_COLORS.comGlow,
      transparent: true,
      opacity: 0.28,
      depthTest: false,
      depthWrite: false,
    })
  );
  comSphere.add(comGlow);
  comSphere.renderOrder = 9;
  comGlow.renderOrder = 8;
  group.add(comSphere);

  // Vertical plumb line from CoM straight down to ground
  const plumbGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(),
    new THREE.Vector3(),
  ]);
  const plumbLine = new THREE.Line(
    plumbGeo,
    new THREE.LineDashedMaterial({
      color: OVERLAY_COLORS.plumb,
      dashSize: 0.16,
      gapSize: 0.11,
      transparent: true,
      opacity: 0.95,
      depthTest: false,
      depthWrite: false,
    })
  );
  plumbLine.frustumCulled = false;
  plumbLine.renderOrder = 7;
  group.add(plumbLine);

  // Ground support point (small ring where plumb line meets the floor)
  const plumbFoot = new THREE.Mesh(
    new THREE.RingGeometry(0.1, 0.16, 20),
    new THREE.MeshBasicMaterial({
      color: OVERLAY_COLORS.plumb,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.9,
      depthTest: false,
      depthWrite: false,
    })
  );
  plumbFoot.rotation.x = -Math.PI / 2;
  plumbFoot.renderOrder = 7;
  group.add(plumbFoot);

  // CoM trajectory (full 3D + ground projection)
  const trajPositions = new Float32Array(TRAJECTORY_MAX_POINTS * 3);
  const trajGeo = new THREE.BufferGeometry();
  trajGeo.setAttribute("position", new THREE.BufferAttribute(trajPositions, 3));
  trajGeo.setDrawRange(0, 0);
  const trajLine = new THREE.Line(
    trajGeo,
    new THREE.LineBasicMaterial({
      color: OVERLAY_COLORS.trajectory,
      transparent: true,
      opacity: 0.95,
      depthTest: false,
      depthWrite: false,
    })
  );
  trajLine.frustumCulled = false;
  trajLine.renderOrder = 6;
  group.add(trajLine);

  const trajGroundPositions = new Float32Array(TRAJECTORY_MAX_POINTS * 3);
  const trajGroundGeo = new THREE.BufferGeometry();
  trajGroundGeo.setAttribute(
    "position",
    new THREE.BufferAttribute(trajGroundPositions, 3)
  );
  trajGroundGeo.setDrawRange(0, 0);
  const trajGroundLine = new THREE.Line(
    trajGroundGeo,
    new THREE.LineBasicMaterial({
      color: OVERLAY_COLORS.trajectoryGround,
      transparent: true,
      opacity: 0.55,
      depthTest: false,
      depthWrite: false,
    })
  );
  trajGroundLine.frustumCulled = false;
  trajGroundLine.renderOrder = 5;
  group.add(trajGroundLine);

  // Support polygon footprint
  const supportPositions = new Float32Array(64 * 3);
  const supportGeo = new THREE.BufferGeometry();
  supportGeo.setAttribute(
    "position",
    new THREE.BufferAttribute(supportPositions, 3)
  );
  supportGeo.setDrawRange(0, 0);
  const supportLine = new THREE.LineLoop(
    supportGeo,
    new THREE.LineBasicMaterial({
      color: OVERLAY_COLORS.supportEdge,
      transparent: true,
      opacity: 0.95,
      depthTest: false,
      depthWrite: false,
    })
  );
  supportLine.frustumCulled = false;
  supportLine.renderOrder = 5;
  group.add(supportLine);

  const supportFillMat = new THREE.MeshBasicMaterial({
    color: OVERLAY_COLORS.supportFill,
    transparent: true,
    opacity: 0.18,
    side: THREE.DoubleSide,
    depthTest: false,
    depthWrite: false,
  });
  const supportFillPositions = new Float32Array(62 * 3 * 3);
  const supportFillGeo = new THREE.BufferGeometry();
  supportFillGeo.setAttribute(
    "position",
    new THREE.BufferAttribute(supportFillPositions, 3)
  );
  supportFillGeo.setDrawRange(0, 0);
  const supportFill = new THREE.Mesh(supportFillGeo, supportFillMat);
  supportFill.frustumCulled = false;
  supportFill.renderOrder = 4;
  group.add(supportFill);

  // Ground-contact rings
  const contactRings = {};
  for (const jointName of CONTACT_JOINTS) {
    const mat = new THREE.MeshBasicMaterial({
      color: OVERLAY_COLORS.contactOff,
      transparent: true,
      opacity: 0.55,
      side: THREE.DoubleSide,
      depthTest: false,
      depthWrite: false,
    });
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.42, 0.54, 28), mat);
    ring.rotation.x = -Math.PI / 2;
    ring.visible = false;
    ring.renderOrder = 4;
    group.add(ring);
    contactRings[jointName] = ring;
  }

  // ZMP (Zero-Moment Point) reticle: green when inside support hull, amber/red when tipping outside
  const zmpReticleMat = new THREE.MeshBasicMaterial({
    color: OVERLAY_COLORS.zmpBalanced,
    side: THREE.DoubleSide,
    transparent: true,
    opacity: 0.95,
    depthTest: false,
    depthWrite: false,
  });
  const zmpReticle = new THREE.Group();
  zmpReticle.name = "ZmpReticle";
  const zmpRing = new THREE.Mesh(
    new THREE.RingGeometry(0.2, 0.29, 28),
    zmpReticleMat
  );
  zmpRing.rotation.x = -Math.PI / 2;
  zmpRing.renderOrder = 8;
  zmpReticle.add(zmpRing);

  const zmpCrossGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(-0.42, 0, 0),
    new THREE.Vector3(0.42, 0, 0),
    new THREE.Vector3(0, 0, -0.42),
    new THREE.Vector3(0, 0, 0.42),
  ]);
  const zmpCrossMat = new THREE.LineBasicMaterial({
    color: OVERLAY_COLORS.zmpBalanced,
    transparent: true,
    opacity: 0.9,
    depthTest: false,
    depthWrite: false,
  });
  const zmpCross = new THREE.LineSegments(zmpCrossGeo, zmpCrossMat);
  zmpCross.renderOrder = 8;
  zmpReticle.add(zmpCross);

  const zmpDot = new THREE.Mesh(
    new THREE.CircleGeometry(0.07, 16),
    zmpReticleMat
  );
  zmpDot.rotation.x = -Math.PI / 2;
  zmpDot.renderOrder = 8;
  zmpReticle.add(zmpDot);
  group.add(zmpReticle);

  // CoM velocity vector arrow (cyan)
  const velocityArrow = new THREE.ArrowHelper(
    new THREE.Vector3(0, 1, 0),
    new THREE.Vector3(),
    1,
    OVERLAY_COLORS.velocity,
    0.26,
    0.16
  );
  velocityArrow.visible = false;
  velocityArrow.traverse((obj) => {
    if (obj.material) {
      obj.material.depthTest = false;
      obj.material.depthWrite = false;
      obj.material.transparent = true;
      obj.renderOrder = 8;
    }
  });
  group.add(velocityArrow);

  // Ground Reaction Force (GRF) arrow originating at the ZMP/CoP pushing upward through the body
  const grfArrow = new THREE.ArrowHelper(
    new THREE.Vector3(0, 1, 0),
    new THREE.Vector3(),
    1.2,
    OVERLAY_COLORS.grf,
    0.32,
    0.18
  );
  grfArrow.visible = false;
  grfArrow.traverse((obj) => {
    if (obj.material) {
      obj.material.depthTest = false;
      obj.material.depthWrite = false;
      obj.material.transparent = true;
      obj.material.opacity = 0.92;
      obj.renderOrder = 8;
    }
  });
  group.add(grfArrow);

  // Aerodynamic drag vector arrow (violet) opposing relative airflow during jumps & fast moves
  const dragArrow = new THREE.ArrowHelper(
    new THREE.Vector3(0, 1, 0),
    new THREE.Vector3(),
    0.8,
    OVERLAY_COLORS.drag,
    0.24,
    0.15
  );
  dragArrow.visible = false;
  dragArrow.traverse((obj) => {
    if (obj.material) {
      obj.material.depthTest = false;
      obj.material.depthWrite = false;
      obj.material.transparent = true;
      obj.material.opacity = 0.9;
      obj.renderOrder = 8;
    }
  });
  group.add(dragArrow);

  // Aerodynamic lift vector arrow (sky blue) showing airfoil lift on angled jumps & glides
  const liftArrow = new THREE.ArrowHelper(
    new THREE.Vector3(0, 1, 0),
    new THREE.Vector3(),
    0.8,
    OVERLAY_COLORS.lift,
    0.22,
    0.14
  );
  liftArrow.visible = false;
  liftArrow.traverse((obj) => {
    if (obj.material) {
      obj.material.depthTest = false;
      obj.material.depthWrite = false;
      obj.material.transparent = true;
      obj.material.opacity = 0.88;
      obj.renderOrder = 8;
    }
  });
  group.add(liftArrow);

  const tmpVec = new THREE.Vector3();
  const tmpPlumb = new THREE.Vector3();
  const groundY = 0.02;

  function setLineSegment(line, a, b) {
    const pos = line.geometry.attributes.position;
    pos.setXYZ(0, a[0], a[1], a[2]);
    pos.setXYZ(1, b[0], b[1], b[2]);
    pos.needsUpdate = true;
    line.geometry.setDrawRange(0, 2);
    if (line.computeLineDistances) line.computeLineDistances();
  }

  function buildSupportPolygon(points, y) {
    const valid = (points || []).filter(
      (p) => Array.isArray(p) && Number.isFinite(p[0]) && Number.isFinite(p[1])
    );
    if (valid.length < 3) {
      supportLine.geometry.setDrawRange(0, 0);
      supportFill.visible = false;
      return;
    }
    const n = Math.min(valid.length, 64);
    const attr = supportLine.geometry.attributes.position;
    for (let i = 0; i < n; i++) {
      attr.setXYZ(i, valid[i][0], y + 0.015, valid[i][1]);
    }
    attr.needsUpdate = true;
    supportLine.geometry.setDrawRange(0, n);

    // Reuse pre-allocated triangle fan buffer (zero per-frame GPU allocation)
    const fillAttr = supportFillGeo.attributes.position;
    let vIdx = 0;
    const py = y + 0.01;
    for (let i = 1; i < n - 1; i++) {
      fillAttr.setXYZ(vIdx++, valid[0][0], py, valid[0][1]);
      fillAttr.setXYZ(vIdx++, valid[i][0], py, valid[i][1]);
      fillAttr.setXYZ(vIdx++, valid[i + 1][0], py, valid[i + 1][1]);
    }
    fillAttr.needsUpdate = true;
    supportFillGeo.setDrawRange(0, vIdx);
    supportFill.visible = true;
  }

  function update(report, time, rig) {
    if (!report || !Array.isArray(report.frames) || report.frames.length === 0) {
      group.visible = false;
      return null;
    }
    group.visible = true;
    const floorY = Number.isFinite(report.groundY) ? report.groundY : 0;

    // Pick nearest baked frame for the current timestamp
    let best = report.frames[0];
    let bestDist = Infinity;
    for (const frame of report.frames) {
      const d = Math.abs((frame.time ?? 0) - time);
      if (d < bestDist) {
        bestDist = d;
        best = frame;
      }
    }

    // CoM position: frame.com > report.comTrajectory > null
    let com = Array.isArray(best.com) ? best.com : null;
    if (!com && Array.isArray(report.comTrajectory) && report.comTrajectory.length) {
      const idx = report.frames.indexOf(best);
      const tIdx = Math.max(
        0,
        Math.min(
          report.comTrajectory.length - 1,
          Math.round((idx / Math.max(1, report.frames.length - 1)) * (report.comTrajectory.length - 1))
        )
      );
      com = report.comTrajectory[tIdx];
    }
    if (!com) {
      group.visible = false;
      return null;
    }

    comSphere.position.set(com[0], com[1], com[2]);
    plumbFoot.position.set(com[0], floorY + 0.012, com[2]);
    setLineSegment(
      plumbLine,
      [com[0], com[1], com[2]],
      [com[0], floorY + 0.01, com[2]]
    );

    // Full trajectory + ground projection
    const traj = Array.isArray(report.comTrajectory) && report.comTrajectory.length
      ? report.comTrajectory
      : report.frames.map((f) => f.com).filter(Boolean);
    const count = Math.min(traj.length, TRAJECTORY_MAX_POINTS);
    for (let i = 0; i < count; i++) {
      const p = traj[i];
      trajPositions[i * 3] = p[0];
      trajPositions[i * 3 + 1] = p[1];
      trajPositions[i * 3 + 2] = p[2];
      trajGroundPositions[i * 3] = p[0];
      trajGroundPositions[i * 3 + 1] = floorY + 0.008;
      trajGroundPositions[i * 3 + 2] = p[2];
    }
    trajGeo.attributes.position.needsUpdate = true;
    trajGeo.setDrawRange(0, count);
    trajGroundGeo.attributes.position.needsUpdate = true;
    trajGroundGeo.setDrawRange(0, count);

    // Support polygon: frame.supportPolygon > report.supportPolygon (only when grounded)
    const poly = Array.isArray(best.supportPolygon)
      ? best.supportPolygon
      : best.grounded === false
        ? []
        : report.supportPolygon || [];
    buildSupportPolygon(poly, floorY);

    // ZMP reticle + in/out-of-support stability
    const zmp = Array.isArray(best.zmp)
      ? best.zmp
      : [com[0], com[2]];
    const grounded = best.grounded !== false;
    const balanced =
      typeof best.inSupportPolygon === "boolean"
        ? best.inSupportPolygon
        : grounded && pointInPolygon(zmp, poly);
    zmpReticle.position.set(zmp[0], floorY + 0.035, zmp[1]);
    zmpReticle.visible = true;
    const zmpColor = !grounded
      ? OVERLAY_COLORS.zmpAirborne
      : balanced
        ? OVERLAY_COLORS.zmpBalanced
        : OVERLAY_COLORS.zmpOutside;
    zmpReticleMat.color.setHex(zmpColor);
    zmpCrossMat.color.setHex(zmpColor);
    zmpReticleMat.opacity = grounded ? 0.95 : 0.55;

    // CoM velocity vector arrow
    let velocity = Array.isArray(best.comVelocity) ? best.comVelocity : null;
    if (!velocity) {
      const idx = report.frames.indexOf(best);
      const prev = report.frames[Math.max(0, idx - 1)];
      const next = report.frames[Math.min(report.frames.length - 1, idx + 1)];
      const dt = Math.max(1e-3, (next.time ?? 0) - (prev.time ?? 0));
      if (Array.isArray(prev.com) && Array.isArray(next.com)) {
        velocity = [
          (next.com[0] - prev.com[0]) / dt,
          (next.com[1] - prev.com[1]) / dt,
          (next.com[2] - prev.com[2]) / dt,
        ];
      }
    }
    const speed = velocity
      ? Math.hypot(velocity[0], velocity[1], velocity[2])
      : 0;
    if (velocity && speed > 0.2) {
      velocityArrow.visible = true;
      velocityArrow.position.set(com[0], com[1], com[2]);
      tmpVec.set(velocity[0], velocity[1], velocity[2]).normalize();
      velocityArrow.setDirection(tmpVec);
      velocityArrow.setLength(Math.max(0.4, Math.min(3.4, speed * 0.22)), 0.26, 0.16);
    } else {
      velocityArrow.visible = false;
    }

    // Ground Reaction Force (GRF) vector arrow pushing from ZMP upward along true force direction
    const grf = Array.isArray(best.grf) ? best.grf : null;
    const grfBw = Number(best.grfBw || 0);
    if (grounded && grf && grfBw > 0.08) {
      grfArrow.visible = true;
      grfArrow.position.set(zmp[0], floorY + 0.04, zmp[1]);
      tmpVec.set(grf[0], Math.max(0.1, grf[1]), grf[2]).normalize();
      grfArrow.setDirection(tmpVec);
      grfArrow.setLength(Math.max(0.6, Math.min(3.6, grfBw * 1.35)), 0.3, 0.17);
      const grfHex = grfBw > 1.85 ? OVERLAY_COLORS.zmpOutside : OVERLAY_COLORS.grf;
      grfArrow.setColor(grfHex);
    } else {
      grfArrow.visible = false;
    }

    // Aerodynamic drag force arrow (violet) opposing airflow
    const dragForce = Array.isArray(best.dragForce) ? best.dragForce : null;
    const dragN = Number(best.dragN || 0);
    if (dragForce && dragN > 0.35) {
      dragArrow.visible = true;
      dragArrow.position.set(com[0], com[1], com[2]);
      tmpVec.set(dragForce[0], dragForce[1], dragForce[2]).normalize();
      dragArrow.setDirection(tmpVec);
      dragArrow.setLength(Math.max(0.45, Math.min(2.8, Math.sqrt(dragN) * 0.22)), 0.24, 0.15);
    } else {
      dragArrow.visible = false;
    }

    // Aerodynamic lift vector arrow (sky blue)
    const liftForce = Array.isArray(best.liftForce) ? best.liftForce : null;
    const liftN = Number(best.liftN || 0);
    if (liftForce && liftN > 0.35) {
      liftArrow.visible = true;
      liftArrow.position.set(com[0], com[1], com[2]);
      tmpVec.set(liftForce[0], liftForce[1], liftForce[2]).normalize();
      liftArrow.setDirection(tmpVec);
      liftArrow.setLength(Math.max(0.45, Math.min(2.6, Math.sqrt(liftN) * 0.24)), 0.22, 0.14);
    } else {
      liftArrow.visible = false;
    }

    // Contact rings at joint world positions projected on floor
    const contacts = best.contacts || {};
    if (rig && rig.root) {
      rig.root.updateMatrixWorld(true);
      for (const jointName of CONTACT_JOINTS) {
        const ring = contactRings[jointName];
        const joint = rig.joints?.[jointName];
        if (!joint) {
          ring.visible = false;
          continue;
        }
        joint.getWorldPosition(tmpVec);
        const active = Boolean(contacts[jointName]);
        if (!active) {
          ring.visible = false;
          continue;
        }
        ring.visible = true;
        ring.position.set(tmpVec.x, floorY + 0.02, tmpVec.z);
        ring.material.color.setHex(OVERLAY_COLORS.contactOn);
        ring.material.opacity = 0.85;
      }
    } else {
      for (const ring of Object.values(contactRings)) ring.visible = false;
    }

    return {
      frame: best,
      com,
      zmp,
      grounded,
      balanced,
      velocity: velocity || [0, 0, 0],
      speed,
    };
  }

  function dispose() {
    group.traverse((obj) => {
      if (obj.geometry) obj.geometry.dispose();
      if (obj.material) {
        if (Array.isArray(obj.material)) obj.material.forEach((m) => m.dispose());
        else obj.material.dispose();
      }
    });
  }

  return {
    group,
    update,
    dispose,
    setVisible(v) {
      if (!v) group.visible = false;
    },
    get visible() {
      return group.visible;
    },
  };
}

export const CAMERA_PRESETS = {
  three_quarter: { pos: [5.6, 3.8, -6.4], target: [0, 2.45, 0], label: "3/4 View" },
  front: { pos: [0, 2.75, -8.2], target: [0, 2.45, 0], label: "Front (-Z)" },
  side: { pos: [8.4, 2.75, 0], target: [0, 2.45, 0], label: "Side (+X)" },
  back: { pos: [0, 2.75, 8.2], target: [0, 2.45, 0], label: "Back (+Z)" },
  top: { pos: [0, 10.2, -0.01], target: [0, 2.4, 0], label: "Top (+Y)" },
};

export function applyCameraPreset(camera, controls, angle) {
  const preset = CAMERA_PRESETS[angle] || CAMERA_PRESETS.three_quarter;
  camera.position.set(preset.pos[0], preset.pos[1], preset.pos[2]);
  if (controls) {
    controls.target.set(preset.target[0], preset.target[1], preset.target[2]);
    controls.update();
  } else {
    camera.lookAt(preset.target[0], preset.target[1], preset.target[2]);
  }
}

/**
 * AnimAi — Deterministic 3D Linear Algebra, Quaternion & 3x3 Inertia Tensor Math
 * -------------------------------------------------------------------------------
 * Zero external dependencies. Used identically in browser WebGL and Node.js tests.
 * Row-major 3x3 matrices represented as 9-element Float64-safe arrays:
 *   [m00, m01, m02,  m10, m11, m12,  m20, m21, m22]
 * Quaternions represented as [x, y, z, w].
 */

export const DEG2RAD = Math.PI / 180;
export const RAD2DEG = 180 / Math.PI;

/* ---------- Vector3 ---------- */

export function v3(x = 0, y = 0, z = 0) {
  return [x, y, z];
}

export function clone3(a) {
  return [a[0], a[1], a[2]];
}

export function add3(a, b) {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

export function sub3(a, b) {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

export function scale3(a, s) {
  return [a[0] * s, a[1] * s, a[2] * s];
}

export function addScaled3(a, b, s) {
  return [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
}

export function lerp3(a, b, t) {
  return [
    a[0] + (b[0] - a[0]) * t,
    a[1] + (b[1] - a[1]) * t,
    a[2] + (b[2] - a[2]) * t,
  ];
}

export function dot3(a, b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function cross3(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

export function lenSq3(a) {
  return a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
}

export function len3(a) {
  return Math.hypot(a[0], a[1], a[2]);
}

export function dist3(a, b) {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

export function norm3(a, fallback = [0, 1, 0]) {
  const l = Math.hypot(a[0], a[1], a[2]);
  return l > 1e-10 ? [a[0] / l, a[1] / l, a[2] / l] : [fallback[0], fallback[1], fallback[2]];
}

export function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

export function clampLen3(a, maxLen) {
  const l = Math.hypot(a[0], a[1], a[2]);
  if (l <= maxLen || l < 1e-12) return [a[0], a[1], a[2]];
  const s = maxLen / l;
  return [a[0] * s, a[1] * s, a[2] * s];
}

export function isFinite3(a) {
  return Number.isFinite(a[0]) && Number.isFinite(a[1]) && Number.isFinite(a[2]);
}

export function round2(n) {
  return Math.round(n * 100) / 100;
}

export function round3(n) {
  return Math.round(n * 1000) / 1000;
}

export function round4(n) {
  return Math.round(n * 10000) / 10000;
}

export function smoothstep(edge0, edge1, x) {
  const t = clamp((x - edge0) / Math.max(1e-9, edge1 - edge0), 0, 1);
  return t * t * (3 - 2 * t);
}

export function quinticstep(edge0, edge1, x) {
  const t = clamp((x - edge0) / Math.max(1e-9, edge1 - edge0), 0, 1);
  return t * t * t * (t * (t * 6 - 15) + 10);
}

/* ---------- Quaternions ---------- */

export function quatIdentity() {
  return [0, 0, 0, 1];
}

export function cloneQ(q) {
  return [q[0], q[1], q[2], q[3]];
}

export function normQ(q) {
  const l = Math.hypot(q[0], q[1], q[2], q[3]);
  if (l < 1e-12) return [0, 0, 0, 1];
  return [q[0] / l, q[1] / l, q[2] / l, q[3] / l];
}

export function conjQ(q) {
  return [-q[0], -q[1], -q[2], q[3]];
}

export function mulQ(a, b) {
  return normQ([
    a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
  ]);
}

export function rotateVecQ(v, q) {
  const qx = q[0], qy = q[1], qz = q[2], qw = q[3];
  const tx = 2 * (qy * v[2] - qz * v[1]);
  const ty = 2 * (qz * v[0] - qx * v[2]);
  const tz = 2 * (qx * v[1] - qy * v[0]);
  return [
    v[0] + qw * tx + (qy * tz - qz * ty),
    v[1] + qw * ty + (qz * tx - qx * tz),
    v[2] + qw * tz + (qx * ty - qy * tx),
  ];
}

export function axisAngleQ(axis, rad) {
  const half = rad * 0.5;
  const s = Math.sin(half);
  const n = norm3(axis, [1, 0, 0]);
  return normQ([n[0] * s, n[1] * s, n[2] * s, Math.cos(half)]);
}

/**
 * Exponential map: integrates world-space rotation vector (omega * dt) onto quaternion q.
 * Exact SO(3) integration (no small-angle drift).
 */
export function expMapQ(rotVec) {
  const angle = len3(rotVec);
  if (angle < 1e-10) {
    return normQ([rotVec[0] * 0.5, rotVec[1] * 0.5, rotVec[2] * 0.5, 1]);
  }
  const half = angle * 0.5;
  const s = Math.sin(half) / angle;
  return normQ([rotVec[0] * s, rotVec[1] * s, rotVec[2] * s, Math.cos(half)]);
}

/**
 * Logarithmic map: shortest signed rotation vector taking unit quaternion qA -> qB.
 */
export function logMapDiffQ(qFrom, qTo) {
  let b = normQ(qTo);
  const a = normQ(qFrom);
  let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  if (d < 0) {
    b = [-b[0], -b[1], -b[2], -b[3]];
  }
  const err = mulQ(b, conjQ(a));
  const w = clamp(err[3], -1, 1);
  const angle = 2 * Math.acos(w);
  const s = Math.sqrt(Math.max(0, 1 - w * w));
  if (s < 1e-7) return [err[0] * 2, err[1] * 2, err[2] * 2];
  return [(err[0] / s) * angle, (err[1] / s) * angle, (err[2] / s) * angle];
}

export function integrateQuat(q, omegaWorld, dt) {
  const dq = expMapQ(scale3(omegaWorld, dt));
  return mulQ(dq, q);
}

export function slerpQ(a, b, t) {
  const qa = normQ(a);
  let qb = normQ(b);
  let dot = qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3];
  if (dot < 0) {
    qb = [-qb[0], -qb[1], -qb[2], -qb[3]];
    dot = -dot;
  }
  if (dot > 0.9995) {
    return normQ([
      qa[0] + (qb[0] - qa[0]) * t,
      qa[1] + (qb[1] - qa[1]) * t,
      qa[2] + (qb[2] - qa[2]) * t,
      qa[3] + (qb[3] - qa[3]) * t,
    ]);
  }
  const theta0 = Math.acos(clamp(dot, -1, 1));
  const sin0 = Math.sin(theta0);
  const theta = theta0 * t;
  const s0 = Math.sin(theta0 - theta) / sin0;
  const s1 = Math.sin(theta) / sin0;
  return normQ([
    qa[0] * s0 + qb[0] * s1,
    qa[1] * s0 + qb[1] * s1,
    qa[2] * s0 + qb[2] * s1,
    qa[3] * s0 + qb[3] * s1,
  ]);
}

export function shortestArcQ(fromDir, toDir) {
  const f = norm3(fromDir, [0, 1, 0]);
  const t = norm3(toDir, [0, 1, 0]);
  const d = dot3(f, t);
  if (d > 0.999995) return [0, 0, 0, 1];
  if (d < -0.999995) {
    const ortho = Math.abs(f[0]) < 0.8 ? cross3([1, 0, 0], f) : cross3([0, 0, 1], f);
    const n = norm3(ortho, [1, 0, 0]);
    return [n[0], n[1], n[2], 0];
  }
  const c = cross3(f, t);
  return normQ([c[0], c[1], c[2], 1 + d]);
}

export function quatToMat3(q) {
  const [x, y, z, w] = normQ(q);
  const xx = x * x, yy = y * y, zz = z * z;
  const xy = x * y, xz = x * z, yz = y * z;
  const wx = w * x, wy = w * y, wz = w * z;
  return [
    1 - 2 * (yy + zz), 2 * (xy - wz),     2 * (xz + wy),
    2 * (xy + wz),     1 - 2 * (xx + zz), 2 * (yz - wx),
    2 * (xz - wy),     2 * (yz + wx),     1 - 2 * (xx + yy),
  ];
}

export function mat3ToQuat(m) {
  const m00 = m[0], m01 = m[1], m02 = m[2];
  const m10 = m[3], m11 = m[4], m12 = m[5];
  const m20 = m[6], m21 = m[7], m22 = m[8];
  const tr = m00 + m11 + m22;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1.0) * 2;
    return normQ([(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s]);
  }
  if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1.0 + m00 - m11 - m22) * 2;
    return normQ([0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s]);
  }
  if (m11 > m22) {
    const s = Math.sqrt(1.0 + m11 - m00 - m22) * 2;
    return normQ([(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s]);
  }
  const s = Math.sqrt(1.0 + m22 - m00 - m11) * 2;
  return normQ([(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s]);
}

/* ---------- 3x3 Matrix Algebra ---------- */

export function m3Zero() {
  return [0, 0, 0, 0, 0, 0, 0, 0, 0];
}

export function m3Identity() {
  return [1, 0, 0, 0, 1, 0, 0, 0, 1];
}

export function m3Diag(xx, yy, zz) {
  return [xx, 0, 0, 0, yy, 0, 0, 0, zz];
}

export function m3Add(a, b) {
  return [
    a[0] + b[0], a[1] + b[1], a[2] + b[2],
    a[3] + b[3], a[4] + b[4], a[5] + b[5],
    a[6] + b[6], a[7] + b[7], a[8] + b[8],
  ];
}

export function m3Scale(a, s) {
  return [
    a[0] * s, a[1] * s, a[2] * s,
    a[3] * s, a[4] * s, a[5] * s,
    a[6] * s, a[7] * s, a[8] * s,
  ];
}

export function m3Mul(a, b) {
  return [
    a[0] * b[0] + a[1] * b[3] + a[2] * b[6],
    a[0] * b[1] + a[1] * b[4] + a[2] * b[7],
    a[0] * b[2] + a[1] * b[5] + a[2] * b[8],
    a[3] * b[0] + a[4] * b[3] + a[5] * b[6],
    a[3] * b[1] + a[4] * b[4] + a[5] * b[7],
    a[3] * b[2] + a[4] * b[5] + a[5] * b[8],
    a[6] * b[0] + a[7] * b[3] + a[8] * b[6],
    a[6] * b[1] + a[7] * b[4] + a[8] * b[7],
    a[6] * b[2] + a[7] * b[5] + a[8] * b[8],
  ];
}

export function m3Transpose(a) {
  return [
    a[0], a[3], a[6],
    a[1], a[4], a[7],
    a[2], a[5], a[8],
  ];
}

export function m3MulVec(m, v) {
  return [
    m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
    m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
    m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
  ];
}

/**
 * Computes R * diag(Ixx, Iyy, Izz) * R^T directly in world frame.
 */
export function m3RotateDiag(R, ixx, iyy, izz) {
  const r00 = R[0], r01 = R[1], r02 = R[2];
  const r10 = R[3], r11 = R[4], r12 = R[5];
  const r20 = R[6], r21 = R[7], r22 = R[8];
  const a00 = r00 * ixx, a01 = r01 * iyy, a02 = r02 * izz;
  const a10 = r10 * ixx, a11 = r11 * iyy, a12 = r12 * izz;
  const a20 = r20 * ixx, a21 = r21 * iyy, a22 = r22 * izz;
  return [
    a00 * r00 + a01 * r01 + a02 * r02,
    a00 * r10 + a01 * r11 + a02 * r12,
    a00 * r20 + a01 * r21 + a02 * r22,
    a10 * r00 + a11 * r01 + a12 * r02,
    a10 * r10 + a11 * r11 + a12 * r12,
    a10 * r20 + a11 * r21 + a12 * r22,
    a20 * r00 + a21 * r01 + a22 * r02,
    a20 * r10 + a21 * r11 + a22 * r12,
    a20 * r20 + a21 * r21 + a22 * r22,
  ];
}

/**
 * Accumulates parallel-axis theorem contribution for mass m at offset r = (x,y,z):
 *   out += m * (|r|^2 * I - r * r^T)
 */
export function m3AccumParallelAxis(out, m, r) {
  const x = r[0], y = r[1], z = r[2];
  const xx = x * x, yy = y * y, zz = z * z;
  const xy = x * y, xz = x * z, yz = y * z;
  out[0] += m * (yy + zz);
  out[1] -= m * xy;
  out[2] -= m * xz;
  out[3] -= m * xy;
  out[4] += m * (xx + zz);
  out[5] -= m * yz;
  out[6] -= m * xz;
  out[7] -= m * yz;
  out[8] += m * (xx + yy);
}

/**
 * Robust 3x3 matrix inverse with diagonal regularization for numerical stability.
 */
export function m3Inverse(m, eps = 1e-6) {
  const a00 = m[0], a01 = m[1], a02 = m[2];
  const a10 = m[3], a11 = m[4], a12 = m[5];
  const a20 = m[6], a21 = m[7], a22 = m[8];

  const c00 = a11 * a22 - a12 * a21;
  const c01 = -(a10 * a22 - a12 * a20);
  const c02 = a10 * a21 - a11 * a20;
  const det = a00 * c00 + a01 * c01 + a02 * c02;

  if (Math.abs(det) < eps) {
    // Symmetrized damped fallback for near-singular tensor
    const d0 = Math.max(eps, a00);
    const d1 = Math.max(eps, a11);
    const d2 = Math.max(eps, a22);
    return [1 / d0, 0, 0, 0, 1 / d1, 0, 0, 0, 1 / d2];
  }
  const invDet = 1 / det;
  return [
    c00 * invDet,
    (a02 * a21 - a01 * a22) * invDet,
    (a01 * a12 - a02 * a11) * invDet,
    c01 * invDet,
    (a00 * a22 - a02 * a20) * invDet,
    (a02 * a10 - a00 * a12) * invDet,
    c02 * invDet,
    (a01 * a20 - a00 * a21) * invDet,
    (a00 * a11 - a01 * a10) * invDet,
  ];
}

export function m3Trace(m) {
  return m[0] + m[4] + m[8];
}

/**
 * Computes orthonormal basis (xAxis, yAxis, zAxis) aligned to a forward direction (-Z) and up hint (+Y).
 */
export function lookBasisQ(forwardDir, upHint = [0, 1, 0]) {
  const f = norm3(forwardDir, [0, 0, -1]);
  const zAxis = scale3(f, -1);
  let xAxis = cross3(upHint, zAxis);
  if (len3(xAxis) < 1e-5) xAxis = cross3([1, 0, 0], zAxis);
  xAxis = norm3(xAxis, [1, 0, 0]);
  const yAxis = norm3(cross3(zAxis, xAxis), [0, 1, 0]);
  return mat3ToQuat([
    xAxis[0], yAxis[0], zAxis[0],
    xAxis[1], yAxis[1], zAxis[1],
    xAxis[2], yAxis[2], zAxis[2],
  ]);
}

/* ---------- Rigid-body orthogonal-axis inertia helper ---------- */

/**
 * Box inertia tensor principal moments (kg*m^2) for a uniform solid box with full dimensions (wx, wy, wz).
 */
export function solidBoxInertia(massKg, wx, wy, wz) {
  const k = massKg / 12;
  return [
    k * (wy * wy + wz * wz),
    k * (wx * wx + wz * wz),
    k * (wx * wx + wy * wy),
  ];
}

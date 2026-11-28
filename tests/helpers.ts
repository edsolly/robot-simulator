/**
 * Shared utilities for the cross-cutting verification tests.
 *
 * The matrix routines here are a deliberately small, independent reference
 * implementation (column-major 4×4, same layout as the core) so that expected
 * values never come from the code under test.
 */
import { expect } from 'vitest';
import { analyzeJacobian } from '@core';
import type { DHRow, JointVector, Mat4, RobotModel, Vec3 } from '@core';

// ---------------------------------------------------------------------------
// Deterministic pseudo-random numbers
// ---------------------------------------------------------------------------

/** Mulberry32: tiny, fast, deterministic PRNG returning values in [0, 1). */
export function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Uniform sample in [lo, hi). */
export function uniform(rng: () => number, lo: number, hi: number): number {
  return lo + (hi - lo) * rng();
}

// ---------------------------------------------------------------------------
// Reference 4×4 transforms (column-major: element (r, c) is m[c * 4 + r])
// ---------------------------------------------------------------------------

/** Builds a Mat4 from 16 values given in row-major reading order. */
export function fromRows(rows: readonly number[]): Mat4 {
  if (rows.length !== 16) throw new Error('fromRows expects 16 values');
  const m = new Float64Array(16);
  for (let r = 0; r < 4; r++) {
    for (let c = 0; c < 4; c++) m[c * 4 + r] = rows[r * 4 + c] ?? 0;
  }
  return m;
}

export function el(m: Mat4, r: number, c: number): number {
  return m[c * 4 + r] ?? Number.NaN;
}

export function identity(): Mat4 {
  return fromRows([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
}

export function mul(a: Mat4, b: Mat4): Mat4 {
  const out = new Float64Array(16);
  for (let r = 0; r < 4; r++) {
    for (let c = 0; c < 4; c++) {
      let s = 0;
      for (let k = 0; k < 4; k++) s += el(a, r, k) * el(b, k, c);
      out[c * 4 + r] = s;
    }
  }
  return out;
}

export function chain(...ms: Mat4[]): Mat4 {
  return ms.reduce((acc, m) => mul(acc, m), identity());
}

export function trans(x: number, y: number, z: number): Mat4 {
  return fromRows([1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1]);
}

export function rotX(a: number): Mat4 {
  const c = Math.cos(a);
  const s = Math.sin(a);
  return fromRows([1, 0, 0, 0, 0, c, -s, 0, 0, s, c, 0, 0, 0, 0, 1]);
}

export function rotY(a: number): Mat4 {
  const c = Math.cos(a);
  const s = Math.sin(a);
  return fromRows([c, 0, s, 0, 0, 1, 0, 0, -s, 0, c, 0, 0, 0, 0, 1]);
}

export function rotZ(a: number): Mat4 {
  const c = Math.cos(a);
  const s = Math.sin(a);
  return fromRows([c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
}

/** Rigid-transform inverse [Rᵀ, −Rᵀt]. */
export function rigidInverse(m: Mat4): Mat4 {
  const R = rot3(m);
  const t = position(m);
  const rows: number[] = [];
  for (let r = 0; r < 3; r++) {
    const rt0 = R[0]?.[r] ?? 0;
    const rt1 = R[1]?.[r] ?? 0;
    const rt2 = R[2]?.[r] ?? 0;
    rows.push(rt0, rt1, rt2, -(rt0 * t[0] + rt1 * t[1] + rt2 * t[2]));
  }
  rows.push(0, 0, 0, 1);
  return fromRows(rows);
}

export function position(m: Mat4): Vec3 {
  return [el(m, 0, 3), el(m, 1, 3), el(m, 2, 3)];
}

/** Rotation block as row-major nested arrays. */
export function rot3(m: Mat4): number[][] {
  return [0, 1, 2].map((r) => [0, 1, 2].map((c) => el(m, r, c)));
}

/**
 * Standard (distal) DH link transform A = Rz(θ)·Tz(d)·Tx(a)·Rx(α), written out
 * in closed form.
 */
export function dhStandard(a: number, alpha: number, d: number, theta: number): Mat4 {
  const ct = Math.cos(theta);
  const st = Math.sin(theta);
  const ca = Math.cos(alpha);
  const sa = Math.sin(alpha);
  return fromRows([
    ct,
    -st * ca,
    st * sa,
    a * ct,
    st,
    ct * ca,
    -ct * sa,
    a * st,
    0,
    sa,
    ca,
    d,
    0,
    0,
    0,
    1,
  ]);
}

/**
 * Modified (proximal, Craig) DH link transform A = Rx(α_{i-1})·Tx(a_{i-1})·Rz(θ)·Tz(d),
 * written out in closed form.
 */
export function dhModified(a: number, alpha: number, d: number, theta: number): Mat4 {
  const ct = Math.cos(theta);
  const st = Math.sin(theta);
  const ca = Math.cos(alpha);
  const sa = Math.sin(alpha);
  return fromRows([
    ct,
    -st,
    0,
    a,
    st * ca,
    ct * ca,
    -sa,
    -sa * d,
    st * sa,
    ct * sa,
    ca,
    ca * d,
    0,
    0,
    0,
    1,
  ]);
}

/** Product of DH link transforms for a table, without base or tool. */
export function dhChain(convention: 'standard' | 'modified', rows: DHRow[], q: JointVector): Mat4 {
  let m = identity();
  rows.forEach((row, i) => {
    const qi = q[i] ?? 0;
    const theta = row.type === 'revolute' ? row.theta + qi : row.theta;
    const d = row.type === 'prismatic' ? row.d + qi : row.d;
    const A =
      convention === 'standard'
        ? dhStandard(row.a, row.alpha, d, theta)
        : dhModified(row.a, row.alpha, d, theta);
    m = mul(m, A);
  });
  return m;
}

/** Reference TCP pose of a DH-sourced model: base · ΠA_i · tool. */
export function referenceDHTcp(model: RobotModel, q: JointVector): Mat4 {
  if (model.source.kind !== 'dh') throw new Error(`${model.id} is not a DH model`);
  return chain(model.base, dhChain(model.source.convention, model.source.rows, q), model.tool);
}

// ---------------------------------------------------------------------------
// Rotations
// ---------------------------------------------------------------------------

/** Rotation vector (axis·angle) of a 3×3 rotation, robust near 0 and π. */
export function rotationLog(R: number[][]): Vec3 {
  const g = (r: number, c: number): number => R[r]?.[c] ?? 0;
  const tr = g(0, 0) + g(1, 1) + g(2, 2);
  const cosA = Math.min(1, Math.max(-1, (tr - 1) / 2));
  const angle = Math.acos(cosA);
  const v: Vec3 = [g(2, 1) - g(1, 2), g(0, 2) - g(2, 0), g(1, 0) - g(0, 1)];
  if (angle < 1e-6) return [v[0] / 2, v[1] / 2, v[2] / 2];
  if (Math.PI - angle > 1e-4) {
    const k = angle / (2 * Math.sin(angle));
    return [v[0] * k, v[1] * k, v[2] * k];
  }
  // Near π: axis from the diagonal of (R + I) / 2 = a·aᵀ.
  const xx = Math.sqrt(Math.max(0, (g(0, 0) + 1) / 2));
  const yy = Math.sqrt(Math.max(0, (g(1, 1) + 1) / 2));
  const zz = Math.sqrt(Math.max(0, (g(2, 2) + 1) / 2));
  let axis: Vec3;
  if (xx >= yy && xx >= zz)
    axis = [xx, (g(0, 1) + g(1, 0)) / (4 * xx), (g(0, 2) + g(2, 0)) / (4 * xx)];
  else if (yy >= zz) axis = [(g(0, 1) + g(1, 0)) / (4 * yy), yy, (g(1, 2) + g(2, 1)) / (4 * yy)];
  else axis = [(g(0, 2) + g(2, 0)) / (4 * zz), (g(1, 2) + g(2, 1)) / (4 * zz), zz];
  // Fix the sign using the (small) skew part.
  if (axis[0] * v[0] + axis[1] * v[1] + axis[2] * v[2] < 0) axis = [-axis[0], -axis[1], -axis[2]];
  return [axis[0] * angle, axis[1] * angle, axis[2] * angle];
}

/** Angle (rad) of the relative rotation between two transforms. */
export function rotationDistance(a: Mat4, b: Mat4): number {
  const Ra = rot3(a);
  const Rb = rot3(b);
  // Relative rotation Raᵀ·Rb; atan2 of its skew and symmetric parts stays
  // accurate for tiny angles where acos((tr − 1) / 2) has a ~1e-8 floor.
  const g = (r: number, c: number): number => {
    let s = 0;
    for (let k = 0; k < 3; k++) s += (Ra[k]?.[r] ?? 0) * (Rb[k]?.[c] ?? 0);
    return s;
  };
  const tr = g(0, 0) + g(1, 1) + g(2, 2);
  const sinA = 0.5 * Math.hypot(g(2, 1) - g(1, 2), g(0, 2) - g(2, 0), g(1, 0) - g(0, 1));
  return Math.atan2(sinA, (tr - 1) / 2);
}

export function distance(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

/** Wraps an angle to (−π, π]. */
export function wrapAngle(a: number): number {
  let x = a % (2 * Math.PI);
  if (x <= -Math.PI) x += 2 * Math.PI;
  if (x > Math.PI) x -= 2 * Math.PI;
  return x;
}

// ---------------------------------------------------------------------------
// Assertions
// ---------------------------------------------------------------------------

/** Asserts two transforms agree in position (m) and orientation (rad). */
export function expectPoseClose(
  actual: Mat4,
  expected: Mat4,
  posTol = 1e-9,
  rotTol = 1e-9,
  label = '',
): void {
  const dp = distance(position(actual), position(expected));
  const dr = rotationDistance(actual, expected);
  expect(dp, `${label} position error ${dp}`).toBeLessThanOrEqual(posTol);
  expect(dr, `${label} orientation error ${dr}`).toBeLessThanOrEqual(rotTol);
  expect(el(actual, 3, 0)).toBe(0);
  expect(el(actual, 3, 1)).toBe(0);
  expect(el(actual, 3, 2)).toBe(0);
  expect(el(actual, 3, 3)).toBe(1);
}

/** Element-wise comparison of two 4×4 matrices. */
export function expectMat4Close(actual: Mat4, expected: Mat4, tol = 1e-9, label = ''): void {
  expect(actual.length).toBe(16);
  for (let i = 0; i < 16; i++) {
    const a = actual[i] ?? Number.NaN;
    const e = expected[i] ?? Number.NaN;
    expect(Math.abs(a - e), `${label} element ${i}: ${a} vs ${e}`).toBeLessThanOrEqual(tol);
  }
}

export function expectVecClose(
  actual: readonly number[],
  expected: readonly number[],
  tol: number,
  label = '',
): void {
  expect(actual.length, `${label} length`).toBe(expected.length);
  actual.forEach((a, i) => {
    const e = expected[i] ?? Number.NaN;
    expect(Math.abs(a - e), `${label}[${i}]: ${a} vs ${e}`).toBeLessThanOrEqual(tol);
  });
}

// ---------------------------------------------------------------------------
// Configurations
// ---------------------------------------------------------------------------

/**
 * Random configuration inside the joint limits, shrunk by `marginFrac` of each
 * range. Revolute ranges wider than ±π are restricted to (−π, π] so that
 * samples stay representative of the useful workspace.
 */
export function randomConfig(model: RobotModel, rng: () => number, marginFrac = 0.05): JointVector {
  return model.joints.map((j) => {
    let lo = j.limits.min;
    let hi = j.limits.max;
    if (j.type === 'revolute') {
      lo = Math.max(lo, -Math.PI);
      hi = Math.min(hi, Math.PI);
    }
    const m = (hi - lo) * marginFrac;
    return uniform(rng, lo + m, hi - m);
  });
}

/**
 * Random configuration that the core's Jacobian analysis considers well away
 * from any singularity (smallest singular value at least `minSigma`).
 */
export function randomWellConditioned(
  model: RobotModel,
  rng: () => number,
  minSigma = 0.02,
  marginFrac = 0.05,
): JointVector {
  for (let attempt = 0; attempt < 1000; attempt++) {
    const q = randomConfig(model, rng, marginFrac);
    const a = analyzeJacobian(model, q);
    const smallest = a.singularValues[a.singularValues.length - 1] ?? 0;
    if (!a.singularity.near && smallest >= minSigma) return q;
  }
  throw new Error(`no well-conditioned configuration found for ${model.id}`);
}

/** Joint limits factory for hand-written DH tables. */
export function limits(min: number, max: number, maxVelocity = 2, maxAcceleration = 5) {
  return { min, max, maxVelocity, maxAcceleration };
}

export const BUILTIN_IDS = ['kestrel-c6', 'corvid-p6', 'heron-h6'] as const;

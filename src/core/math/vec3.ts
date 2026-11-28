import type { Vec3 } from '../types';

export const vec3 = (x = 0, y = 0, z = 0): Vec3 => [x, y, z];

export const vAdd = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];

export const vSub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];

export const vScale = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];

/** a + b·s */
export const vAddScaled = (a: Vec3, b: Vec3, s: number): Vec3 => [
  a[0] + b[0] * s,
  a[1] + b[1] * s,
  a[2] + b[2] * s,
];

export const vDot = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

export const vCross = (a: Vec3, b: Vec3): Vec3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];

export const vNorm = (a: Vec3): number => Math.hypot(a[0], a[1], a[2]);

export const vNormSq = (a: Vec3): number => a[0] * a[0] + a[1] * a[1] + a[2] * a[2];

export const vDist = (a: Vec3, b: Vec3): number =>
  Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

/** Unit vector in the direction of `a`; returns `fallback` when |a| is ~0. */
export const vNormalize = (a: Vec3, fallback: Vec3 = [0, 0, 1]): Vec3 => {
  const n = vNorm(a);
  if (n < 1e-15) return [fallback[0], fallback[1], fallback[2]];
  return [a[0] / n, a[1] / n, a[2] / n];
};

export const vLerp = (a: Vec3, b: Vec3, t: number): Vec3 => [
  a[0] + (b[0] - a[0]) * t,
  a[1] + (b[1] - a[1]) * t,
  a[2] + (b[2] - a[2]) * t,
];

export const vNeg = (a: Vec3): Vec3 => [-a[0], -a[1], -a[2]];

/** Any unit vector perpendicular to the unit vector `a`. */
export const vPerpendicular = (a: Vec3): Vec3 => {
  const ax = Math.abs(a[0]);
  const ay = Math.abs(a[1]);
  const az = Math.abs(a[2]);
  const other: Vec3 = ax <= ay && ax <= az ? [1, 0, 0] : ay <= az ? [0, 1, 0] : [0, 0, 1];
  return vNormalize(vCross(a, other));
};

/**
 * Cartesian TCP paths. Position follows a straight line or a circular arc;
 * orientation is slerped from the start to the target orientation with the
 * same path parameter s(t), so both arrive together. s(t) is a trapezoidal
 * time scaling over the path length (m) with the move's speed and
 * acceleration. Pure rotations (or moves where rotation dominates) are timed
 * over an equivalent length θ·ρ with ρ = `rotationRadius`.
 */
import type { Mat4, Quat, Vec3 } from '../types';
import { mat4Translation } from '../math/mat4';
import { mat4FromQuat, quatAngleBetween, quatFromMat4, quatSlerp } from '../math/quat';
import { vAdd, vCross, vDot, vLerp, vNorm, vNormSq, vScale, vSub } from '../math/vec3';
import { trapezoidalTimeScaling, type TimeScaling } from './profiles';

export interface CartesianPath {
  duration: number;
  /** Path length of the TCP position (m). */
  length: number;
  poseAt(t: number): Mat4;
  /** Path parameter scaling (s in [0, 1]). */
  scaling: TimeScaling;
}

export interface CartesianPathOptions {
  /** Stretch the path to at least this duration (s). */
  minDuration?: number;
  /** Radius (m) converting rotation angle to an equivalent path length. Default 0.2. */
  rotationRadius?: number;
}

const scalingFor = (
  length: number,
  speed: number,
  acceleration: number,
  minDuration: number,
): TimeScaling => {
  if (!(speed > 0) || !(acceleration > 0)) {
    throw new Error('Cartesian path: speed and acceleration must be positive');
  }
  if (length < 1e-9) {
    const T = Math.max(0, minDuration);
    return { duration: T, at: (t) => (T > 0 && t < T ? [t / T, 1 / T, 0] : [1, 0, 0]) };
  }
  return trapezoidalTimeScaling(speed / length, acceleration / length, minDuration);
};

export const linearCartesianPath = (
  start: Mat4,
  end: Mat4,
  speed: number,
  acceleration: number,
  opts: CartesianPathOptions = {},
): CartesianPath => {
  const p0 = mat4Translation(start);
  const p1 = mat4Translation(end);
  const q0 = quatFromMat4(start);
  const q1 = quatFromMat4(end);
  const length = vNorm(vSub(p1, p0));
  const theta = quatAngleBetween(q0, q1);
  const eq = Math.max(length, theta * (opts.rotationRadius ?? 0.2));
  const scaling = scalingFor(eq, speed, acceleration, opts.minDuration ?? 0);
  return {
    duration: scaling.duration,
    length,
    scaling,
    poseAt(t) {
      const s = scaling.at(t)[0];
      return mat4FromQuat(quatSlerp(q0, q1, s), vLerp(p0, p1, s));
    },
  };
};

export interface Arc {
  center: Vec3;
  radius: number;
  /** Unit vectors spanning the arc plane; e1 points to the start point. */
  e1: Vec3;
  e2: Vec3;
  /** Swept angle from start through via to end, in (0, 2π). */
  angle: number;
}

/** Circle through three points, swept p0 → pv → p1. Throws if they are collinear. */
export const arcThroughPoints = (p0: Vec3, pv: Vec3, p1: Vec3): Arc => {
  const u = vSub(pv, p0);
  const v = vSub(p1, p0);
  const w = vCross(u, v);
  const ww = vNormSq(w);
  if (ww < 1e-14 * Math.max(vNormSq(u) * vNormSq(v), 1e-300) || ww < 1e-20) {
    throw new Error('circular move: start, via and target points are collinear or coincident');
  }
  const rel = vScale(vCross(vSub(vScale(v, vNormSq(u)), vScale(u, vNormSq(v))), w), 1 / (2 * ww));
  const center = vAdd(p0, rel);
  const radius = vNorm(rel);
  const n = vScale(w, 1 / Math.sqrt(ww));
  const e1 = vScale(vSub(p0, center), 1 / radius);
  const e2 = vCross(n, e1);
  const ang = (p: Vec3) => {
    const d = vSub(p, center);
    let a = Math.atan2(vDot(d, e2), vDot(d, e1));
    if (a <= 0) a += 2 * Math.PI;
    return a;
  };
  return { center, radius, e1, e2, angle: ang(p1) };
};

export const circularCartesianPath = (
  start: Mat4,
  via: Mat4,
  end: Mat4,
  speed: number,
  acceleration: number,
  opts: CartesianPathOptions = {},
): CartesianPath => {
  const arc = arcThroughPoints(mat4Translation(start), mat4Translation(via), mat4Translation(end));
  const q0: Quat = quatFromMat4(start);
  const q1: Quat = quatFromMat4(end);
  const length = arc.radius * arc.angle;
  const theta = quatAngleBetween(q0, q1);
  const eq = Math.max(length, theta * (opts.rotationRadius ?? 0.2));
  const scaling = scalingFor(eq, speed, acceleration, opts.minDuration ?? 0);
  return {
    duration: scaling.duration,
    length,
    scaling,
    poseAt(t) {
      const s = scaling.at(t)[0];
      const phi = s * arc.angle;
      const p = vAdd(
        arc.center,
        vAdd(
          vScale(arc.e1, arc.radius * Math.cos(phi)),
          vScale(arc.e2, arc.radius * Math.sin(phi)),
        ),
      );
      return mat4FromQuat(quatSlerp(q0, q1, s), p);
    },
  };
};

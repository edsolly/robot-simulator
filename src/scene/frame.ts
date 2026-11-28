import type { Quaternion } from 'three';
import { Matrix4, Vector3 } from 'three';
import type { Mat4, Pose, Vec3 } from '@core';

/**
 * Core uses a right-handed Z-up world; Three.js is Y-up. All world content is
 * wrapped in one group rotated by this angle about X (see WorldFrame.tsx), so
 * objects inside that group can use core coordinates verbatim.
 */
export const WORLD_ROTATION_X = -Math.PI / 2;

/** Matrix mapping core world coordinates to Three.js world coordinates. */
export const CORE_TO_THREE = new Matrix4().makeRotationX(WORLD_ROTATION_X);

/** Core (Z-up) point → Three.js (Y-up) vector. */
export function coreToThree(v: Vec3 | Vector3, out = new Vector3()): Vector3 {
  if (v instanceof Vector3) out.copy(v);
  else out.set(v[0], v[1], v[2]);
  return out.applyMatrix4(CORE_TO_THREE);
}

/** Copies a column-major core matrix into a Three.js matrix. */
export function setMatrix(target: Matrix4, m: Mat4): Matrix4 {
  return target.fromArray(m);
}

/** Converts a Three.js matrix to a core Mat4 (Float64Array, column-major). */
export function toMat4(m: Matrix4): Mat4 {
  return Float64Array.from(m.elements);
}

/** Core pose from a Three.js position/quaternion pair. */
export function poseFrom(position: Vector3, quaternion: Quaternion): Pose {
  const q = quaternion.clone().normalize();
  if (q.w < 0) q.set(-q.x, -q.y, -q.z, -q.w);
  return { position: [position.x, position.y, position.z], quaternion: [q.x, q.y, q.z, q.w] };
}

/** Translation of a core matrix as a Vector3 (core coordinates). */
export function translationOf(m: Mat4, out = new Vector3()): Vector3 {
  return out.set(m[12] ?? 0, m[13] ?? 0, m[14] ?? 0);
}

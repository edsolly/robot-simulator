/**
 * Roll–pitch–yaw and rotation-distance helpers.
 *
 * RPY convention (URDF / ROS): R = Rz(yaw) · Ry(pitch) · Rx(roll), i.e. fixed
 * axes X then Y then Z, equivalently intrinsic Z–Y′–X″.
 */
import type { Mat4, Vec3 } from '../types';
import { mat4AxisAngle, mat4FromRotationTranslation, mat4Multiply, mat4InvertRigid } from './mat4';
import { quatFromMat4, quatToRotationVector } from './quat';

const TWO_PI = 2 * Math.PI;

/** Wraps an angle to (−π, π]. */
export const wrapAngle = (a: number): number => {
  let r = a % TWO_PI;
  if (r <= -Math.PI) r += TWO_PI;
  else if (r > Math.PI) r -= TWO_PI;
  return r;
};

export const mat4FromRPY = (rpy: Vec3, t: Vec3 = [0, 0, 0]): Mat4 => {
  const [r, p, y] = rpy;
  const cr = Math.cos(r),
    sr = Math.sin(r);
  const cp = Math.cos(p),
    sp = Math.sin(p);
  const cy = Math.cos(y),
    sy = Math.sin(y);
  return mat4FromRotationTranslation(
    [
      cy * cp,
      cy * sp * sr - sy * cr,
      cy * sp * cr + sy * sr,
      sy * cp,
      sy * sp * sr + cy * cr,
      sy * sp * cr - cy * sr,
      -sp,
      cp * sr,
      cp * cr,
    ],
    t,
  );
};

/**
 * Extracts [roll, pitch, yaw] with pitch in [−π/2, π/2] and roll, yaw in (−π, π].
 * At gimbal lock (|pitch| = π/2) roll and yaw are not separable; roll is set to
 * 0 and the whole rotation about Z is reported as yaw.
 */
export const rpyFromMat4 = (m: Mat4): Vec3 => {
  const r00 = m[0]!,
    r10 = m[1]!,
    r20 = m[2]!;
  const r01 = m[4]!,
    r11 = m[5]!;
  const r21 = m[6]!,
    r22 = m[10]!;
  const cp = Math.hypot(r00, r10);
  const pitch = Math.atan2(-r20, cp);
  if (cp < 1e-9) {
    // Gimbal lock: R = [[0, ∓sin(yaw ∓ roll) …]]; with roll = 0, yaw = atan2(−r01, r11).
    return [0, pitch, Math.atan2(-r01, r11)];
  }
  return [Math.atan2(r21, r22), pitch, Math.atan2(r10, r00)];
};

/**
 * Rotation vector ω (world frame) with Exp(ω) · R_from = R_to, i.e. the axis·angle
 * of R_to · R_fromᵀ. |ω| ∈ [0, π]. Robust near 0 and π.
 */
export const rotationErrorVector = (from: Mat4, to: Mat4): Vec3 => {
  const rel = mat4Multiply(to, mat4InvertRigid(from));
  return quatToRotationVector(quatFromMat4(rel));
};

/** Geodesic angle (rad, in [0, π]) between the rotation parts of two transforms. */
export const rotationAngleBetween = (a: Mat4, b: Mat4): number => {
  // Relative rotation Raᵀ·Rb; angle = atan2(|vee(R − Rᵀ)|/2, (tr R − 1)/2).
  const r = new Float64Array(9);
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      // (Raᵀ Rb)_ij = Σ_k Ra_ki Rb_kj, with Ra_ki = a[i*4 + k].
      r[i * 3 + j] =
        a[i * 4]! * b[j * 4]! + a[i * 4 + 1]! * b[j * 4 + 1]! + a[i * 4 + 2]! * b[j * 4 + 2]!;
    }
  }
  const tr = r[0]! + r[4]! + r[8]!;
  const sx = r[7]! - r[5]!;
  const sy = r[2]! - r[6]!;
  const sz = r[3]! - r[1]!;
  return Math.atan2(0.5 * Math.hypot(sx, sy, sz), 0.5 * (tr - 1));
};

/** Exponential map: rotation of |ω| about ω/|ω|, with translation t. */
export const mat4FromRotationVector = (w: Vec3, t: Vec3 = [0, 0, 0]): Mat4 => {
  const angle = Math.hypot(w[0], w[1], w[2]);
  if (angle < 1e-15) {
    return mat4FromRotationTranslation([1, 0, 0, 0, 1, 0, 0, 0, 1], t);
  }
  return mat4AxisAngle([w[0] / angle, w[1] / angle, w[2] / angle], angle, t);
};

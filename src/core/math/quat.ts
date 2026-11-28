/** Quaternions in [x, y, z, w] order, canonicalised to w ≥ 0 on output. */
import type { Mat4, Pose, Quat, Vec3 } from '../types';
import { mat4Translation } from './mat4';

export const quatIdentity = (): Quat => [0, 0, 0, 1];

/** Normalises and flips the sign so that w ≥ 0 (ties broken on x, y, z). */
export const quatCanonical = (q: Quat): Quat => {
  let [x, y, z, w] = q;
  const n = Math.hypot(x, y, z, w);
  if (!(n > 1e-300)) return [0, 0, 0, 1];
  x /= n;
  y /= n;
  z /= n;
  w /= n;
  let flip = w < 0;
  if (Math.abs(w) < 1e-15) {
    w = 0;
    flip = x < 0 || (x === 0 && (y < 0 || (y === 0 && z < 0)));
  }
  return flip ? [-x, -y, -z, -w] : [x, y, z, w];
};

export const quatNormalize = (q: Quat): Quat => {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  if (!(n > 1e-300)) return [0, 0, 0, 1];
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
};

/** Hamilton product a ⊗ b (apply b first, then a). */
export const quatMultiply = (a: Quat, b: Quat): Quat => {
  const [ax, ay, az, aw] = a;
  const [bx, by, bz, bw] = b;
  return [
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ];
};

export const quatConjugate = (q: Quat): Quat => [-q[0], -q[1], -q[2], q[3]];

export const quatFromAxisAngle = (axis: Vec3, angle: number): Quat => {
  const n = Math.hypot(axis[0], axis[1], axis[2]);
  if (n < 1e-15) return [0, 0, 0, 1];
  const s = Math.sin(angle / 2) / n;
  return [axis[0] * s, axis[1] * s, axis[2] * s, Math.cos(angle / 2)];
};

/** Rotation vector (axis · angle, angle in [0, π]) of a unit quaternion. */
export const quatToRotationVector = (q: Quat): Vec3 => {
  const c = quatCanonical(q);
  const s = Math.hypot(c[0], c[1], c[2]);
  if (s < 1e-12) {
    // Small-angle limit: angle ≈ 2·s, axis·angle ≈ 2·(x, y, z).
    return [2 * c[0], 2 * c[1], 2 * c[2]];
  }
  const angle = 2 * Math.atan2(s, c[3]);
  const k = angle / s;
  return [c[0] * k, c[1] * k, c[2] * k];
};

export const quatRotateVector = (q: Quat, v: Vec3): Vec3 => {
  const [x, y, z, w] = q;
  // t = 2 · (q.xyz × v)
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  return [
    v[0] + w * tx + (y * tz - z * ty),
    v[1] + w * ty + (z * tx - x * tz),
    v[2] + w * tz + (x * ty - y * tx),
  ];
};

/** Rotation part of a transform as a canonical unit quaternion (Shepperd's method). */
export const quatFromMat4 = (m: Mat4): Quat => {
  const m00 = m[0]!,
    m01 = m[4]!,
    m02 = m[8]!;
  const m10 = m[1]!,
    m11 = m[5]!,
    m12 = m[9]!;
  const m20 = m[2]!,
    m21 = m[6]!,
    m22 = m[10]!;
  const trace = m00 + m11 + m22;
  let x: number, y: number, z: number, w: number;
  if (trace > 0) {
    const s = 0.5 / Math.sqrt(trace + 1);
    w = 0.25 / s;
    x = (m21 - m12) * s;
    y = (m02 - m20) * s;
    z = (m10 - m01) * s;
  } else if (m00 > m11 && m00 > m22) {
    const s = 2 * Math.sqrt(1 + m00 - m11 - m22);
    w = (m21 - m12) / s;
    x = 0.25 * s;
    y = (m01 + m10) / s;
    z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const s = 2 * Math.sqrt(1 + m11 - m00 - m22);
    w = (m02 - m20) / s;
    x = (m01 + m10) / s;
    y = 0.25 * s;
    z = (m12 + m21) / s;
  } else {
    const s = 2 * Math.sqrt(1 + m22 - m00 - m11);
    w = (m10 - m01) / s;
    x = (m02 + m20) / s;
    y = (m12 + m21) / s;
    z = 0.25 * s;
  }
  return quatCanonical([x, y, z, w]);
};

/** Transform with rotation `q` (normalised internally) and translation `t`. */
export const mat4FromQuat = (q: Quat, t: Vec3 = [0, 0, 0]): Mat4 => {
  const [x, y, z, w] = quatNormalize(q);
  const m = new Float64Array(16);
  const xx = x * x,
    yy = y * y,
    zz = z * z;
  const xy = x * y,
    xz = x * z,
    yz = y * z;
  const wx = w * x,
    wy = w * y,
    wz = w * z;
  m[0] = 1 - 2 * (yy + zz);
  m[1] = 2 * (xy + wz);
  m[2] = 2 * (xz - wy);
  m[4] = 2 * (xy - wz);
  m[5] = 1 - 2 * (xx + zz);
  m[6] = 2 * (yz + wx);
  m[8] = 2 * (xz + wy);
  m[9] = 2 * (yz - wx);
  m[10] = 1 - 2 * (xx + yy);
  m[12] = t[0];
  m[13] = t[1];
  m[14] = t[2];
  m[15] = 1;
  return m;
};

/** Spherical linear interpolation along the shortest arc; result is canonical. */
export const quatSlerp = (a: Quat, b: Quat, t: number): Quat => {
  const qa = quatNormalize(a);
  let qb = quatNormalize(b);
  let dot = qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3];
  if (dot < 0) {
    qb = [-qb[0], -qb[1], -qb[2], -qb[3]];
    dot = -dot;
  }
  if (dot > 0.9995) {
    // Nearly parallel: normalised linear interpolation is accurate and stable.
    return quatCanonical([
      qa[0] + (qb[0] - qa[0]) * t,
      qa[1] + (qb[1] - qa[1]) * t,
      qa[2] + (qb[2] - qa[2]) * t,
      qa[3] + (qb[3] - qa[3]) * t,
    ]);
  }
  const theta = Math.acos(Math.min(1, dot));
  const sinTheta = Math.sin(theta);
  const wa = Math.sin((1 - t) * theta) / sinTheta;
  const wb = Math.sin(t * theta) / sinTheta;
  return quatCanonical([
    qa[0] * wa + qb[0] * wb,
    qa[1] * wa + qb[1] * wb,
    qa[2] * wa + qb[2] * wb,
    qa[3] * wa + qb[3] * wb,
  ]);
};

/** Angle (rad, in [0, π]) of the rotation taking a to b. */
export const quatAngleBetween = (a: Quat, b: Quat): number => {
  const qa = quatNormalize(a);
  const qb = quatNormalize(b);
  const d = Math.abs(qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3]);
  const r = quatMultiply(quatConjugate(qa), qb);
  return 2 * Math.atan2(Math.hypot(r[0], r[1], r[2]), Math.min(1, d));
};

export const poseFromMat4 = (m: Mat4): Pose => ({
  position: mat4Translation(m),
  quaternion: quatFromMat4(m),
});

export const mat4FromPose = (p: Pose): Mat4 => mat4FromQuat(p.quaternion, p.position);

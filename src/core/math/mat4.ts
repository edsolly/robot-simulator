/**
 * 4×4 homogeneous transforms stored column-major in a Float64Array(16), the same
 * layout as THREE.Matrix4.elements: element (row r, column c) is m[c * 4 + r] and
 * the translation lives in m[12], m[13], m[14].
 */
import type { Mat4, Vec3 } from '../types';
import { vCross, vDot, vNormalize, vPerpendicular } from './vec3';

export const mat4Identity = (): Mat4 => {
  const m = new Float64Array(16);
  m[0] = m[5] = m[10] = m[15] = 1;
  return m;
};

export const mat4Clone = (m: Mat4): Mat4 => new Float64Array(m);

/** Writes a·b into `out` (which may alias a or b) and returns it. */
export const mat4MultiplyInto = (out: Mat4, a: Mat4, b: Mat4): Mat4 => {
  const a00 = a[0]!,
    a10 = a[1]!,
    a20 = a[2]!,
    a30 = a[3]!;
  const a01 = a[4]!,
    a11 = a[5]!,
    a21 = a[6]!,
    a31 = a[7]!;
  const a02 = a[8]!,
    a12 = a[9]!,
    a22 = a[10]!,
    a32 = a[11]!;
  const a03 = a[12]!,
    a13 = a[13]!,
    a23 = a[14]!,
    a33 = a[15]!;
  for (let c = 0; c < 4; c++) {
    const b0 = b[c * 4]!,
      b1 = b[c * 4 + 1]!,
      b2 = b[c * 4 + 2]!,
      b3 = b[c * 4 + 3]!;
    out[c * 4] = a00 * b0 + a01 * b1 + a02 * b2 + a03 * b3;
    out[c * 4 + 1] = a10 * b0 + a11 * b1 + a12 * b2 + a13 * b3;
    out[c * 4 + 2] = a20 * b0 + a21 * b1 + a22 * b2 + a23 * b3;
    out[c * 4 + 3] = a30 * b0 + a31 * b1 + a32 * b2 + a33 * b3;
  }
  return out;
};

export const mat4Multiply = (a: Mat4, b: Mat4): Mat4 =>
  mat4MultiplyInto(new Float64Array(16), a, b);

/** Product of any number of transforms, left to right. */
export const mat4Chain = (...ms: Mat4[]): Mat4 => {
  const out = mat4Identity();
  for (const m of ms) mat4MultiplyInto(out, out, m);
  return out;
};

/** General 4×4 inverse. Throws if the matrix is singular. */
export const mat4Invert = (m: Mat4): Mat4 => {
  const n11 = m[0]!,
    n21 = m[1]!,
    n31 = m[2]!,
    n41 = m[3]!;
  const n12 = m[4]!,
    n22 = m[5]!,
    n32 = m[6]!,
    n42 = m[7]!;
  const n13 = m[8]!,
    n23 = m[9]!,
    n33 = m[10]!,
    n43 = m[11]!;
  const n14 = m[12]!,
    n24 = m[13]!,
    n34 = m[14]!,
    n44 = m[15]!;

  const t11 =
    n23 * n34 * n42 -
    n24 * n33 * n42 +
    n24 * n32 * n43 -
    n22 * n34 * n43 -
    n23 * n32 * n44 +
    n22 * n33 * n44;
  const t12 =
    n14 * n33 * n42 -
    n13 * n34 * n42 -
    n14 * n32 * n43 +
    n12 * n34 * n43 +
    n13 * n32 * n44 -
    n12 * n33 * n44;
  const t13 =
    n13 * n24 * n42 -
    n14 * n23 * n42 +
    n14 * n22 * n43 -
    n12 * n24 * n43 -
    n13 * n22 * n44 +
    n12 * n23 * n44;
  const t14 =
    n14 * n23 * n32 -
    n13 * n24 * n32 -
    n14 * n22 * n33 +
    n12 * n24 * n33 +
    n13 * n22 * n34 -
    n12 * n23 * n34;

  const det = n11 * t11 + n21 * t12 + n31 * t13 + n41 * t14;
  if (!Number.isFinite(det) || Math.abs(det) < 1e-300) {
    throw new Error('mat4Invert: matrix is singular');
  }
  const d = 1 / det;
  const o = new Float64Array(16);
  o[0] = t11 * d;
  o[1] =
    (n24 * n33 * n41 -
      n23 * n34 * n41 -
      n24 * n31 * n43 +
      n21 * n34 * n43 +
      n23 * n31 * n44 -
      n21 * n33 * n44) *
    d;
  o[2] =
    (n22 * n34 * n41 -
      n24 * n32 * n41 +
      n24 * n31 * n42 -
      n21 * n34 * n42 -
      n22 * n31 * n44 +
      n21 * n32 * n44) *
    d;
  o[3] =
    (n23 * n32 * n41 -
      n22 * n33 * n41 -
      n23 * n31 * n42 +
      n21 * n33 * n42 +
      n22 * n31 * n43 -
      n21 * n32 * n43) *
    d;
  o[4] = t12 * d;
  o[5] =
    (n13 * n34 * n41 -
      n14 * n33 * n41 +
      n14 * n31 * n43 -
      n11 * n34 * n43 -
      n13 * n31 * n44 +
      n11 * n33 * n44) *
    d;
  o[6] =
    (n14 * n32 * n41 -
      n12 * n34 * n41 -
      n14 * n31 * n42 +
      n11 * n34 * n42 +
      n12 * n31 * n44 -
      n11 * n32 * n44) *
    d;
  o[7] =
    (n12 * n33 * n41 -
      n13 * n32 * n41 +
      n13 * n31 * n42 -
      n11 * n33 * n42 -
      n12 * n31 * n43 +
      n11 * n32 * n43) *
    d;
  o[8] = t13 * d;
  o[9] =
    (n14 * n23 * n41 -
      n13 * n24 * n41 -
      n14 * n21 * n43 +
      n11 * n24 * n43 +
      n13 * n21 * n44 -
      n11 * n23 * n44) *
    d;
  o[10] =
    (n12 * n24 * n41 -
      n14 * n22 * n41 +
      n14 * n21 * n42 -
      n11 * n24 * n42 -
      n12 * n21 * n44 +
      n11 * n22 * n44) *
    d;
  o[11] =
    (n13 * n22 * n41 -
      n12 * n23 * n41 -
      n13 * n21 * n42 +
      n11 * n23 * n42 +
      n12 * n21 * n43 -
      n11 * n22 * n43) *
    d;
  o[12] = t14 * d;
  o[13] =
    (n13 * n24 * n31 -
      n14 * n23 * n31 +
      n14 * n21 * n33 -
      n11 * n24 * n33 -
      n13 * n21 * n34 +
      n11 * n23 * n34) *
    d;
  o[14] =
    (n14 * n22 * n31 -
      n12 * n24 * n31 -
      n14 * n21 * n32 +
      n11 * n24 * n32 +
      n12 * n21 * n34 -
      n11 * n22 * n34) *
    d;
  o[15] =
    (n12 * n23 * n31 -
      n13 * n22 * n31 +
      n13 * n21 * n32 -
      n11 * n23 * n32 -
      n12 * n21 * n33 +
      n11 * n22 * n33) *
    d;
  return o;
};

/** Inverse of a rigid transform [R t; 0 1] → [Rᵀ −Rᵀt; 0 1]. */
export const mat4InvertRigid = (m: Mat4): Mat4 => {
  const o = new Float64Array(16);
  // Transpose the rotation block.
  o[0] = m[0]!;
  o[1] = m[4]!;
  o[2] = m[8]!;
  o[4] = m[1]!;
  o[5] = m[5]!;
  o[6] = m[9]!;
  o[8] = m[2]!;
  o[9] = m[6]!;
  o[10] = m[10]!;
  const tx = m[12]!,
    ty = m[13]!,
    tz = m[14]!;
  o[12] = -(o[0] * tx + o[4] * ty + o[8] * tz);
  o[13] = -(o[1] * tx + o[5] * ty + o[9] * tz);
  o[14] = -(o[2] * tx + o[6] * ty + o[10] * tz);
  o[15] = 1;
  return o;
};

/** Builds a transform from a row-major 3×3 rotation and a translation. */
export const mat4FromRotationTranslation = (R: ArrayLike<number>, t: Vec3 = [0, 0, 0]): Mat4 => {
  const m = new Float64Array(16);
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) m[c * 4 + r] = R[r * 3 + c]!;
  }
  m[12] = t[0];
  m[13] = t[1];
  m[14] = t[2];
  m[15] = 1;
  return m;
};

/** Row-major 3×3 rotation block. */
export const mat4Rotation = (m: Mat4): number[] => [
  m[0]!,
  m[4]!,
  m[8]!,
  m[1]!,
  m[5]!,
  m[9]!,
  m[2]!,
  m[6]!,
  m[10]!,
];

export const mat4Translation = (m: Mat4): Vec3 => [m[12]!, m[13]!, m[14]!];

/** Column c (0 = x axis, 1 = y axis, 2 = z axis, 3 = origin) of the transform. */
export const mat4Column = (m: Mat4, c: number): Vec3 => [m[c * 4]!, m[c * 4 + 1]!, m[c * 4 + 2]!];

export const mat4TransformPoint = (m: Mat4, p: Vec3): Vec3 => [
  m[0]! * p[0] + m[4]! * p[1] + m[8]! * p[2] + m[12]!,
  m[1]! * p[0] + m[5]! * p[1] + m[9]! * p[2] + m[13]!,
  m[2]! * p[0] + m[6]! * p[1] + m[10]! * p[2] + m[14]!,
];

/** Applies the rotation block only. */
export const mat4TransformVector = (m: Mat4, v: Vec3): Vec3 => [
  m[0]! * v[0] + m[4]! * v[1] + m[8]! * v[2],
  m[1]! * v[0] + m[5]! * v[1] + m[9]! * v[2],
  m[2]! * v[0] + m[6]! * v[1] + m[10]! * v[2],
];

/** Applies the transposed rotation block (world → local direction). */
export const mat4TransformVectorTransposed = (m: Mat4, v: Vec3): Vec3 => [
  m[0]! * v[0] + m[1]! * v[1] + m[2]! * v[2],
  m[4]! * v[0] + m[5]! * v[1] + m[6]! * v[2],
  m[8]! * v[0] + m[9]! * v[1] + m[10]! * v[2],
];

export const mat4FromTranslation = (t: Vec3): Mat4 => {
  const m = mat4Identity();
  m[12] = t[0];
  m[13] = t[1];
  m[14] = t[2];
  return m;
};

export const mat4RotX = (a: number): Mat4 => {
  const c = Math.cos(a),
    s = Math.sin(a);
  return mat4FromRotationTranslation([1, 0, 0, 0, c, -s, 0, s, c]);
};

export const mat4RotY = (a: number): Mat4 => {
  const c = Math.cos(a),
    s = Math.sin(a);
  return mat4FromRotationTranslation([c, 0, s, 0, 1, 0, -s, 0, c]);
};

export const mat4RotZ = (a: number): Mat4 => {
  const c = Math.cos(a),
    s = Math.sin(a);
  return mat4FromRotationTranslation([c, -s, 0, s, c, 0, 0, 0, 1]);
};

/**
 * Writes a rotation of `angle` about the unit `axis` (Rodrigues) with
 * translation `t` into `out`.
 */
export const mat4AxisAngleInto = (
  out: Mat4,
  axis: Vec3,
  angle: number,
  tx = 0,
  ty = 0,
  tz = 0,
): Mat4 => {
  const [x, y, z] = axis;
  const c = Math.cos(angle),
    s = Math.sin(angle),
    v = 1 - c;
  out[0] = c + x * x * v;
  out[1] = y * x * v + z * s;
  out[2] = z * x * v - y * s;
  out[3] = 0;
  out[4] = x * y * v - z * s;
  out[5] = c + y * y * v;
  out[6] = z * y * v + x * s;
  out[7] = 0;
  out[8] = x * z * v + y * s;
  out[9] = y * z * v - x * s;
  out[10] = c + z * z * v;
  out[11] = 0;
  out[12] = tx;
  out[13] = ty;
  out[14] = tz;
  out[15] = 1;
  return out;
};

export const mat4AxisAngle = (axis: Vec3, angle: number, t: Vec3 = [0, 0, 0]): Mat4 =>
  mat4AxisAngleInto(new Float64Array(16), vNormalize(axis), angle, t[0], t[1], t[2]);

/**
 * A transform whose local +Z axis points along `zAxis` and whose origin is
 * `origin`. The local X axis is chosen deterministically.
 */
export const mat4FromZAxis = (zAxis: Vec3, origin: Vec3 = [0, 0, 0]): Mat4 => {
  const z = vNormalize(zAxis);
  const x = vPerpendicular(z);
  const y = vCross(z, x);
  return mat4FromRotationTranslation(
    [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]],
    origin,
  );
};

/** Max absolute element difference ≤ tol. */
export const mat4ApproxEqual = (a: Mat4, b: Mat4, tol = 1e-9): boolean => {
  for (let i = 0; i < 16; i++) if (Math.abs(a[i]! - b[i]!) > tol) return false;
  return true;
};

/** True when the rotation block is orthonormal with det +1 (within tol). */
export const mat4IsRigid = (m: Mat4, tol = 1e-6): boolean => {
  const x = mat4Column(m, 0),
    y = mat4Column(m, 1),
    z = mat4Column(m, 2);
  const ok =
    Math.abs(vDot(x, x) - 1) < tol &&
    Math.abs(vDot(y, y) - 1) < tol &&
    Math.abs(vDot(z, z) - 1) < tol &&
    Math.abs(vDot(x, y)) < tol &&
    Math.abs(vDot(y, z)) < tol &&
    Math.abs(vDot(x, z)) < tol &&
    Math.abs(vDot(vCross(x, y), z) - 1) < tol;
  return (
    ok &&
    Math.abs(m[3]!) < tol &&
    Math.abs(m[7]!) < tol &&
    Math.abs(m[11]!) < tol &&
    Math.abs(m[15]! - 1) < tol
  );
};

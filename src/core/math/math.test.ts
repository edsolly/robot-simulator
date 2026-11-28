import { describe, expect, it } from 'vitest';
import type { Mat4, Quat, Vec3 } from '../types';
import {
  mat4ApproxEqual,
  mat4AxisAngle,
  mat4Chain,
  mat4Column,
  mat4FromRotationTranslation,
  mat4FromTranslation,
  mat4FromZAxis,
  mat4Identity,
  mat4Invert,
  mat4InvertRigid,
  mat4IsRigid,
  mat4Multiply,
  mat4Rotation,
  mat4RotX,
  mat4RotY,
  mat4RotZ,
  mat4TransformPoint,
  mat4Translation,
} from './mat4';
import {
  mat4FromPose,
  mat4FromQuat,
  poseFromMat4,
  quatAngleBetween,
  quatCanonical,
  quatFromAxisAngle,
  quatFromMat4,
  quatMultiply,
  quatRotateVector,
  quatSlerp,
  quatToRotationVector,
} from './quat';
import {
  mat4FromRotationVector,
  mat4FromRPY,
  rotationAngleBetween,
  rotationErrorVector,
  rpyFromMat4,
  wrapAngle,
} from './rotations';
import {
  dampedPseudoInverse,
  matFromRows,
  matIdentity,
  matMul,
  matMulVec,
  matCreate,
  matTranspose,
  matSub,
  matMaxAbs,
  matToRows,
  pseudoInverse,
  solveLinear,
  svd,
  symmetricEigen,
} from './linalg';
import { vCross, vDot, vNorm, vNormalize, vPerpendicular } from './vec3';
import { createRng } from './prng';

const rng = createRng(42);
const rand = (a = -1, b = 1) => a + (b - a) * rng();
const randVec = (): Vec3 => [rand(), rand(), rand()];
const randRigid = (): Mat4 =>
  mat4AxisAngle(vNormalize(randVec()), rand(-Math.PI, Math.PI), [rand(), rand(), rand()]);

describe('mat4', () => {
  it('uses column-major layout with translation in 12..14', () => {
    const m = mat4FromTranslation([1, 2, 3]);
    expect([m[12], m[13], m[14]]).toEqual([1, 2, 3]);
    const r = mat4RotZ(Math.PI / 2);
    // x axis maps to +y: column 0 = (0, 1, 0)
    expect(mat4Column(r, 0)[1]).toBeCloseTo(1, 15);
    expect(mat4TransformPoint(r, [1, 0, 0])[1]).toBeCloseTo(1, 15);
  });

  it('identity is neutral and multiplication is associative', () => {
    const a = randRigid(),
      b = randRigid(),
      c = randRigid();
    expect(mat4ApproxEqual(mat4Multiply(a, mat4Identity()), a, 1e-15)).toBe(true);
    expect(
      mat4ApproxEqual(
        mat4Multiply(mat4Multiply(a, b), c),
        mat4Multiply(a, mat4Multiply(b, c)),
        1e-12,
      ),
    ).toBe(true);
    expect(mat4ApproxEqual(mat4Chain(a, b, c), mat4Multiply(mat4Multiply(a, b), c), 1e-12)).toBe(
      true,
    );
  });

  it('general and rigid inverses agree and invert', () => {
    for (let k = 0; k < 20; k++) {
      const a = randRigid();
      const inv = mat4Invert(a);
      expect(mat4ApproxEqual(inv, mat4InvertRigid(a), 1e-12)).toBe(true);
      expect(mat4ApproxEqual(mat4Multiply(a, inv), mat4Identity(), 1e-12)).toBe(true);
    }
    // Non-rigid (scaled) matrix
    const s = mat4Identity();
    s[0] = 2;
    s[5] = 3;
    s[13] = 1;
    expect(mat4ApproxEqual(mat4Multiply(s, mat4Invert(s)), mat4Identity(), 1e-14)).toBe(true);
    expect(() => mat4Invert(new Float64Array(16))).toThrow();
  });

  it('elementary rotations match right-hand rule', () => {
    expect(mat4TransformPoint(mat4RotX(Math.PI / 2), [0, 1, 0])[2]).toBeCloseTo(1, 15);
    expect(mat4TransformPoint(mat4RotY(Math.PI / 2), [0, 0, 1])[0]).toBeCloseTo(1, 15);
    expect(mat4TransformPoint(mat4RotZ(Math.PI / 2), [1, 0, 0])[1]).toBeCloseTo(1, 15);
    const aa = mat4AxisAngle([0, 0, 2], 0.7);
    expect(mat4ApproxEqual(aa, mat4RotZ(0.7), 1e-15)).toBe(true);
  });

  it('rotation/translation constructors round-trip', () => {
    const a = randRigid();
    const b = mat4FromRotationTranslation(mat4Rotation(a), mat4Translation(a));
    expect(mat4ApproxEqual(a, b, 1e-15)).toBe(true);
    expect(mat4IsRigid(a)).toBe(true);
    const z = vNormalize([0.3, -0.5, 0.8]);
    const f = mat4FromZAxis(z, [1, 2, 3]);
    expect(mat4IsRigid(f)).toBe(true);
    expect(vDot(mat4Column(f, 2), z)).toBeCloseTo(1, 14);
    expect(mat4Translation(f)).toEqual([1, 2, 3]);
  });
});

describe('quaternions', () => {
  it('matrix ↔ quaternion round trip for random rotations (including near 180°)', () => {
    const cases: Mat4[] = [];
    for (let k = 0; k < 50; k++) cases.push(randRigid());
    cases.push(
      mat4RotX(Math.PI),
      mat4RotY(Math.PI),
      mat4RotZ(Math.PI),
      mat4AxisAngle([1, 1, 0], Math.PI),
    );
    for (const m of cases) {
      const q = quatFromMat4(m);
      expect(q[3]).toBeGreaterThanOrEqual(0);
      expect(Math.hypot(...q)).toBeCloseTo(1, 14);
      const back = mat4FromQuat(q, mat4Translation(m));
      expect(mat4ApproxEqual(back, m, 1e-12)).toBe(true);
    }
  });

  it('canonicalises sign to w ≥ 0', () => {
    expect(quatCanonical([0, 0, -0.6, -0.8])).toEqual([-0, -0, 0.6, 0.8]);
    const q = quatCanonical([0, -1, 0, 0]);
    expect(q[1]).toBe(1);
  });

  it('products compose like matrices', () => {
    const a = quatFromMat4(randRigid());
    const b = quatFromMat4(randRigid());
    const ab = quatMultiply(a, b);
    const m = mat4Multiply(mat4FromQuat(a), mat4FromQuat(b));
    expect(mat4ApproxEqual(mat4FromQuat(ab), m, 1e-12)).toBe(true);
    const v: Vec3 = [0.3, -0.2, 0.9];
    const r1 = quatRotateVector(a, v);
    const r2 = mat4TransformPoint(mat4FromQuat(a), v);
    r1.forEach((x, i) => expect(x).toBeCloseTo(r2[i]!, 12));
  });

  it('slerp interpolates along the shortest arc at constant rate', () => {
    const a: Quat = [0, 0, 0, 1];
    const b = quatFromAxisAngle([0, 0, 1], 2);
    expect(quatAngleBetween(quatSlerp(a, b, 0), a)).toBeLessThan(1e-12);
    expect(quatAngleBetween(quatSlerp(a, b, 1), b)).toBeLessThan(1e-7);
    expect(quatAngleBetween(quatSlerp(a, b, 0.25), a)).toBeCloseTo(0.5, 10);
    // Negated b represents the same rotation; slerp must take the short way.
    const nb: Quat = [-b[0], -b[1], -b[2], -b[3]];
    expect(quatAngleBetween(quatSlerp(a, nb, 0.5), a)).toBeCloseTo(1, 10);
    // Nearly identical endpoints (nlerp branch)
    const c = quatFromAxisAngle([1, 0, 0], 1e-4);
    expect(quatAngleBetween(quatSlerp(a, c, 0.5), a)).toBeCloseTo(5e-5, 9);
  });

  it('rotation vector of axis-angle quaternion', () => {
    const w = quatToRotationVector(quatFromAxisAngle([0, 1, 0], 1.2));
    expect(w[1]).toBeCloseTo(1.2, 14);
    const small = quatToRotationVector(quatFromAxisAngle([0, 0, 1], 1e-14));
    expect(small[2]).toBeCloseTo(1e-14, 20);
  });

  it('pose ↔ matrix round trip', () => {
    const m = randRigid();
    expect(mat4ApproxEqual(mat4FromPose(poseFromMat4(m)), m, 1e-12)).toBe(true);
  });
});

describe('RPY', () => {
  it('composes R = Rz(yaw)·Ry(pitch)·Rx(roll)', () => {
    const rpy: Vec3 = [0.3, -0.4, 1.1];
    const ref = mat4Chain(mat4RotZ(rpy[2]), mat4RotY(rpy[1]), mat4RotX(rpy[0]));
    expect(mat4ApproxEqual(mat4FromRPY(rpy), ref, 1e-15)).toBe(true);
  });

  it('round-trips away from gimbal lock', () => {
    for (let k = 0; k < 100; k++) {
      const rpy: Vec3 = [rand(-3, 3), rand(-1.5, 1.5), rand(-3, 3)];
      const out = rpyFromMat4(mat4FromRPY(rpy));
      out.forEach((v, i) => expect(v).toBeCloseTo(rpy[i]!, 9));
    }
  });

  it('handles gimbal lock by reporting roll = 0 with the same rotation', () => {
    for (const pitch of [Math.PI / 2, -Math.PI / 2]) {
      const m = mat4FromRPY([0.7, pitch, -0.4]);
      const out = rpyFromMat4(m);
      expect(out[0]).toBe(0);
      expect(out[1]).toBeCloseTo(pitch, 9);
      expect(mat4ApproxEqual(mat4FromRPY(out), m, 1e-9)).toBe(true);
    }
  });

  it('wrapAngle maps to (−π, π]', () => {
    expect(wrapAngle(3 * Math.PI)).toBeCloseTo(Math.PI, 12);
    expect(wrapAngle(-Math.PI)).toBeCloseTo(Math.PI, 12);
    expect(wrapAngle(7)).toBeCloseTo(7 - 2 * Math.PI, 12);
  });
});

describe('rotation distance', () => {
  it('rotationAngleBetween equals the relative rotation angle', () => {
    const a = randRigid();
    for (const ang of [0, 1e-6, 0.5, 2, Math.PI - 1e-6, Math.PI]) {
      const b = mat4Multiply(a, mat4AxisAngle(vNormalize([1, 2, 3]), ang));
      expect(rotationAngleBetween(a, b)).toBeCloseTo(ang, 6);
    }
  });

  it('rotationErrorVector satisfies Exp(ω)·R_from = R_to', () => {
    for (let k = 0; k < 30; k++) {
      const a = randRigid();
      const b = randRigid();
      const w = rotationErrorVector(a, b);
      const r = mat4Multiply(mat4FromRotationVector(w), a);
      expect(rotationAngleBetween(r, b)).toBeLessThan(1e-9);
      expect(vNorm(w)).toBeLessThanOrEqual(Math.PI + 1e-12);
    }
  });
});

describe('vec3', () => {
  it('perpendicular is unit and orthogonal', () => {
    for (const v of [[1, 0, 0], [0, 0, 1], vNormalize([1, 2, 3])] as Vec3[]) {
      const p = vPerpendicular(v);
      expect(vNorm(p)).toBeCloseTo(1, 14);
      expect(vDot(p, v)).toBeCloseTo(0, 14);
    }
    expect(vCross([1, 0, 0], [0, 1, 0])).toEqual([0, 0, 1]);
  });
});

const randMatrix = (r: number, c: number) => {
  const m = matCreate(r, c);
  for (let i = 0; i < r * c; i++) m.data[i] = rand();
  return m;
};

describe('linear algebra', () => {
  it('SVD reconstructs A with orthonormal factors and sorted singular values', () => {
    for (const [r, c] of [
      [6, 6],
      [6, 4],
      [4, 6],
      [3, 7],
      [1, 1],
    ] as const) {
      const A = randMatrix(r, c);
      const { U, S, V } = svd(A);
      const k = Math.min(r, c);
      expect(S.length).toBe(k);
      for (let i = 1; i < k; i++) expect(S[i - 1]!).toBeGreaterThanOrEqual(S[i]!);
      const Sm = matCreate(k, k);
      S.forEach((s, i) => (Sm.data[i * k + i] = s));
      const rec = matMul(matMul(U, Sm), matTranspose(V));
      expect(matMaxAbs(matSub(rec, A))).toBeLessThan(1e-12);
      expect(matMaxAbs(matSub(matMul(matTranspose(V), V), matIdentity(k)))).toBeLessThan(1e-12);
      expect(matMaxAbs(matSub(matMul(matTranspose(U), U), matIdentity(k)))).toBeLessThan(1e-12);
    }
  });

  it('SVD of a rank-deficient matrix has zero singular values', () => {
    const A = matFromRows([
      [1, 2, 3],
      [2, 4, 6],
      [1, 0, 1],
    ]);
    const { S } = svd(A);
    expect(S[2]!).toBeLessThan(1e-12);
    expect(S[0]!).toBeGreaterThan(0);
  });

  it('symmetric eigen decomposition', () => {
    const B = randMatrix(5, 5);
    const A = matMul(B, matTranspose(B));
    const { values, vectors } = symmetricEigen(A);
    for (let i = 1; i < 5; i++) expect(values[i - 1]!).toBeGreaterThanOrEqual(values[i]!);
    for (let k = 0; k < 5; k++) {
      const v = Array.from({ length: 5 }, (_, i) => vectors.data[i * 5 + k]!);
      const Av = matMulVec(A, v);
      Av.forEach((x, i) => expect(x).toBeCloseTo(values[k]! * v[i]!, 10));
    }
    expect(() => symmetricEigen(matCreate(2, 3))).toThrow();
  });

  it('pseudo-inverse satisfies the Moore–Penrose conditions', () => {
    const A = randMatrix(6, 4);
    const P = pseudoInverse(A);
    expect(matMaxAbs(matSub(matMul(matMul(A, P), A), A))).toBeLessThan(1e-12);
    expect(matMaxAbs(matSub(matMul(matMul(P, A), P), P))).toBeLessThan(1e-12);
    const W = randMatrix(4, 6);
    const Pw = pseudoInverse(W);
    expect(matMaxAbs(matSub(matMul(W, Pw), matIdentity(4)))).toBeLessThan(1e-12);
  });

  it('damped pseudo-inverse equals Jᵀ(JJᵀ + λ²I)⁻¹', () => {
    const J = randMatrix(3, 5);
    const lambda = 0.3;
    const D = dampedPseudoInverse(J, lambda);
    const JJt = matMul(J, matTranspose(J));
    for (let i = 0; i < 3; i++) JJt.data[i * 3 + i]! += lambda * lambda;
    const e = [0.1, -0.4, 0.7];
    const y = solveLinear(JJt, e);
    const ref = matMulVec(matTranspose(J), y);
    const got = matMulVec(D, e);
    got.forEach((x, i) => expect(x).toBeCloseTo(ref[i]!, 12));
  });

  it('solveLinear solves and detects singular systems', () => {
    const A = matFromRows([
      [0, 2, 1],
      [1, 1, 1],
      [2, 1, 0],
    ]);
    const x = solveLinear(A, [5, 6, 4]);
    expect(matMulVec(A, x).map((v) => Number(v.toFixed(12)))).toEqual([5, 6, 4]);
    expect(() =>
      solveLinear(
        matFromRows([
          [1, 2],
          [2, 4],
        ]),
        [1, 2],
      ),
    ).toThrow();
    expect(matToRows(matIdentity(2))).toEqual([
      [1, 0],
      [0, 1],
    ]);
  });
});

describe('prng', () => {
  it('is deterministic and in [0, 1)', () => {
    const a = createRng(7);
    const b = createRng(7);
    for (let i = 0; i < 100; i++) {
      const x = a();
      expect(x).toBe(b());
      expect(x).toBeGreaterThanOrEqual(0);
      expect(x).toBeLessThan(1);
    }
  });
});

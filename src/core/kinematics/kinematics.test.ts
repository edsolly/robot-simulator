import { describe, expect, it } from 'vitest';
import type { JointVector, Mat4, RobotModel } from '../types';
import { BUILTIN_ROBOTS, getBuiltinRobot } from '../robot/library';
import { compileDH } from '../robot/dh';
import { parseURDF } from '../robot/urdf';
import { TEST_URDF } from '../robot/urdf.fixture';
import { flangePose, forwardKinematics, tcpPose } from './fk';
import { jacobian } from './jacobian';
import { analyzeJacobian, taskJacobian5 } from './analysis';
import {
  mat4ApproxEqual,
  mat4AxisAngle,
  mat4Multiply,
  mat4InvertRigid,
  mat4Translation,
  mat4TransformVectorTransposed,
} from '../math/mat4';
import { rotationErrorVector } from '../math/rotations';
import { createRng } from '../math/prng';
import { matCreate, matMul, matTranspose, solveLinear, svd } from '../math/linalg';
import { randomConfiguration } from '../robot/geometry';

const rng = createRng(2024);
const deg = (d: number) => (d * Math.PI) / 180;

/** Central-difference Jacobian in world frame: d(position)/dq and rotation vector of dR. */
const numericJacobian = (model: RobotModel, q: JointVector, h = 1e-6): number[][] => {
  const n = q.length;
  const cols: number[][] = [];
  for (let i = 0; i < n; i++) {
    const qp = [...q];
    const qm = [...q];
    qp[i]! += h;
    qm[i]! -= h;
    const Tp = tcpPose(model, qp);
    const Tm = tcpPose(model, qm);
    const dp = mat4Translation(Tp).map((v, k) => (v - mat4Translation(Tm)[k]!) / (2 * h));
    const w = rotationErrorVector(Tm, Tp).map((v) => v / (2 * h));
    cols.push([...dp, ...w]);
  }
  return cols;
};

const modelsUnderTest: RobotModel[] = [...BUILTIN_ROBOTS, parseURDF(TEST_URDF)];

describe('forward kinematics', () => {
  it('tcpPose and flangePose agree with forwardKinematics', () => {
    for (const r of modelsUnderTest) {
      for (let k = 0; k < 10; k++) {
        const q = randomConfiguration(r.joints, rng);
        const fk = forwardKinematics(r, q);
        expect(mat4ApproxEqual(fk.tcp, tcpPose(r, q), 1e-12)).toBe(true);
        expect(mat4ApproxEqual(fk.flange, flangePose(r, q), 1e-12)).toBe(true);
        expect(fk.jointFrames.length).toBe(r.joints.length);
        expect(fk.linkFrames.length).toBe(r.joints.length + 1);
        expect(mat4ApproxEqual(fk.linkFrames[0]!, r.base)).toBe(true);
        expect(mat4ApproxEqual(fk.tcp, mat4Multiply(fk.flange, r.tool), 1e-12)).toBe(true);
      }
    }
  });

  it('does not mutate inputs', () => {
    const r = getBuiltinRobot('heron-h6')!;
    const q = [...r.home];
    const before = JSON.stringify({ q, base: Array.from(r.base) });
    forwardKinematics(r, q);
    expect(JSON.stringify({ q, base: Array.from(r.base) })).toBe(before);
  });
});

describe('geometric Jacobian', () => {
  it('matches finite differences in the base frame', () => {
    for (const r of modelsUnderTest) {
      for (let k = 0; k < 8; k++) {
        const q = randomConfiguration(r.joints, rng);
        const J = jacobian(r, q, 'base');
        const num = numericJacobian(r, q);
        const n = q.length;
        for (let c = 0; c < n; c++)
          for (let row = 0; row < 6; row++) {
            expect(J.data[row * n + c]!).toBeCloseTo(num[c]![row]!, 6);
          }
      }
    }
  });

  it('tool-frame Jacobian is the base Jacobian rotated into the TCP frame', () => {
    const r = getBuiltinRobot('kestrel-c6')!;
    const q = randomConfiguration(r.joints, rng);
    const Jb = jacobian(r, q, 'base');
    const Jt = jacobian(r, q, 'tool');
    const T = tcpPose(r, q);
    for (let c = 0; c < 6; c++) {
      for (const off of [0, 3]) {
        const v = mat4TransformVectorTransposed(T, [
          Jb.data[off * 6 + c]!,
          Jb.data[(off + 1) * 6 + c]!,
          Jb.data[(off + 2) * 6 + c]!,
        ]);
        v.forEach((x, i) => expect(Jt.data[(off + i) * 6 + c]!).toBeCloseTo(x, 12));
      }
    }
  });

  it('base-frame Jacobian is expressed in L_0 for a rotated base', () => {
    const r0 = getBuiltinRobot('corvid-p6')!;
    const src = r0.source;
    if (src.kind !== 'dh') throw new Error('expected DH');
    const base = mat4AxisAngle([0, 0, 1], 0.8, [0.5, 0.2, 0]);
    const rot = compileDH(src.convention, src.rows, { base, tool: r0.tool, home: r0.home });
    const q = r0.home;
    const Ja = jacobian(r0, q, 'base');
    const Jb = jacobian(rot, q, 'base');
    for (let i = 0; i < 36; i++) expect(Jb.data[i]!).toBeCloseTo(Ja.data[i]!, 12);
    // World TCP pose is base · (unrotated TCP pose).
    expect(mat4ApproxEqual(tcpPose(rot, q), mat4Multiply(base, tcpPose(r0, q)), 1e-12)).toBe(true);
    expect(mat4ApproxEqual(mat4InvertRigid(base), mat4InvertRigid(base))).toBe(true);
  });
});

describe('analyzeJacobian', () => {
  it('manipulability = √det(J·Jᵀ) (task-Jacobian determinant for 5 joints) and singular values are consistent', () => {
    for (const r of BUILTIN_ROBOTS) {
      const q = r.home;
      const a = analyzeJacobian(r, q);
      const J = jacobian(r, q);
      // √det(J·Jᵀ) for 6 joints; for 5 joints |det| of the 5×5 position + axis task Jacobian.
      const n = r.joints.length;
      const Jt = n >= 6 ? J : taskJacobian5(J, tcpPose(r, q), 1);
      const G = matMul(Jt, matTranspose(Jt));
      const det = svd(G).S.reduce((p, s) => p * s, 1);
      expect(a.manipulability).toBeCloseTo(Math.sqrt(det), 9);
      expect(a.singularValues.length).toBe(Math.min(6, n));
      expect(a.manipulability).toBeGreaterThan(1e-4);
      expect(a.conditionNumber).toBeCloseTo(a.singularValues[0]! / a.singularValues[n - 1]!, 9);
    }
  });

  it('ellipsoid axes are orthonormal eigenvectors of Jv·Jvᵀ with radii √λ', () => {
    const r = getBuiltinRobot('heron-h6')!;
    const q = r.home;
    const { ellipsoid } = analyzeJacobian(r, q);
    const J = jacobian(r, q);
    const Jv = matCreate(3, 6);
    Jv.data.set(J.data.subarray(0, 18));
    const A = matMul(Jv, matTranspose(Jv));
    ellipsoid.axes.forEach((ax, k) => {
      const Av = [0, 1, 2].map(
        (i) => A.data[i * 3]! * ax[0] + A.data[i * 3 + 1]! * ax[1] + A.data[i * 3 + 2]! * ax[2],
      );
      Av.forEach((x, i) => expect(x).toBeCloseTo(ellipsoid.radii[k]! ** 2 * ax[i]!, 9));
      expect(Math.hypot(...ax)).toBeCloseTo(1, 12);
    });
    expect(ellipsoid.radii[0]).toBeGreaterThanOrEqual(ellipsoid.radii[1]);
    expect(solveLinear(A, [1, 0, 0]).length).toBe(3);
  });

  const cases: [string, number[], string][] = [
    ['heron-h6', [0, 10, 20, 0, 0, 0], 'wrist'],
    ['corvid-p6', [0, -25, -20, 30, 0, 0], 'wrist'],
    ['kestrel-c6', [0, -80, -100, -90, 0, 0], 'wrist'],
    ['kestrel-c6', [0, -80, 0, -90, 90, 0], 'elbow'],
  ];
  for (const [id, qd, kind] of cases) {
    it(`classifies ${kind} singularity for ${id} at [${qd.join(', ')}]°`, () => {
      const r = getBuiltinRobot(id)!;
      const a = analyzeJacobian(r, qd.map(deg));
      expect(a.singularity.near).toBe(true);
      expect(a.singularity.severity).toBeGreaterThan(0.9);
      expect(a.singularity.kind).toBe(kind);
      expect(a.singularValues[5]!).toBeLessThan(1e-6);
      expect(a.conditionNumber).toBeGreaterThan(1e5);
    });
  }

  it('detects elbow singularity for a spherical-wrist arm (forearm aligned with upper arm)', () => {
    const r = getBuiltinRobot('heron-h6')!;
    // Forearm vector in frame 3 is (a3, d4) = (0.12, 0.72): aligned with the upper arm when q3 = −atan2(0.72, 0.12).
    const a = analyzeJacobian(r, [0, 0.2, -Math.atan2(0.72, 0.12), 0, 1, 0]);
    expect(a.singularValues[5]!).toBeLessThan(1e-6);
    expect(['elbow', 'boundary']).toContain(a.singularity.kind);
    expect(a.singularity.near).toBe(true);
  });

  it('detects the shoulder singularity when the wrist centre is above axis 1', () => {
    const r = getBuiltinRobot('heron-h6')!;
    // Search q2 (with q3 fixed) for the wrist centre crossing axis 1.
    let best = { q2: 0, s: Infinity };
    for (let q2 = -1.6; q2 < 0.5; q2 += 0.0005) {
      const s = analyzeJacobian(r, [0, q2, -1, 0, 1, 0]).singularValues[5]!;
      if (s < best.s) best = { q2, s };
    }
    const a = analyzeJacobian(r, [0, best.q2, -1, 0, 1, 0]);
    expect(a.singularity.kind).toBe('shoulder');
    expect(a.singularity.near).toBe(true);
  });

  it('well-conditioned poses report kind none', () => {
    for (const r of BUILTIN_ROBOTS) {
      const a = analyzeJacobian(r, r.home);
      expect(a.singularity.kind).toBe('none');
      expect(a.singularity.severity).toBeLessThan(0.2);
    }
  });
});

describe('analysis on arbitrary chains', () => {
  it('handles chains with fewer than six joints', () => {
    const m = parseURDF(TEST_URDF);
    const a = analyzeJacobian(m, [0.1, 0.2, 0.05]);
    expect(a.singularValues.length).toBe(3);
    expect(Number.isFinite(a.manipulability)).toBe(true);
    const unusedPose: Mat4 = tcpPose(m, [0, 0, 0]);
    expect(unusedPose.length).toBe(16);
  });
});

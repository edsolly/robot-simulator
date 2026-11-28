import { describe, expect, it } from 'vitest';
import type { DHRow, JointVector, RobotModel } from '../types';
import { BUILTIN_ROBOTS, getBuiltinRobot } from '../robot/library';
import { compileDH } from '../robot/dh';
import { withinLimits } from '../robot/limits';
import { randomConfiguration } from '../robot/geometry';
import { tcpPose } from '../kinematics/fk';
import { DEFAULT_IK_OPTIONS, poseErrors, solveIK } from './dls';
import { solveAnalyticIK, supportsAnalyticIK } from './analytic';
import { jogCartesian } from './jog';
import { createRng } from '../math/prng';
import {
  mat4FromTranslation,
  mat4Multiply,
  mat4RotX,
  mat4Translation,
  mat4TransformVector,
} from '../math/mat4';
import { rotationAngleBetween } from '../math/rotations';
import { vNorm, vSub } from '../math/vec3';

const rng = createRng(77);

/** Random configuration away from the outer limits (keeps targets well inside). */
const randomQ = (r: RobotModel): JointVector =>
  r.joints.map((j) => {
    const lo = Math.max(j.limits.min, -Math.PI),
      hi = Math.min(j.limits.max, Math.PI);
    const span = hi - lo;
    return lo + 0.05 * span + 0.9 * span * rng();
  });

describe('solveIK (damped least squares)', () => {
  for (const r of BUILTIN_ROBOTS) {
    it(`${r.id}: converges from a nearby seed on random reachable targets`, () => {
      let ok = 0;
      const N = 40;
      for (let k = 0; k < N; k++) {
        const q = randomQ(r);
        const T = tcpPose(r, q);
        const seed = q.map((v) => v + (rng() - 0.5) * 0.4);
        const res = solveIK(r, T, seed);
        if (res.success) {
          ok++;
          expect(res.positionError).toBeLessThanOrEqual(DEFAULT_IK_OPTIONS.positionTolerance);
          expect(res.orientationError).toBeLessThanOrEqual(DEFAULT_IK_OPTIONS.orientationTolerance);
          expect(withinLimits(r, res.q)).toBe(true);
          const e = poseErrors(r, res.q, T);
          expect(e.position).toBeCloseTo(res.positionError, 12);
        }
      }
      expect(ok).toBe(N);
    });

    it(`${r.id}: converges from the home pose on ≥90% of random reachable targets (with restarts)`, () => {
      let ok = 0;
      const N = 30;
      for (let k = 0; k < N; k++) {
        const T = tcpPose(r, randomQ(r));
        if (solveIK(r, T, r.home).success) ok++;
      }
      expect(ok).toBeGreaterThanOrEqual(Math.ceil(0.9 * N));
    });
  }

  it('reports failure (best effort) for unreachable targets', () => {
    const r = getBuiltinRobot('kestrel-c6')!;
    const res = solveIK(r, mat4FromTranslation([3, 0, 0.5]), r.home, { maxIterations: 40 });
    expect(res.success).toBe(false);
    expect(res.positionError).toBeGreaterThan(1.5);
    expect(withinLimits(r, res.q)).toBe(true);
    expect(res.iterations).toBeGreaterThan(0);
  });

  it('position-only mode ignores orientation', () => {
    const r = getBuiltinRobot('heron-h6')!;
    const T = mat4Multiply(tcpPose(r, r.home), mat4FromTranslation([0.1, 0.05, -0.05]));
    const rotated = mat4Multiply(T, mat4RotX(1));
    const res = solveIK(r, rotated, r.home, { positionOnly: true });
    expect(res.success).toBe(true);
    expect(res.positionError).toBeLessThan(1e-5);
  });

  it('respects joint limits when requested', () => {
    const r = getBuiltinRobot('corvid-p6')!;
    for (let k = 0; k < 10; k++) {
      const T = tcpPose(r, randomConfiguration(r.joints, rng));
      const res = solveIK(r, T, r.home);
      expect(withinLimits(r, res.q)).toBe(true);
    }
  });

  it('is deterministic', () => {
    const r = getBuiltinRobot('kestrel-c6')!;
    const T = tcpPose(r, randomQ(r));
    expect(solveIK(r, T, r.home).q).toEqual(solveIK(r, T, r.home).q);
  });

  it('copes with a seed exactly at a wrist singularity', () => {
    const r = getBuiltinRobot('heron-h6')!;
    const seed = [0, 0.1, 0.2, 0, 0, 0];
    const T = tcpPose(r, [0.05, 0.12, 0.25, 0.3, 0.2, -0.1]);
    expect(solveIK(r, T, seed).success).toBe(true);
  });
});

/** Same configuration modulo 2π on every joint. */
const sameConfig = (a: JointVector, b: JointVector, tol = 1e-6) =>
  a.every((v, i) => Math.abs(Math.atan2(Math.sin(v - b[i]!), Math.cos(v - b[i]!))) < tol);

describe('analytic IK', () => {
  for (const id of ['corvid-p6', 'heron-h6']) {
    it(`${id}: every branch is FK-verified, labelled uniquely and the original is recovered`, () => {
      const r = getBuiltinRobot(id)!;
      let eight = 0;
      const N = 60;
      for (let k = 0; k < N; k++) {
        const q = randomQ(r);
        const T = tcpPose(r, q);
        const sols = solveAnalyticIK(r, T);
        expect(sols.length).toBeGreaterThan(0);
        expect(sols.length).toBeLessThanOrEqual(8);
        if (sols.length === 8) eight++;
        const labels = new Set(
          sols.map((s) => `${s.branch.shoulder}/${s.branch.elbow}/${s.branch.wrist}`),
        );
        expect(labels.size).toBe(sols.length);
        for (const s of sols) {
          const e = poseErrors(r, s.q, T);
          expect(e.position).toBeLessThan(1e-6);
          expect(e.orientation).toBeLessThan(1e-6);
          expect(s.error).toBeLessThan(2e-6);
          expect(s.withinLimits).toBe(withinLimits(r, s.q, 1e-9));
        }
        expect(sols.some((s) => sameConfig(s.q, q))).toBe(true);
      }
      expect(eight).toBeGreaterThan(N / 2);
    });
  }

  it('returns 8 distinct solutions for a generic pose in front of the robot', () => {
    const r = getBuiltinRobot('corvid-p6')!;
    const sols = solveAnalyticIK(r, tcpPose(r, r.home));
    expect(sols.length).toBe(8);
    expect(sols.filter((s) => s.withinLimits).length).toBeGreaterThan(0);
    const shoulders = new Set(sols.map((s) => s.branch.shoulder));
    const elbows = new Set(sols.map((s) => s.branch.elbow));
    const wrists = new Set(sols.map((s) => s.branch.wrist));
    expect([shoulders.size, elbows.size, wrists.size]).toEqual([2, 2, 2]);
    // Ordered right/up/noflip first.
    expect(sols[0]!.branch).toEqual({ shoulder: 'right', elbow: 'up', wrist: 'noflip' });
  });

  it('home branch of Heron is elbow-up, shoulder-right', () => {
    const r = getBuiltinRobot('heron-h6')!;
    const sols = solveAnalyticIK(r, tcpPose(r, r.home));
    const home = sols.find((s) => sameConfig(s.q, r.home));
    expect(home?.branch.shoulder).toBe('right');
    expect(home?.branch.elbow).toBe('up');
  });

  it('returns no solutions for unreachable targets', () => {
    const r = getBuiltinRobot('heron-h6')!;
    expect(solveAnalyticIK(r, mat4FromTranslation([5, 0, 0]))).toEqual([]);
  });

  it('handles the wrist singularity (q5 = 0)', () => {
    const r = getBuiltinRobot('heron-h6')!;
    const q = [0.2, 0.3, 0.1, 0.4, 0, -0.3];
    const T = tcpPose(r, q);
    const sols = solveAnalyticIK(r, T);
    expect(sols.length).toBeGreaterThan(0);
    for (const s of sols) expect(poseErrors(r, s.q, T).position).toBeLessThan(1e-6);
  });

  it('supports the same arm described with modified DH and a rotated base', () => {
    const r = getBuiltinRobot('heron-h6')!;
    if (r.source.kind !== 'dh') throw new Error('expected DH');
    const std = r.source.rows;
    // Standard → modified: modified row i carries (a, α) of standard row i−1.
    const mod: DHRow[] = std.map((row, i) => ({
      ...row,
      a: i === 0 ? 0 : std[i - 1]!.a,
      alpha: i === 0 ? 0 : std[i - 1]!.alpha,
    }));
    const last = std[std.length - 1]!;
    // Remaining (a6, α6) of the last standard row goes into the tool.
    const tool = mat4Multiply(
      mat4Multiply(mat4FromTranslation([last.a, 0, 0]), mat4RotX(last.alpha)),
      r.tool,
    );
    const base = mat4Multiply(mat4FromTranslation([0.3, -0.2, 0.1]), mat4RotX(0.2));
    const m = compileDH('modified', mod, { tool, base, home: r.home });
    expect(supportsAnalyticIK(m)).toBe(true);
    for (let k = 0; k < 10; k++) {
      const q = randomQ(m);
      const T = tcpPose(m, q);
      const sols = solveAnalyticIK(m, T);
      expect(sols.some((s) => sameConfig(s.q, q))).toBe(true);
    }
  });

  it('rejects unsupported layouts', () => {
    expect(supportsAnalyticIK(getBuiltinRobot('kestrel-c6')!)).toBe(false);
    expect(
      solveAnalyticIK(
        getBuiltinRobot('kestrel-c6')!,
        tcpPose(getBuiltinRobot('kestrel-c6')!, [0, 0, 0, 0, 0, 0]),
      ),
    ).toEqual([]);
    const L = { min: -3, max: 3, maxVelocity: 1, maxAcceleration: 1 };
    const planar = compileDH('standard', [
      { a: 0.5, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: L },
      { a: 0.3, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: L },
    ]);
    expect(supportsAnalyticIK(planar)).toBe(false);
  });
});

describe('jogCartesian', () => {
  it('translates the TCP by the requested amount in the base frame', () => {
    const r = getBuiltinRobot('kestrel-c6')!;
    const T0 = tcpPose(r, r.home);
    const q = jogCartesian(r, r.home, { linear: [0.005, 0, 0], angular: [0, 0, 0] }, 'base');
    const T1 = tcpPose(r, q);
    const d = vSub(mat4Translation(T1), mat4Translation(T0));
    expect(d[0]).toBeCloseTo(0.005, 6);
    expect(Math.abs(d[1])).toBeLessThan(1e-6);
    expect(rotationAngleBetween(T0, T1)).toBeLessThan(1e-5);
  });

  it('moves along the tool z axis in the tool frame', () => {
    const r = getBuiltinRobot('heron-h6')!;
    const T0 = tcpPose(r, r.home);
    const q = jogCartesian(r, r.home, { linear: [0, 0, 0.01], angular: [0, 0, 0] }, 'tool');
    const d = vSub(mat4Translation(tcpPose(r, q)), mat4Translation(T0));
    const z = mat4TransformVector(T0, [0, 0, 1]);
    d.forEach((v, i) => expect(v).toBeCloseTo(0.01 * z[i]!, 6));
  });

  it('rotates about the TCP without translating it', () => {
    const r = getBuiltinRobot('corvid-p6')!;
    const T0 = tcpPose(r, r.home);
    const q = jogCartesian(r, r.home, { linear: [0, 0, 0], angular: [0, 0, 0.02] }, 'tool');
    const T1 = tcpPose(r, q);
    expect(vNorm(vSub(mat4Translation(T1), mat4Translation(T0)))).toBeLessThan(1e-6);
    expect(rotationAngleBetween(T0, T1)).toBeCloseTo(0.02, 6);
  });
});

import { describe, expect, it } from 'vitest';
import type { JointVector, RobotModel } from '../types';
import { getBuiltinRobot } from '../robot/library';
import { withinLimits } from '../robot/limits';
import { tcpPose } from '../kinematics/fk';
import { axisAngleBetween, axisErrorVector, poseErrors, resolveTargetMode, solveIK } from './dls';
import { solveAnalyticIK, supportsAnalyticIK } from './analytic';
import { jogCartesian } from './jog';
import { createRng } from '../math/prng';
import {
  mat4AxisAngle,
  mat4Column,
  mat4FromTranslation,
  mat4Multiply,
  mat4RotX,
  mat4RotZ,
  mat4Translation,
} from '../math/mat4';
import { mat4FromRotationVector, rotationAngleBetween } from '../math/rotations';
import { vDot, vNorm, vSub } from '../math/vec3';

const finch = getBuiltinRobot('finch-f5')!;
const heron = getBuiltinRobot('heron-h6')!;
const rng = createRng(31);
const randomQ = (r: RobotModel): JointVector =>
  r.joints.map((j) => j.limits.min + (j.limits.max - j.limits.min) * (0.05 + 0.9 * rng()));

const sameConfig = (a: JointVector, b: JointVector, tol = 1e-6) =>
  a.every((v, i) => Math.abs(Math.atan2(Math.sin(v - b[i]!), Math.cos(v - b[i]!))) < tol);

describe('target modes', () => {
  it('resolves positionOnly, explicit modes and model defaults', () => {
    expect(resolveTargetMode(finch, {})).toBe('position-axis');
    expect(resolveTargetMode(heron, {})).toBe('pose');
    expect(resolveTargetMode(heron, { targetMode: 'position-axis' })).toBe('position-axis');
    expect(resolveTargetMode(finch, { targetMode: 'pose', positionOnly: true })).toBe('position');
  });

  it('axis error vector rotates z onto the target z, including the antiparallel case', () => {
    const a = mat4RotX(0.3);
    const b = mat4Multiply(mat4RotZ(1.1), mat4RotX(-0.5));
    const w = axisErrorVector(a, b);
    const z = mat4Column(mat4Multiply(mat4FromRotationVector(w), a), 2);
    mat4Column(b, 2).forEach((v, i) => expect(z[i]).toBeCloseTo(v, 12));
    expect(vDot(w, mat4Column(a, 2))).toBeCloseTo(0, 12);
    const flip = mat4RotX(Math.PI);
    expect(vNorm(axisErrorVector(mat4RotX(0), flip))).toBeCloseTo(Math.PI, 12);
    expect(axisAngleBetween(mat4RotX(0), mat4RotZ(2))).toBeCloseTo(0, 12);
  });

  it('5-axis arm: position-axis IK converges on random reachable targets (twist free)', () => {
    let near = 0,
      home = 0;
    const N = 40;
    for (let k = 0; k < N; k++) {
      const q = randomQ(finch);
      // Spin the target about its own z: must not matter in position-axis mode.
      const T = mat4Multiply(tcpPose(finch, q), mat4RotZ(rng() * 6));
      const a = solveIK(
        finch,
        T,
        q.map((v) => v + 0.2 * (rng() - 0.5)),
      );
      if (a.success) {
        near++;
        const e = poseErrors(finch, a.q, T, 'position-axis');
        expect(e.position).toBeLessThan(1e-5);
        expect(e.orientation).toBeLessThan(1e-4);
        expect(a.orientationError).toBeCloseTo(e.orientation, 12);
        expect(withinLimits(finch, a.q)).toBe(true);
      }
      if (solveIK(finch, T, finch.home).success) home++;
    }
    expect(near).toBe(N);
    expect(home).toBeGreaterThanOrEqual(Math.ceil(0.9 * N));
  });

  it('5-axis arm in pose mode generally fails, position mode ignores orientation', () => {
    const T = mat4Multiply(tcpPose(finch, finch.home), mat4AxisAngle([1, 1, 0], 0.4));
    const pose = solveIK(finch, T, finch.home, { targetMode: 'pose', maxIterations: 30 });
    expect(pose.success).toBe(false);
    const pos = solveIK(finch, T, finch.home, { targetMode: 'position' });
    expect(pos.success).toBe(true);
    expect(pos.positionError).toBeLessThan(1e-5);
  });

  it('6-axis arm in position-axis mode leaves the twist free', () => {
    const T = tcpPose(heron, [0.2, 0.3, 0.1, 0.4, 0.8, 0.2]);
    const res = solveIK(heron, mat4Multiply(T, mat4RotZ(1)), heron.home, {
      targetMode: 'position-axis',
    });
    expect(res.success).toBe(true);
    const z = mat4Column(tcpPose(heron, res.q), 2);
    expect(vDot(z, mat4Column(T, 2))).toBeCloseTo(1, 8);
  });

  it('jogging a 5-axis arm translates the claw and keeps its approach axis', () => {
    const T0 = tcpPose(finch, finch.home);
    const q = jogCartesian(
      finch,
      finch.home,
      { linear: [0.01, 0.005, 0], angular: [0, 0, 0] },
      'base',
    );
    const T1 = tcpPose(finch, q);
    const d = vSub(mat4Translation(T1), mat4Translation(T0));
    expect(d[0]).toBeCloseTo(0.01, 6);
    expect(d[1]).toBeCloseTo(0.005, 6);
    expect(axisAngleBetween(T0, T1)).toBeLessThan(1e-5);
    // Tilting the approach axis in the tool frame.
    const q2 = jogCartesian(
      finch,
      finch.home,
      { linear: [0, 0, 0], angular: [0.02, 0, 0] },
      'tool',
    );
    expect(axisAngleBetween(T0, tcpPose(finch, q2))).toBeCloseTo(0.02, 5);
    expect(rotationAngleBetween(T0, T0)).toBe(0);
  });
});

describe('analytic IK for the 5-axis arm', () => {
  it('is supported for the Finch layout only', () => {
    expect(supportsAnalyticIK(finch)).toBe(true);
  });

  it('returns up to 8 FK-verified branches containing the original configuration', () => {
    let eight = 0;
    const N = 60;
    for (let k = 0; k < N; k++) {
      const q = randomQ(finch);
      const T = mat4Multiply(tcpPose(finch, q), mat4RotZ(rng() * 6));
      const sols = solveAnalyticIK(finch, T);
      if (sols.length === 8) eight++;
      const labels = new Set(
        sols.map((s) => `${s.branch.shoulder}/${s.branch.elbow}/${s.branch.wrist}`),
      );
      expect(labels.size).toBe(sols.length);
      for (const s of sols) {
        const e = poseErrors(finch, s.q, T, 'position-axis');
        expect(e.position).toBeLessThan(1e-6);
        expect(e.orientation).toBeLessThan(1e-6);
        expect(s.withinLimits).toBe(withinLimits(finch, s.q, 1e-9));
      }
      expect(sols.some((s) => sameConfig(s.q, q))).toBe(true);
    }
    expect(eight).toBeGreaterThan(N / 2);
  });

  it('home pose: the right/up branch is within limits; unreachable targets give none', () => {
    const sols = solveAnalyticIK(finch, tcpPose(finch, finch.home));
    expect(sols[0]!.branch).toEqual({ shoulder: 'right', elbow: 'up', wrist: 'noflip' });
    expect(sols.find((s) => sameConfig(s.q, finch.home))?.withinLimits).toBe(true);
    expect(solveAnalyticIK(finch, mat4FromTranslation([2, 0, 0]))).toEqual([]);
  });

  it('handles the wrist singularity (approach parallel to the roll axis)', () => {
    const q = [0.3, 0.2, 0.5, 0.7, 0];
    const T = tcpPose(finch, q);
    const sols = solveAnalyticIK(finch, T);
    expect(sols.length).toBeGreaterThan(0);
    for (const s of sols)
      expect(poseErrors(finch, s.q, T, 'position-axis').position).toBeLessThan(1e-6);
  });
});

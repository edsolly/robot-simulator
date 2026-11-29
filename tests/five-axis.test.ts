/**
 * Verification of the 5-axis 'finch-f5' arm: forward kinematics against the
 * independent DH reference, position + approach-axis IK (numerical and
 * analytic), and Jacobian analysis.
 */
import { describe, expect, it } from 'vitest';
import {
  analyzeJacobian,
  defaultIKTargetMode,
  forwardKinematics,
  getBuiltinRobot,
  gripperLinkLength,
  jacobian,
  solveAnalyticIK,
  solveIK,
  supportsAnalyticIK,
  tcpPose,
} from '@core';
import type { JointVector, Mat4, RobotModel } from '@core';
import {
  chain,
  distance,
  expectPoseClose,
  fromRows,
  mulberry32,
  position,
  randomConfig,
  referenceDHTcp,
  rotY,
  rotZ,
  rotationDistance,
  trans,
  uniform,
  wrapAngle,
} from './helpers';

function builtin(id: string): RobotModel {
  const m = getBuiltinRobot(id);
  if (!m) throw new Error(`built-in robot ${id} missing`);
  return m;
}

/** TCP approach axis (+Z column of the rotation). */
function approach(m: Mat4): [number, number, number] {
  return [m[8] ?? NaN, m[9] ?? NaN, m[10] ?? NaN];
}

function axisAngle(a: Mat4, b: Mat4): number {
  const u = approach(a);
  const v = approach(b);
  const c = u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
  const s = Math.hypot(
    u[1] * v[2] - u[2] * v[1],
    u[2] * v[0] - u[0] * v[2],
    u[0] * v[1] - u[1] * v[0],
  );
  return Math.atan2(s, c);
}

function perturb(model: RobotModel, q: JointVector, rng: () => number, amount: number) {
  return q.map((v, i) => {
    const j = model.joints[i];
    if (!j) return v;
    return Math.min(j.limits.max, Math.max(j.limits.min, v + uniform(rng, -amount, amount)));
  });
}

function inLimits(model: RobotModel, q: JointVector, tol = 1e-9): boolean {
  return model.joints.every((j, i) => {
    const v = q[i] ?? NaN;
    return v >= j.limits.min - tol && v <= j.limits.max + tol;
  });
}

/** Random configuration whose Jacobian is comfortably full rank (σ5 ≥ minSigma). */
function wellConditioned(model: RobotModel, rng: () => number, minSigma = 0.02): JointVector {
  for (let k = 0; k < 2000; k++) {
    const q = randomConfig(model, rng, 0.05);
    const a = analyzeJacobian(model, q);
    if (!a.singularity.near && (a.singularValues[a.singularValues.length - 1] ?? 0) >= minSigma)
      return q;
  }
  throw new Error('no well-conditioned configuration');
}

const finch = () => builtin('finch-f5');

// ---------------------------------------------------------------------------
// Forward kinematics
// ---------------------------------------------------------------------------

describe('finch-f5 forward kinematics', () => {
  it('is a 5-joint DH arm with a claw gripper', () => {
    const m = finch();
    expect(m.joints).toHaveLength(5);
    expect(m.home).toHaveLength(5);
    expect(m.source.kind).toBe('dh');
    expect(m.gripper?.kind).toBe('claw');
    expect(m.joints.every((j) => j.type === 'revolute')).toBe(true);
  });

  it('matches the reference DH product at zero, home and 100 random configurations', () => {
    const m = finch();
    const configs: JointVector[] = [[0, 0, 0, 0, 0], m.home];
    const rng = mulberry32(515);
    for (let k = 0; k < 100; k++) configs.push(randomConfig(m, rng, 0));
    configs.forEach((q, k) => {
      expectPoseClose(tcpPose(m, q), referenceDHTcp(m, q), 1e-10, 1e-10, `#${k}`);
      expectPoseClose(forwardKinematics(m, q).tcp, referenceDHTcp(m, q), 1e-10, 1e-10, `fk #${k}`);
    });
  });

  it('hand-derived zero pose: arm horizontal along +X, claw approaching along +X', () => {
    const m = finch();
    if (m.source.kind !== 'dh') throw new Error('expected DH source');
    expect(m.source.convention).toBe('standard');
    const r = m.source.rows;
    const H = Math.PI / 2;
    // Structure assumed by the derivation below.
    expect(r.map((x) => x.alpha)).toEqual([-H, 0, -H, H, -H]);
    expect(r.map((x) => x.theta)).toEqual([0, -H, 0, 0, 0]);
    expect([r[0]?.a, r[2]?.a, r[3]?.a, r[4]?.a]).toEqual([0, 0, 0, 0]);
    expect([r[1]?.d, r[2]?.d, r[4]?.d]).toEqual([0, 0, 0]);
    const d1 = r[0]?.d ?? NaN;
    const a2 = r[1]?.a ?? NaN;
    const d4 = r[3]?.d ?? NaN;
    // Walking the chain at q = 0 (base frame axes x0, y0, z0):
    //   1: up d1;  Rx(−π/2): x1 = x0, y1 = −z0, z1 = y0.
    //   2: Rz(−π/2) about z1: x2 = −y1 = z0, y2 = x1 = x0; a2 along x2 = z0
    //      → origin (0, 0, d1 + a2): the upper arm points straight up.
    //   3: Rx(−π/2): x3 = z0, y3 = −y0, z3 = x0.
    //   4: d4 along z3 = x0 → origin (d4, 0, d1 + a2): the forearm is horizontal;
    //      Rx(π/2): x4 = z0, y4 = x0, z4 = y0.
    //   5: Rx(−π/2): x5 = z0, y5 = −y0, z5 = x0.
    // The tool is a pure offset L along the flange Z (= x0), so
    //   TCP = (d4 + L, 0, d1 + a2) with columns x = z0, y = −y0, z = x0.
    const tool = m.tool;
    expectPoseClose(tool, chain(trans(0, 0, tool[14] ?? NaN)), 1e-15, 1e-15, 'tool');
    const L = tool[14] ?? NaN;
    const s = m.gripper;
    if (s?.kind !== 'claw') throw new Error('missing claw');
    // Parallel-linkage claw: the closed fingers hang on bars beyond the palm
    // end, so the tips are at least palm + finger length out and at most one
    // bar length further (the exact value is checked in gripper.test.ts, where
    // the TCP must sit midway between the closed fingertips).
    expect(L).toBeGreaterThanOrEqual(s.palmLength + s.fingerLength - 1e-9);
    expect(L).toBeLessThanOrEqual(s.palmLength + s.fingerLength + gripperLinkLength(s) + 1e-9);
    const expected = fromRows([0, 0, 1, d4 + L, 0, -1, 0, 0, 1, 0, 0, d1 + a2, 0, 0, 0, 1]);
    expectPoseClose(tcpPose(m, [0, 0, 0, 0, 0]), expected, 1e-12, 1e-12, 'tcp');
    expectPoseClose(
      forwardKinematics(m, [0, 0, 0, 0, 0]).flange,
      chain(trans(d4, 0, d1 + a2), rotY(H), rotZ(Math.PI)),
      1e-12,
      1e-12,
      'flange',
    );
  });

  it('flange · tool = tcp, six link frames', () => {
    const m = finch();
    const fk = forwardKinematics(m, m.home);
    expect(fk.linkFrames).toHaveLength(6);
    expect(fk.jointFrames).toHaveLength(5);
    expectPoseClose(fk.tcp, chain(fk.flange, m.tool), 1e-12, 1e-12);
  });
});

// ---------------------------------------------------------------------------
// IK target modes
// ---------------------------------------------------------------------------

describe('IK target modes', () => {
  it('default mode: position-axis for 5 joints, pose for 6', () => {
    expect(defaultIKTargetMode(finch())).toBe('position-axis');
    for (const id of ['kestrel-c6', 'corvid-p6', 'heron-h6']) {
      expect(defaultIKTargetMode(builtin(id))).toBe('pose');
    }
  });

  it('finch: DLS round trips match position and approach axis (default mode)', () => {
    const m = finch();
    const rng = mulberry32(8080);
    for (let k = 0; k < 60; k++) {
      const q = wellConditioned(m, rng);
      const target = tcpPose(m, q);
      const seed = perturb(m, q, rng, 0.1);
      const res = solveIK(m, target, seed);
      const reached = tcpPose(m, res.q);
      const label = `#${k} q=${q.map((v) => v.toFixed(4)).join(',')}`;
      expect(res.success, label).toBe(true);
      expect(distance(position(reached), position(target)), label).toBeLessThan(1e-4);
      expect(axisAngle(reached, target), label).toBeLessThan(1e-3);
      expect(Math.abs(res.orientationError - axisAngle(reached, target)), label).toBeLessThan(1e-6);
      expect(inLimits(m, res.q), label).toBe(true);
    }
  });

  it('finch: ignores a twist about the approach axis that no 5-axis pose can match', () => {
    const m = finch();
    const rng = mulberry32(99);
    let ok = 0;
    const trials = 30;
    for (let k = 0; k < trials; k++) {
      const q = wellConditioned(m, rng);
      // Rotating the target about its own Z leaves position and approach axis unchanged.
      const target = chain(tcpPose(m, q), rotZ(0.7));
      const res = solveIK(m, target, perturb(m, q, rng, 0.1));
      const reached = tcpPose(m, res.q);
      if (
        res.success &&
        distance(position(reached), position(target)) < 1e-4 &&
        axisAngle(reached, target) < 1e-3
      ) {
        ok++;
      }
      // The full orientation is not matched: the 0.7 rad twist remains.
      if (res.success) expect(rotationDistance(reached, target)).toBeGreaterThan(0.1);
    }
    expect(ok).toBe(trials);
  });

  it('finch: explicit position mode ignores orientation', () => {
    const m = finch();
    const rng = mulberry32(3);
    const q = wellConditioned(m, rng);
    const target = tcpPose(m, q);
    const res = solveIK(m, target, perturb(m, q, rng, 0.1), { targetMode: 'position' });
    expect(res.success).toBe(true);
    expect(distance(position(tcpPose(m, res.q)), position(target))).toBeLessThan(1e-4);
  });

  it('finch: far seeds reach ≥ 90% of targets', () => {
    const m = finch();
    const rng = mulberry32(1717);
    const trials = 60;
    let ok = 0;
    for (let k = 0; k < trials; k++) {
      const q = wellConditioned(m, rng);
      const target = tcpPose(m, q);
      const res = solveIK(m, target, perturb(m, q, rng, 0.6), { maxIterations: 300 });
      const reached = tcpPose(m, res.q);
      const good =
        distance(position(reached), position(target)) < 1e-4 && axisAngle(reached, target) < 1e-3;
      if (res.success) expect(good, `#${k} reported success`).toBe(true);
      if (good) ok++;
    }
    expect(ok / trials).toBeGreaterThanOrEqual(0.9);
  });

  it('6-joint arms still solve the full pose by default', () => {
    const m = builtin('corvid-p6');
    const rng = mulberry32(12);
    for (let k = 0; k < 10; k++) {
      const q = randomConfig(m, rng, 0.2);
      const a = analyzeJacobian(m, q);
      if (a.singularity.near) continue;
      const target = chain(tcpPose(m, q), rotZ(0.05));
      const res = solveIK(m, target, q);
      expect(res.success).toBe(true);
      expect(rotationDistance(tcpPose(m, res.q), target)).toBeLessThan(1e-3);
    }
  });
});

// ---------------------------------------------------------------------------
// Analytic IK
// ---------------------------------------------------------------------------

describe('finch analytic IK', () => {
  it('is supported', () => {
    expect(supportsAnalyticIK(finch())).toBe(true);
  });

  it('every branch reproduces position + axis; original q is recovered', () => {
    const m = finch();
    const rng = mulberry32(2468);
    for (let k = 0; k < 40; k++) {
      const q = wellConditioned(m, rng, 0.03);
      const target = tcpPose(m, q);
      const sols = solveAnalyticIK(m, target);
      const label = `#${k} q=${q.map((v) => v.toFixed(4)).join(',')}`;
      expect(sols.length, label).toBeGreaterThan(0);
      expect(sols.length, label).toBeLessThanOrEqual(8);
      for (const s of sols) {
        expect(s.q).toHaveLength(5);
        const reached = tcpPose(m, s.q);
        expect(distance(position(reached), position(target)), label).toBeLessThan(1e-6);
        expect(axisAngle(reached, target), label).toBeLessThan(1e-6);
        expect(s.withinLimits, label).toBe(inLimits(m, s.q));
      }
      const keys = sols.map((s) => `${s.branch.shoulder}/${s.branch.elbow}/${s.branch.wrist}`);
      expect(new Set(keys).size, `${label} ${keys.join(' ')}`).toBe(keys.length);
      const found = sols.some((s) =>
        s.q.every((v, i) => Math.abs(wrapAngle(v - (q[i] ?? 0))) < 1e-5),
      );
      expect(found, `${label}: original configuration missing`).toBe(true);
    }
  });

  it('returns no solutions for an unreachable target', () => {
    const m = finch();
    const target = tcpPose(m, m.home);
    target[12] = (target[12] ?? 0) + 10 * m.meta.reach;
    expect(solveAnalyticIK(m, target)).toEqual([]);
  });
});

// ---------------------------------------------------------------------------
// Jacobian
// ---------------------------------------------------------------------------

describe('finch Jacobian analysis', () => {
  it('is 6×5 and matches finite differences of the TCP position', () => {
    const m = finch();
    const q = m.home.map((v, i) => v + 0.1 * (i + 1));
    const J = jacobian(m, q);
    expect(J.rows).toBe(6);
    expect(J.cols).toBe(5);
    const h = 1e-6;
    for (let c = 0; c < 5; c++) {
      const qp = [...q];
      const qm = [...q];
      qp[c] = (qp[c] ?? 0) + h;
      qm[c] = (qm[c] ?? 0) - h;
      const pp = position(tcpPose(m, qp));
      const pm = position(tcpPose(m, qm));
      for (let r = 0; r < 3; r++) {
        expect(
          Math.abs((J.data[r * 5 + c] ?? NaN) - ((pp[r] ?? 0) - (pm[r] ?? 0)) / (2 * h)),
        ).toBeLessThan(1e-6);
      }
    }
  });

  it('manipulability at home is positive and equals the product of the 5 singular values', () => {
    const m = finch();
    const a = analyzeJacobian(m, m.home);
    expect(a.singularValues).toHaveLength(5);
    const prod = a.singularValues.reduce((p, s) => p * s, 1);
    expect(a.manipulability).toBeGreaterThan(1e-6);
    expect(Math.abs(a.manipulability - prod)).toBeLessThan(1e-12 + 1e-9 * prod);
    expect(a.singularity.near).toBe(false);
  });

  it('drops to zero with the elbow fully stretched', () => {
    const m = finch();
    // Scan q3 for the configuration maximising the shoulder-to-wrist distance
    // (upper arm and forearm collinear), keeping the other joints generic.
    const base = [0.3, 0.4, 0, 0.5, 0.7];
    const reachAt = (q3: number) => {
      const q = [...base];
      q[2] = q3;
      const fk = forwardKinematics(m, q);
      const s = fk.jointFrames[1];
      const w = fk.jointFrames[4];
      if (!s || !w) throw new Error('missing frames');
      return distance(position(s), position(w));
    };
    let best = 0;
    let bestR = -Infinity;
    for (let k = 0; k <= 720; k++) {
      const q3 = -Math.PI + (2 * Math.PI * k) / 720;
      const r = reachAt(q3);
      if (r > bestR) {
        bestR = r;
        best = q3;
      }
    }
    let a = best - Math.PI / 360;
    let b = best + Math.PI / 360;
    for (let it = 0; it < 80; it++) {
      const m1 = b - (b - a) / 1.618;
      const m2 = a + (b - a) / 1.618;
      if (reachAt(m1) > reachAt(m2)) b = m2;
      else a = m1;
    }
    const q = [...base];
    q[2] = (a + b) / 2;
    const res = analyzeJacobian(m, q);
    const home = analyzeJacobian(m, m.home);
    expect(res.manipulability).toBeLessThan(1e-6 * Math.max(1, home.manipulability));
    expect(res.singularValues[4] ?? 1).toBeLessThan(1e-6);
    expect(res.singularity.near).toBe(true);
  });
});

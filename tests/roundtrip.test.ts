/**
 * FK → IK → FK round trips for every built-in robot, for both the damped
 * least-squares solver and (where available) the analytic solver.
 */
import { describe, expect, it } from 'vitest';
import {
  getBuiltinRobot,
  solveAnalyticIK,
  solveIK,
  supportsAnalyticIK,
  tcpPose,
  withinLimits,
} from '@core';
import type { JointVector, RobotModel } from '@core';
import {
  BUILTIN_IDS,
  distance,
  expectPoseClose,
  mulberry32,
  position,
  randomWellConditioned,
  rotationDistance,
  uniform,
  wrapAngle,
} from './helpers';

function builtin(id: string): RobotModel {
  const m = getBuiltinRobot(id);
  if (!m) throw new Error(`built-in robot ${id} missing`);
  return m;
}

function inLimits(model: RobotModel, q: JointVector, tol = 1e-9): boolean {
  return model.joints.every((j, i) => {
    const v = q[i] ?? Number.NaN;
    return v >= j.limits.min - tol && v <= j.limits.max + tol;
  });
}

function perturb(model: RobotModel, q: JointVector, rng: () => number, amount: number) {
  return q.map((v, i) => {
    const j = model.joints[i];
    if (!j) return v;
    return Math.min(j.limits.max, Math.max(j.limits.min, v + uniform(rng, -amount, amount)));
  });
}

const POS_TOL = 1e-4;
const ROT_TOL = 1e-3;

describe.each(BUILTIN_IDS)('%s: DLS round trip', (id) => {
  it('converges from nearby seeds (±0.1 rad) for 40 random targets', () => {
    const model = builtin(id);
    const rng = mulberry32(1234 + id.charCodeAt(0));
    for (let k = 0; k < 40; k++) {
      const q = randomWellConditioned(model, rng);
      const target = tcpPose(model, q);
      const seed = perturb(model, q, rng, 0.1);
      const res = solveIK(model, target, seed);
      const label = `${id} #${k} q=${q.map((v) => v.toFixed(4)).join(',')}`;
      expect(res.success, label).toBe(true);
      expect(res.positionError, label).toBeLessThan(POS_TOL);
      expect(res.orientationError, label).toBeLessThan(ROT_TOL);
      // The reported errors must agree with an independent FK evaluation.
      const reached = tcpPose(model, res.q);
      expectPoseClose(reached, target, POS_TOL, ROT_TOL, label);
      expect(
        Math.abs(distance(position(reached), position(target)) - res.positionError),
      ).toBeLessThan(1e-6);
      expect(inLimits(model, res.q), label).toBe(true);
      expect(withinLimits(model, res.q)).toBe(true);
    }
  });

  it('reaches ≥ 95% of targets from far seeds (±0.6 rad)', () => {
    const model = builtin(id);
    const rng = mulberry32(777 + id.length);
    const trials = 60;
    let ok = 0;
    for (let k = 0; k < trials; k++) {
      const q = randomWellConditioned(model, rng);
      const target = tcpPose(model, q);
      const seed = perturb(model, q, rng, 0.6);
      const res = solveIK(model, target, seed, { maxIterations: 300 });
      const reached = tcpPose(model, res.q);
      const good =
        distance(position(reached), position(target)) < POS_TOL &&
        rotationDistance(reached, target) < ROT_TOL;
      // A claimed success must be genuine.
      if (res.success) expect(good, `${id} #${k} reported success`).toBe(true);
      if (good) ok++;
      expect(inLimits(model, res.q)).toBe(true);
    }
    expect(ok / trials).toBeGreaterThanOrEqual(0.95);
  });

  it('reports failure honestly for an unreachable target', () => {
    const model = builtin(id);
    const target = tcpPose(model, model.home);
    target[12] = (target[12] ?? 0) + 10 * model.meta.reach;
    const res = solveIK(model, target, model.home);
    expect(res.success).toBe(false);
    expect(res.positionError).toBeGreaterThan(1);
    expect(res.q.every(Number.isFinite)).toBe(true);
    expect(inLimits(model, res.q)).toBe(true);
  });

  it('position-only mode ignores orientation', () => {
    const model = builtin(id);
    const rng = mulberry32(55);
    const q = randomWellConditioned(model, rng);
    const target = tcpPose(model, q);
    const seed = perturb(model, q, rng, 0.1);
    const res = solveIK(model, target, seed, { positionOnly: true });
    expect(res.success).toBe(true);
    expect(distance(position(tcpPose(model, res.q)), position(target))).toBeLessThan(POS_TOL);
  });

  it('does not mutate the seed or target', () => {
    const model = builtin(id);
    const seed = [...model.home];
    const target = tcpPose(
      model,
      model.home.map((v) => v + 0.05),
    );
    const targetCopy = Float64Array.from(target);
    solveIK(model, target, seed);
    expect(seed).toEqual(model.home);
    expect(Array.from(target)).toEqual(Array.from(targetCopy));
  });
});

describe.each(BUILTIN_IDS)('%s: analytic IK', (id) => {
  it('availability matches the spherical-wrist flag', () => {
    const model = builtin(id);
    expect(supportsAnalyticIK(model)).toBe(model.meta.sphericalWrist);
  });

  it('every solution reproduces the target and the original q is recovered', () => {
    const model = builtin(id);
    if (!supportsAnalyticIK(model)) return;
    const rng = mulberry32(4242 + id.length);
    for (let k = 0; k < 40; k++) {
      const q = randomWellConditioned(model, rng, 0.05);
      const target = tcpPose(model, q);
      const sols = solveAnalyticIK(model, target);
      const label = `${id} #${k} q=${q.map((v) => v.toFixed(4)).join(',')}`;
      expect(sols.length, label).toBeGreaterThan(0);
      expect(sols.length, label).toBeLessThanOrEqual(8);

      for (const s of sols) {
        expect(s.q).toHaveLength(6);
        const reached = tcpPose(model, s.q);
        expectPoseClose(reached, target, 1e-6, 1e-6, label);
        expect(s.error).toBeLessThanOrEqual(2e-6);
        expect(s.withinLimits, label).toBe(inLimits(model, s.q, 1e-9));
      }

      const keys = sols.map((s) => `${s.branch.shoulder}/${s.branch.elbow}/${s.branch.wrist}`);
      expect(new Set(keys).size, `${label} branches ${keys.join(' ')}`).toBe(keys.length);

      const found = sols.some((s) =>
        s.q.every((v, i) => Math.abs(wrapAngle(v - (q[i] ?? 0))) < 1e-5),
      );
      expect(found, `${label}: original configuration not among solutions`).toBe(true);
    }
  });

  it('returns eight distinct branches for a generic interior target', () => {
    const model = builtin(id);
    if (!supportsAnalyticIK(model)) return;
    const rng = mulberry32(31337);
    let best = 0;
    for (let k = 0; k < 10; k++) {
      const q = randomWellConditioned(model, rng, 0.05);
      best = Math.max(best, solveAnalyticIK(model, tcpPose(model, q)).length);
    }
    expect(best).toBe(8);
  });

  it('returns no solutions for an unreachable target', () => {
    const model = builtin(id);
    if (!supportsAnalyticIK(model)) return;
    const target = tcpPose(model, model.home);
    target[12] = (target[12] ?? 0) + 10 * model.meta.reach;
    expect(solveAnalyticIK(model, target)).toEqual([]);
  });
});

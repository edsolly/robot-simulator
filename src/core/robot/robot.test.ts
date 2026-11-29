import { describe, expect, it } from 'vitest';
import type { DHRow, JointLimits, Mat4 } from '../types';
import { compileDH, dhRowToJoint } from './dh';
import { BUILTIN_ROBOTS, getBuiltinRobot } from './library';
import { clampToLimits, normalizeIntoLimits, withinLimits } from './limits';
import { forwardKinematics, tcpPose } from '../kinematics/fk';
import { analyzeJacobian } from '../kinematics/analysis';
import { checkCollisions } from '../collision/check';
import {
  mat4ApproxEqual,
  mat4FromRotationTranslation,
  mat4FromTranslation,
  mat4Multiply,
  mat4Translation,
  mat4Identity,
  mat4RotZ,
} from '../math/mat4';
import { createRng } from '../math/prng';
import { supportsAnalyticIK } from '../ik/analytic';

const L: JointLimits = { min: -Math.PI, max: Math.PI, maxVelocity: 2, maxAcceleration: 5 };
const rng = createRng(9);
const rand = (a: number, b: number) => a + (b - a) * rng();

/** Closed-form standard DH link matrix. */
const stdDH = (a: number, alpha: number, d: number, theta: number): Mat4 => {
  const ct = Math.cos(theta),
    st = Math.sin(theta),
    ca = Math.cos(alpha),
    sa = Math.sin(alpha);
  return mat4FromRotationTranslation(
    [ct, -st * ca, st * sa, st, ct * ca, -ct * sa, 0, sa, ca],
    [a * ct, a * st, d],
  );
};

/** Closed-form modified (Craig) DH link matrix. */
const modDH = (a: number, alpha: number, d: number, theta: number): Mat4 => {
  const ct = Math.cos(theta),
    st = Math.sin(theta),
    ca = Math.cos(alpha),
    sa = Math.sin(alpha);
  return mat4FromRotationTranslation(
    [ct, -st, 0, st * ca, ct * ca, -sa, st * sa, ct * sa, ca],
    [a, -sa * d, ca * d],
  );
};

const randRow = (type: 'revolute' | 'prismatic' = 'revolute'): DHRow => ({
  a: rand(-0.5, 0.5),
  alpha: rand(-Math.PI, Math.PI),
  d: rand(-0.5, 0.5),
  theta: rand(-Math.PI, Math.PI),
  type,
  limits: { ...L, min: -2, max: 2 },
});

describe('compileDH', () => {
  it('reproduces the closed-form standard DH product (revolute and prismatic)', () => {
    for (let trial = 0; trial < 10; trial++) {
      const rows = [randRow(), randRow('prismatic'), randRow(), randRow()];
      const model = compileDH('standard', rows, { linkRadius: 0.03 });
      const q = rows.map(() => rand(-1, 1));
      let T = mat4Identity();
      rows.forEach((r, i) => {
        const theta = r.type === 'revolute' ? r.theta + q[i]! : r.theta;
        const d = r.type === 'prismatic' ? r.d + q[i]! : r.d;
        T = mat4Multiply(T, stdDH(r.a, r.alpha, d, theta));
      });
      expect(mat4ApproxEqual(tcpPose(model, q), T, 1e-12)).toBe(true);
      // Link frames are the DH frames.
      const fk = forwardKinematics(model, q);
      expect(mat4ApproxEqual(fk.flange, T, 1e-12)).toBe(true);
    }
  });

  it('reproduces the closed-form modified DH product', () => {
    for (let trial = 0; trial < 10; trial++) {
      const rows = [randRow(), randRow(), randRow('prismatic'), randRow()];
      const model = compileDH('modified', rows, { linkRadius: 0.03 });
      const q = rows.map(() => rand(-1, 1));
      let T = mat4Identity();
      rows.forEach((r, i) => {
        const theta = r.type === 'revolute' ? r.theta + q[i]! : r.theta;
        const d = r.type === 'prismatic' ? r.d + q[i]! : r.d;
        T = mat4Multiply(T, modDH(r.a, r.alpha, d, theta));
      });
      expect(mat4ApproxEqual(tcpPose(model, q), T, 1e-12)).toBe(true);
    }
  });

  it('planar two-link arm matches hand calculation', () => {
    const model = compileDH('standard', [
      { a: 0.5, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: L },
      { a: 0.3, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: L },
    ]);
    const q = [0.4, -1.1];
    const p = mat4Translation(tcpPose(model, q));
    expect(p[0]).toBeCloseTo(0.5 * Math.cos(0.4) + 0.3 * Math.cos(0.4 - 1.1), 14);
    expect(p[1]).toBeCloseTo(0.5 * Math.sin(0.4) + 0.3 * Math.sin(0.4 - 1.1), 14);
    expect(p[2]).toBeCloseTo(0, 14);
    expect(model.meta.reach).toBeGreaterThan(0.78);
    expect(model.meta.reach).toBeLessThanOrEqual(0.8 + 1e-9);
  });

  it('applies base and tool transforms', () => {
    const rows: DHRow[] = [{ a: 0.5, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: L }];
    const base = mat4FromTranslation([1, 0, 0.2]);
    const tool = mat4FromTranslation([0, 0, 0.1]);
    const model = compileDH('standard', rows, { base, tool });
    const T = tcpPose(model, [Math.PI / 2]);
    expect(mat4Translation(T)[0]).toBeCloseTo(1, 12);
    expect(mat4Translation(T)[1]).toBeCloseTo(0.5, 12);
    expect(mat4Translation(T)[2]).toBeCloseTo(0.3, 12);
  });

  it('generic joint form for standard revolute rows', () => {
    const j = dhRowToJoint(
      'standard',
      { a: 0.2, alpha: 0.5, d: 0.1, theta: 0.3, type: 'revolute', limits: L },
      0,
    );
    expect(j.offset).toBe(0.3);
    expect(j.axis).toEqual([0, 0, 1]);
    expect(j.name).toBe('joint_1');
    expect(mat4ApproxEqual(j.pre, mat4Identity())).toBe(true);
  });

  it('validates input', () => {
    expect(() => compileDH('standard', [])).toThrow();
    expect(() =>
      compileDH('standard', [{ a: NaN, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: L }]),
    ).toThrow(/non-finite/);
    expect(() =>
      compileDH('standard', [
        { a: 0, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: { ...L, min: 1, max: 0 } },
      ]),
    ).toThrow(/min > max/);
    expect(() =>
      compileDH('standard', [
        { a: 0, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: { ...L, maxVelocity: 0 } },
      ]),
    ).toThrow(/positive/);
  });

  it('generates link shapes, collision shapes and allowed pairs for every link', () => {
    for (const r of BUILTIN_ROBOTS) {
      const n = r.joints.length;
      expect(r.linkShapes.length).toBe(n + 1);
      expect(r.collisionShapes.length).toBe(n + 1);
      // The flange disc and tool stub are omitted when a gripper occupies the flange.
      expect(r.linkShapes.flat().some((s) => s.role === 'flange')).toBe(!r.gripper);
      if (r.gripper) expect(r.linkShapes.flat().some((s) => s.role === 'tool')).toBe(false);
      expect(r.linkShapes[0]!.every((s) => s.role === 'base')).toBe(true);
      for (let i = 0; i < n; i++) expect(r.allowedCollisionPairs).toContainEqual([i, i + 1]);
      for (const list of r.collisionShapes) expect(list.length).toBeGreaterThan(0);
    }
  });

  it('home pose defaults to zero clamped into limits', () => {
    const m = compileDH('standard', [
      { a: 0.3, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: { ...L, min: 0.5, max: 1 } },
    ]);
    expect(m.home).toEqual([0.5]);
  });
});

describe('built-in library', () => {
  it('contains exactly the four original arms with unique ids and joint names', () => {
    expect(BUILTIN_ROBOTS.map((r) => r.id)).toEqual([
      'kestrel-c6',
      'corvid-p6',
      'heron-h6',
      'finch-f5',
    ]);
    for (const r of BUILTIN_ROBOTS) {
      const n = r.id === 'finch-f5' ? 5 : 6;
      expect(r.joints.length).toBe(n);
      expect(new Set(r.joints.map((j) => j.name)).size).toBe(n);
      expect(r.description).toBeTruthy();
      expect(r.meta.payloadKg).toBeGreaterThan(0);
      expect(r.source.kind).toBe('dh');
      expect(getBuiltinRobot(r.id)).toBe(r);
    }
    expect(getBuiltinRobot('nope')).toBeUndefined();
  });

  it('Kestrel C6 zero pose matches the hand-derived position', () => {
    const r = getBuiltinRobot('kestrel-c6')!;
    // At q = 0: x = a2 + a3, y = −(d4 + d6 + tool), z = d1 − d5.
    const p = mat4Translation(tcpPose(r, [0, 0, 0, 0, 0, 0]));
    expect(p[0]).toBeCloseTo(-0.42 - 0.39, 12);
    expect(p[1]).toBeCloseTo(-(0.13 + 0.098 + 0.025), 12);
    expect(p[2]).toBeCloseTo(0.16 - 0.102, 12);
  });

  it('wrist type metadata is correct', () => {
    expect(getBuiltinRobot('kestrel-c6')!.meta.sphericalWrist).toBe(false);
    expect(getBuiltinRobot('corvid-p6')!.meta.sphericalWrist).toBe(true);
    expect(getBuiltinRobot('heron-h6')!.meta.sphericalWrist).toBe(true);
    expect(supportsAnalyticIK(getBuiltinRobot('kestrel-c6')!)).toBe(false);
    expect(supportsAnalyticIK(getBuiltinRobot('corvid-p6')!)).toBe(true);
    expect(supportsAnalyticIK(getBuiltinRobot('heron-h6')!)).toBe(true);
  });

  it('home poses are within limits, non-singular, collision-free and point the tool down', () => {
    for (const r of BUILTIN_ROBOTS) {
      expect(withinLimits(r, r.home)).toBe(true);
      const a = analyzeJacobian(r, r.home);
      expect(a.singularity.near).toBe(false);
      expect(a.conditionNumber).toBeLessThan(50);
      const fk = forwardKinematics(r, r.home);
      expect(checkCollisions(r, fk, []).colliding).toBe(false);
      expect(fk.tcp[10]!).toBeCloseTo(-1, 6); // tool z axis points down
      expect(fk.tcp[14]!).toBeGreaterThan(r.gripper ? 0.05 : 0.2);
    }
  });

  it('reach estimates are plausible', () => {
    expect(getBuiltinRobot('kestrel-c6')!.meta.reach).toBeGreaterThan(0.9);
    expect(getBuiltinRobot('kestrel-c6')!.meta.reach).toBeLessThan(1.3);
    expect(getBuiltinRobot('heron-h6')!.meta.reach).toBeGreaterThan(1.6);
  });
});

describe('limits', () => {
  const r = getBuiltinRobot('corvid-p6')!;
  it('clamps, fills missing values and rejects bad lengths', () => {
    const q = clampToLimits(r, [10, -10, NaN]);
    expect(q.length).toBe(6);
    expect(q[0]).toBeCloseTo(r.joints[0]!.limits.max);
    expect(q[1]).toBeCloseTo(r.joints[1]!.limits.min);
    expect(q[2]).toBeCloseTo(r.home[2]!);
    expect(withinLimits(r, q)).toBe(true);
    expect(withinLimits(r, [0, 0])).toBe(false);
    expect(withinLimits(r, [0, 0, 0, 0, 0, 100])).toBe(false);
  });

  it('normalizeIntoLimits picks a 2π-equivalent within range', () => {
    const q = [0, 0, 0, 0, 0, 0];
    q[3] = 2 * Math.PI + 0.1; // wrist roll limited to ±170°
    const res = normalizeIntoLimits(r, q);
    expect(res.within).toBe(true);
    expect(res.q[3]).toBeCloseTo(0.1, 12);
    const bad = normalizeIntoLimits(r, [Math.PI, 0, 0, 0, 0, 0]); // waist ±165°
    expect(bad.within).toBe(false);
  });

  it('rotated base frames are respected by FK', () => {
    const model = compileDH(
      'standard',
      [{ a: 0.5, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: L }],
      {
        base: mat4RotZ(Math.PI / 2),
      },
    );
    expect(mat4Translation(tcpPose(model, [0]))[1]).toBeCloseTo(0.5, 12);
  });
});

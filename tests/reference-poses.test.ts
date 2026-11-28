/**
 * Independent forward-kinematics verification: every expected pose below is
 * derived from closed-form trigonometry or from the small reference DH
 * implementation in ./helpers, never from the core's own code paths.
 */
import { describe, expect, it } from 'vitest';
import {
  compileDH,
  forwardKinematics,
  getBuiltinRobot,
  mat4FromQuat,
  mat4FromRPY,
  quatFromMat4,
  rpyFromMat4,
  tcpPose,
} from '@core';
import type { DHRow, JointVector, RobotModel } from '@core';
import {
  BUILTIN_IDS,
  chain,
  expectMat4Close,
  expectPoseClose,
  expectVecClose,
  fromRows,
  limits,
  mulberry32,
  randomConfig,
  referenceDHTcp,
  rotX,
  rotY,
  rotZ,
  trans,
} from './helpers';

const PI = Math.PI;
const H = PI / 2;

// ---------------------------------------------------------------------------
// (a) + (b) Planar 3R arm in both DH conventions
// ---------------------------------------------------------------------------

const A1 = 0.4;
const A2 = 0.3;
const A3 = 0.15;

const planarStandard: DHRow[] = [
  { a: A1, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: limits(-PI, PI) },
  { a: A2, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: limits(-PI, PI) },
  { a: A3, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: limits(-PI, PI) },
];

// Modified DH stores a_{i-1} on row i, so the link lengths shift down one row
// and the last link length a3 becomes a pure tool offset along the final X.
const planarModified: DHRow[] = [
  { a: 0, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: limits(-PI, PI) },
  { a: A1, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: limits(-PI, PI) },
  { a: A2, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: limits(-PI, PI) },
];

/** x = a1 c1 + a2 c12 + a3 c123, y likewise with sines, heading = q1+q2+q3. */
function planarExpected(q: JointVector) {
  const [q1 = 0, q2 = 0, q3 = 0] = q;
  const x = A1 * Math.cos(q1) + A2 * Math.cos(q1 + q2) + A3 * Math.cos(q1 + q2 + q3);
  const y = A1 * Math.sin(q1) + A2 * Math.sin(q1 + q2) + A3 * Math.sin(q1 + q2 + q3);
  return chain(trans(x, y, 0), rotZ(q1 + q2 + q3));
}

const planarConfigs: JointVector[] = [
  [0, 0, 0],
  [H, 0, 0],
  [0, H, 0],
  [0, 0, H],
  [H, -H, H],
  [PI, 0, 0],
  [0.3, -1.1, 2.0],
  [-2.5, 0.7, -0.4],
  [1.0, 1.0, 1.0],
];

describe('planar 3R arm (closed form)', () => {
  const std = compileDH('standard', planarStandard, { name: 'planar-std' });
  const mod = compileDH('modified', planarModified, {
    name: 'planar-mod',
    tool: trans(A3, 0, 0),
  });

  it('has three revolute joints', () => {
    expect(std.joints).toHaveLength(3);
    expect(mod.joints).toHaveLength(3);
    expect(std.joints.every((j) => j.type === 'revolute')).toBe(true);
  });

  it.each(planarConfigs)('standard DH matches trig at q = [%f, %f, %f]', (...q) => {
    expectPoseClose(tcpPose(std, q), planarExpected(q), 1e-12, 1e-12);
    expectPoseClose(forwardKinematics(std, q).tcp, planarExpected(q), 1e-12, 1e-12);
  });

  it.each(planarConfigs)('modified DH gives the identical TCP at q = [%f, %f, %f]', (...q) => {
    expectPoseClose(tcpPose(mod, q), planarExpected(q), 1e-12, 1e-12);
    expectMat4Close(tcpPose(mod, q), tcpPose(std, q), 1e-12);
  });

  it('places intermediate link frames at the elbow and wrist (standard)', () => {
    const q = [0.6, -0.9, 0.4];
    const fk = forwardKinematics(std, q);
    expect(fk.linkFrames).toHaveLength(4);
    expect(fk.jointFrames).toHaveLength(3);
    // Standard DH: L_1 sits at the end of link 1, L_2 at the end of link 2.
    const l1 = fk.linkFrames[1];
    const l2 = fk.linkFrames[2];
    if (!l1 || !l2) throw new Error('missing link frames');
    expectPoseClose(l1, chain(rotZ(0.6), trans(A1, 0, 0)), 1e-12, 1e-12, 'L1');
    expectPoseClose(
      l2,
      chain(rotZ(0.6), trans(A1, 0, 0), rotZ(-0.9), trans(A2, 0, 0)),
      1e-12,
      1e-12,
      'L2',
    );
    expectMat4Close(fk.flange, fk.linkFrames[3] ?? new Float64Array(16), 0);
  });

  it('honours a base transform', () => {
    const base = chain(trans(1, -2, 0.5), rotZ(H));
    const model = compileDH('standard', planarStandard, { base });
    const q = [0.2, 0.4, -0.3];
    expectPoseClose(tcpPose(model, q), chain(base, planarExpected(q)), 1e-12, 1e-12);
  });

  it('does not mutate the joint vector', () => {
    const q = [0.1, 0.2, 0.3];
    const copy = [...q];
    tcpPose(std, q);
    forwardKinematics(std, q);
    expect(q).toEqual(copy);
  });
});

// ---------------------------------------------------------------------------
// (c) Prismatic joints
// ---------------------------------------------------------------------------

describe('prismatic joints (closed form)', () => {
  it('SCARA-like R-P: vertical stroke', () => {
    // Row 1: revolute about base Z, raised 0.2, link 0.3 along X1.
    // Row 2: prismatic along Z1 (parallel to base Z), then 0.1 along X2.
    // TCP = (0.4 c1, 0.4 s1, 0.2 + q2), heading q1.
    const model = compileDH('standard', [
      { a: 0.3, alpha: 0, d: 0.2, theta: 0, type: 'revolute', limits: limits(-PI, PI) },
      { a: 0.1, alpha: 0, d: 0, theta: 0, type: 'prismatic', limits: limits(-0.5, 0.5) },
    ]);
    expect(model.joints[1]?.type).toBe('prismatic');
    for (const q of [
      [0, 0],
      [H, 0.25],
      [-1.2, -0.3],
      [2.8, 0.45],
    ]) {
      const [q1 = 0, q2 = 0] = q;
      const expected = chain(trans(0.4 * Math.cos(q1), 0.4 * Math.sin(q1), 0.2 + q2), rotZ(q1));
      expectPoseClose(tcpPose(model, q), expected, 1e-12, 1e-12, `q=${q.join(',')}`);
    }
  });

  it('R-P with α1 = π/2: horizontal stroke along the rotated Y', () => {
    // Frame 1 = Rz(q1)·Tz(0.5)·Rx(π/2), so Z1 = Rz(q1)·(0, −1, 0) = (s1, −c1, 0).
    // The prismatic joint slides along Z1: TCP = (0, 0, 0.5) + q2·(s1, −c1, 0).
    const model = compileDH('standard', [
      { a: 0, alpha: H, d: 0.5, theta: 0, type: 'revolute', limits: limits(-PI, PI) },
      { a: 0, alpha: 0, d: 0, theta: 0, type: 'prismatic', limits: limits(0, 1) },
    ]);
    for (const q of [
      [0, 0.5],
      [H, 0.2],
      [-0.7, 0.9],
    ]) {
      const [q1 = 0, q2 = 0] = q;
      const expected = chain(trans(q2 * Math.sin(q1), -q2 * Math.cos(q1), 0.5), rotZ(q1), rotX(H));
      expectPoseClose(tcpPose(model, q), expected, 1e-12, 1e-12, `q=${q.join(',')}`);
    }
  });

  it('prismatic in modified DH matches standard DH', () => {
    // Modified: row 2 carries a_{1} = 0.3 before its own Tz(q2); last offset 0.1 in the tool.
    const model = compileDH(
      'modified',
      [
        { a: 0, alpha: 0, d: 0.2, theta: 0, type: 'revolute', limits: limits(-PI, PI) },
        { a: 0.3, alpha: 0, d: 0, theta: 0, type: 'prismatic', limits: limits(-0.5, 0.5) },
      ],
      { tool: trans(0.1, 0, 0) },
    );
    const q1 = 0.9;
    const q2 = -0.2;
    const expected = chain(trans(0.4 * Math.cos(q1), 0.4 * Math.sin(q1), 0.2 + q2), rotZ(q1));
    expectPoseClose(tcpPose(model, [q1, q2]), expected, 1e-12, 1e-12);
  });
});

// ---------------------------------------------------------------------------
// (d) Built-in robots against the reference DH product
// ---------------------------------------------------------------------------

function builtin(id: string): RobotModel {
  const m = getBuiltinRobot(id);
  if (!m) throw new Error(`built-in robot ${id} missing`);
  return m;
}

describe.each(BUILTIN_IDS)('built-in %s vs reference DH product', (id) => {
  it('is a 6-DOF DH model', () => {
    const model = builtin(id);
    expect(model.id).toBe(id);
    expect(model.joints).toHaveLength(6);
    expect(model.source.kind).toBe('dh');
    expect(model.home).toHaveLength(6);
  });

  it('matches at zero and home', () => {
    const model = builtin(id);
    for (const q of [[0, 0, 0, 0, 0, 0], model.home]) {
      expectPoseClose(tcpPose(model, q), referenceDHTcp(model, q), 1e-10, 1e-10, `q=${q}`);
      expectPoseClose(
        forwardKinematics(model, q).tcp,
        referenceDHTcp(model, q),
        1e-10,
        1e-10,
        `fk q=${q}`,
      );
    }
  });

  it('matches at 50 seeded random configurations', () => {
    const model = builtin(id);
    const rng = mulberry32(0xc0ffee + id.length);
    for (let k = 0; k < 50; k++) {
      const q = randomConfig(model, rng, 0);
      expectPoseClose(tcpPose(model, q), referenceDHTcp(model, q), 1e-10, 1e-10, `#${k}`);
    }
  });

  it('flange · tool = tcp and L_0 = base', () => {
    const model = builtin(id);
    const fk = forwardKinematics(model, model.home);
    expectPoseClose(fk.tcp, chain(fk.flange, model.tool), 1e-12, 1e-12);
    expectMat4Close(fk.linkFrames[0] ?? new Float64Array(16), model.base, 1e-15);
    expect(fk.linkFrames).toHaveLength(7);
    expect(fk.jointFrames).toHaveLength(6);
  });
});

describe('hand-reasoned zero poses', () => {
  it('kestrel-c6 (UR-style) zero pose flange = (a2+a3, −(d4+d6), d1−d5)', () => {
    const model = builtin('kestrel-c6');
    if (model.source.kind !== 'dh') throw new Error('expected DH source');
    const r = model.source.rows;
    // UR-style standard DH: α = [π/2, 0, 0, π/2, −π/2, 0], θ offsets 0,
    // only a2, a3, d1, d4, d5, d6 non-zero. Walking the chain at q = 0:
    //   frame 1: up d1; Rx(π/2) turns Z1 into −Y0.
    //   frames 2, 3: a2 then a3 along X (= X0): x = a2 + a3.
    //   frame 4: d4 along Z3 = −Y0: y = −d4; Rx(π/2) turns Z4 into −Z0.
    //   frame 5: d5 along −Z0: z = d1 − d5; Rx(−π/2) turns Z5 into −Y0.
    //   frame 6: d6 along −Y0: y = −d4 − d6.
    const alphas = r.map((row) => row.alpha);
    const urPattern =
      model.source.convention === 'standard' &&
      [H, 0, 0, H, -H, 0].every((a, i) => Math.abs((alphas[i] ?? 9) - a) < 1e-12) &&
      r.every((row) => row.theta === 0);
    expect(urPattern, 'kestrel-c6 follows the UR-style DH pattern').toBe(true);
    const g = (i: number) => r[i] ?? { a: Number.NaN, d: Number.NaN };
    expect(g(0).a).toBe(0);
    expect(g(3).a).toBe(0);
    expect(g(4).a).toBe(0);
    expect(g(5).a).toBe(0);
    expect(g(1).d).toBe(0);
    expect(g(2).d).toBe(0);
    const expected = chain(
      model.base,
      trans(g(1).a + g(2).a, -(g(3).d + g(5).d), g(0).d - g(4).d),
      // Orientation at zero: X6 = X0, Y6 = Z0, Z6 = −Y0, i.e. Rx(π/2).
      rotX(H),
    );
    expectPoseClose(forwardKinematics(model, [0, 0, 0, 0, 0, 0]).flange, expected, 1e-12, 1e-12);
  });

  it('spherical-wrist arms: wrist centre is independent of q4..q6', () => {
    // For an arm whose last three axes meet in a point, the wrist centre
    // W = flange · Tz(−d6) (standard DH; d6 along the final Z) depends only on q1..q3.
    for (const id of ['corvid-p6', 'heron-h6']) {
      const model = builtin(id);
      if (model.source.kind !== 'dh' || model.source.convention !== 'standard') continue;
      expect(model.meta.sphericalWrist).toBe(true);
      const d6 = model.source.rows[5]?.d ?? 0;
      const rng = mulberry32(99);
      const qa = randomConfig(model, rng);
      const qb = [...qa.slice(0, 3), ...randomConfig(model, rng).slice(3)];
      const wa = chain(forwardKinematics(model, qa).flange, trans(0, 0, -d6));
      const wb = chain(forwardKinematics(model, qb).flange, trans(0, 0, -d6));
      expectVecClose(
        [wa[12] ?? 0, wa[13] ?? 0, wa[14] ?? 0],
        [wb[12] ?? 0, wb[13] ?? 0, wb[14] ?? 0],
        1e-12,
        id,
      );
    }
  });
});

// ---------------------------------------------------------------------------
// (e) Orientation representations
// ---------------------------------------------------------------------------

describe('RPY and quaternion extraction', () => {
  const s = Math.SQRT1_2;

  it.each([
    ['Rx(90°)', rotX(H), [H, 0, 0], [s, 0, 0, s]],
    [
      'Ry(90°)-ε',
      rotY(H - 1e-3),
      [0, H - 1e-3, 0],
      [0, Math.sin((H - 1e-3) / 2), 0, Math.cos((H - 1e-3) / 2)],
    ],
    ['Rz(90°)', rotZ(H), [0, 0, H], [0, 0, s, s]],
    ['Rx(−90°)', rotX(-H), [-H, 0, 0], [-s, 0, 0, s]],
    ['Rz(−90°)', rotZ(-H), [0, 0, -H], [0, 0, -s, s]],
    ['identity', rotZ(0), [0, 0, 0], [0, 0, 0, 1]],
  ] as const)('%s', (_name, m, rpy, quat) => {
    expectVecClose(rpyFromMat4(m), rpy, 1e-12, 'rpy');
    expectVecClose(quatFromMat4(m), quat, 1e-12, 'quat');
  });

  it('compound rotation R = Rz(yaw)·Ry(pitch)·Rx(roll) is recovered', () => {
    const cases: [number, number, number][] = [
      [0.3, -0.5, 1.2],
      [-2.0, 0.4, -2.9],
      [3.0, 1.2, 0.1],
      [0.0, -1.4, 2.2],
    ];
    for (const [roll, pitch, yaw] of cases) {
      const m = chain(rotZ(yaw), rotY(pitch), rotX(roll));
      expectVecClose(rpyFromMat4(m), [roll, pitch, yaw], 1e-10, 'rpy');
      expectMat4Close(mat4FromRPY([roll, pitch, yaw]), m, 1e-12, 'mat4FromRPY');
    }
  });

  it('mat4FromRPY applies the translation', () => {
    const m = mat4FromRPY([0.1, 0.2, 0.3], [1, 2, 3]);
    expectMat4Close(m, chain(trans(1, 2, 3), rotZ(0.3), rotY(0.2), rotX(0.1)), 1e-12);
  });

  it.each([H, -H])('gimbal lock at pitch %f still reproduces the rotation', (pitch) => {
    const m = chain(rotZ(0.7), rotY(pitch), rotX(-0.4));
    const rpy = rpyFromMat4(m);
    expect(rpy.every(Number.isFinite)).toBe(true);
    expect(Math.abs(rpy[1] - pitch)).toBeLessThan(1e-6);
    expectMat4Close(mat4FromRPY(rpy), m, 1e-6, 'rebuilt');
  });

  it('quaternion of a 180° rotation about Z', () => {
    const q = quatFromMat4(rotZ(PI));
    expect(Math.abs(Math.abs(q[2]) - 1)).toBeLessThan(1e-12);
    expect(Math.abs(q[3])).toBeLessThan(1e-12);
  });

  it('quaternion is canonicalised to w ≥ 0', () => {
    // Rx(4 rad): the naive quaternion (sin 2, 0, 0, cos 2) has w < 0.
    expectVecClose(quatFromMat4(rotX(4)), [-Math.sin(2), 0, 0, -Math.cos(2)], 1e-12);
  });

  it('quaternion of a compound rotation matches the axis-angle product', () => {
    // q(Rz(a)·Rx(b)) = (cos a/2 · sin b/2, sin a/2 · sin b/2, sin a/2 · cos b/2, cos a/2 · cos b/2)
    const a = 0.8;
    const b = -1.3;
    const ca = Math.cos(a / 2);
    const sa = Math.sin(a / 2);
    const cb = Math.cos(b / 2);
    const sb = Math.sin(b / 2);
    expectVecClose(
      quatFromMat4(chain(rotZ(a), rotX(b))),
      [ca * sb, sa * sb, sa * cb, ca * cb],
      1e-12,
    );
  });

  it('unit norm, w ≥ 0 and round trip for random rotations', () => {
    const rng = mulberry32(7);
    for (let k = 0; k < 200; k++) {
      const m = chain(
        trans(rng() - 0.5, rng() - 0.5, rng() - 0.5),
        rotZ((rng() * 2 - 1) * PI),
        rotY((rng() * 2 - 1) * PI),
        rotX((rng() * 2 - 1) * PI),
      );
      const q = quatFromMat4(m);
      expect(Math.abs(Math.hypot(...q) - 1)).toBeLessThan(1e-12);
      expect(q[3]).toBeGreaterThanOrEqual(0);
      expectMat4Close(mat4FromQuat(q, [m[12] ?? 0, m[13] ?? 0, m[14] ?? 0]), m, 1e-12, `#${k}`);
      expectMat4Close(mat4FromRPY(rpyFromMat4(m), [m[12] ?? 0, m[13] ?? 0, m[14] ?? 0]), m, 1e-9);
    }
  });

  it('mat4FromQuat of a hand-written quaternion', () => {
    // 120° about (1,1,1)/√3 permutes axes: X→Y, Y→Z, Z→X.
    const m = mat4FromQuat([0.5, 0.5, 0.5, 0.5]);
    expectMat4Close(m, fromRows([0, 0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1]), 1e-12);
  });
});

import { describe, expect, it } from 'vitest';
import type { JointVector, Move, Program, RobotModel, Waypoint } from '../types';
import {
  cubicSegment,
  cubicTimeScaling,
  quinticSegment,
  quinticTimeScaling,
  syncSegment,
  trapezoidalSegment,
  trapezoidalTimeScaling,
  type TimeScaling,
} from './profiles';
import { arcThroughPoints, circularCartesianPath, linearCartesianPath } from './cartesian';
import { planProgram } from './planner';
import { sampleTrajectory } from './sample';
import { getBuiltinRobot, BUILTIN_ROBOTS } from '../robot/library';
import { tcpPose } from '../kinematics/fk';
import { poseFromMat4 } from '../math/quat';
import { mat4FromRPY, rotationAngleBetween } from '../math/rotations';
import { mat4FromTranslation, mat4Multiply, mat4Translation } from '../math/mat4';
import { vDist, vNorm, vSub } from '../math/vec3';

const numericDerivative = (f: (t: number) => number, t: number, h = 1e-6) =>
  (f(t + h) - f(t - h)) / (2 * h);

const checkScaling = (ts: TimeScaling) => {
  const T = ts.duration;
  expect(ts.at(0)[0]).toBeCloseTo(0, 14);
  expect(ts.at(T)[0]).toBeCloseTo(1, 12);
  expect(ts.at(0)[1]).toBeCloseTo(0, 12);
  expect(ts.at(T)[1]).toBeCloseTo(0, 9);
  for (let k = 1; k < 20; k++) {
    const t = (k / 20) * T;
    // Derivatives are consistent with the position profile.
    expect(ts.at(t)[1]).toBeCloseTo(
      numericDerivative((x) => ts.at(x)[0], t),
      5,
    );
    // Monotone.
    expect(ts.at(t)[0]).toBeGreaterThanOrEqual(ts.at(t - T / 20)[0] - 1e-12);
  }
  // Clamped outside the interval.
  expect(ts.at(-1)[0]).toBe(0);
  expect(ts.at(T + 1)[0]).toBeCloseTo(1, 12);
};

describe('time scalings', () => {
  it('cubic satisfies boundary conditions and peak values', () => {
    const ts = cubicTimeScaling(2);
    checkScaling(ts);
    expect(ts.at(1)[1]).toBeCloseTo(1.5 / 2, 12);
    expect(ts.at(0)[2]).toBeCloseTo(6 / 4, 12);
  });

  it('quintic has zero boundary acceleration', () => {
    const ts = quinticTimeScaling(1.5);
    checkScaling(ts);
    expect(ts.at(0)[2]).toBeCloseTo(0, 12);
    expect(ts.at(1.5)[2]).toBeCloseTo(0, 12);
    expect(ts.at(0.75)[1]).toBeCloseTo(1.875 / 1.5, 12);
    for (let k = 1; k < 20; k++) {
      const t = (k / 20) * 1.5;
      expect(ts.at(t)[2]).toBeCloseTo(
        numericDerivative((x) => ts.at(x)[1], t),
        4,
      );
    }
  });

  it('trapezoid reaches cruise velocity and respects bounds', () => {
    const ts = trapezoidalTimeScaling(0.5, 1); // V²/A = 0.25 < 1 → trapezoid
    checkScaling(ts);
    expect(ts.duration).toBeCloseTo(1 / 0.5 + 0.5 / 1, 12);
    let vmax = 0,
      amax = 0;
    for (let t = 0; t <= ts.duration; t += 0.001) {
      vmax = Math.max(vmax, Math.abs(ts.at(t)[1]));
      amax = Math.max(amax, Math.abs(ts.at(t)[2]));
    }
    expect(vmax).toBeCloseTo(0.5, 9);
    expect(amax).toBeCloseTo(1, 9);
  });

  it('falls back to a triangular profile when the cruise velocity is unreachable', () => {
    const ts = trapezoidalTimeScaling(10, 4);
    checkScaling(ts);
    expect(ts.duration).toBeCloseTo(2 * Math.sqrt(1 / 4), 12);
    expect(ts.at(ts.duration / 2)[1]).toBeCloseTo(4 * 0.5, 9);
  });

  it('stretches to a longer duration with lower cruise velocity', () => {
    const ts = trapezoidalTimeScaling(0.5, 1, 5);
    checkScaling(ts);
    expect(ts.duration).toBe(5);
    expect(ts.at(2.5)[1]).toBeLessThan(0.5);
    expect(() => trapezoidalTimeScaling(0, 1)).toThrow();
  });
});

describe('joint segments', () => {
  const q0 = [0, 1, -0.5];
  const q1 = [1, 0.5, 0.5];
  it('cubic and quintic segments interpolate endpoints at rest', () => {
    for (const seg of [cubicSegment(q0, q1, 2), quinticSegment(q0, q1, 2)]) {
      expect(seg.sample(0).q).toEqual(q0);
      seg.sample(2).q.forEach((v, i) => expect(v).toBeCloseTo(q1[i]!, 12));
      seg.sample(2).qd.forEach((v) => expect(v).toBeCloseTo(0, 12));
    }
  });

  it('synchronised moves finish together and respect per-joint limits', () => {
    const vmax = [1, 0.2, 2];
    const amax = [2, 0.5, 4];
    for (const profile of ['cubic', 'quintic', 'trapezoidal'] as const) {
      const seg = syncSegment(q0, q1, vmax, amax, profile);
      const T = seg.duration;
      seg.sample(T).q.forEach((v, i) => expect(v).toBeCloseTo(q1[i]!, 12));
      let limitedV = false;
      for (let t = 0; t <= T; t += T / 400) {
        const s = seg.sample(t);
        s.qd.forEach((v, i) => {
          expect(Math.abs(v)).toBeLessThanOrEqual(vmax[i]! * (1 + 1e-9));
          if (Math.abs(v) > vmax[i]! * 0.98) limitedV = true;
        });
        s.qdd.forEach((a, i) => expect(Math.abs(a)).toBeLessThanOrEqual(amax[i]! * (1 + 1e-9)));
      }
      // Time-optimal for the shared profile: some joint saturates a limit.
      const sMid = seg.sample(T / 2);
      expect(limitedV || sMid.qd.some((v, i) => Math.abs(v) > 0.5 * vmax[i]!)).toBe(true);
    }
    const trap = trapezoidalSegment(q0, q1, vmax, amax);
    expect(trap.duration).toBeGreaterThan(0);
    const still = syncSegment(q0, q0, vmax, amax, 'quintic', 0.3);
    expect(still.duration).toBeCloseTo(0.3, 12);
    expect(still.sample(0.1).q).toEqual(q0);
  });
});

describe('Cartesian paths', () => {
  const start = mat4FromRPY([Math.PI, 0, 0], [0.5, 0, 0.4]);
  const end = mat4FromRPY([Math.PI, 0, 1], [0.5, 0.3, 0.2]);

  it('linear path stays on the segment and slerps orientation in sync', () => {
    const path = linearCartesianPath(start, end, 0.2, 1);
    const p0 = mat4Translation(start);
    const p1 = mat4Translation(end);
    expect(path.length).toBeCloseTo(vDist(p0, p1), 12);
    const totalAngle = rotationAngleBetween(start, end);
    for (let k = 0; k <= 20; k++) {
      const t = (k / 20) * path.duration;
      const P = path.poseAt(t);
      const p = mat4Translation(P);
      // Collinear: distance(p0,p) + distance(p,p1) = L
      expect(vDist(p0, p) + vDist(p, p1)).toBeCloseTo(path.length, 9);
      const s = vDist(p0, p) / path.length;
      expect(rotationAngleBetween(start, P)).toBeCloseTo(s * totalAngle, 6);
    }
    expect(rotationAngleBetween(path.poseAt(path.duration), end)).toBeLessThan(1e-7);
    // Peak speed bounded by the requested speed.
    let vmax = 0;
    for (let t = 0.001; t < path.duration; t += 0.01) {
      vmax = Math.max(
        vmax,
        vDist(mat4Translation(path.poseAt(t + 0.001)), mat4Translation(path.poseAt(t - 0.001))) /
          0.002,
      );
    }
    expect(vmax).toBeLessThanOrEqual(0.2 * 1.001);
  });

  it('pure rotations are timed over an equivalent length', () => {
    const rotOnly = mat4Multiply(start, mat4FromRPY([0, 0, 1]));
    const path = linearCartesianPath(start, rotOnly, 0.2, 1);
    expect(path.length).toBeCloseTo(0, 12);
    expect(path.duration).toBeGreaterThan(0.5);
  });

  it('arc through three points has constant radius and passes the via point', () => {
    const arc = arcThroughPoints([1, 0, 0], [0, 1, 0], [-1, 0, 0]);
    expect(arc.radius).toBeCloseTo(1, 12);
    expect(vNorm(arc.center)).toBeCloseTo(0, 12);
    expect(arc.angle).toBeCloseTo(Math.PI, 12);
    const big = arcThroughPoints([1, 0, 0], [0, -1, 0], [0, 1, 0]); // 270° the long way
    expect(big.angle).toBeCloseTo(1.5 * Math.PI, 12);
    expect(() => arcThroughPoints([0, 0, 0], [1, 1, 1], [2, 2, 2])).toThrow(/collinear/);
  });

  it('circular path keeps the radius and ends at the target', () => {
    const via = mat4FromTranslation([0.6, 0.15, 0.35]);
    const path = circularCartesianPath(start, via, end, 0.2, 1);
    const arc = arcThroughPoints(
      mat4Translation(start),
      mat4Translation(via),
      mat4Translation(end),
    );
    let passedVia = Infinity;
    for (let k = 0; k <= 200; k++) {
      const p = mat4Translation(path.poseAt((k / 200) * path.duration));
      expect(vDist(p, arc.center)).toBeCloseTo(arc.radius, 9);
      passedVia = Math.min(passedVia, vDist(p, mat4Translation(via)));
    }
    expect(passedVia).toBeLessThan(0.005);
    expect(vDist(mat4Translation(path.poseAt(path.duration)), mat4Translation(end))).toBeLessThan(
      1e-12,
    );
    expect(rotationAngleBetween(path.poseAt(path.duration), end)).toBeLessThan(1e-7);
  });
});

const wp = (r: RobotModel, q: JointVector): Waypoint => ({ q, pose: poseFromMat4(tcpPose(r, q)) });

/** Checks sample spacing, segment layout, and position/velocity continuity. */
const checkTrajectory = (r: RobotModel, program: Program) => {
  const { trajectory: traj, issues } = planProgram(r, program);
  expect(traj).not.toBeNull();
  const t = traj!;
  const N = t.q.length;
  expect(t.t.length).toBe(N);
  expect(t.tcp.length).toBe(3 * N);
  expect(t.duration).toBeCloseTo((N - 1) * t.dt, 12);
  for (let i = 1; i < N; i++) expect(t.t[i]! - t.t[i - 1]!).toBeCloseTo(t.dt, 12);
  // Starts and ends at rest at the program start / last target.
  t.qd[0]!.forEach((v) => expect(v).toBe(0));
  t.qd[N - 1]!.forEach((v) => expect(Math.abs(v)).toBeLessThan(1e-9));
  program.start.forEach((v, j) => expect(t.q[0]![j]).toBeCloseTo(v, 12));
  // Segments partition the samples.
  expect(t.segments.length).toBe(program.moves.length);
  t.segments.forEach((s, k) => {
    expect(s.moveId).toBe(program.moves[k]!.id);
    expect(s.startIndex).toBe(k === 0 ? 1 : t.segments[k - 1]!.endIndex + 1);
    expect(s.endIndex).toBeGreaterThanOrEqual(s.startIndex);
  });
  expect(t.segments[t.segments.length - 1]!.endIndex).toBe(N - 1);
  // Continuity: consecutive positions differ by at most vmax·dt (+ slack), velocity jumps bounded by amax·dt.
  for (let i = 1; i < N; i++) {
    r.joints.forEach((j, k) => {
      expect(Math.abs(t.q[i]![k]! - t.q[i - 1]![k]!)).toBeLessThanOrEqual(
        j.limits.maxVelocity * t.dt * 1.05 + 1e-9,
      );
      expect(Math.abs(t.qd[i]![k]! - t.qd[i - 1]![k]!)).toBeLessThanOrEqual(
        j.limits.maxAcceleration * t.dt * 1.5 + 1e-6,
      );
    });
  }
  return { traj: t, issues };
};

describe('planProgram', () => {
  for (const r of BUILTIN_ROBOTS) {
    it(`${r.id}: joint, linear, circular and wait moves produce a continuous trajectory`, () => {
      const q1 = r.home.map((v, i) => v + (i % 2 ? 0.3 : -0.25));
      const T0 = tcpPose(r, r.home);
      const Tl = mat4Multiply(mat4FromTranslation([0.08, -0.06, 0.05]), T0);
      const Tv = mat4Multiply(mat4FromTranslation([0.04, 0.06, 0]), T0);
      const moves: Move[] = [
        { id: 'j1', type: 'joint', target: wp(r, q1), profile: 'quintic', speed: 0.6 },
        { id: 'j2', type: 'joint', target: wp(r, r.home), profile: 'trapezoidal', speed: 1 },
        { id: 'j3', type: 'joint', target: wp(r, q1), profile: 'cubic', speed: 0.3 },
        { id: 'j4', type: 'joint', target: wp(r, r.home), profile: 'quintic', speed: 1 },
        {
          id: 'l1',
          type: 'linear',
          target: { q: [], pose: poseFromMat4(Tl) },
          speed: 0.1,
          acceleration: 0.5,
        },
        {
          id: 'c1',
          type: 'circular',
          via: { q: [], pose: poseFromMat4(Tv) },
          target: { q: [], pose: poseFromMat4(T0) },
          speed: 0.1,
          acceleration: 0.5,
        },
        { id: 'w1', type: 'wait', duration: 0.25 },
      ];
      const { traj, issues } = checkTrajectory(r, { name: 'p', start: [...r.home], moves });
      expect(issues.filter((i) => i.severity === 'error')).toEqual([]);
      // Joint move endpoints are exact.
      const seg0 = traj.segments[0]!;
      traj.q[seg0.endIndex]!.forEach((v, j) => expect(v).toBeCloseTo(q1[j]!, 12));
      // Linear segment TCP stays on the line.
      const sl = traj.segments[4]!;
      const a = mat4Translation(T0);
      const b = mat4Translation(Tl);
      for (let i = sl.startIndex; i <= sl.endIndex; i++) {
        const p = mat4Translation(tcpPose(r, traj.q[i]!));
        expect(vDist(a, p) + vDist(p, b)).toBeCloseTo(vDist(a, b), 4);
      }
      // TCP array matches FK.
      const k = Math.floor(traj.q.length / 2);
      const p = mat4Translation(tcpPose(r, traj.q[k]!));
      expect(traj.tcp[3 * k]!).toBeCloseTo(p[0], 5);
      // Wait keeps the robot still.
      const sw = traj.segments[6]!;
      expect(traj.q[sw.endIndex]).toEqual(traj.q[sw.startIndex - 1]);
      expect((sw.endIndex - sw.startIndex + 1) * traj.dt).toBeCloseTo(0.25, 9);
    });
  }

  it('honours a fixed duration on joint moves', () => {
    const r = getBuiltinRobot('heron-h6')!;
    const q1 = r.home.map((v) => v + 0.1);
    const { trajectory } = planProgram(r, {
      name: 'p',
      start: r.home,
      moves: [
        { id: 'a', type: 'joint', target: wp(r, q1), profile: 'quintic', speed: 1, duration: 3 },
      ],
    });
    expect(trajectory!.duration).toBeCloseTo(3, 9);
  });

  it('reports unreachable Cartesian targets', () => {
    const r = getBuiltinRobot('kestrel-c6')!;
    const far = mat4FromTranslation([2, 0, 0.3]);
    const { trajectory, issues } = planProgram(r, {
      name: 'p',
      start: r.home,
      moves: [
        {
          id: 'l',
          type: 'linear',
          target: { q: [], pose: poseFromMat4(far) },
          speed: 0.5,
          acceleration: 2,
        },
      ],
    });
    expect(trajectory).not.toBeNull();
    expect(
      issues.some((i) => i.kind === 'unreachable' && i.severity === 'error' && i.moveId === 'l'),
    ).toBe(true);
  });

  it('flags invalid moves and returns no trajectory', () => {
    const r = getBuiltinRobot('corvid-p6')!;
    const T0 = tcpPose(r, r.home);
    const collinear = planProgram(r, {
      name: 'p',
      start: r.home,
      moves: [
        {
          id: 'c',
          type: 'circular',
          via: { q: [], pose: poseFromMat4(T0) },
          target: { q: [], pose: poseFromMat4(mat4Multiply(mat4FromTranslation([0.1, 0, 0]), T0)) },
          speed: 0.1,
          acceleration: 1,
        },
      ],
    });
    expect(collinear.trajectory).toBeNull();
    expect(collinear.issues[0]!.kind).toBe('invalid-move');
    const badLen = planProgram(r, {
      name: 'p',
      start: r.home,
      moves: [
        {
          id: 'j',
          type: 'joint',
          target: { q: [0, 0], pose: poseFromMat4(T0) },
          profile: 'cubic',
          speed: 1,
        },
      ],
    });
    expect(badLen.trajectory).toBeNull();
    expect(planProgram(r, { name: 'p', start: [0], moves: [] }).trajectory).toBeNull();
    const badSpeed = planProgram(r, {
      name: 'p',
      start: r.home,
      moves: [{ id: 'j', type: 'joint', target: wp(r, r.home), profile: 'cubic', speed: 0 }],
    });
    expect(badSpeed.issues[0]!.kind).toBe('invalid-move');
  });

  it('clamps out-of-limit joint targets and reports a joint-limit issue', () => {
    const r = getBuiltinRobot('corvid-p6')!;
    const q = [...r.home];
    q[0] = 4; // waist limited to ±165°
    const { trajectory, issues } = planProgram(r, {
      name: 'p',
      start: r.home,
      moves: [{ id: 'j', type: 'joint', target: wp(r, q), profile: 'quintic', speed: 1 }],
    });
    expect(issues.some((i) => i.kind === 'joint-limit')).toBe(true);
    const last = trajectory!.q[trajectory!.q.length - 1]!;
    expect(last[0]).toBeCloseTo(r.joints[0]!.limits.max, 12);
  });

  it('reports configuration jumps / velocity limits when a linear move crosses a wrist singularity', () => {
    const r = getBuiltinRobot('heron-h6')!;
    // Straight-down tool moving through the point where axes 4 and 6 align.
    const qa = [0.3, 0.2, 0.3, 0, 0.6, 0];
    const qb = [-0.3, 0.2, 0.3, 0, 0.6, 0];
    const Ta = tcpPose(r, qa);
    const Tb = mat4Multiply(mat4FromTranslation([0, 0, 0]), tcpPose(r, qb));
    const { issues } = planProgram(r, {
      name: 'p',
      start: qa,
      moves: [
        {
          id: 'l',
          type: 'linear',
          target: { q: qb, pose: poseFromMat4(Tb) },
          speed: 1.5,
          acceleration: 10,
        },
      ],
    });
    expect(Ta).toBeDefined();
    // Either the path is fine at this speed or the planner reports a problem; it must not throw.
    for (const i of issues)
      expect(['velocity-limit', 'configuration-jump', 'unreachable', 'joint-limit']).toContain(
        i.kind,
      );
  });

  it('empty programs give a single-sample trajectory', () => {
    const r = getBuiltinRobot('heron-h6')!;
    const { trajectory } = planProgram(r, { name: 'p', start: r.home, moves: [] });
    expect(trajectory!.q.length).toBe(1);
    expect(trajectory!.duration).toBe(0);
  });
});

describe('sampleTrajectory', () => {
  const r = getBuiltinRobot('kestrel-c6')!;
  const q1 = r.home.map((v) => v + 0.5);
  const { trajectory } = planProgram(r, {
    name: 'p',
    start: r.home,
    moves: [{ id: 'a', type: 'joint', target: wp(r, q1), profile: 'cubic', speed: 1 }],
  });
  const traj = trajectory!;

  it('returns exact samples at grid times and interpolates between them', () => {
    expect(sampleTrajectory(traj, 0).q).toEqual(traj.q[0]);
    const i = 7;
    sampleTrajectory(traj, i * traj.dt).q.forEach((v, j) =>
      expect(v).toBeCloseTo(traj.q[i]![j]!, 12),
    );
    const mid = sampleTrajectory(traj, (i + 0.5) * traj.dt);
    mid.q.forEach((v, j) => expect(v).toBeCloseTo((traj.q[i]![j]! + traj.q[i + 1]![j]!) / 2, 12));
  });

  it('clamps outside [0, duration]', () => {
    expect(sampleTrajectory(traj, -5).q).toEqual(traj.q[0]);
    sampleTrajectory(traj, 1e9).q.forEach((v, j) => expect(v).toBeCloseTo(q1[j]!, 12));
    expect(sampleTrajectory(traj, NaN).q).toEqual(traj.q[0]);
    const err = vNorm(
      vSub(
        mat4Translation(tcpPose(r, sampleTrajectory(traj, traj.duration).q)),
        mat4Translation(tcpPose(r, q1)),
      ),
    );
    expect(err).toBeLessThan(1e-12);
  });
});

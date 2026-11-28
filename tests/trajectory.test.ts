/**
 * Continuity and geometric checks for planned programs mixing joint,
 * linear, circular and wait moves.
 */
import { describe, expect, it } from 'vitest';
import {
  getBuiltinRobot,
  planProgram,
  poseFromMat4,
  sampleTrajectory,
  solveIK,
  tcpPose,
} from '@core';
import type {
  JointMove,
  JointVector,
  Move,
  Program,
  RobotModel,
  Trajectory,
  Vec3,
  Waypoint,
} from '@core';
import {
  BUILTIN_IDS,
  distance,
  expectPoseClose,
  mulberry32,
  position,
  randomWellConditioned,
  rotationDistance,
} from './helpers';

function builtin(id: string): RobotModel {
  const m = getBuiltinRobot(id);
  if (!m) throw new Error(`built-in robot ${id} missing`);
  return m;
}

function waypointAt(model: RobotModel, q: JointVector): Waypoint {
  return { q: [...q], pose: poseFromMat4(tcpPose(model, q)) };
}

/** Waypoint whose TCP is the TCP of `from` translated by `offset` in the base frame. */
function shiftedWaypoint(model: RobotModel, from: JointVector, offset: Vec3): Waypoint {
  const target = tcpPose(model, from);
  const shifted = new Float64Array(target);
  shifted[12] = (target[12] ?? 0) + offset[0];
  shifted[13] = (target[13] ?? 0) + offset[1];
  shifted[14] = (target[14] ?? 0) + offset[2];
  const res = solveIK(model, shifted, from);
  if (!res.success) throw new Error(`test setup: shifted waypoint unreachable for ${model.id}`);
  return { q: res.q, pose: poseFromMat4(shifted) };
}

function offsetConfig(model: RobotModel, q: JointVector, delta: number[]): JointVector {
  return q.map((v, i) => {
    const j = model.joints[i];
    const x = v + (delta[i] ?? 0);
    if (!j) return x;
    const m = 0.05 * (j.limits.max - j.limits.min);
    return Math.min(j.limits.max - m, Math.max(j.limits.min + m, x));
  });
}

interface Fixture {
  model: RobotModel;
  program: Program;
  traj: Trajectory;
  circleCentre: Vec3;
  circleRadius: number;
}

function buildFixture(id: string): Fixture {
  const model = builtin(id);
  const rng = mulberry32(90210 + id.length);
  const q0 = randomWellConditioned(model, rng, 0.08, 0.2);
  const qA = offsetConfig(model, q0, [0.3, -0.2, 0.25, 0.4, -0.3, 0.5]);
  const qB = offsetConfig(model, qA, [-0.2, 0.15, -0.1, -0.5, 0.2, -0.6]);
  const qC = offsetConfig(model, qB, [0.1, 0.1, -0.15, 0.2, 0.1, 0.3]);
  const lin = shiftedWaypoint(model, qC, [0.05, -0.04, 0.03]);
  // Circle through S, S + (r, r, 0), S + (2r, 0, 0): centre S + (r, 0, 0), radius r.
  const r = 0.03;
  const via = shiftedWaypoint(model, lin.q, [r, r, 0]);
  const end = shiftedWaypoint(model, lin.q, [2 * r, 0, 0]);
  const S = position(tcpPose(model, lin.q));
  const moves: Move[] = [
    { id: 'm-cubic', type: 'joint', target: waypointAt(model, qA), profile: 'cubic', speed: 0.8 },
    {
      id: 'm-quintic',
      type: 'joint',
      target: waypointAt(model, qB),
      profile: 'quintic',
      speed: 0.6,
    },
    {
      id: 'm-trap',
      type: 'joint',
      target: waypointAt(model, qC),
      profile: 'trapezoidal',
      speed: 0.5,
    },
    { id: 'm-wait', type: 'wait', duration: 0.25 },
    { id: 'm-lin', type: 'linear', target: lin, speed: 0.1, acceleration: 0.5 },
    { id: 'm-circ', type: 'circular', via, target: end, speed: 0.08, acceleration: 0.4 },
    {
      id: 'm-back',
      type: 'joint',
      target: waypointAt(model, q0),
      profile: 'quintic',
      speed: 1,
      duration: 6,
    },
  ];
  const program: Program = { name: `test-${id}`, start: q0, moves };
  const plan = planProgram(model, program, { dt: 0.01 });
  const errors = plan.issues.filter((i) => i.severity === 'error');
  expect(errors, JSON.stringify(errors)).toEqual([]);
  if (!plan.trajectory) throw new Error(`no trajectory: ${JSON.stringify(plan.issues)}`);
  return {
    model,
    program,
    traj: plan.trajectory,
    circleCentre: [S[0] + r, S[1], S[2]],
    circleRadius: r,
  };
}

const fixtures = new Map<string, Fixture>();
function fixture(id: string): Fixture {
  let f = fixtures.get(id);
  if (!f) {
    f = buildFixture(id);
    fixtures.set(id, f);
  }
  return f;
}

function row(rows: JointVector[], i: number): JointVector {
  const r = rows[i];
  if (!r) throw new Error(`missing row ${i}`);
  return r;
}

/**
 * Index of the sample holding a move's initial state. Segments may either
 * share their first sample with the previous segment's last one or start on
 * the following sample; in both cases the move begins from the previous
 * segment's final state (or from sample 0 for the first move).
 */
function moveStart(traj: Trajectory, k: number): number {
  if (k === 0) return 0;
  const prev = traj.segments[k - 1];
  if (!prev) throw new Error('segment missing');
  return prev.endIndex;
}

describe.each(BUILTIN_IDS)('%s mixed program', (id) => {
  it('is uniformly sampled with monotonic time', () => {
    const { traj } = fixture(id);
    const N = traj.t.length;
    expect(N).toBeGreaterThan(10);
    expect(traj.dt).toBe(0.01);
    expect(traj.q).toHaveLength(N);
    expect(traj.qd).toHaveLength(N);
    expect(traj.qdd).toHaveLength(N);
    expect(traj.tcp).toHaveLength(3 * N);
    expect(traj.t[0]).toBe(0);
    for (let i = 1; i < N; i++) {
      expect(Math.abs((traj.t[i] ?? 0) - i * traj.dt), `t[${i}]`).toBeLessThan(1e-9);
    }
    expect(Math.abs(traj.duration - (traj.t[N - 1] ?? 0))).toBeLessThan(1e-9);
  });

  it('starts at program.start and segments tile the trajectory in order', () => {
    const { traj, program } = fixture(id);
    row(traj.q, 0).forEach((v, j) => expect(v).toBeCloseTo(program.start[j] ?? NaN, 12));
    expect(traj.segments.map((s) => s.moveId)).toEqual(program.moves.map((m) => m.id));
    // Sample 0 holds the program start; the first segment may include it or begin at sample 1.
    expect([0, 1]).toContain(traj.segments[0]?.startIndex);
    expect(traj.segments[traj.segments.length - 1]?.endIndex).toBe(traj.t.length - 1);
    for (let k = 1; k < traj.segments.length; k++) {
      const prev = traj.segments[k - 1];
      const cur = traj.segments[k];
      if (!prev || !cur) throw new Error('segment missing');
      expect([prev.endIndex, prev.endIndex + 1]).toContain(cur.startIndex);
      expect(cur.endIndex).toBeGreaterThan(cur.startIndex);
    }
  });

  it('ends every segment at its waypoint', () => {
    const { traj, program, model } = fixture(id);
    program.moves.forEach((m, k) => {
      const seg = traj.segments[k];
      if (!seg) throw new Error('segment missing');
      const s0 = moveStart(traj, k);
      const qEnd = row(traj.q, seg.endIndex);
      if (m.type === 'joint') {
        qEnd.forEach((v, j) =>
          expect(Math.abs(v - (m.target.q[j] ?? NaN)), `${m.id} j${j}`).toBeLessThan(1e-6),
        );
      } else if (m.type === 'linear' || m.type === 'circular') {
        const target = tcpPose(model, m.target.q);
        expectPoseClose(tcpPose(model, qEnd), target, 1e-4, 1e-3, m.id);
      } else {
        const qStart = row(traj.q, s0);
        qEnd.forEach((v, j) => expect(v).toBeCloseTo(qStart[j] ?? NaN, 12));
      }
    });
  });

  it('TCP samples match FK of the joint samples', () => {
    const { traj, model } = fixture(id);
    for (let i = 0; i < traj.t.length; i += 7) {
      const p = position(tcpPose(model, row(traj.q, i)));
      const s: Vec3 = [
        traj.tcp[3 * i] ?? NaN,
        traj.tcp[3 * i + 1] ?? NaN,
        traj.tcp[3 * i + 2] ?? NaN,
      ];
      expect(distance(p, s)).toBeLessThan(1e-5);
    }
  });

  it('has no position jumps', () => {
    const { traj, model } = fixture(id);
    const dof = model.joints.length;
    const maxQd = new Array<number>(dof).fill(0);
    traj.qd.forEach((r) => r.forEach((v, j) => (maxQd[j] = Math.max(maxQd[j] ?? 0, Math.abs(v)))));
    for (let i = 1; i < traj.t.length; i++) {
      const a = row(traj.q, i - 1);
      const b = row(traj.q, i);
      for (let j = 0; j < dof; j++) {
        const step = Math.abs((b[j] ?? 0) - (a[j] ?? 0));
        expect(step, `sample ${i} joint ${j}`).toBeLessThanOrEqual(
          (maxQd[j] ?? 0) * traj.dt * 1.05 + 1e-6,
        );
      }
    }
  });

  it('joint moves: continuous velocity, zero boundary velocity, limits respected', () => {
    const { traj, program, model } = fixture(id);
    program.moves.forEach((m, k) => {
      if (m.type !== 'joint') return;
      const seg = traj.segments[k];
      if (!seg) throw new Error('segment missing');
      const s0 = moveStart(traj, k);
      const jm: JointMove = m;
      const dof = model.joints.length;
      const maxQdd = new Array<number>(dof).fill(0);
      for (let i = s0; i <= seg.endIndex; i++) {
        row(traj.qdd, i).forEach((v, j) => (maxQdd[j] = Math.max(maxQdd[j] ?? 0, Math.abs(v))));
      }
      for (let i = s0; i <= seg.endIndex; i++) {
        const qd = row(traj.qd, i);
        qd.forEach((v, j) => {
          const lim = (model.joints[j]?.limits.maxVelocity ?? 0) * jm.speed;
          expect(Math.abs(v), `${m.id} sample ${i} joint ${j} |qd|`).toBeLessThanOrEqual(
            lim * (1 + 1e-6) + 1e-9,
          );
        });
        if (i > s0) {
          const prev = row(traj.qd, i - 1);
          qd.forEach((v, j) => {
            const jump = Math.abs(v - (prev[j] ?? 0));
            expect(jump, `${m.id} sample ${i} joint ${j} Δqd`).toBeLessThanOrEqual(
              (maxQdd[j] ?? 0) * traj.dt * 1.01 + 1e-9,
            );
          });
        }
      }
      row(traj.qd, s0).forEach((v) => expect(Math.abs(v), `${m.id} start qd`).toBeLessThan(1e-9));
      row(traj.qd, seg.endIndex).forEach((v) =>
        expect(Math.abs(v), `${m.id} end qd`).toBeLessThan(1e-6),
      );
      if (jm.profile === 'quintic') {
        // The boundary sample s0 carries the previous move's final acceleration,
        // so check the first sample of this move instead. With q̈(0) = 0 a
        // quintic gives |q̈(dt)| ≈ 60·Δ·dt/T³ ≈ 10.4·(dt/T)·max|q̈|; any non-zero
        // initial acceleration would show up as a value near max|q̈|.
        const T = (seg.endIndex - s0) * traj.dt;
        const first = row(traj.qdd, s0 + 1);
        first.forEach((v, j) => {
          let peak = 0;
          for (let i = s0 + 1; i <= seg.endIndex; i++) {
            peak = Math.max(peak, Math.abs(row(traj.qdd, i)[j] ?? 0));
          }
          expect(Math.abs(v), `${m.id} joint ${j} start qdd`).toBeLessThanOrEqual(
            12 * (traj.dt / T) * peak + 1e-9,
          );
        });
        row(traj.qdd, seg.endIndex).forEach((v) =>
          expect(Math.abs(v), `${m.id} end qdd`).toBeLessThan(1e-4),
        );
      }
      if (jm.duration !== undefined) {
        const segDuration = (seg.endIndex - s0) * traj.dt;
        expect(segDuration).toBeGreaterThanOrEqual(jm.duration - 1.5 * traj.dt);
        expect(segDuration).toBeLessThanOrEqual(jm.duration + 1.5 * traj.dt);
      }
    });
  });

  it('wait move holds still', () => {
    const { traj, program } = fixture(id);
    const k = program.moves.findIndex((m) => m.type === 'wait');
    const seg = traj.segments[k];
    if (!seg) throw new Error('segment missing');
    const s0 = moveStart(traj, k);
    const q0 = row(traj.q, s0);
    for (let i = s0; i <= seg.endIndex; i++) {
      row(traj.q, i).forEach((v, j) => expect(Math.abs(v - (q0[j] ?? 0))).toBeLessThan(1e-12));
      if (i > s0 && i < seg.endIndex)
        row(traj.qd, i).forEach((v) => expect(Math.abs(v)).toBeLessThan(1e-9));
    }
    expect((seg.endIndex - s0) * traj.dt).toBeCloseTo(0.25, 1);
  });

  it('linear move keeps the TCP on the straight line with constant orientation', () => {
    const { traj, program, model } = fixture(id);
    const k = program.moves.findIndex((m) => m.type === 'linear');
    const seg = traj.segments[k];
    if (!seg) throw new Error('segment missing');
    const s0 = moveStart(traj, k);
    const T0 = tcpPose(model, row(traj.q, s0));
    const a = position(T0);
    const b = position(tcpPose(model, row(traj.q, seg.endIndex)));
    const ab: Vec3 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    const len = Math.hypot(...ab);
    expect(len).toBeGreaterThan(0.05);
    let lastS = -Infinity;
    for (let i = s0; i <= seg.endIndex; i++) {
      const T = tcpPose(model, row(traj.q, i));
      const p = position(T);
      const ap: Vec3 = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
      const s = (ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / len;
      const perp = Math.sqrt(Math.max(0, ap[0] ** 2 + ap[1] ** 2 + ap[2] ** 2 - s * s));
      expect(perp, `sample ${i} off-line`).toBeLessThan(1e-4);
      expect(s).toBeGreaterThanOrEqual(lastS - 1e-6);
      expect(s).toBeLessThanOrEqual(len + 1e-4);
      lastS = s;
      expect(rotationDistance(T, T0), `sample ${i} orientation`).toBeLessThan(1e-3);
    }
    // Cartesian speed never exceeds the programmed speed (finite differences of FK).
    for (let i = s0 + 1; i <= seg.endIndex; i++) {
      const p1 = position(tcpPose(model, row(traj.q, i - 1)));
      const p2 = position(tcpPose(model, row(traj.q, i)));
      expect(distance(p1, p2) / traj.dt).toBeLessThanOrEqual(0.1 * 1.05 + 1e-3);
    }
  });

  it('circular move keeps constant radius about the centre and stays in-plane', () => {
    const { traj, program, model, circleCentre, circleRadius } = fixture(id);
    const k = program.moves.findIndex((m) => m.type === 'circular');
    const seg = traj.segments[k];
    if (!seg) throw new Error('segment missing');
    const s0 = moveStart(traj, k);
    let passedVia = false;
    for (let i = s0; i <= seg.endIndex; i++) {
      const p = position(tcpPose(model, row(traj.q, i)));
      expect(Math.abs(distance(p, circleCentre) - circleRadius), `sample ${i} radius`).toBeLessThan(
        1e-4,
      );
      expect(Math.abs(p[2] - circleCentre[2]), `sample ${i} plane`).toBeLessThan(1e-4);
      // The arc passes through the via point (y = centre.y + r), not the other way round.
      if (p[1] - circleCentre[1] > circleRadius - 1e-3) passedVia = true;
      expect(p[1] - circleCentre[1]).toBeGreaterThan(-1e-4);
    }
    expect(passedVia).toBe(true);
  });

  it('sampleTrajectory reproduces samples and interpolates linearly', () => {
    const { traj } = fixture(id);
    const N = traj.t.length;
    const first = sampleTrajectory(traj, 0);
    first.q.forEach((v, j) => expect(v).toBeCloseTo(row(traj.q, 0)[j] ?? NaN, 12));
    const last = sampleTrajectory(traj, traj.duration);
    last.q.forEach((v, j) => expect(v).toBeCloseTo(row(traj.q, N - 1)[j] ?? NaN, 12));
    const before = sampleTrajectory(traj, -1);
    before.q.forEach((v, j) => expect(v).toBeCloseTo(row(traj.q, 0)[j] ?? NaN, 12));
    const after = sampleTrajectory(traj, traj.duration + 5);
    after.q.forEach((v, j) => expect(v).toBeCloseTo(row(traj.q, N - 1)[j] ?? NaN, 12));
    for (const i of [1, Math.floor(N / 3), Math.floor(N / 2), N - 2]) {
      const exact = sampleTrajectory(traj, traj.t[i] ?? 0);
      exact.q.forEach((v, j) => expect(v).toBeCloseTo(row(traj.q, i)[j] ?? NaN, 10));
      exact.qd.forEach((v, j) => expect(v).toBeCloseTo(row(traj.qd, i)[j] ?? NaN, 10));
      const mid = sampleTrajectory(traj, ((traj.t[i] ?? 0) + (traj.t[i + 1] ?? 0)) / 2);
      mid.q.forEach((v, j) =>
        expect(v).toBeCloseTo(((row(traj.q, i)[j] ?? 0) + (row(traj.q, i + 1)[j] ?? 0)) / 2, 10),
      );
      mid.qdd.forEach((v, j) =>
        expect(v).toBeCloseTo(
          ((row(traj.qdd, i)[j] ?? 0) + (row(traj.qdd, i + 1)[j] ?? 0)) / 2,
          10,
        ),
      );
    }
  });
});

describe('planner edge cases', () => {
  it('unreachable linear target yields a PlanIssue instead of throwing', () => {
    const model = builtin('corvid-p6');
    const q0 = model.home;
    const far = tcpPose(model, q0);
    const shifted = new Float64Array(far);
    shifted[12] = (far[12] ?? 0) + 5;
    const program: Program = {
      name: 'unreachable',
      start: q0,
      moves: [
        {
          id: 'too-far',
          type: 'linear',
          target: { q: [...q0], pose: poseFromMat4(shifted) },
          speed: 0.2,
          acceleration: 1,
        },
      ],
    };
    const plan = planProgram(model, program);
    const issue = plan.issues.find((i) => i.moveId === 'too-far');
    expect(issue).toBeDefined();
    expect(issue?.kind).toBe('unreachable');
    expect(typeof issue?.message).toBe('string');
  });

  it('empty program yields a single-sample (or empty) trajectory at the start', () => {
    const model = builtin('kestrel-c6');
    const plan = planProgram(model, { name: 'empty', start: model.home, moves: [] });
    if (plan.trajectory) {
      expect(plan.trajectory.segments).toEqual([]);
      const q = plan.trajectory.q[0];
      if (q) q.forEach((v, j) => expect(v).toBeCloseTo(model.home[j] ?? NaN, 12));
    }
    expect(plan.issues.filter((i) => i.severity === 'error')).toEqual([]);
  });

  it('single-joint trapezoidal move at full speed is time-optimal-ish and reaches the limit velocity', () => {
    const model = builtin('heron-h6');
    const q0 = [...model.home];
    const q1 = [...q0];
    q1[0] = (q1[0] ?? 0) + 1.5;
    const plan = planProgram(model, {
      name: 'trap',
      start: q0,
      moves: [
        { id: 't', type: 'joint', target: waypointAt(model, q1), profile: 'trapezoidal', speed: 1 },
      ],
    });
    const traj = plan.trajectory;
    if (!traj) throw new Error('no trajectory');
    const lim = model.joints[0]?.limits;
    if (!lim) throw new Error('missing joint');
    const peak = Math.max(...traj.qd.map((r) => Math.abs(r[0] ?? 0)));
    expect(peak).toBeLessThanOrEqual(lim.maxVelocity * (1 + 1e-6));
    // Minimum time for distance D with limits v, a: D/v + v/a when D ≥ v²/a, else 2√(D/a).
    const D = 1.5;
    const v = lim.maxVelocity;
    const a = lim.maxAcceleration;
    const tMin = D >= (v * v) / a ? D / v + v / a : 2 * Math.sqrt(D / a);
    expect(traj.duration).toBeGreaterThanOrEqual(tMin - 2 * traj.dt);
    expect(traj.duration).toBeLessThanOrEqual(tMin * 1.05 + 2 * traj.dt);
    // Other joints stay put.
    traj.q.forEach((r) =>
      r.slice(1).forEach((x, j) => expect(x).toBeCloseTo(q0[j + 1] ?? NaN, 12)),
    );
  });
});

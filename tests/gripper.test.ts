/**
 * Claw gripper geometry, grasp detection, pick-and-place planning with
 * carried parts, gripper-aware collision checks and file round trips.
 */
import { describe, expect, it } from 'vitest';
import {
  FILE_VERSION,
  SCENE_FORMAT,
  SceneParseError,
  checkCollisions,
  findGraspTarget,
  forwardKinematics,
  getBuiltinRobot,
  gripperFingerFrames,
  gripperGap,
  gripperShapes,
  obstaclesAtSample,
  parseProgram,
  parseSceneFile,
  planProgram,
  poseFromMat4,
  serializeProgram,
  serializeScene,
  tcpPose,
} from '@core';
import type {
  ClawGripperSpec,
  JointVector,
  Mat4,
  Obstacle,
  Pose,
  Program,
  RobotModel,
  SceneFile,
  Shape,
  Trajectory,
} from '@core';
import { chain, distance, expectPoseClose, fromRows, mul, position, trans } from './helpers';

function builtin(id: string): RobotModel {
  const m = getBuiltinRobot(id);
  if (!m) throw new Error(`built-in robot ${id} missing`);
  return m;
}

function finch(): RobotModel {
  return builtin('finch-f5');
}

function spec(model: RobotModel): ClawGripperSpec {
  if (model.gripper?.kind !== 'claw') throw new Error(`${model.id} has no claw`);
  return model.gripper;
}

/** Independent unit-quaternion [x, y, z, w] → transform. */
function poseToMat(p: Pose): Mat4 {
  const [x, y, z, w] = p.quaternion;
  const [tx, ty, tz] = p.position;
  return fromRows([
    1 - 2 * (y * y + z * z),
    2 * (x * y - z * w),
    2 * (x * z + y * w),
    tx,
    2 * (x * y + z * w),
    1 - 2 * (x * x + z * z),
    2 * (y * z - x * w),
    ty,
    2 * (x * z - y * w),
    2 * (y * z + x * w),
    1 - 2 * (x * x + y * y),
    tz,
    0,
    0,
    0,
    1,
  ]);
}

function part(id: string, shape: Shape, pose: Mat4, grabbable = true): Obstacle {
  return { id, name: id, shape, pose: poseFromMat4(pose), grabbable };
}

function tipPosition(frame: Mat4, length: number) {
  return position(mul(frame, trans(0, 0, length)));
}

/**
 * Point on a finger's inner (contact) pad at the tip: the centreline tip moved
 * half the finger thickness along the finger's local X axis, towards `other`.
 * Exact for any finger tilt, since the pad face is normal to the local X axis.
 */
function innerTip(frame: Mat4, s: ClawGripperSpec, other: readonly number[]) {
  const tip = tipPosition(frame, s.fingerLength);
  const ex = [frame[0] ?? 0, frame[1] ?? 0, frame[2] ?? 0];
  const towards =
    (ex[0] ?? 0) * ((other[0] ?? 0) - tip[0]) +
      (ex[1] ?? 0) * ((other[1] ?? 0) - tip[1]) +
      (ex[2] ?? 0) * ((other[2] ?? 0) - tip[2]) >=
    0
      ? 1
      : -1;
  const h = (towards * s.fingerThickness) / 2;
  return [tip[0] + h * (ex[0] ?? 0), tip[1] + h * (ex[1] ?? 0), tip[2] + h * (ex[2] ?? 0)] as const;
}

// ---------------------------------------------------------------------------
// Gripper geometry
// ---------------------------------------------------------------------------

describe('gripper geometry', () => {
  it('gap goes from minGap to maxGap monotonically and clamps', () => {
    const s = spec(finch());
    expect(s.maxGap).toBeGreaterThan(s.minGap);
    expect(gripperGap(s, 0)).toBeCloseTo(s.minGap, 12);
    expect(gripperGap(s, 1)).toBeCloseTo(s.maxGap, 12);
    expect(gripperGap(s, -1)).toBeCloseTo(s.minGap, 12);
    expect(gripperGap(s, 2)).toBeCloseTo(s.maxGap, 12);
    let last = -Infinity;
    for (let k = 0; k <= 50; k++) {
      const g = gripperGap(s, k / 50);
      expect(g).toBeGreaterThan(last);
      last = g;
    }
  });

  it('inner fingertip pads are separated by the gap; fingers mirror each other in the XZ plane', () => {
    const m = finch();
    const s = spec(m);
    for (let k = 0; k <= 10; k++) {
      const o = k / 10;
      const [left, right] = gripperFingerFrames(s, o);
      const tl = tipPosition(left, s.fingerLength);
      const tr = tipPosition(right, s.fingerLength);
      // Left finger on +X, right on −X; both in the flange XZ plane (y = 0);
      // mirror images through the flange YZ plane.
      expect(tl[0]).toBeGreaterThan(0);
      expect(tr[0]).toBeLessThan(0);
      expect(Math.abs(tl[1])).toBeLessThan(1e-12);
      expect(Math.abs(tr[1])).toBeLessThan(1e-12);
      expect(tl[0] + tr[0]).toBeCloseTo(0, 12);
      expect(tl[2]).toBeCloseTo(tr[2], 12);
      // The gap is measured between the inner contact pads, so a part of width
      // w is touched when gripperGap = w; the centrelines are a thickness wider.
      const il = innerTip(left, s, tr);
      const ir = innerTip(right, s, tl);
      expect(Math.abs(il[1]) + Math.abs(ir[1])).toBeLessThan(1e-12);
      expect(il[0] - ir[0], `opening ${o}`).toBeCloseTo(gripperGap(s, o), 9);
      expect(tl[0] - tr[0]).toBeGreaterThan(gripperGap(s, o));
    }
  });

  it('the TCP sits midway between the closed fingertips', () => {
    const m = finch();
    const s = spec(m);
    const [left, right] = gripperFingerFrames(s, 0);
    const tl = tipPosition(left, s.fingerLength);
    const tr = tipPosition(right, s.fingerLength);
    const mid = [(tl[0] + tr[0]) / 2, (tl[1] + tr[1]) / 2, (tl[2] + tr[2]) / 2] as const;
    expect(distance(position(m.tool), [mid[0], mid[1], mid[2]])).toBeLessThan(1e-9);
  });

  it('gripper shapes exist and move with the opening', () => {
    const s = spec(finch());
    const closed = gripperShapes(s, 0);
    const open = gripperShapes(s, 1);
    expect(closed.length).toBeGreaterThanOrEqual(3);
    expect(open.length).toBe(closed.length);
    const moved = closed.some((c, i) => {
      const o = open[i];
      return o !== undefined && distance(position(c.pose), position(o.pose)) > 1e-6;
    });
    expect(moved).toBe(true);
  });
});

// ---------------------------------------------------------------------------
// findGraspTarget
// ---------------------------------------------------------------------------

describe('parallel-linkage claw', () => {
  it('finger bodies stay parallel to the approach axis at every opening', () => {
    const s = spec(finch());
    for (let k = 0; k <= 10; k++) {
      for (const f of gripperFingerFrames(s, k / 10)) {
        // Finger local +Z (third column) is the flange +Z.
        expect(Math.abs((f[8] ?? NaN) - 0), `opening ${k / 10}`).toBeLessThan(1e-12);
        expect(Math.abs((f[9] ?? NaN) - 0)).toBeLessThan(1e-12);
        expect(Math.abs((f[10] ?? NaN) - 1)).toBeLessThan(1e-12);
      }
    }
  });

  it('the inner-pad gap is uniform along the finger', () => {
    const s = spec(finch());
    for (let k = 0; k <= 10; k++) {
      const o = k / 10;
      const [left, right] = gripperFingerFrames(s, o);
      for (const frac of [0.25, 0.5, 0.75, 1]) {
        const pl = position(mul(left, trans(0, 0, frac * s.fingerLength)));
        const pr = position(mul(right, trans(0, 0, frac * s.fingerLength)));
        // Untilted fingers: pads sit half a thickness inside the centrelines.
        expect(pl[0] - pr[0] - s.fingerThickness, `opening ${o} at ${frac}`).toBeCloseTo(
          gripperGap(s, o),
          9,
        );
      }
    }
  });

  it('a 40 × 40 × 50 mm box gripped at its centre contacts at a 40 mm gap without penetration', () => {
    const model = finch();
    const s = spec(model);
    const q0 = [...model.home];
    const tcp0 = tcpPose(model, q0);
    const tall = part('tall', { kind: 'box', halfExtents: [0.02, 0.02, 0.025] }, tcp0);
    const g = findGraspTarget(model, tcp0, [tall]);
    expect(g?.obstacleId).toBe('tall');
    if (!g) return;
    const gap = gripperGap(s, g.contactOpening);
    expect(gap).toBeGreaterThanOrEqual(0.0395);
    expect(gap).toBeLessThanOrEqual(0.0405);

    const qB = offsetQ(model, q0, [0.5, -0.1, 0.1, 0.4, -0.2]);
    const program: Program = {
      name: 'tall-box',
      start: q0,
      gripperStart: 1,
      moves: [
        { id: 'close', type: 'gripper', action: 'close', duration: s.strokeTime + 0.1 },
        {
          id: 'carry',
          type: 'joint',
          target: { q: qB, pose: poseFromMat4(tcpPose(model, qB)) },
          profile: 'quintic',
          speed: 0.5,
        },
        { id: 'open', type: 'gripper', action: 'open', duration: s.strokeTime + 0.1 },
      ],
    };
    const traj = planProgram(model, program, { obstacles: [tall] }).trajectory;
    if (!traj) throw new Error('no trajectory');
    expect(traj.grasps.map((x) => x.obstacleId)).toEqual(['tall']);
    const n = model.joints.length;
    let minDist = Infinity;
    for (let i = 0; i < traj.t.length; i++) {
      const obs = obstaclesAtSample(traj, [tall], i);
      const fk = forwardKinematics(model, traj.q[i] ?? []);
      // Not attached, so every gripper/part distance is reported within the margin.
      const rep = checkCollisions(model, fk, obs, {
        gripperOpening: traj.gripper[i] ?? 1,
        margin: 0.005,
      });
      for (const p of rep.pairs) {
        const linkRef = p.a.kind === 'link' ? p.a : p.b.kind === 'link' ? p.b : null;
        const other = p.a.kind === 'obstacle' ? p.a : p.b.kind === 'obstacle' ? p.b : null;
        if (!linkRef || linkRef.kind !== 'link' || !other || other.kind !== 'obstacle') continue;
        if (other.id !== 'tall' || linkRef.link !== n) continue;
        minDist = Math.min(minDist, p.distance);
        expect(p.distance, `sample ${i}`).toBeGreaterThanOrEqual(-1e-6);
      }
    }
    // The fingers do reach the part while it is held.
    expect(minDist).toBeLessThan(1e-3);
  });
});

describe('findGraspTarget', () => {
  const m = finch();
  const s = spec(m);
  const tcp = tcpPose(m, m.home);
  const width = (s.minGap + s.maxGap) / 2;
  const block: Shape = { kind: 'box', halfExtents: [width / 2, 0.01, 0.01] };

  it('finds a part centred between the fingers with the right opening and offset', () => {
    const p = part('p', block, tcp);
    const g = findGraspTarget(m, tcp, [part('other', block, trans(5, 5, 5)), p]);
    expect(g).not.toBeNull();
    if (!g) return;
    expect(g.obstacleId).toBe('p');
    expect(gripperGap(s, g.contactOpening)).toBeCloseTo(width, 6);
    expectPoseClose(mul(tcp, g.offset), poseToMat(p.pose), 1e-9, 1e-9, 'tcp·offset');
  });

  it('finds a sphere and an offset part, preserving the relative pose', () => {
    const r = width / 2;
    const p = part('ball', { kind: 'sphere', radius: r }, chain(tcp, trans(0, 0.002, -0.003)));
    const g = findGraspTarget(m, tcp, [p]);
    expect(g?.obstacleId).toBe('ball');
    if (!g) return;
    expect(gripperGap(s, g.contactOpening)).toBeCloseTo(2 * r, 6);
    expectPoseClose(mul(tcp, g.offset), poseToMat(p.pose), 1e-9, 1e-9);
    expectPoseClose(g.offset, trans(0, 0.002, -0.003), 1e-9, 1e-9);
  });

  it('ignores fixtures, parts that are too wide and parts away from the fingers', () => {
    expect(findGraspTarget(m, tcp, [part('fixed', block, tcp, false)])).toBeNull();
    const wide: Shape = { kind: 'box', halfExtents: [s.maxGap / 2 + 0.005, 0.01, 0.01] };
    expect(findGraspTarget(m, tcp, [part('wide', wide, tcp)])).toBeNull();
    // Beyond the fingertips along the approach axis, and well off to the side.
    expect(
      findGraspTarget(m, tcp, [part('ahead', block, chain(tcp, trans(0, 0, 0.1)))]),
    ).toBeNull();
    expect(findGraspTarget(m, tcp, [part('side', block, chain(tcp, trans(0, 0.1, 0)))])).toBeNull();
    expect(findGraspTarget(m, tcp, [])).toBeNull();
  });

  it('returns null for a robot without a gripper', () => {
    const c = builtin('corvid-p6');
    const t = tcpPose(c, c.home);
    expect(findGraspTarget(c, t, [part('p', { kind: 'sphere', radius: 0.01 }, t)])).toBeNull();
  });
});

// ---------------------------------------------------------------------------
// Pick-and-place planning
// ---------------------------------------------------------------------------

function offsetQ(model: RobotModel, q: JointVector, d: number[]): JointVector {
  return q.map((v, i) => {
    const j = model.joints[i];
    const x = v + (d[i] ?? 0);
    if (!j) return x;
    return Math.min(j.limits.max - 0.05, Math.max(j.limits.min + 0.05, x));
  });
}

function segmentRange(traj: Trajectory, k: number): [number, number] {
  const seg = traj.segments[k];
  if (!seg) throw new Error(`segment ${k} missing`);
  const prev = traj.segments[k - 1];
  return [k === 0 ? 0 : (prev?.endIndex ?? 0), seg.endIndex];
}

function obstaclePose(obs: Obstacle[], id: string): Mat4 {
  const o = obs.find((x) => x.id === id);
  if (!o) throw new Error(`obstacle ${id} missing`);
  return poseToMat(o.pose);
}

interface PickFixture {
  model: RobotModel;
  program: Program;
  obstacles: Obstacle[];
  traj: Trajectory;
  qB: JointVector;
  qD: JointVector;
  contactA: number;
}

function buildPick(): PickFixture {
  const model = finch();
  const s = spec(model);
  const qA = [...model.home];
  const qB = offsetQ(model, qA, [0.6, -0.1, 0.15, 0.3, -0.2]);
  const qC = offsetQ(model, qA, [-0.6, 0.1, -0.1, -0.2, 0.15]);
  const qD = offsetQ(model, qC, [-0.4, -0.1, 0.1, 0.3, 0.1]);
  const wA = (s.minGap + s.maxGap) / 2;
  const wC = s.minGap + 0.3 * (s.maxGap - s.minGap);
  const obstacles: Obstacle[] = [
    part('partA', { kind: 'box', halfExtents: [wA / 2, 0.01, 0.01] }, tcpPose(model, qA)),
    part('partC', { kind: 'sphere', radius: wC / 2 }, tcpPose(model, qC)),
    part('table', { kind: 'box', halfExtents: [0.3, 0.3, 0.01] }, trans(0, 0, -0.5), false),
  ];
  const wp = (q: JointVector) => ({ q: [...q], pose: poseFromMat4(tcpPose(model, q)) });
  const stroke = s.strokeTime + 0.1;
  const program: Program = {
    name: 'pick-place',
    start: qA,
    gripperStart: 1,
    moves: [
      { id: 'close-A', type: 'gripper', action: 'close', duration: stroke },
      { id: 'carry', type: 'joint', target: wp(qB), profile: 'quintic', speed: 0.5 },
      { id: 'open-B', type: 'gripper', action: 'open', duration: stroke },
      { id: 'to-C', type: 'joint', target: wp(qC), profile: 'quintic', speed: 0.5 },
      { id: 'close-C', type: 'gripper', action: 'close', duration: stroke },
      { id: 'carry-2', type: 'joint', target: wp(qD), profile: 'trapezoidal', speed: 0.5 },
      { id: 'open-D', type: 'gripper', action: 'open', duration: stroke },
      { id: 'retreat', type: 'joint', target: wp(qA), profile: 'cubic', speed: 0.5 },
      { id: 'close-empty', type: 'gripper', action: 'close', duration: stroke },
    ],
  };
  const plan = planProgram(model, program, { obstacles });
  expect(plan.issues.filter((i) => i.severity === 'error')).toEqual([]);
  if (!plan.trajectory) throw new Error(JSON.stringify(plan.issues));
  return {
    model,
    program,
    obstacles,
    traj: plan.trajectory,
    qB,
    qD,
    contactA: (wA - s.minGap) / (s.maxGap - s.minGap),
  };
}

let pickCache: PickFixture | null = null;
const pick = (): PickFixture => (pickCache ??= buildPick());

describe('pick-and-place planning on finch-f5', () => {
  it('gripper channel starts at gripperStart and is continuous', () => {
    const { traj, model } = pick();
    const s = spec(model);
    expect(traj.gripper).toHaveLength(traj.t.length);
    expect(traj.gripper[0]).toBeCloseTo(1, 6);
    const maxStep = (traj.dt / s.strokeTime) * 1.01 + 1e-6;
    for (let i = 1; i < traj.gripper.length; i++) {
      const step = Math.abs((traj.gripper[i] ?? 0) - (traj.gripper[i - 1] ?? 0));
      expect(step, `sample ${i}`).toBeLessThanOrEqual(maxStep);
      expect(traj.gripper[i] ?? -1).toBeGreaterThanOrEqual(-1e-6);
      expect(traj.gripper[i] ?? 2).toBeLessThanOrEqual(1 + 1e-6);
    }
  });

  it('arm holds still during gripper moves', () => {
    const { traj, program } = pick();
    program.moves.forEach((mv, k) => {
      if (mv.type !== 'gripper') return;
      const [a, b] = segmentRange(traj, k);
      const q0 = traj.q[a] ?? [];
      for (let i = a; i <= b; i++) {
        (traj.q[i] ?? []).forEach((v, j) => expect(Math.abs(v - (q0[j] ?? 0))).toBeLessThan(1e-12));
      }
      expect((b - a) * traj.dt).toBeGreaterThanOrEqual(mv.duration - 1.5 * traj.dt);
    });
  });

  it('closes only to the contact opening while holding, fully when empty', () => {
    const { traj, contactA } = pick();
    // close-A (move 0): stops at the part width.
    const [a0, b0] = segmentRange(traj, 0);
    let minA = Infinity;
    for (let i = a0; i <= b0; i++) minA = Math.min(minA, traj.gripper[i] ?? Infinity);
    expect(minA).toBeCloseTo(contactA, 5);
    expect(traj.gripper[b0] ?? NaN).toBeCloseTo(contactA, 5);
    // Holding through the carry.
    const [a1, b1] = segmentRange(traj, 1);
    for (let i = a1; i <= b1; i++) expect(traj.gripper[i] ?? NaN).toBeCloseTo(contactA, 5);
    // open-B ends fully open.
    const [, b2] = segmentRange(traj, 2);
    expect(traj.gripper[b2] ?? NaN).toBeCloseTo(1, 5);
    // close-empty (last move): closes completely.
    expect(traj.gripper[traj.gripper.length - 1] ?? NaN).toBeCloseTo(0, 5);
  });

  it('records one grasp interval per pick, from the close move to the next open', () => {
    const { traj } = pick();
    expect(traj.grasps.map((g) => g.obstacleId)).toEqual(['partA', 'partC']);
    const [g0, g1] = traj.grasps;
    if (!g0 || !g1) throw new Error('missing grasps');
    const [c0a, c0b] = segmentRange(traj, 0);
    const [o0a, o0b] = segmentRange(traj, 2);
    expect(g0.startIndex).toBeGreaterThanOrEqual(c0a);
    expect(g0.startIndex).toBeLessThanOrEqual(c0b);
    expect(g0.endIndex).toBeGreaterThanOrEqual(o0a);
    expect(g0.endIndex).toBeLessThanOrEqual(o0b);
    const [c1a, c1b] = segmentRange(traj, 4);
    const [o1a, o1b] = segmentRange(traj, 6);
    expect(g1.startIndex).toBeGreaterThanOrEqual(c1a);
    expect(g1.startIndex).toBeLessThanOrEqual(c1b);
    expect(g1.endIndex).toBeGreaterThanOrEqual(o1a);
    expect(g1.endIndex).toBeLessThanOrEqual(o1b);
    // Part A was centred on the TCP, so the captured offset is the identity.
    expectPoseClose(g0.offset, trans(0, 0, 0), 1e-9, 1e-9);
  });

  it('carried part keeps a constant pose relative to the TCP and stays where released', () => {
    const { traj, model, obstacles } = pick();
    const g = traj.grasps[0];
    if (!g) throw new Error('missing grasp');
    const authored = obstaclePose(obstacles, 'partA');
    const released = mul(tcpPose(model, traj.q[g.endIndex] ?? []), g.offset);
    for (let i = 0; i < traj.t.length; i += 3) {
      const obs = obstaclesAtSample(traj, obstacles, i);
      expect(obs).toHaveLength(obstacles.length);
      const p = obstaclePose(obs, 'partA');
      if (i < g.startIndex) expectPoseClose(p, authored, 1e-9, 1e-9, `before ${i}`);
      else if (i <= g.endIndex)
        expectPoseClose(p, mul(tcpPose(model, traj.q[i] ?? []), g.offset), 1e-9, 1e-9, `held ${i}`);
      else expectPoseClose(p, released, 1e-9, 1e-9, `after ${i}`);
      // The fixture never moves.
      expectPoseClose(obstaclePose(obs, 'table'), obstaclePose(obstacles, 'table'), 0, 0);
    }
    // The authored list is not mutated.
    expectPoseClose(obstaclePose(obstacles, 'partA'), authored, 0, 0);
  });

  it('moves part A from its pick pose to the place pose', () => {
    const { traj, model, obstacles, qB, qD } = pick();
    const end = obstaclesAtSample(traj, obstacles, traj.t.length - 1);
    const a = obstaclePose(end, 'partA');
    expect(distance(position(a), position(tcpPose(model, qB)))).toBeLessThan(1e-6);
    expect(distance(position(a), position(obstaclePose(obstacles, 'partA')))).toBeGreaterThan(0.05);
    // Second pick: part C ends at the second place pose.
    const c = obstaclePose(end, 'partC');
    expect(distance(position(c), position(tcpPose(model, qD)))).toBeLessThan(1e-6);
  });

  it('without obstacles no grasps are recorded and the claw closes fully', () => {
    const { model, program } = pick();
    const plan = planProgram(model, program);
    const traj = plan.trajectory;
    if (!traj) throw new Error('no trajectory');
    expect(traj.grasps).toEqual([]);
    const [, b0] = segmentRange(traj, 0);
    expect(traj.gripper[b0] ?? NaN).toBeCloseTo(0, 5);
  });

  it('a gripper move on an arm without a gripper warns and acts as a wait', () => {
    const model = builtin('corvid-p6');
    const program: Program = {
      name: 'no-gripper',
      start: model.home,
      moves: [
        { id: 'g', type: 'gripper', action: 'close', duration: 0.5 },
        { id: 'w', type: 'wait', duration: 0.1 },
      ],
    };
    const plan = planProgram(model, program);
    const issue = plan.issues.find((i) => i.moveId === 'g');
    expect(issue?.kind).toBe('invalid-move');
    expect(issue?.severity).toBe('warning');
    const traj = plan.trajectory;
    if (!traj) throw new Error('no trajectory');
    const [a, b] = segmentRange(traj, 0);
    expect((b - a) * traj.dt).toBeCloseTo(0.5, 1);
    for (let i = a; i <= b; i++) {
      (traj.q[i] ?? []).forEach((v, j) => expect(v).toBeCloseTo(model.home[j] ?? NaN, 12));
    }
    expect(Array.from(traj.gripper).every((g) => Math.abs(g - 1) < 1e-6)).toBe(true);
  });
});

// ---------------------------------------------------------------------------
// Collision with a held part
// ---------------------------------------------------------------------------

describe('collisions with a held part', () => {
  const m = finch();
  const s = spec(m);
  const q = [...m.home];
  const fk = forwardKinematics(m, q);
  const r = (s.minGap + s.maxGap) / 4;
  const held = part('held', { kind: 'sphere', radius: r }, fk.tcp);
  const n = m.joints.length;

  it('closed fingers through a free part collide with the last link', () => {
    const rep = checkCollisions(m, fk, [held], { gripperOpening: 0 });
    expect(rep.obstacles.held).toBe(true);
    expect(rep.links[n]).toBe(true);
  });

  it('an attached part is ignored against the last link and gripper', () => {
    const rep = checkCollisions(m, fk, [held], {
      gripperOpening: 0,
      attachedObstacleIds: ['held'],
    });
    expect(rep.obstacles.held).toBe(false);
    expect(rep.links[n]).toBe(false);
    expect(rep.colliding).toBe(false);
  });

  it('an attached part still collides with a fixture it is carried into', () => {
    // Fixture just beyond the fingertips along the approach axis, overlapping the part by 5 mm.
    const fixture = part(
      'fixture',
      { kind: 'sphere', radius: 0.01 },
      chain(fk.tcp, trans(0, 0, r + 0.01 - 0.005)),
      false,
    );
    const rep = checkCollisions(m, fk, [held, fixture], {
      gripperOpening: 0,
      attachedObstacleIds: ['held'],
    });
    expect(rep.colliding).toBe(true);
    expect(rep.obstacles.fixture).toBe(true);
    expect(rep.obstacles.held).toBe(true);
    const pair = rep.pairs.find(
      (p) =>
        p.a.kind === 'obstacle' &&
        p.b.kind === 'obstacle' &&
        new Set([p.a.id, p.b.id]).has('held') &&
        new Set([p.a.id, p.b.id]).has('fixture'),
    );
    expect(pair).toBeDefined();
    expect(pair?.distance ?? 1).toBeCloseTo(-0.005, 6);
  });

  it('the open gripper is part of the last link', () => {
    // A small probe at the open left fingertip must hit the gripper shapes.
    const s2 = spec(m);
    const [left] = gripperFingerFrames(s2, 1);
    const tipFlange = tipPosition(left, s2.fingerLength);
    const tipWorld = position(mul(fk.flange, trans(tipFlange[0], tipFlange[1], tipFlange[2])));
    const probe = part(
      'probe',
      { kind: 'sphere', radius: 0.004 },
      trans(tipWorld[0], tipWorld[1], tipWorld[2]),
      false,
    );
    const rep = checkCollisions(m, fk, [probe], { gripperOpening: 1 });
    expect(rep.obstacles.probe).toBe(true);
    expect(rep.links[n]).toBe(true);
  });
});

// ---------------------------------------------------------------------------
// Files
// ---------------------------------------------------------------------------

describe('gripper file round trips', () => {
  const m = finch();
  const wp = (q: JointVector) => ({ q: [...q], pose: poseFromMat4(tcpPose(m, q)) });
  const program: Program = {
    name: 'gripper-io',
    start: [...m.home],
    gripperStart: 0.5,
    moves: [
      { id: 'o', type: 'gripper', action: 'open', duration: 0.8, label: 'release' },
      {
        id: 'j',
        type: 'joint',
        target: wp(m.home.map((v) => v + 0.1)),
        profile: 'quintic',
        speed: 0.4,
      },
      { id: 'c', type: 'gripper', action: 'close', duration: 1.2 },
    ],
  };
  const scene: SceneFile = {
    format: SCENE_FORMAT,
    version: FILE_VERSION,
    robot: { builtin: 'finch-f5' },
    q: [...m.home],
    obstacles: [
      {
        ...part('cube', { kind: 'box', halfExtents: [0.015, 0.015, 0.015] }, trans(0.2, 0.1, 0.02)),
      },
      {
        ...part(
          'bin',
          { kind: 'box', halfExtents: [0.1, 0.1, 0.05] },
          trans(-0.2, 0.1, 0.05),
          false,
        ),
      },
      {
        id: 'post',
        name: 'post',
        shape: { kind: 'cylinder', radius: 0.02, halfHeight: 0.1 },
        pose: { position: [0, 0.3, 0.1], quaternion: [0, 0, 0, 1] },
      },
    ],
    program,
  };

  it('scene with gripper moves, gripperStart and grabbable parts round trips', () => {
    const text = serializeScene(scene);
    expect(parseSceneFile(text)).toEqual(scene);
    expect(serializeScene(parseSceneFile(text))).toBe(text);
  });

  it('program with gripper moves round trips', () => {
    expect(parseProgram(serializeProgram(program))).toEqual(program);
  });

  const raw = (): Record<string, unknown> =>
    JSON.parse(serializeScene(scene)) as Record<string, unknown>;
  const withMove = (move: Record<string, unknown>) => {
    const r = raw();
    const p = r.program as Program;
    return JSON.stringify({ ...r, program: { ...p, moves: [move] } });
  };

  it.each([
    [
      'unknown action',
      () => withMove({ id: 'g', type: 'gripper', action: 'squeeze', duration: 1 }),
    ],
    ['missing action', () => withMove({ id: 'g', type: 'gripper', duration: 1 })],
    ['missing duration', () => withMove({ id: 'g', type: 'gripper', action: 'open' })],
    [
      'negative duration',
      () => withMove({ id: 'g', type: 'gripper', action: 'open', duration: -1 }),
    ],
    [
      'non-numeric duration',
      () => withMove({ id: 'g', type: 'gripper', action: 'open', duration: 'soon' }),
    ],
    [
      'non-boolean grabbable',
      () => {
        const r = raw();
        const obs = r.obstacles as Obstacle[];
        return JSON.stringify({ ...r, obstacles: [{ ...obs[0], grabbable: 'yes' }] });
      },
    ],
  ])('malformed gripper data (%s) throws SceneParseError', (_n, make) => {
    expect(() => parseSceneFile(make())).toThrow(SceneParseError);
  });
});

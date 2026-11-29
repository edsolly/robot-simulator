import { describe, expect, it } from 'vitest';
import type { Mat4, Obstacle, Program, Waypoint } from '../types';
import { getBuiltinRobot, FINCH_GRIPPER } from '../robot/library';
import { forwardKinematics, tcpPose } from '../kinematics/fk';
import { planProgram } from './planner';
import { obstaclesAtSample } from './carry';
import { solveIK } from '../ik/dls';
import { checkCollisions } from '../collision/check';
import { findGraspTarget, gripperGap, shapeExtentAlong } from '../robot/gripper';
import { mat4FromPose, poseFromMat4 } from '../math/quat';
import { mat4FromTranslation, mat4Multiply, mat4Translation } from '../math/mat4';
import { vDist } from '../math/vec3';

const finch = getBuiltinRobot('finch-f5')!;
const T0 = tcpPose(finch, finch.home);
const pick = mat4Multiply(mat4FromTranslation([0.05, 0.05, -0.05]), T0);
const above = mat4Multiply(mat4FromTranslation([0, 0, 0.06]), pick);
const place = mat4Multiply(mat4FromTranslation([0, -0.15, 0]), above);
const placeDown = mat4Multiply(mat4FromTranslation([0, 0, -0.06]), place);
const wp = (T: Mat4, q: number[] = []): Waypoint => ({ q, pose: poseFromMat4(T) });

const part: Obstacle = {
  id: 'part',
  name: 'part',
  shape: { kind: 'box', halfExtents: [0.015, 0.015, 0.015] },
  pose: poseFromMat4(pick),
  grabbable: true,
};

const pickAndPlace = (): Program => ({
  name: 'pick and place',
  start: [...finch.home],
  moves: [
    {
      id: 'approach',
      type: 'joint',
      target: wp(above, solveIK(finch, above, finch.home).q),
      profile: 'quintic',
      speed: 0.6,
    },
    { id: 'down', type: 'linear', target: wp(pick), speed: 0.1, acceleration: 0.5 },
    { id: 'close', type: 'gripper', action: 'close', duration: 0.2 },
    { id: 'up', type: 'linear', target: wp(above), speed: 0.1, acceleration: 0.5 },
    { id: 'over', type: 'linear', target: wp(place), speed: 0.15, acceleration: 0.5 },
    { id: 'lower', type: 'linear', target: wp(placeDown), speed: 0.1, acceleration: 0.5 },
    { id: 'open', type: 'gripper', action: 'open', duration: 0.2 },
    { id: 'retract', type: 'linear', target: wp(place), speed: 0.1, acceleration: 0.5 },
  ],
});

const seg = (
  traj: { segments: { moveId: string; startIndex: number; endIndex: number }[] },
  id: string,
) => traj.segments.find((s) => s.moveId === id)!;

describe('gripper moves and grasps', () => {
  const { trajectory, issues } = planProgram(finch, pickAndPlace(), { obstacles: [part] });
  const traj = trajectory!;

  it('plans without errors and fills the gripper channel', () => {
    expect(issues.filter((i) => i.severity === 'error')).toEqual([]);
    expect(traj.gripper.length).toBe(traj.q.length);
    expect(traj.gripper[0]).toBe(1);
    expect(traj.gripper[traj.q.length - 1]).toBeCloseTo(1, 6);
  });

  it('closes only to the contact opening, smoothly, with the arm still', () => {
    const s = seg(traj, 'close');
    const g = traj.gripper;
    const contact = g[s.endIndex]!;
    expect(contact).toBeGreaterThan(0.3);
    expect(contact).toBeLessThan(0.6);
    // Gap at contact equals the part width across the jaws (≥ the 30 mm cube side).
    expect(gripperGap(FINCH_GRIPPER, contact)).toBeGreaterThanOrEqual(0.03 - 1e-6);
    for (let i = s.startIndex; i <= s.endIndex; i++) {
      expect(g[i]!).toBeLessThanOrEqual(g[i - 1]! + 1e-7);
      expect(traj.q[i]).toEqual(traj.q[s.startIndex - 1]);
      traj.qd[i]!.forEach((v) => expect(v).toBe(0));
    }
    // Duration extended to the stroke time.
    const stroke = FINCH_GRIPPER.strokeTime * (1 - contact);
    expect((s.endIndex - s.startIndex + 1) * traj.dt).toBeGreaterThanOrEqual(
      Math.max(0.2, stroke) - 1e-9,
    );
    // Smooth start: the first step changes the opening only a little.
    expect(1 - g[s.startIndex]!).toBeLessThan(0.01);
  });

  it('records one grasp interval from the close to the open, with per-sample poses', () => {
    expect(traj.grasps.length).toBe(1);
    const gr = traj.grasps[0]!;
    expect(gr.obstacleId).toBe('part');
    const close = seg(traj, 'close');
    const open = seg(traj, 'open');
    expect(gr.startIndex).toBeGreaterThanOrEqual(close.startIndex);
    expect(gr.startIndex).toBeLessThanOrEqual(close.endIndex);
    expect(gr.endIndex).toBe(open.startIndex - 1);
    expect(gr.poses!.length).toBe(7 * (gr.endIndex - gr.startIndex + 1));
    // offset is TCP⁻¹ · part at the moment of grasping.
    expect(
      vDist(
        mat4Translation(mat4Multiply(tcpPose(finch, traj.q[gr.startIndex]!), gr.offset)),
        mat4Translation(pick),
      ),
    ).toBeLessThan(1e-4);
  });

  it('obstaclesAtSample moves the part with the TCP and leaves it where released', () => {
    const gr = traj.grasps[0]!;
    const before = obstaclesAtSample(traj, [part], gr.startIndex - 1)[0]!;
    expect(before).toBe(part);
    const mid = Math.floor((gr.startIndex + gr.endIndex) / 2);
    const during = mat4FromPose(obstaclesAtSample(traj, [part], mid)[0]!.pose);
    const expected = mat4Multiply(tcpPose(finch, traj.q[mid]!), gr.offset);
    expect(vDist(mat4Translation(during), mat4Translation(expected))).toBeLessThan(1e-9);
    const after = obstaclesAtSample(traj, [part], traj.q.length - 1)[0]!.pose.position;
    expect(vDist(after, mat4Translation(placeDown))).toBeLessThan(1e-4);
    // Other obstacles are untouched.
    const other: Obstacle = { ...part, id: 'other', grabbable: false };
    expect(obstaclesAtSample(traj, [part, other], mid)[1]).toBe(other);
    // Fallback without stored poses keeps the TCP position + offset translation.
    const noPoses = { ...traj, grasps: traj.grasps.map(({ poses: _p, ...g }) => g) };
    const fb = obstaclesAtSample(noPoses, [part], mid)[0]!.pose.position;
    expect(vDist(fb, mat4Translation(T0))).toBeLessThan(1);
  });

  it('carried part is collision-free with the gripper when attached during the carry', () => {
    const gr = traj.grasps[0]!;
    for (let i = gr.startIndex; i <= gr.endIndex; i += 25) {
      const live = obstaclesAtSample(traj, [part], i);
      const rep = checkCollisions(finch, forwardKinematics(finch, traj.q[i]!), live, {
        gripperOpening: traj.gripper[i]!,
        attachedObstacleIds: ['part'],
      });
      expect(rep.obstacles.part).toBe(false);
    }
  });

  it('a later pick uses the released pose (respects earlier carries)', () => {
    const p = pickAndPlace();
    const second: Program = {
      ...p,
      moves: [
        ...p.moves,
        { id: 'redown', type: 'linear', target: wp(placeDown), speed: 0.1, acceleration: 0.5 },
        { id: 'reclose', type: 'gripper', action: 'close', duration: 0.2 },
        { id: 'reup', type: 'linear', target: wp(place), speed: 0.1, acceleration: 0.5 },
      ],
    };
    const t2 = planProgram(finch, second, { obstacles: [part] }).trajectory!;
    expect(t2.grasps.length).toBe(2);
    // Still held at the end of the program.
    expect(t2.grasps[1]!.endIndex).toBe(t2.q.length - 1);
    // Closing at the original pick location (now empty) would grasp nothing.
    const third: Program = {
      ...p,
      moves: [
        ...p.moves.slice(0, 7),
        { id: 'back', type: 'linear', target: wp(pick), speed: 0.1, acceleration: 0.5 },
        { id: 'c2', type: 'gripper', action: 'close', duration: 0.2 },
      ],
    };
    const t3 = planProgram(finch, third, { obstacles: [part] }).trajectory!;
    expect(t3.grasps.length).toBe(1);
    expect(t3.gripper[t3.q.length - 1]).toBeCloseTo(0, 6);
  });

  it('without obstacles the claw closes fully and no grasps are recorded', () => {
    const t = planProgram(finch, pickAndPlace()).trajectory!;
    expect(t.grasps).toEqual([]);
    expect(t.gripper[seg(t, 'close').endIndex]).toBeCloseTo(0, 6);
  });

  it('honours gripperStart', () => {
    const p: Program = {
      name: 'g',
      start: finch.home,
      gripperStart: 0,
      moves: [{ id: 'o', type: 'gripper', action: 'open', duration: 0 }],
    };
    const t = planProgram(finch, p).trajectory!;
    expect(t.gripper[0]).toBe(0);
    expect(t.gripper[t.q.length - 1]).toBe(1);
    // Rate-limited ramp: a full stroke takes strokeTime plus a short acceleration phase.
    expect(t.duration).toBeGreaterThanOrEqual(FINCH_GRIPPER.strokeTime);
    expect(t.duration).toBeLessThan(1.1 * FINCH_GRIPPER.strokeTime);
    for (let i = 1; i < t.gripper.length; i++) {
      expect(t.gripper[i]! - t.gripper[i - 1]!).toBeLessThanOrEqual(
        t.dt / FINCH_GRIPPER.strokeTime + 1e-6,
      );
    }
  });

  it('robots without a gripper: warning, gripper move acts as a wait, channel constant 1', () => {
    const heron = getBuiltinRobot('heron-h6')!;
    const { trajectory: t, issues: iss } = planProgram(heron, {
      name: 'g',
      start: heron.home,
      gripperStart: 0,
      moves: [{ id: 'c', type: 'gripper', action: 'close', duration: 0.3 }],
    });
    expect(iss).toEqual([
      expect.objectContaining({ moveId: 'c', kind: 'invalid-move', severity: 'warning' }),
    ]);
    expect(t!.duration).toBeCloseTo(0.3, 9);
    expect(Array.from(t!.gripper).every((v) => v === 1)).toBe(true);
    expect(t!.grasps).toEqual([]);
  });

  it('rejects malformed gripper moves', () => {
    const bad = planProgram(finch, {
      name: 'g',
      start: finch.home,
      moves: [{ id: 'x', type: 'gripper', action: 'squeeze' as 'open', duration: 0.1 }],
    });
    expect(bad.trajectory).toBeNull();
    const neg = planProgram(finch, {
      name: 'g',
      start: finch.home,
      moves: [{ id: 'x', type: 'gripper', action: 'open', duration: -1 }],
    });
    expect(neg.trajectory).toBeNull();
  });

  it('Cartesian moves on the 5-axis arm keep the approach axis', () => {
    const s = seg(traj, 'over');
    const z0 = [above[8]!, above[9]!, above[10]!];
    for (let i = s.startIndex; i <= s.endIndex; i += 10) {
      const T = tcpPose(finch, traj.q[i]!);
      expect(T[8]! * z0[0]! + T[9]! * z0[1]! + T[10]! * z0[2]!).toBeCloseTo(1, 6);
    }
  });
});

describe('finger/part contact while picking (regression)', () => {
  const down = mat4FromTranslation([0, 0, 0]);
  const parts: [string, Obstacle['shape']][] = [
    ['box', { kind: 'box', halfExtents: [0.02, 0.02, 0.025] }],
    ['cylinder', { kind: 'cylinder', radius: 0.018, halfHeight: 0.025 }],
    ['sphere', { kind: 'sphere', radius: 0.02 }],
    ['narrow box', { kind: 'box', halfExtents: [0.012, 0.015, 0.02] }],
  ];
  for (const [label, shape] of parts) {
    it(`${label}: fingers never penetrate the part, grasp starts when the opening reaches contact`, () => {
      // Claw pointing down with the home orientation, TCP at the part centre.
      const R = tcpPose(finch, finch.home);
      const at = (x: number, y: number, z: number) => {
        const T = new Float64Array(R);
        T[12] = x;
        T[13] = y;
        T[14] = z;
        return T;
      };
      const centre = at(0.3, -0.15, 0.0655);
      const station: Obstacle = {
        id: 'station',
        name: 'station',
        shape: { kind: 'box', halfExtents: [0.06, 0.06, 0.02] },
        pose: { position: [0.3, -0.15, 0.02], quaternion: [0, 0, 0, 1] },
      };
      const obj: Obstacle = {
        id: 'part',
        name: label,
        shape,
        pose: { position: [0.3, -0.15, 0.0655], quaternion: [0, 0, 0, 1] },
        grabbable: true,
      };
      const high = at(0.3, -0.15, 0.15);
      const program: Program = {
        name: 'pick',
        start: [...finch.home],
        moves: [
          {
            id: 'ptp',
            type: 'joint',
            target: wp(high, solveIK(finch, high, finch.home).q),
            profile: 'quintic',
            speed: 0.6,
          },
          { id: 'lin', type: 'linear', target: wp(centre), speed: 0.1, acceleration: 0.5 },
          { id: 'close', type: 'gripper', action: 'close', duration: 0.7 },
          { id: 'up', type: 'linear', target: wp(high), speed: 0.1, acceleration: 0.5 },
        ],
      };
      const { trajectory, issues } = planProgram(finch, program, { obstacles: [station, obj] });
      expect(issues.filter((i) => i.severity === 'error')).toEqual([]);
      const t = trajectory!;
      expect(t.grasps.length).toBe(1);
      const g = t.grasps[0]!;
      const contact = t.gripper[g.startIndex]!;
      // Parallel fingers: contact at the part's width across the jaws (the 5-axis
      // arm leaves the twist free, so measure along the actual jaw direction).
      const T = tcpPose(finch, t.q[g.startIndex]!);
      const width = shapeExtentAlong(shape, mat4FromPose(obj.pose), [T[0]!, T[1]!, T[2]!]);
      if (shape.kind === 'sphere') {
        // Curved part: the rising pads touch it slightly above its equator.
        expect(gripperGap(FINCH_GRIPPER, contact)).toBeLessThanOrEqual(width + 1e-9);
        expect(width - gripperGap(FINCH_GRIPPER, contact)).toBeLessThan(2e-3);
      } else {
        expect(Math.abs(gripperGap(FINCH_GRIPPER, contact) - width)).toBeLessThan(5e-4);
      }
      // The interval starts at the first sample where the opening reaches contact.
      expect(t.gripper[g.startIndex - 1]!).toBeGreaterThan(contact);
      for (let i = 0; i < t.q.length; i++) {
        const live = obstaclesAtSample(t, [station, obj], i);
        const attached = i >= g.startIndex && i <= g.endIndex ? ['part'] : [];
        const rep = checkCollisions(finch, forwardKinematics(finch, t.q[i]!), live, {
          gripperOpening: t.gripper[i]!,
          attachedObstacleIds: attached,
          margin: 0.001,
        });
        for (const p of rep.pairs) {
          if (p.b.kind === 'obstacle' && p.b.id === 'part' && p.a.kind === 'link') {
            expect(p.distance, `sample ${i}`).toBeGreaterThanOrEqual(-1e-6);
          }
        }
      }
      // At contact the fingers just touch the part (within 0.1 mm).
      const live = obstaclesAtSample(t, [obj], g.startIndex);
      const rep = checkCollisions(finch, forwardKinematics(finch, t.q[g.startIndex]!), live, {
        gripperOpening: contact,
        margin: 1e-4,
      });
      expect(rep.pairs.some((p) => p.b.kind === 'obstacle' && p.b.id === 'part')).toBe(true);
      expect(down[15]).toBe(1);
    });
  }

  it('manual path: findGraspTarget contact opening leaves the fingers just touching', () => {
    const tcp = tcpPose(finch, finch.home);
    for (const [, shape] of parts) {
      const obj: Obstacle = { id: 'p', name: 'p', shape, pose: poseFromMat4(tcp), grabbable: true };
      const t = findGraspTarget(finch, tcp, [obj])!;
      const fk = forwardKinematics(finch, finch.home);
      const at = (o: number) =>
        Math.min(
          Infinity,
          ...checkCollisions(finch, fk, [obj], { gripperOpening: o, margin: 0.01 }).pairs.map(
            (p) => p.distance,
          ),
        );
      expect(at(t.contactOpening)).toBeGreaterThanOrEqual(-1e-6);
      expect(at(t.contactOpening)).toBeLessThan(1e-4);
      expect(at(Math.max(0, t.contactOpening - 0.01))).toBeLessThan(0);
    }
  });
});

describe('parallel-linkage grasp quality (regression)', () => {
  it('a 40 × 40 × 50 mm box contacts at a 40 mm gap for any grip height', () => {
    const box: Obstacle['shape'] = { kind: 'box', halfExtents: [0.02, 0.02, 0.025] };
    const tcp = tcpPose(finch, finch.home);
    for (const gz of [-0.015, -0.01, 0, 0.005, 0.01]) {
      // Part centre gz along the approach axis from the TCP.
      const pose = poseFromMat4(mat4Multiply(tcp, mat4FromTranslation([0, 0, gz])));
      const t = findGraspTarget(finch, tcp, [
        { id: 'b', name: 'b', shape: box, pose, grabbable: true },
      ]);
      expect(t, `gz ${gz}`).not.toBeNull();
      expect(Math.abs(gripperGap(FINCH_GRIPPER, t!.contactOpening) - 0.04)).toBeLessThan(5e-4);
    }
  });
});

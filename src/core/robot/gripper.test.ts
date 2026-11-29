import { describe, expect, it } from 'vitest';
import type { Obstacle, Shape } from '../types';
import { getBuiltinRobot, FINCH_GRIPPER } from './library';
import {
  defaultIKTargetMode,
  findGraspTarget,
  gripperLinkAngle,
  gripperLinkFrames,
  gripperLinkLength,
  gripperFingerFrames,
  gripperGap,
  gripperShapes,
  gripperTipDistance,
  gripperToolTransform,
  shapeExtentAlong,
} from './gripper';
import { forwardKinematics, tcpPose } from '../kinematics/fk';
import { analyzeJacobian } from '../kinematics/analysis';
import { checkCollisions } from '../collision/check';
import {
  mat4AxisAngle,
  mat4Column,
  mat4FromTranslation,
  mat4Identity,
  mat4Multiply,
  mat4TransformPoint,
  mat4Translation,
} from '../math/mat4';
import { poseFromMat4 } from '../math/quat';
import { compileDH } from './dh';

const finch = getBuiltinRobot('finch-f5')!;
const spec = FINCH_GRIPPER;

describe('Finch F5 model', () => {
  it('is a 5-joint arm with a gripper, after the 6-axis arms', () => {
    expect(finch.joints.length).toBe(5);
    expect(finch.gripper).toEqual(spec);
    expect(finch.meta.payloadKg).toBe(0.5);
    expect(finch.meta.reach).toBeGreaterThan(0.55);
    expect(finch.meta.reach).toBeLessThan(0.65);
    expect(finch.meta.sphericalWrist).toBe(false);
    expect(defaultIKTargetMode(finch)).toBe('position-axis');
    expect(defaultIKTargetMode(getBuiltinRobot('heron-h6')!)).toBe('pose');
  });

  it('puts the TCP midway between the closed fingertips', () => {
    expect(finch.tool[14]).toBeCloseTo(gripperTipDistance(spec, 0), 15);
    const [l, r] = gripperFingerFrames(spec, 0);
    const tl = mat4TransformPoint(l, [0, 0, spec.fingerLength]);
    const tr = mat4TransformPoint(r, [0, 0, spec.fingerLength]);
    const mid = [(tl[0] + tr[0]) / 2, (tl[1] + tr[1]) / 2, (tl[2] + tr[2]) / 2];
    mid.forEach((v, i) =>
      expect(v).toBeCloseTo(mat4Translation(gripperToolTransform(spec))[i]!, 12),
    );
  });

  it('home pose: claw pointing down, not singular, collision-free', () => {
    const fk = forwardKinematics(finch, finch.home);
    expect(fk.tcp[10]!).toBeCloseTo(-1, 9);
    expect(analyzeJacobian(finch, finch.home).singularity.near).toBe(false);
    expect(checkCollisions(finch, fk, [], { gripperOpening: 0 }).colliding).toBe(false);
    expect(checkCollisions(finch, fk, [], { gripperOpening: 1 }).colliding).toBe(false);
  });

  it('reports a wrist singularity when the approach axis aligns with the roll axis', () => {
    const a = analyzeJacobian(finch, [0, 0.2, 0.4, 0.3, 0]);
    expect(a.singularity.kind).toBe('wrist');
    expect(a.singularity.near).toBe(true);
    // Manipulability uses the 5×5 task Jacobian, not √det(JJᵀ) ≡ 0; it vanishes at the singularity.
    expect(analyzeJacobian(finch, [0, 0.2, 0.4, 0.3, 0]).manipulability).toBeLessThan(1e-9);
    expect(analyzeJacobian(finch, finch.home).manipulability).toBeGreaterThan(1e-4);
  });

  it('leaves the flange free of auto geometry', () => {
    const last = finch.linkShapes[5]!;
    expect(last.some((s) => s.role === 'tool' || s.role === 'flange')).toBe(false);
  });
});

describe('gripper geometry', () => {
  it('gap is linear in the opening and uniform along the parallel fingers', () => {
    expect(gripperGap(spec, 0)).toBe(spec.minGap);
    expect(gripperGap(spec, 1)).toBe(spec.maxGap);
    expect(gripperGap(spec, -1)).toBe(spec.minGap);
    expect(gripperGap(spec, 2)).toBe(spec.maxGap);
    let lastTip = Infinity;
    for (const o of [0, 0.25, 0.5, 0.8, 1]) {
      const [l, r] = gripperFingerFrames(spec, o);
      // Finger bodies stay parallel to flange +Z.
      for (const f of [l, r])
        mat4Column(f, 2).forEach((v, i) => expect(v).toBeCloseTo([0, 0, 1][i]!, 15));
      for (const frac of [0, 0.5, 1]) {
        const pl = mat4TransformPoint(l, [-spec.fingerThickness / 2, 0, frac * spec.fingerLength]);
        const pr = mat4TransformPoint(r, [spec.fingerThickness / 2, 0, frac * spec.fingerLength]);
        // Inner pad surfaces are gripperGap apart all along the finger.
        expect(pl[0] - pr[0]).toBeCloseTo(gripperGap(spec, o), 12);
        expect(pl[1]).toBe(0);
        expect(pl[2]).toBeCloseTo(pr[2], 12);
      }
      // Tips move towards the palm as the claw opens, but never into it.
      const tip = gripperTipDistance(spec, o);
      expect(tip).toBeLessThanOrEqual(lastTip + 1e-12);
      expect(mat4Translation(l)[2]).toBeGreaterThan(spec.palmLength);
      expect(tip).toBeCloseTo(mat4Translation(l)[2] + spec.fingerLength, 12);
      lastTip = tip;
    }
    expect(gripperLinkAngle(spec, 0)).toBe(0);
    expect(gripperLinkAngle(spec, 1)).toBeCloseTo(Math.PI / 4, 12);
  });

  it('links form parallelograms with the fingers', () => {
    const len = gripperLinkLength(spec);
    for (const o of [0, 0.4, 1]) {
      const links = gripperLinkFrames(spec, o);
      expect(links.length).toBe(4);
      const [l, r] = gripperFingerFrames(spec, o);
      links.forEach((frame, k) => {
        const finger = k < 2 ? l : r;
        const end = mat4TransformPoint(frame, [0, 0, len]);
        // Bar ends lie on the finger's centre line (x) and move with it.
        expect(end[0]).toBeCloseTo(mat4Translation(finger)[0], 12);
        // All bars of one finger are parallel.
        mat4Column(frame, 2).forEach((v, i) =>
          expect(v).toBeCloseTo(mat4Column(links[k < 2 ? 0 : 2]!, 2)[i]!, 12),
        );
      });
      // Driver bar ends at the finger frame origin height.
      expect(mat4TransformPoint(links[0]!, [0, 0, len])[2]).toBeCloseTo(mat4Translation(l)[2], 12);
    }
  });

  it('shapes: palm cylinder, two finger boxes along the fingers, four link bars', () => {
    const shapes = gripperShapes(spec, 0.3);
    expect(shapes.map((s) => s.shape.kind)).toEqual([
      'cylinder',
      'box',
      'box',
      'box',
      'box',
      'box',
      'box',
    ]);
    expect(shapes.every((s) => s.role === 'tool')).toBe(true);
    const [l] = gripperFingerFrames(spec, 0.3);
    const fingerCentre = mat4Translation(shapes[1]!.pose);
    const expected = mat4TransformPoint(l, [0, 0, spec.fingerLength / 2]);
    fingerCentre.forEach((v, i) => expect(v).toBeCloseTo(expected[i]!, 12));
  });

  it('shape extents along a direction', () => {
    const I = mat4Identity();
    expect(shapeExtentAlong({ kind: 'sphere', radius: 0.02 }, I, [1, 0, 0])).toBeCloseTo(0.04);
    expect(
      shapeExtentAlong({ kind: 'box', halfExtents: [0.01, 0.02, 0.03] }, I, [0, 1, 0]),
    ).toBeCloseTo(0.04);
    const rot = mat4AxisAngle([0, 0, 1], Math.PI / 4);
    expect(
      shapeExtentAlong({ kind: 'box', halfExtents: [0.01, 0.01, 0.03] }, rot, [1, 0, 0]),
    ).toBeCloseTo(0.02 * Math.SQRT2, 12);
    expect(
      shapeExtentAlong({ kind: 'cylinder', radius: 0.01, halfHeight: 0.05 }, I, [1, 0, 0]),
    ).toBeCloseTo(0.02);
    expect(
      shapeExtentAlong({ kind: 'capsule', radius: 0.01, halfHeight: 0.05 }, I, [0, 0, 1]),
    ).toBeCloseTo(0.12);
  });
});

describe('findGraspTarget', () => {
  const tcp = tcpPose(finch, finch.home);
  const at = (
    id: string,
    shape: Shape,
    local: [number, number, number],
    grabbable = true,
  ): Obstacle => ({
    id,
    name: id,
    shape,
    pose: poseFromMat4(mat4Multiply(tcp, mat4FromTranslation(local))),
    grabbable,
  });
  const cube = (h: number): Shape => ({ kind: 'box', halfExtents: [h, h, h] });

  it('finds a part centred between the fingers with the contact opening', () => {
    const t = findGraspTarget(finch, tcp, [at('a', cube(0.015), [0, 0, -0.01])]);
    expect(t?.obstacleId).toBe('a');
    expect(t!.contactOpening).toBeCloseTo((0.03 - spec.minGap) / (spec.maxGap - spec.minGap), 9); // bisection on the finger boxes
    expect(gripperGap(spec, t!.contactOpening)).toBeCloseTo(0.03, 9);
    // offset = TCP⁻¹ · object
    expect(mat4Translation(t!.offset)[2]).toBeCloseTo(-0.01, 12);
  });

  it('ignores fixtures, parts outside the jaws or too wide, and picks the nearest', () => {
    expect(findGraspTarget(finch, tcp, [at('f', cube(0.015), [0, 0, 0], false)])).toBeNull();
    expect(findGraspTarget(finch, tcp, [at('far', cube(0.015), [0, 0, -0.2])])).toBeNull();
    expect(findGraspTarget(finch, tcp, [at('side', cube(0.015), [0.05, 0, 0])])).toBeNull();
    expect(findGraspTarget(finch, tcp, [at('off', cube(0.005), [0, 0.03, 0])])).toBeNull();
    expect(findGraspTarget(finch, tcp, [at('wide', cube(0.04), [0, 0, 0])])).toBeNull();
    const pick = findGraspTarget(finch, tcp, [
      at('b', { kind: 'sphere', radius: 0.012 }, [0, 0, -0.03]),
      at('c', { kind: 'cylinder', radius: 0.01, halfHeight: 0.02 }, [0, 0, -0.005]),
    ]);
    expect(pick?.obstacleId).toBe('c');
    // A robot without a gripper never grasps.
    expect(
      findGraspTarget(getBuiltinRobot('heron-h6')!, tcp, [at('a', cube(0.015), [0, 0, 0])]),
    ).toBeNull();
  });

  it('small parts close fully (contactOpening 0)', () => {
    const t = findGraspTarget(finch, tcp, [at('s', cube(0.001), [0, 0, 0])]);
    expect(t?.contactOpening).toBe(0);
  });
});

describe('collision with gripper and held parts', () => {
  const fk = forwardKinematics(finch, finch.home);
  const tcp = fk.tcp;
  const part: Obstacle = {
    id: 'part',
    name: 'part',
    shape: { kind: 'box', halfExtents: [0.015, 0.015, 0.015] },
    pose: poseFromMat4(mat4Multiply(tcp, mat4FromTranslation([0, 0, -0.01]))),
    grabbable: true,
  };

  it('a part between closed fingers collides with the gripper unless attached', () => {
    const rep = checkCollisions(finch, fk, [part], { gripperOpening: 0 });
    expect(rep.colliding).toBe(true);
    expect(rep.links[5]).toBe(true);
    expect(rep.obstacles.part).toBe(true);
    // Shape indices beyond the link's own collision shapes are gripper shapes.
    expect(
      rep.pairs.some((p) => p.a.kind === 'link' && p.a.shape >= finch.collisionShapes[5]!.length),
    ).toBe(true);
    const held = checkCollisions(finch, fk, [part], {
      gripperOpening: 0,
      attachedObstacleIds: ['part'],
    });
    expect(held.colliding).toBe(false);
    // Open fingers clear it.
    expect(checkCollisions(finch, fk, [part], { gripperOpening: 1 }).colliding).toBe(false);
  });

  it('a held part is checked against other obstacles', () => {
    const fixture: Obstacle = {
      id: 'fix',
      name: 'fixture',
      shape: { kind: 'box', halfExtents: [0.05, 0.05, 0.01] },
      pose: poseFromMat4(mat4Multiply(tcp, mat4FromTranslation([0, 0, -0.03]))),
    };
    const rep = checkCollisions(finch, fk, [part, fixture], {
      gripperOpening: 0.4,
      attachedObstacleIds: ['part'],
    });
    expect(rep.colliding).toBe(true);
    expect(rep.obstacles).toEqual({ part: true, fix: true });
    expect(rep.pairs.some((p) => p.a.kind === 'obstacle' && p.b.kind === 'obstacle')).toBe(true);
    // Unattached obstacles are never checked against each other.
    const free = checkCollisions(finch, fk, [part, fixture], { gripperOpening: 1 });
    expect(free.pairs.some((p) => p.a.kind === 'obstacle')).toBe(false);
  });

  it('robots compiled with a gripper get it in their allowed pairs computation', () => {
    const src = finch.source;
    if (src.kind !== 'dh') throw new Error('expected DH');
    const m = compileDH('standard', src.rows, {
      tool: finch.tool,
      home: finch.home,
      gripper: spec,
    });
    expect(m.gripper).toEqual(spec);
    expect(m.allowedCollisionPairs).toEqual(finch.allowedCollisionPairs);
  });
});

/**
 * Gripper types (claw, parallel jaw, vacuum cup), the preset catalogue, and
 * mounting / swapping / removing grippers on any robot, including grasping,
 * pick-and-place planning and scene-file round trips.
 */
import { describe, expect, it } from 'vitest';
import {
  BUILTIN_ROBOTS,
  FILE_VERSION,
  GRIPPER_PRESETS,
  SCENE_FORMAT,
  SceneParseError,
  VACUUM_REACH,
  checkCollisions,
  compileDH,
  findGraspTarget,
  findGripperPreset,
  forwardKinematics,
  getBuiltinRobot,
  getGripperPreset,
  gripperFingerFrames,
  gripperGap,
  gripperShapes,
  gripperTipDistance,
  gripperToolTransform,
  hasFingers,
  obstaclesAtSample,
  parseSceneFile,
  planProgram,
  poseFromMat4,
  robotFromSceneEntry,
  sameGripper,
  serializeScene,
  solveAnalyticIK,
  supportsAnalyticIK,
  tcpPose,
  vacuumLipCompliance,
  validateGripper,
  withGripper,
} from '@core';
import type {
  GripperSpec,
  JointVector,
  Mat4,
  Obstacle,
  ParallelGripperSpec,
  Program,
  RobotModel,
  SceneFile,
  Shape,
  VacuumGripperSpec,
} from '@core';
import { chain, distance, expectMat4Close, mul, position, trans } from './helpers';

function builtin(id: string): RobotModel {
  const m = getBuiltinRobot(id);
  if (!m) throw new Error(`missing robot ${id}`);
  return m;
}

function preset(id: string): GripperSpec {
  const p = getGripperPreset(id);
  if (!p) throw new Error(`missing preset ${id}`);
  return p.spec;
}

function part(id: string, shape: Shape, pose: Mat4, grabbable = true): Obstacle {
  return { id, name: id, shape, pose: poseFromMat4(pose), grabbable };
}

const PARALLEL_S = preset('parallel-s') as ParallelGripperSpec;
const VACUUM_L = preset('vacuum-l') as VacuumGripperSpec;

// ---------------------------------------------------------------------------
// Catalogue and per-type geometry
// ---------------------------------------------------------------------------

describe('gripper catalogue', () => {
  it('has two sizes of each type with unique ids, all passing file validation', () => {
    expect(GRIPPER_PRESETS.map((p) => p.id)).toEqual([
      'claw-s',
      'claw-l',
      'parallel-s',
      'parallel-l',
      'vacuum-s',
      'vacuum-l',
    ]);
    for (const p of GRIPPER_PRESETS) {
      expect(validateGripper(JSON.parse(JSON.stringify(p.spec)))).toEqual(p.spec);
      expect(findGripperPreset(p.spec)).toBe(p);
      expect(findGripperPreset({ ...p.spec, strokeTime: p.spec.strokeTime + 1 })).toBeUndefined();
    }
  });

  it('the Finch carries the Claw S preset', () => {
    expect(findGripperPreset(builtin('finch-f5').gripper)?.id).toBe('claw-s');
  });

  it('the tool transform reaches the working end along flange +Z', () => {
    for (const { spec } of GRIPPER_PRESETS) {
      expectMat4Close(gripperToolTransform(spec), trans(0, 0, gripperTipDistance(spec)), 0);
    }
    expect(gripperTipDistance(VACUUM_L)).toBeCloseTo(VACUUM_L.stemLength + VACUUM_L.cupHeight, 12);
  });

  it('parallel-jaw fingers slide straight: tips at a fixed depth, gap linear in the opening', () => {
    const s = PARALLEL_S;
    for (const o of [0, 0.3, 0.7, 1]) {
      const [l, r] = gripperFingerFrames(s, o);
      // Pure translations at the end of the body, mirrored about the flange YZ plane.
      expectMat4Close(
        l,
        trans(gripperGap(s, o) / 2 + s.fingerThickness / 2, 0, s.bodyLength),
        1e-15,
      );
      expectMat4Close(
        r,
        trans(-(gripperGap(s, o) / 2 + s.fingerThickness / 2), 0, s.bodyLength),
        1e-15,
      );
      // Inner pad surfaces are exactly gripperGap apart.
      const inner =
        position(l)[0] - s.fingerThickness / 2 - (position(r)[0] + s.fingerThickness / 2);
      expect(inner).toBeCloseTo(gripperGap(s, o), 12);
      expect(gripperTipDistance(s, o)).toBe(s.bodyLength + s.fingerLength);
    }
  });

  it('collision shapes per type: claw 7, parallel 3, vacuum 2; open fingers stay inside the body width', () => {
    expect(gripperShapes(preset('claw-s'), 1)).toHaveLength(7);
    for (const id of ['parallel-s', 'parallel-l']) {
      const s = preset(id) as ParallelGripperSpec;
      const shapes = gripperShapes(s, 1);
      expect(shapes).toHaveLength(3);
      const outer = s.maxGap / 2 + s.fingerThickness;
      expect(outer).toBeLessThanOrEqual(s.bodyWidth / 2);
    }
    const v = gripperShapes(VACUUM_L, 0);
    expect(v).toHaveLength(2);
    // The cup collider stops short of the compliant lip.
    const cup = v[1];
    if (!cup || cup.shape.kind !== 'cylinder') throw new Error('expected a cup cylinder');
    const end = (cup.pose[14] ?? 0) + cup.shape.halfHeight;
    expect(gripperTipDistance(VACUUM_L) - end).toBeCloseTo(vacuumLipCompliance(VACUUM_L), 12);
  });

  it('hasFingers distinguishes finger grippers from the vacuum cup', () => {
    expect(GRIPPER_PRESETS.map((p) => hasFingers(p.spec))).toEqual([
      true,
      true,
      true,
      true,
      false,
      false,
    ]);
  });
});

// ---------------------------------------------------------------------------
// Mounting, swapping and removing
// ---------------------------------------------------------------------------

describe('withGripper', () => {
  it('mounts every preset on every built-in arm', () => {
    for (const robot of BUILTIN_ROBOTS) {
      for (const { id, spec } of GRIPPER_PRESETS) {
        const m = withGripper(robot, spec);
        const label = `${robot.id} + ${id}`;
        expect(m.gripper, label).toEqual(spec);
        expect(m.id).toBe(robot.id);
        expect(m.source).toBe(robot.source);
        expectMat4Close(m.tool, gripperToolTransform(spec), 0, label);
        // The bare-flange disc and stub give way to the gripper.
        const last = m.linkShapes[m.joints.length] ?? [];
        expect(
          last.some((s) => s.role === 'tool' || s.role === 'flange'),
          label,
        ).toBe(false);
        // TCP = flange · tool.
        const fk = forwardKinematics(m, m.home);
        expectMat4Close(fk.tcp, mul(fk.flange, gripperToolTransform(spec)), 1e-12, label);
        // Home pose is free of self-collision with the gripper open and closed.
        for (const opening of [0, 1]) {
          const rep = checkCollisions(m, fk, [], { gripperOpening: opening });
          expect(rep.colliding, `${label} @ ${opening}`).toBe(false);
        }
        // The input model is untouched.
        expect(robot.tool).not.toBe(m.tool);
      }
    }
  });

  it('removing a gripper restores the bare robot exactly', () => {
    for (const robot of BUILTIN_ROBOTS.filter((r) => !r.gripper)) {
      const off = withGripper(withGripper(robot, preset('parallel-l')), null);
      expect(off.gripper).toBeUndefined();
      expect(off.bare).toBeUndefined();
      expectMat4Close(off.tool, robot.tool, 0);
      expect(off.linkShapes).toBe(robot.linkShapes);
      expect(off.collisionShapes).toBe(robot.collisionShapes);
      expect(off.allowedCollisionPairs).toEqual(robot.allowedCollisionPairs);
      expect(off.meta.reach).toBeCloseTo(robot.meta.reach, 12);
    }
    // Removing from a robot without a gripper is a no-op.
    const k = builtin('kestrel-c6');
    expect(withGripper(k, null)).toBe(k);
  });

  it('the Finch can lose its claw (bare flange with a tool stub) and get it back', () => {
    const finch = builtin('finch-f5');
    const bare = withGripper(finch, null);
    expect(bare.gripper).toBeUndefined();
    expect(bare.tool[14]).toBeCloseTo(0.03, 12);
    const last = bare.linkShapes[bare.joints.length] ?? [];
    expect(last.some((s) => s.role === 'tool')).toBe(true);
    expect(last.some((s) => s.role === 'flange')).toBe(true);
    const again = withGripper(bare, preset('claw-s'));
    expectMat4Close(again.tool, finch.tool, 0);
    expect(again.linkShapes).toEqual(finch.linkShapes);
    expect(again.allowedCollisionPairs).toEqual(finch.allowedCollisionPairs);
  });

  it('swapping grippers equals mounting the new one on the bare robot', () => {
    const k = builtin('heron-h6');
    const direct = withGripper(k, VACUUM_L);
    const swapped = withGripper(withGripper(k, preset('claw-l')), VACUUM_L);
    expectMat4Close(swapped.tool, direct.tool, 0);
    expect(swapped.linkShapes).toEqual(direct.linkShapes);
    expect(swapped.collisionShapes).toEqual(direct.collisionShapes);
    expect(swapped.allowedCollisionPairs).toEqual(direct.allowedCollisionPairs);
    expect(swapped.bare).toEqual(direct.bare);
  });

  it('closed-form IK still solves grasp poses with a gripper mounted', () => {
    for (const robot of BUILTIN_ROBOTS) {
      if (!supportsAnalyticIK(robot)) continue;
      for (const id of ['claw-l', 'parallel-s', 'vacuum-l']) {
        const m = withGripper(robot, preset(id));
        expect(supportsAnalyticIK(m), `${robot.id} + ${id}`).toBe(true);
        const q = m.home.map((v, i) => v + 0.15 * Math.sin(i + 1));
        const target = tcpPose(m, q);
        const sols = solveAnalyticIK(m, target).filter((s) => s.withinLimits);
        expect(sols.length, `${robot.id} + ${id}`).toBeGreaterThan(0);
        for (const s of sols) {
          expect(distance(position(tcpPose(m, s.q)), position(target))).toBeLessThan(1e-6);
        }
      }
    }
  });

  it('compileDH with a gripper keeps the given tool as the bare flange', () => {
    const k = builtin('kestrel-c6');
    if (k.source.kind !== 'dh') throw new Error('expected DH');
    const m = compileDH(k.source.convention, k.source.rows, { tool: k.tool, gripper: VACUUM_L });
    expect(m.gripper).toEqual(VACUUM_L);
    expectMat4Close(m.tool, gripperToolTransform(VACUUM_L), 0);
    expectMat4Close(m.bare?.tool ?? new Float64Array(16), k.tool, 0);
  });

  it('sameGripper compares structurally', () => {
    expect(sameGripper(undefined, undefined)).toBe(true);
    expect(sameGripper(PARALLEL_S, undefined)).toBe(false);
    expect(sameGripper(PARALLEL_S, { ...PARALLEL_S })).toBe(true);
    expect(sameGripper(PARALLEL_S, { ...PARALLEL_S, maxGap: 0.051 })).toBe(false);
    expect(sameGripper(PARALLEL_S, VACUUM_L)).toBe(false);
  });
});

// ---------------------------------------------------------------------------
// Grasping
// ---------------------------------------------------------------------------

describe('parallel-jaw grasping', () => {
  const m = withGripper(builtin('kestrel-c6'), PARALLEL_S);
  const tcp = tcpPose(m, m.home);
  const width = 0.03;
  const block: Shape = { kind: 'box', halfExtents: [width / 2, 0.01, 0.012] };

  it('finds a part between the jaws and closes exactly onto its width', () => {
    const g = findGraspTarget(m, tcp, [part('p', block, chain(tcp, trans(0, 0, -0.01)))]);
    expect(g?.obstacleId).toBe('p');
    expect(gripperGap(PARALLEL_S, g?.contactOpening ?? NaN)).toBeCloseTo(width, 6);
  });

  it('rejects parts wider than the jaws, beyond the tips or beside the fingers', () => {
    const wide: Shape = { kind: 'box', halfExtents: [0.03, 0.01, 0.01] };
    expect(findGraspTarget(m, tcp, [part('w', wide, tcp)])).toBeNull();
    expect(findGraspTarget(m, tcp, [part('a', block, chain(tcp, trans(0, 0, 0.05)))])).toBeNull();
    expect(findGraspTarget(m, tcp, [part('s', block, chain(tcp, trans(0, 0.05, 0)))])).toBeNull();
  });
});

describe('vacuum grasping', () => {
  const m = withGripper(builtin('corvid-p6'), VACUUM_L);
  const tcp = tcpPose(m, m.home);
  const h = 0.015;
  const box: Shape = { kind: 'box', halfExtents: [0.04, 0.04, h] };
  /** Part whose near face is `gap` beyond the lip (negative: pressed into it). */
  const at = (gap: number, dx = 0, shape = box) =>
    part(
      'p',
      shape,
      chain(tcp, trans(dx, 0, gap + (shape.kind === 'box' ? shape.halfExtents[2] : 0))),
    );

  it('picks up a part resting against the lip, with suction fully on', () => {
    for (const gap of [0, 0.002, VACUUM_REACH, -vacuumLipCompliance(VACUUM_L)]) {
      const g = findGraspTarget(m, tcp, [at(gap)]);
      expect(g?.obstacleId, `gap ${gap}`).toBe('p');
      expect(g?.contactOpening).toBe(0);
    }
  });

  it('a part pressed into the soft lip does not collide with the cup', () => {
    const fk = forwardKinematics(m, m.home);
    const rep = checkCollisions(m, fk, [at(-vacuumLipCompliance(VACUUM_L) * 0.9)], {
      gripperOpening: 1,
    });
    expect(rep.colliding).toBe(false);
  });

  it('rejects parts too far away, pressed through the lip, off the face or too small to seal', () => {
    expect(findGraspTarget(m, tcp, [at(VACUUM_REACH + 0.002)])).toBeNull();
    expect(findGraspTarget(m, tcp, [at(-0.01)])).toBeNull();
    expect(findGraspTarget(m, tcp, [at(0, 0.05)])).toBeNull();
    const tiny: Shape = { kind: 'box', halfExtents: [0.01, 0.01, 0.01] };
    expect(findGraspTarget(m, tcp, [at(0, 0, tiny)])).toBeNull();
    expect(findGraspTarget(m, tcp, [{ ...at(0), grabbable: false }])).toBeNull();
  });

  it('chooses the part whose face is closest to the lip', () => {
    const near = { ...at(0.001), id: 'near' };
    const far = { ...at(0.003), id: 'far' };
    expect(findGraspTarget(m, tcp, [far, near])?.obstacleId).toBe('near');
  });
});

// ---------------------------------------------------------------------------
// Pick and place with each type
// ---------------------------------------------------------------------------

function pickAndPlace(model: RobotModel, shape: Shape, partPose: Mat4, qPlace: JointVector) {
  const s = model.gripper;
  if (!s) throw new Error('no gripper');
  const wp = (q: JointVector) => ({ q: [...q], pose: poseFromMat4(tcpPose(model, q)) });
  const obstacles = [part('part', shape, partPose)];
  const stroke = s.strokeTime + 0.1;
  const program: Program = {
    name: 'pick',
    start: [...model.home],
    gripperStart: 1,
    moves: [
      { id: 'grip', type: 'gripper', action: 'close', duration: stroke },
      { id: 'carry', type: 'joint', target: wp(qPlace), profile: 'quintic', speed: 0.5 },
      { id: 'release', type: 'gripper', action: 'open', duration: stroke },
    ],
  };
  const plan = planProgram(model, program, { obstacles });
  expect(plan.issues).toEqual([]);
  if (!plan.trajectory) throw new Error('no trajectory');
  return { traj: plan.trajectory, obstacles };
}

describe('pick and place with a mounted gripper', () => {
  for (const id of ['parallel-l', 'vacuum-l', 'claw-l']) {
    it(`${id} on the Heron carries the part and leaves it at the place pose`, () => {
      const m = withGripper(builtin('heron-h6'), preset(id));
      const tcp = tcpPose(m, m.home);
      const spec = preset(id);
      // A 40 mm cube: between the fingers, or with its top face on the cup lip.
      const shape: Shape = { kind: 'box', halfExtents: [0.02, 0.02, 0.02] };
      const pose =
        spec.kind === 'vacuum' ? chain(tcp, trans(0, 0, 0.02)) : chain(tcp, trans(0, 0, -0.015));
      const qPlace = m.home.map((v, i) => (i === 0 ? v + 0.8 : v));
      const { traj, obstacles } = pickAndPlace(m, shape, pose, qPlace);
      expect(traj.grasps.map((g) => g.obstacleId)).toEqual(['part']);
      // Vacuum closes fully; finger grippers stop on the part.
      const held = traj.gripper[traj.grasps[0]?.startIndex ?? 0] ?? NaN;
      if (spec.kind === 'vacuum') expect(held).toBeCloseTo(0, 6);
      else expect(gripperGap(spec, held)).toBeCloseTo(0.04, 4);
      const end = obstaclesAtSample(traj, obstacles, traj.t.length - 1)[0];
      if (!end) throw new Error('part missing');
      const expected = mul(tcpPose(m, qPlace), traj.grasps[0]?.offset ?? new Float64Array(16));
      expect(distance(end.pose.position, position(expected))).toBeLessThan(1e-9);
      expect(distance(end.pose.position, position(pose))).toBeGreaterThan(0.1);
    });
  }

  it('after removing the gripper, grip moves warn and act as waits', () => {
    const m = withGripper(builtin('finch-f5'), null);
    const plan = planProgram(m, {
      name: 'x',
      start: [...m.home],
      moves: [{ id: 'g', type: 'gripper', action: 'close', duration: 0.3 }],
    });
    expect(plan.issues.map((i) => [i.moveId, i.severity])).toEqual([['g', 'warning']]);
  });
});

// ---------------------------------------------------------------------------
// Scene files
// ---------------------------------------------------------------------------

function scene(robot: SceneFile['robot'], model: RobotModel): SceneFile {
  return {
    format: SCENE_FORMAT,
    version: FILE_VERSION,
    robot,
    q: [...model.home],
    obstacles: [],
    program: { name: 'p', start: [...model.home], moves: [] },
  };
}

describe('scene files with grippers', () => {
  it('a built-in with a mounted gripper round-trips and rebuilds the mounted robot', () => {
    const k = builtin('kestrel-c6');
    const text = serializeScene(scene({ builtin: 'kestrel-c6', gripper: VACUUM_L }, k));
    const back = parseSceneFile(text);
    expect(serializeScene(back)).toBe(text);
    const model = robotFromSceneEntry(back.robot);
    expect(model.gripper).toEqual(VACUUM_L);
    expectMat4Close(model.tool, withGripper(k, VACUUM_L).tool, 0);
  });

  it('gripper: null removes a built-in default gripper; no key keeps the built-in by identity', () => {
    const finch = builtin('finch-f5');
    const off = robotFromSceneEntry(
      parseSceneFile(serializeScene(scene({ builtin: 'finch-f5', gripper: null }, finch))).robot,
    );
    expect(off.gripper).toBeUndefined();
    expect(robotFromSceneEntry({ builtin: 'finch-f5' })).toBe(finch);
  });

  it('a custom robot stores its bare tool and the gripper separately', () => {
    const k = builtin('corvid-p6');
    const m = withGripper(k, PARALLEL_S);
    const entry: SceneFile['robot'] = {
      custom: m.source,
      name: 'Custom arm',
      tool: Array.from(m.bare?.tool ?? []),
      gripper: PARALLEL_S,
    };
    const model = robotFromSceneEntry(parseSceneFile(serializeScene(scene(entry, k))).robot);
    expect(model.gripper).toEqual(PARALLEL_S);
    expectMat4Close(model.tool, m.tool, 1e-15);
    expectMat4Close(model.bare?.tool ?? new Float64Array(16), k.tool, 1e-15);
  });

  it('invalid gripper specs are rejected with the field path', () => {
    const k = builtin('kestrel-c6');
    const bad = (gripper: unknown) => {
      const s = scene({ builtin: 'kestrel-c6' }, k) as unknown as {
        robot: Record<string, unknown>;
      };
      s.robot.gripper = gripper;
      return () => parseSceneFile(JSON.stringify(s));
    };
    expect(bad({ kind: 'magnet' })).toThrow(/robot\.gripper\.kind must be one of/);
    expect(bad({ ...VACUUM_L, cupRadius: -1 })).toThrow(
      /robot\.gripper\.cupRadius must be a positive number/,
    );
    expect(bad({ ...PARALLEL_S, maxGap: 0.001 })).toThrow(
      /robot\.gripper\.maxGap must be greater than minGap/,
    );
    expect(bad({ ...PARALLEL_S, bodyDepth: undefined })).toThrow(SceneParseError);
  });
});

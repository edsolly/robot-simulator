/**
 * Collision distance queries against analytic expectations, robot/obstacle
 * checks, and scene/program/CSV serialisation.
 */
import { describe, expect, it } from 'vitest';
import {
  BUILTIN_ROBOTS,
  FILE_VERSION,
  PROGRAM_FORMAT,
  SCENE_FORMAT,
  SceneParseError,
  checkCollisions,
  forwardKinematics,
  getBuiltinRobot,
  parseProgram,
  parseSceneFile,
  planProgram,
  poseFromMat4,
  robotFromSceneEntry,
  serializeProgram,
  serializeScene,
  shapeDistance,
  tcpPose,
  trajectoryToCSV,
} from '@core';
import type { Obstacle, Program, RobotModel, SceneFile, Shape } from '@core';
import {
  BUILTIN_IDS,
  chain,
  expectMat4Close,
  identity,
  position,
  rotX,
  rotY,
  rotZ,
  trans,
} from './helpers';

function builtin(id: string): RobotModel {
  const m = getBuiltinRobot(id);
  if (!m) throw new Error(`built-in robot ${id} missing`);
  return m;
}

const sphere = (radius: number): Shape => ({ kind: 'sphere', radius });
const capsule = (radius: number, halfHeight: number): Shape => ({
  kind: 'capsule',
  radius,
  halfHeight,
});
const box = (x: number, y: number, z: number): Shape => ({ kind: 'box', halfExtents: [x, y, z] });

// ---------------------------------------------------------------------------
// shapeDistance
// ---------------------------------------------------------------------------

describe('shapeDistance (analytic)', () => {
  const I = identity();

  it.each([
    ['separated', trans(1, 0, 0), 0.7],
    ['diagonal', trans(0.6, 0.8, 0), 0.7],
    ['touching', trans(0.3, 0, 0), 0],
    ['penetrating', trans(0.25, 0, 0), -0.05],
  ])('sphere–sphere %s', (_n, pose, expected) => {
    // Radii 0.1 and 0.2: distance = |c1 − c2| − 0.3.
    expect(shapeDistance(sphere(0.1), I, sphere(0.2), pose)).toBeCloseTo(expected, 9);
  });

  it.each([
    // Capsule along Z, radius 0.1, segment z ∈ [−0.5, 0.5]; sphere radius 0.1.
    ['beside the segment', trans(0.5, 0, 0.2), 0.5 - 0.2],
    ['beyond the end cap', trans(0, 0, 1.0), 1.0 - 0.5 - 0.2],
    ['diagonal from the cap', trans(0.3, 0, 0.9), 0.5 - 0.2],
    ['penetrating the side', trans(0.15, 0, -0.3), -0.05],
  ])('capsule–sphere %s', (_n, pose, expected) => {
    expect(shapeDistance(capsule(0.1, 0.5), I, sphere(0.1), pose)).toBeCloseTo(expected, 9);
  });

  it('capsule pose is respected (capsule rotated onto X)', () => {
    // Ry(90°) maps local Z onto world X; sphere above the end at x = 0.5 is 0.4 − 0.2 away.
    expect(
      shapeDistance(capsule(0.1, 0.5), rotY(Math.PI / 2), sphere(0.1), trans(0.5, 0, 0.4)),
    ).toBeCloseTo(0.2, 9);
  });

  it.each([
    // Box half extents (0.5, 0.3, 0.2); sphere radius 0.1.
    ['face', trans(1, 0, 0), 0.4],
    ['edge', trans(1, 0.7, 0), Math.hypot(0.5, 0.4) - 0.1],
    ['corner', trans(1, 1, 1), Math.sqrt(0.25 + 0.49 + 0.64) - 0.1],
    ['penetrating face', trans(0.55, 0, 0), -0.05],
  ])('box–sphere %s', (_n, pose, expected) => {
    expect(shapeDistance(box(0.5, 0.3, 0.2), I, sphere(0.1), pose)).toBeCloseTo(expected, 9);
  });

  it('sphere centre inside a box is negative', () => {
    expect(shapeDistance(box(0.5, 0.3, 0.2), I, sphere(0.1), trans(0.1, 0, 0))).toBeLessThan(-0.1);
  });

  it('rotated box', () => {
    // 90° about Z: the 0.3 half extent now lies along X.
    expect(
      shapeDistance(box(0.5, 0.3, 0.2), rotZ(Math.PI / 2), sphere(0.1), trans(1, 0, 0)),
    ).toBeCloseTo(0.6, 9);
    // Cube rotated 45° about Z presents an edge at x = 0.5·√2.
    expect(
      shapeDistance(box(0.5, 0.5, 0.5), rotZ(Math.PI / 4), sphere(0.1), trans(1, 0, 0)),
    ).toBeCloseTo(1 - 0.5 * Math.SQRT2 - 0.1, 9);
    // Translated and rotated box, sphere offset along the box's local Y.
    const pose = chain(trans(2, 1, 0), rotX(Math.PI / 2));
    // Local Y maps to world Z; local half extent 0.3 along Y → 0.3 along world Z.
    expect(shapeDistance(box(0.5, 0.3, 0.2), pose, sphere(0.1), trans(2, 1, 1))).toBeCloseTo(
      0.6,
      9,
    );
  });

  it('capsule–capsule parallel and crossed', () => {
    expect(shapeDistance(capsule(0.1, 0.5), I, capsule(0.05, 0.3), trans(1, 0, 0))).toBeCloseTo(
      0.85,
      9,
    );
    // Second capsule along X, raised 0.5 along Y: closest points are the two centres.
    expect(
      shapeDistance(
        capsule(0.1, 0.5),
        I,
        capsule(0.05, 0.3),
        chain(trans(0, 0.5, 0), rotY(Math.PI / 2)),
      ),
    ).toBeCloseTo(0.35, 9);
    // Crossing through each other.
    expect(shapeDistance(capsule(0.1, 0.5), I, capsule(0.1, 0.5), rotY(Math.PI / 2))).toBeLessThan(
      0,
    );
  });

  it('is symmetric', () => {
    const pairs: [Shape, Shape][] = [
      [sphere(0.1), capsule(0.05, 0.4)],
      [box(0.2, 0.3, 0.1), sphere(0.15)],
      [capsule(0.1, 0.2), box(0.1, 0.1, 0.4)],
    ];
    const pa = chain(trans(0.1, -0.2, 0.3), rotX(0.4));
    const pb = chain(trans(0.7, 0.2, 0.1), rotZ(1.1), rotY(0.3));
    for (const [a, b] of pairs) {
      expect(shapeDistance(a, pa, b, pb)).toBeCloseTo(shapeDistance(b, pb, a, pa), 6);
    }
  });
});

// ---------------------------------------------------------------------------
// checkCollisions
// ---------------------------------------------------------------------------

function obstacleAt(id: string, shape: Shape, x: number, y: number, z: number): Obstacle {
  return { id, name: id, shape, pose: { position: [x, y, z], quaternion: [0, 0, 0, 1] } };
}

describe.each(BUILTIN_IDS)('%s collisions', (id) => {
  it('home pose has no self-collision', () => {
    const model = builtin(id);
    const report = checkCollisions(model, forwardKinematics(model, model.home), [], {
      selfCollision: true,
    });
    expect(report.colliding, JSON.stringify(report.pairs)).toBe(false);
    expect(report.links).toHaveLength(model.joints.length + 1);
    expect(report.links.every((l) => !l)).toBe(true);
  });

  it('zero pose has no self-collision', () => {
    const model = builtin(id);
    const report = checkCollisions(model, forwardKinematics(model, [0, 0, 0, 0, 0, 0]), [], {
      selfCollision: true,
    });
    expect(report.colliding, JSON.stringify(report.pairs)).toBe(false);
  });

  it('obstacle at the flange flags the last link and that obstacle', () => {
    const model = builtin(id);
    const fk = forwardKinematics(model, model.home);
    const [x, y, z] = position(fk.flange);
    const ob = obstacleAt('probe', sphere(0.03), x, y, z);
    const far = obstacleAt('far', sphere(0.1), 50, 50, 50);
    const report = checkCollisions(model, fk, [ob, far]);
    expect(report.colliding).toBe(true);
    expect(report.links[model.joints.length]).toBe(true);
    expect(report.links[0]).toBe(false);
    expect(report.obstacles.probe).toBe(true);
    expect(report.obstacles.far).toBe(false);
    const pair = report.pairs.find(
      (p) =>
        (p.a.kind === 'obstacle' && p.a.id === 'probe') ||
        (p.b.kind === 'obstacle' && p.b.id === 'probe'),
    );
    expect(pair).toBeDefined();
    expect(pair?.distance ?? 1).toBeLessThan(0);
  });

  it('obstacle at the TCP is detected', () => {
    const model = builtin(id);
    const fk = forwardKinematics(model, model.home);
    const [x, y, z] = position(tcpPose(model, model.home));
    const report = checkCollisions(model, fk, [obstacleAt('tcp', sphere(0.05), x, y, z)]);
    expect(report.obstacles.tcp).toBe(true);
    expect(report.colliding).toBe(true);
  });

  it('far obstacle produces no collision; margin reports near pairs only', () => {
    const model = builtin(id);
    const fk = forwardKinematics(model, model.home);
    const report = checkCollisions(model, fk, [obstacleAt('far', box(0.2, 0.2, 0.2), 10, 0, 0)]);
    expect(report.colliding).toBe(false);
    expect(report.obstacles.far).toBe(false);
    expect(report.pairs).toEqual([]);
    expect(report.links.every((l) => !l)).toBe(true);
    // A huge margin lists the pair without calling it a collision.
    const wide = checkCollisions(model, fk, [obstacleAt('far', box(0.2, 0.2, 0.2), 10, 0, 0)], {
      margin: 100,
    });
    expect(wide.pairs.length).toBeGreaterThan(0);
    expect(wide.pairs.every((p) => p.distance > 0)).toBe(true);
    expect(wide.colliding).toBe(false);
  });
});

// ---------------------------------------------------------------------------
// Scene / program I/O
// ---------------------------------------------------------------------------

function sampleProgram(model: RobotModel): Program {
  const q0 = [...model.home];
  const q1 = q0.map((v, i) => v + 0.05 * (i + 1));
  const wp = (q: number[]) => ({ q, pose: poseFromMat4(tcpPose(model, q)) });
  return {
    name: 'demo',
    start: q0,
    moves: [
      { id: 'a', type: 'joint', target: wp(q1), profile: 'quintic', speed: 0.5, label: 'approach' },
      { id: 'b', type: 'joint', target: wp(q0), profile: 'trapezoidal', speed: 1, duration: 2.5 },
      { id: 'c', type: 'linear', target: wp(q1), speed: 0.1, acceleration: 0.5 },
      { id: 'd', type: 'circular', via: wp(q0), target: wp(q1), speed: 0.1, acceleration: 0.5 },
      { id: 'e', type: 'wait', duration: 1 },
      { id: 'f', type: 'joint', target: wp(q0), profile: 'cubic', speed: 0.25 },
    ],
  };
}

function sampleScene(model: RobotModel): SceneFile {
  return {
    format: SCENE_FORMAT,
    version: FILE_VERSION,
    robot: { builtin: model.id },
    q: model.home.map((v) => v + 0.1),
    obstacles: [
      obstacleAt('o1', sphere(0.1), 0.5, 0.2, 0.3),
      {
        id: 'o2',
        name: 'Table',
        shape: box(0.4, 0.3, 0.02),
        pose: { position: [0.6, 0, -0.02], quaternion: [0, 0, Math.SQRT1_2, Math.SQRT1_2] },
      },
      obstacleAt('o3', capsule(0.05, 0.2), -0.4, 0.1, 0.5),
      {
        id: 'o4',
        name: 'Post',
        shape: { kind: 'cylinder', radius: 0.05, halfHeight: 0.5 },
        pose: { position: [0, -0.6, 0.5], quaternion: [0, 0, 0, 1] },
      },
    ],
    program: sampleProgram(model),
  };
}

describe('scene and program files', () => {
  const model = builtin('corvid-p6');

  it('scene round trip is lossless', () => {
    const scene = sampleScene(model);
    const text = serializeScene(scene);
    expect(typeof text).toBe('string');
    const parsed = parseSceneFile(text);
    expect(parsed).toEqual(scene);
    // Stable: serialising again produces identical text.
    expect(serializeScene(parsed)).toBe(text);
    // Valid JSON carrying the format tag.
    const raw = JSON.parse(text) as { format: string; version: number };
    expect(raw.format).toBe(SCENE_FORMAT);
    expect(raw.version).toBe(FILE_VERSION);
  });

  it('custom DH robot entry round trips and rebuilds the same kinematics', () => {
    const scene: SceneFile = {
      ...sampleScene(model),
      robot: { custom: model.source, name: 'My arm', tool: Array.from(model.tool) },
    };
    const parsed = parseSceneFile(serializeScene(scene));
    expect(parsed).toEqual(scene);
    const rebuilt = robotFromSceneEntry(parsed.robot);
    expect(rebuilt.joints).toHaveLength(6);
    expectMat4Close(tcpPose(rebuilt, model.home), tcpPose(model, model.home), 1e-12);
  });

  it('built-in robot entry rebuilds the built-in', () => {
    for (const m of BUILTIN_ROBOTS) {
      const rebuilt = robotFromSceneEntry({ builtin: m.id });
      expect(rebuilt.id).toBe(m.id);
    }
  });

  it('program round trip is lossless', () => {
    const p = sampleProgram(model);
    const text = serializeProgram(p);
    expect(parseProgram(text)).toEqual(p);
    const raw = JSON.parse(text) as { format: string };
    expect(raw.format).toBe(PROGRAM_FORMAT);
  });

  const good = (): Record<string, unknown> =>
    JSON.parse(serializeScene(sampleScene(model))) as Record<string, unknown>;

  it.each([
    ['not JSON', () => '{nope'],
    ['empty object', () => '{}'],
    ['array', () => '[]'],
    ['null', () => 'null'],
    ['wrong format', () => JSON.stringify({ ...good(), format: 'something-else' })],
    ['future version', () => JSON.stringify({ ...good(), version: 999 })],
    ['missing q', () => JSON.stringify({ ...good(), q: undefined })],
    ['non-numeric q', () => JSON.stringify({ ...good(), q: ['a', 1, 2, 3, 4, 5] })],
    ['obstacles not an array', () => JSON.stringify({ ...good(), obstacles: 3 })],
    [
      'bad obstacle shape',
      () =>
        JSON.stringify({
          ...good(),
          obstacles: [
            {
              id: 'x',
              name: 'x',
              shape: { kind: 'blob' },
              pose: { position: [0, 0, 0], quaternion: [0, 0, 0, 1] },
            },
          ],
        }),
    ],
    ['missing program', () => JSON.stringify({ ...good(), program: undefined })],
    [
      'bad move type',
      () => {
        const g = good();
        const program = g.program as Program;
        return JSON.stringify({
          ...g,
          program: { ...program, moves: [{ id: 'z', type: 'teleport' }] },
        });
      },
    ],
  ])('malformed scene (%s) throws SceneParseError', (_name, make) => {
    expect(() => parseSceneFile(make())).toThrow(SceneParseError);
  });

  it('malformed program throws', () => {
    expect(() => parseProgram('{')).toThrow();
    expect(() =>
      parseProgram(JSON.stringify({ format: 'nope', version: 1, program: {} })),
    ).toThrow();
  });
});

// ---------------------------------------------------------------------------
// CSV export
// ---------------------------------------------------------------------------

describe('trajectoryToCSV', () => {
  it('has the documented columns, one row per sample and numeric cells', () => {
    const model = builtin('heron-h6');
    const q1 = model.home.map((v, i) => v + 0.1 * (i % 2 === 0 ? 1 : -1));
    const plan = planProgram(model, {
      name: 'csv',
      start: model.home,
      moves: [
        {
          id: 'm',
          type: 'joint',
          target: { q: q1, pose: poseFromMat4(tcpPose(model, q1)) },
          profile: 'quintic',
          speed: 1,
        },
      ],
    });
    const traj = plan.trajectory;
    if (!traj) throw new Error('no trajectory');
    const names = model.joints.map((j) => j.name);
    const csv = trajectoryToCSV(traj, names);
    const lines = csv.split(/\r?\n/).filter((l) => l.length > 0);
    const header = (lines[0] ?? '').split(',').map((h) => h.trim());
    const dof = names.length;
    expect(header).toHaveLength(1 + 3 * dof + 3);
    expect(header[0]).toBe('t');
    expect(header.slice(1, 1 + dof)).toEqual(names.map((n) => `q_${n}`));
    expect(header.slice(1 + dof, 1 + 2 * dof)).toEqual(names.map((n) => `qd_${n}`));
    expect(header.slice(1 + 2 * dof, 1 + 3 * dof)).toEqual(names.map((n) => `qdd_${n}`));
    expect(header.slice(-3)).toEqual(['tcp_x', 'tcp_y', 'tcp_z']);
    expect(lines).toHaveLength(traj.t.length + 1);
    lines.slice(1).forEach((line, i) => {
      const cells = line.split(',');
      expect(cells).toHaveLength(header.length);
      const nums = cells.map(Number);
      expect(nums.every(Number.isFinite), `row ${i}: ${line}`).toBe(true);
      expect(Math.abs((nums[0] ?? NaN) - (traj.t[i] ?? 0))).toBeLessThan(1e-6);
      const q = traj.q[i] ?? [];
      q.forEach((v, j) => expect(Math.abs((nums[1 + j] ?? NaN) - v)).toBeLessThan(1e-5));
      expect(Math.abs((nums[1 + 3 * dof] ?? NaN) - (traj.tcp[3 * i] ?? 0))).toBeLessThan(1e-5);
    });
  });
});

import { describe, expect, it } from 'vitest';
import { FILE_VERSION, PROGRAM_FORMAT, SCENE_FORMAT, type Program, type SceneFile } from '../types';
import {
  parseProgram,
  parseSceneFile,
  robotFromSceneEntry,
  SceneParseError,
  serializeProgram,
  serializeScene,
} from './scene';
import { trajectoryToCSV } from './csv';
import { BUILTIN_ROBOTS, getBuiltinRobot } from '../robot/library';
import { tcpPose } from '../kinematics/fk';
import { poseFromMat4 } from '../math/quat';
import { planProgram } from '../trajectory/planner';
import { mat4ApproxEqual, mat4FromTranslation } from '../math/mat4';
import { TEST_URDF } from '../robot/urdf.fixture';

const robot = getBuiltinRobot('corvid-p6')!;
const wp = (q: number[]) => ({ q, pose: poseFromMat4(tcpPose(robot, q)) });

const program: Program = {
  name: 'demo',
  start: [...robot.home],
  moves: [
    {
      id: 'a',
      type: 'joint',
      label: 'approach',
      target: wp(robot.home.map((v) => v + 0.1)),
      profile: 'quintic',
      speed: 0.5,
    },
    { id: 'b', type: 'linear', target: wp(robot.home), speed: 0.2, acceleration: 1 },
    {
      id: 'c',
      type: 'circular',
      via: wp(robot.home),
      target: wp(robot.home),
      speed: 0.2,
      acceleration: 1,
    },
    { id: 'd', type: 'wait', duration: 0.5 },
    {
      id: 'e',
      type: 'joint',
      target: wp(robot.home),
      profile: 'trapezoidal',
      speed: 1,
      duration: 2,
    },
  ],
};

const scene: SceneFile = {
  format: SCENE_FORMAT,
  version: FILE_VERSION,
  robot: { builtin: 'corvid-p6' },
  q: [...robot.home],
  obstacles: [
    {
      id: 'o1',
      name: 'Box',
      shape: { kind: 'box', halfExtents: [0.1, 0.2, 0.3] },
      pose: { position: [0.5, 0, 0.1], quaternion: [0, 0, 0, 1] },
    },
    {
      id: 'o2',
      name: 'Ball',
      shape: { kind: 'sphere', radius: 0.1 },
      pose: { position: [0.4, 0.3, 0.2], quaternion: [0, 0, 0.6, 0.8] },
    },
  ],
  program,
};

describe('scene files', () => {
  it('round-trips a scene', () => {
    const back = parseSceneFile(serializeScene(scene));
    expect(back).toEqual(scene);
    expect(serializeScene(back)).toBe(serializeScene(scene));
  });

  it('round-trips custom DH and URDF robots', () => {
    const src = robot.source;
    const custom: SceneFile = {
      ...scene,
      robot: { custom: src, name: 'My arm', tool: Array.from(mat4FromTranslation([0, 0, 0.1])) },
    };
    const back = parseSceneFile(serializeScene(custom));
    expect(back.robot).toEqual(custom.robot);
    const model = robotFromSceneEntry(back.robot);
    expect(model.name).toBe('My arm');
    expect(model.tool[14]).toBeCloseTo(0.1);
    expect(model).not.toBe(robot);
    const urdf: SceneFile = {
      ...scene,
      robot: { custom: { kind: 'urdf', xml: TEST_URDF, tipLink: 'tool0' }, name: 'U' },
    };
    const um = robotFromSceneEntry(parseSceneFile(serializeScene(urdf)).robot);
    expect(um.joints.map((j) => j.name)).toEqual(['j_yaw', 'j_pitch', 'j_slide']);
    expect(um.name).toBe('U');
  });

  it('returns the identical built-in object for built-in entries', () => {
    for (const r of BUILTIN_ROBOTS) expect(robotFromSceneEntry({ builtin: r.id })).toBe(r);
    expect(() => robotFromSceneEntry({ builtin: 'missing' })).toThrow(SceneParseError);
  });

  it('wraps custom robot build failures', () => {
    expect(() =>
      robotFromSceneEntry({ custom: { kind: 'urdf', xml: '<robot name="x"/>' }, name: 'x' }),
    ).toThrow(/could not be built/);
  });

  const bad = (mut: (o: Record<string, unknown>) => void, msg: RegExp) => {
    const o = JSON.parse(serializeScene(scene)) as Record<string, unknown>;
    mut(o);
    expect(() => parseSceneFile(JSON.stringify(o))).toThrow(SceneParseError);
    expect(() => parseSceneFile(JSON.stringify(o))).toThrow(msg);
  };

  it('rejects invalid scenes with helpful messages', () => {
    expect(() => parseSceneFile('{nope')).toThrow(/Invalid JSON/);
    expect(() => parseSceneFile('[]')).toThrow(/must be an object/);
    bad((o) => (o.format = 'other'), /format must be "robot-simulator\/scene"/);
    bad((o) => (o.version = 99), /version 99 is not supported/);
    bad((o) => (o.robot = { builtin: 'zzz' }), /unknown built-in robot "zzz"/);
    bad((o) => (o.robot = {}), /robot must contain "builtin" or "custom"/);
    bad((o) => (o.q = [0, 'x']), /q\[1\] must be a finite number/);
    bad(
      (o) => ((o.obstacles as { shape: unknown }[])[1]!.shape = { kind: 'sphere', radius: -1 }),
      /obstacles\[1\]\.shape\.radius must be a positive number/,
    );
    bad(
      (o) => ((o.obstacles as { shape: unknown }[])[0]!.shape = { kind: 'torus' }),
      /obstacles\[0\]\.shape\.kind must be one of/,
    );
    bad(
      (o) =>
        ((o.obstacles as { pose: { quaternion: number[] } }[])[0]!.pose.quaternion = [0, 0, 0, 0]),
      /quaternion must be non-zero/,
    );
    bad((o) => ((o.obstacles as { id: string }[])[1]!.id = 'o1'), /duplicates id "o1"/);
    bad(
      (o) => ((o.program as { moves: { type: string }[] }).moves[0]!.type = 'teleport'),
      /program\.moves\[0\]\.type must be/,
    );
    bad(
      (o) => ((o.program as { moves: { speed: number }[] }).moves[0]!.speed = 2),
      /speed must be in \(0, 1\]/,
    );
    bad(
      (o) => ((o.program as { moves: { profile: string }[] }).moves[0]!.profile = 'sine'),
      /profile must be/,
    );
    bad(
      (o) => ((o.program as { moves: { target: unknown }[] }).moves[1]!.target = { q: [] }),
      /moves\[1\]\.target\.pose must be an object/,
    );
    bad(
      (o) => (o.robot = { custom: { kind: 'dh', convention: 'weird', rows: [] }, name: 'x' }),
      /convention/,
    );
    bad(
      (o) =>
        (o.robot = {
          custom: {
            kind: 'dh',
            convention: 'standard',
            rows: [
              {
                a: 0,
                alpha: 0,
                d: 0,
                theta: 0,
                type: 'revolute',
                limits: { min: 1, max: 0, maxVelocity: 1, maxAcceleration: 1 },
              },
            ],
          },
          name: 'x',
        }),
      /rows\[0\]\.limits has min > max/,
    );
    bad(
      (o) => (o.robot = { custom: { kind: 'step' }, name: 'x' }),
      /custom\.kind must be "dh" or "urdf"/,
    );
  });
});

describe('program files', () => {
  it('round-trips a program and accepts bare programs', () => {
    const text = serializeProgram(program);
    expect(JSON.parse(text)).toMatchObject({ format: PROGRAM_FORMAT, version: FILE_VERSION });
    expect(parseProgram(text)).toEqual(program);
    expect(parseProgram(JSON.stringify(program))).toEqual(program);
  });

  it('rejects malformed program files', () => {
    expect(() =>
      parseProgram(JSON.stringify({ format: SCENE_FORMAT, version: 1, program })),
    ).toThrow(/program file/);
    expect(() => parseProgram(JSON.stringify({ name: 'x', start: [], moves: {} }))).toThrow(
      /moves must be an array/,
    );
    expect(() =>
      parseProgram(
        JSON.stringify({ name: 'x', start: [], moves: [{ id: 'w', type: 'wait', duration: -1 }] }),
      ),
    ).toThrow(/duration must be a number ≥ 0/);
  });
});

describe('trajectoryToCSV', () => {
  it('writes the documented header and one row per sample', () => {
    const plan = planProgram(robot, { name: 'p', start: robot.home, moves: [program.moves[0]!] });
    const traj = plan.trajectory!;
    const names = robot.joints.map((j) => j.name);
    const csv = trajectoryToCSV(traj, names);
    const lines = csv.trimEnd().split('\n');
    expect(lines.length).toBe(traj.q.length + 1);
    const header = lines[0]!.split(',');
    expect(header[0]).toBe('t');
    expect(header.slice(1, 7)).toEqual(names.map((n) => `q_${n}`));
    expect(header.slice(7, 13)).toEqual(names.map((n) => `qd_${n}`));
    expect(header.slice(13, 19)).toEqual(names.map((n) => `qdd_${n}`));
    expect(header.slice(19)).toEqual(['tcp_x', 'tcp_y', 'tcp_z']);
    const row = lines[5]!.split(',').map(Number);
    expect(row.length).toBe(22);
    expect(row[0]).toBeCloseTo(traj.t[4]!, 9);
    expect(row[1]).toBeCloseTo(traj.q[4]![0]!, 8);
    expect(row[19]).toBeCloseTo(traj.tcp[12]!, 6);
    expect(mat4ApproxEqual(mat4FromTranslation([0, 0, 0]), mat4FromTranslation([0, 0, 0]))).toBe(
      true,
    );
  });

  it('sanitises joint names', () => {
    const plan = planProgram(robot, { name: 'p', start: robot.home, moves: [] });
    const csv = trajectoryToCSV(plan.trajectory!, ['a b', 'c,d']);
    expect(csv.split('\n')[0]).toContain('q_a_b,q_c_d,q_j3');
  });
});

describe('gripper fields in files', () => {
  const withGripper: SceneFile = {
    ...scene,
    robot: { builtin: 'finch-f5' },
    obstacles: [{ ...scene.obstacles[0]!, grabbable: true }, scene.obstacles[1]!],
    program: {
      ...program,
      gripperStart: 0.5,
      moves: [
        ...program.moves,
        { id: 'g', type: 'gripper', action: 'close', duration: 0.4, label: 'grip' },
      ],
    },
  };

  it('round-trips gripper moves, gripperStart and grabbable exactly', () => {
    const text = serializeScene(withGripper);
    const back = parseSceneFile(text);
    expect(back).toEqual(withGripper);
    expect(serializeScene(back)).toBe(text);
    const p = parseProgram(serializeProgram(withGripper.program));
    expect(p).toEqual(withGripper.program);
  });

  const badProgram = (mut: (p: Record<string, unknown>) => void, msg: RegExp) => {
    const o = JSON.parse(serializeProgram(withGripper.program)) as {
      program: Record<string, unknown>;
    };
    mut(o.program);
    expect(() => parseProgram(JSON.stringify(o))).toThrow(msg);
  };

  it('validates gripper fields', () => {
    badProgram((p) => (p.gripperStart = 2), /gripperStart must be in \[0, 1\]/);
    badProgram((p) => (p.gripperStart = 'open'), /gripperStart must be a finite number/);
    badProgram(
      (p) => ((p.moves as { action: string }[])[5]!.action = 'squeeze'),
      /moves\[5\]\.action must be "open" or "close"/,
    );
    badProgram(
      (p) => ((p.moves as { duration: number }[])[5]!.duration = -1),
      /moves\[5\]\.duration must be a number ≥ 0/,
    );
    const o = JSON.parse(serializeScene(withGripper)) as { obstacles: { grabbable: unknown }[] };
    o.obstacles[0]!.grabbable = 'yes';
    expect(() => parseSceneFile(JSON.stringify(o))).toThrow(
      /obstacles\[0\]\.grabbable must be true or false/,
    );
  });
});

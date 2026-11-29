/**
 * Scene and program files: JSON (de)serialisation with thorough validation.
 * Parse errors name the offending field path, e.g.
 * `obstacles[2].shape.radius must be a positive number`.
 */
import {
  FILE_VERSION,
  PROGRAM_FORMAT,
  SCENE_FORMAT,
  type DHRow,
  type GripperSpec,
  type JointLimits,
  type Move,
  type Obstacle,
  type Pose,
  type Program,
  type ProgramFile,
  type RobotModel,
  type RobotSource,
  type SceneFile,
  type Shape,
  type Waypoint,
} from '../types';
import { compileDH } from '../robot/dh';
import { parseURDF } from '../robot/urdf';
import { getBuiltinRobot } from '../robot/library';
import { withGripper } from '../robot/mount';

export class SceneParseError extends Error {
  override name = 'SceneParseError';
}

type Obj = Record<string, unknown>;

const fail = (path: string, msg: string): never => {
  throw new SceneParseError(path ? `${path} ${msg}` : msg);
};

/**
 * Returns `out` with object keys ordered as in `src` (recursively), so a parsed
 * file re-serialises to the same text. Keys missing from `src` go last.
 */
const matchOrder = <T>(out: T, src: unknown): T => {
  if (Array.isArray(out) && Array.isArray(src)) {
    return out.map((v: unknown, i) => matchOrder(v, src[i])) as T;
  }
  if (isObj(out) && isObj(src)) {
    const order = Object.keys(src);
    const keys = Object.keys(out).sort((a, b) => {
      const ia = order.indexOf(a);
      const ib = order.indexOf(b);
      return (ia < 0 ? Infinity : ia) - (ib < 0 ? Infinity : ib);
    });
    const res: Obj = {};
    for (const k of keys) res[k] = matchOrder(out[k], src[k]);
    return res as T;
  }
  return out;
};

const isObj = (v: unknown): v is Obj => typeof v === 'object' && v !== null && !Array.isArray(v);

const obj = (v: unknown, path: string): Obj => (isObj(v) ? v : fail(path, 'must be an object'));

const finite = (v: unknown, path: string): number =>
  typeof v === 'number' && Number.isFinite(v) ? v : fail(path, 'must be a finite number');

const positive = (v: unknown, path: string): number => {
  const x = finite(v, path);
  return x > 0 ? x : fail(path, 'must be a positive number');
};

const nonNegative = (v: unknown, path: string): number => {
  const x = finite(v, path);
  return x >= 0 ? x : fail(path, 'must be a number ≥ 0');
};

const bool = (v: unknown, path: string): boolean =>
  typeof v === 'boolean' ? v : fail(path, 'must be true or false');

const str = (v: unknown, path: string): string =>
  typeof v === 'string' ? v : fail(path, 'must be a string');

const numArray = (v: unknown, path: string, length?: number): number[] => {
  if (!Array.isArray(v)) return fail(path, 'must be an array of numbers');
  if (length !== undefined && v.length !== length)
    fail(path, `must have ${length} elements (found ${v.length})`);
  return v.map((x, i) => finite(x, `${path}[${i}]`));
};

const vec3 = (v: unknown, path: string) => numArray(v, path, 3) as [number, number, number];

const pose = (v: unknown, path: string): Pose => {
  const o = obj(v, path);
  const q = numArray(o.quaternion, `${path}.quaternion`, 4) as [number, number, number, number];
  const n = Math.hypot(...q);
  if (n < 1e-9) fail(`${path}.quaternion`, 'must be non-zero');
  return {
    position: vec3(o.position, `${path}.position`),
    // Normalise only when the stored quaternion is noticeably off unit length, so
    // unit quaternions round-trip bit-exactly.
    quaternion: Math.abs(n - 1) > 1e-9 ? (q.map((x) => x / n) as typeof q) : q,
  };
};

const shape = (v: unknown, path: string): Shape => {
  const o = obj(v, path);
  switch (o.kind) {
    case 'sphere':
      return { kind: 'sphere', radius: positive(o.radius, `${path}.radius`) };
    case 'box': {
      const he = vec3(o.halfExtents, `${path}.halfExtents`);
      he.forEach((x, i) => positive(x, `${path}.halfExtents[${i}]`));
      return { kind: 'box', halfExtents: he };
    }
    case 'cylinder':
    case 'capsule':
      return {
        kind: o.kind,
        radius: positive(o.radius, `${path}.radius`),
        halfHeight: nonNegative(o.halfHeight, `${path}.halfHeight`),
      };
    default:
      return fail(
        `${path}.kind`,
        `must be one of "sphere", "box", "cylinder", "capsule" (found ${JSON.stringify(o.kind)})`,
      );
  }
};

const obstacle = (v: unknown, path: string): Obstacle => {
  const o = obj(v, path);
  return {
    id: str(o.id, `${path}.id`),
    name: str(o.name, `${path}.name`),
    shape: shape(o.shape, `${path}.shape`),
    pose: pose(o.pose, `${path}.pose`),
    ...(o.grabbable === undefined ? {} : { grabbable: bool(o.grabbable, `${path}.grabbable`) }),
  };
};

const waypoint = (v: unknown, path: string): Waypoint => {
  const o = obj(v, path);
  return { q: numArray(o.q, `${path}.q`), pose: pose(o.pose, `${path}.pose`) };
};

const optionalLabel = (o: Obj, path: string): { label?: string } =>
  o.label === undefined ? {} : { label: str(o.label, `${path}.label`) };

const move = (v: unknown, path: string): Move => {
  const o = obj(v, path);
  const id = str(o.id, `${path}.id`);
  switch (o.type) {
    case 'joint': {
      const profile = o.profile;
      if (profile !== 'cubic' && profile !== 'quintic' && profile !== 'trapezoidal') {
        return fail(`${path}.profile`, 'must be "cubic", "quintic" or "trapezoidal"');
      }
      const speed = positive(o.speed, `${path}.speed`);
      if (speed > 1) fail(`${path}.speed`, 'must be in (0, 1]');
      return {
        id,
        type: 'joint',
        ...optionalLabel(o, path),
        target: waypoint(o.target, `${path}.target`),
        profile,
        speed,
        ...(o.duration === undefined
          ? {}
          : { duration: nonNegative(o.duration, `${path}.duration`) }),
      };
    }
    case 'linear':
      return {
        id,
        type: 'linear',
        ...optionalLabel(o, path),
        target: waypoint(o.target, `${path}.target`),
        speed: positive(o.speed, `${path}.speed`),
        acceleration: positive(o.acceleration, `${path}.acceleration`),
      };
    case 'circular':
      return {
        id,
        type: 'circular',
        ...optionalLabel(o, path),
        via: waypoint(o.via, `${path}.via`),
        target: waypoint(o.target, `${path}.target`),
        speed: positive(o.speed, `${path}.speed`),
        acceleration: positive(o.acceleration, `${path}.acceleration`),
      };
    case 'wait':
      return {
        id,
        type: 'wait',
        ...optionalLabel(o, path),
        duration: nonNegative(o.duration, `${path}.duration`),
      };
    case 'gripper':
      if (o.action !== 'open' && o.action !== 'close') {
        return fail(
          `${path}.action`,
          `must be "open" or "close" (found ${JSON.stringify(o.action)})`,
        );
      }
      return {
        id,
        type: 'gripper',
        ...optionalLabel(o, path),
        action: o.action,
        duration: nonNegative(o.duration, `${path}.duration`),
      };
    default:
      return fail(
        `${path}.type`,
        `must be "joint", "linear", "circular", "wait" or "gripper" (found ${JSON.stringify(o.type)})`,
      );
  }
};

export const validateProgram = (v: unknown, path = 'program'): Program => {
  const o = obj(v, path);
  if (!Array.isArray(o.moves)) fail(`${path}.moves`, 'must be an array');
  const moves = (o.moves as unknown[]).map((m, i) => move(m, `${path}.moves[${i}]`));
  const ids = new Set<string>();
  moves.forEach((m, i) => {
    if (ids.has(m.id)) fail(`${path}.moves[${i}].id`, `duplicates id "${m.id}"`);
    ids.add(m.id);
  });
  const program: Program = {
    name: str(o.name, `${path}.name`),
    start: numArray(o.start, `${path}.start`),
    moves,
  };
  if (o.gripperStart !== undefined) {
    const g = finite(o.gripperStart, `${path}.gripperStart`);
    if (g < 0 || g > 1) fail(`${path}.gripperStart`, 'must be in [0, 1]');
    program.gripperStart = g;
  }
  return program;
};

const limits = (v: unknown, path: string): JointLimits => {
  const o = obj(v, path);
  const l = {
    min: finite(o.min, `${path}.min`),
    max: finite(o.max, `${path}.max`),
    maxVelocity: positive(o.maxVelocity, `${path}.maxVelocity`),
    maxAcceleration: positive(o.maxAcceleration, `${path}.maxAcceleration`),
  };
  if (l.min > l.max) fail(path, 'has min > max');
  return l;
};

const dhRow = (v: unknown, path: string): DHRow => {
  const o = obj(v, path);
  if (o.type !== 'revolute' && o.type !== 'prismatic')
    fail(`${path}.type`, 'must be "revolute" or "prismatic"');
  return {
    a: finite(o.a, `${path}.a`),
    alpha: finite(o.alpha, `${path}.alpha`),
    d: finite(o.d, `${path}.d`),
    theta: finite(o.theta, `${path}.theta`),
    type: o.type as DHRow['type'],
    ...(o.name === undefined ? {} : { name: str(o.name, `${path}.name`) }),
    limits: limits(o.limits, `${path}.limits`),
  };
};

const robotSource = (v: unknown, path: string): RobotSource => {
  const o = obj(v, path);
  if (o.kind === 'dh') {
    if (o.convention !== 'standard' && o.convention !== 'modified') {
      fail(`${path}.convention`, 'must be "standard" or "modified"');
    }
    if (!Array.isArray(o.rows) || o.rows.length === 0)
      fail(`${path}.rows`, 'must be a non-empty array');
    return {
      kind: 'dh',
      convention: o.convention as 'standard' | 'modified',
      rows: (o.rows as unknown[]).map((r, i) => dhRow(r, `${path}.rows[${i}]`)),
    };
  }
  if (o.kind === 'urdf') {
    return {
      kind: 'urdf',
      xml: str(o.xml, `${path}.xml`),
      ...(o.baseLink === undefined ? {} : { baseLink: str(o.baseLink, `${path}.baseLink`) }),
      ...(o.tipLink === undefined ? {} : { tipLink: str(o.tipLink, `${path}.tipLink`) }),
    };
  }
  return fail(`${path}.kind`, 'must be "dh" or "urdf"');
};

/** Gripper spec: every dimension positive, and minGap ≥ 0 < maxGap for finger grippers. */
export const validateGripper = (v: unknown, path = 'gripper'): GripperSpec => {
  const o = obj(v, path);
  const p = (k: string) => positive(o[k], `${path}.${k}`);
  const gaps = () => {
    const minGap = nonNegative(o.minGap, `${path}.minGap`);
    const maxGap = positive(o.maxGap, `${path}.maxGap`);
    if (maxGap <= minGap) fail(`${path}.maxGap`, 'must be greater than minGap');
    return { minGap, maxGap };
  };
  switch (o.kind) {
    case 'claw':
      return {
        kind: 'claw',
        palmLength: p('palmLength'),
        palmRadius: p('palmRadius'),
        fingerLength: p('fingerLength'),
        fingerWidth: p('fingerWidth'),
        fingerThickness: p('fingerThickness'),
        ...gaps(),
        strokeTime: p('strokeTime'),
      };
    case 'parallel':
      return {
        kind: 'parallel',
        bodyLength: p('bodyLength'),
        bodyWidth: p('bodyWidth'),
        bodyDepth: p('bodyDepth'),
        fingerLength: p('fingerLength'),
        fingerWidth: p('fingerWidth'),
        fingerThickness: p('fingerThickness'),
        ...gaps(),
        strokeTime: p('strokeTime'),
      };
    case 'vacuum':
      return {
        kind: 'vacuum',
        stemLength: p('stemLength'),
        stemRadius: p('stemRadius'),
        cupRadius: p('cupRadius'),
        cupHeight: p('cupHeight'),
        strokeTime: p('strokeTime'),
      };
    default:
      return fail(
        `${path}.kind`,
        `must be one of "claw", "parallel", "vacuum" (found ${JSON.stringify(o.kind)})`,
      );
  }
};

const robotEntry = (v: unknown, path: string): SceneFile['robot'] => {
  const entry = robotBase(v, path);
  const o = v as Obj;
  if (o.gripper !== undefined) {
    entry.gripper = o.gripper === null ? null : validateGripper(o.gripper, `${path}.gripper`);
  }
  return entry;
};

const robotBase = (v: unknown, path: string): SceneFile['robot'] => {
  const o = obj(v, path);
  if ('builtin' in o) {
    const id = str(o.builtin, `${path}.builtin`);
    if (!getBuiltinRobot(id)) fail(`${path}.builtin`, `refers to unknown built-in robot "${id}"`);
    return { builtin: id };
  }
  if ('custom' in o) {
    const entry: SceneFile['robot'] = {
      custom: robotSource(o.custom, `${path}.custom`),
      name: str(o.name, `${path}.name`),
    };
    if (o.tool !== undefined) entry.tool = numArray(o.tool, `${path}.tool`, 16);
    return entry;
  }
  return fail(path, 'must contain "builtin" or "custom"');
};

const parseJSON = (text: string): unknown => {
  try {
    return JSON.parse(text) as unknown;
  } catch (e) {
    throw new SceneParseError(`Invalid JSON: ${e instanceof Error ? e.message : String(e)}`);
  }
};

const checkHeader = (o: Obj, format: string, label: string) => {
  if (o.format !== format) {
    fail(
      'format',
      `must be "${format}" (found ${JSON.stringify(o.format)}); is this a ${label} file?`,
    );
  }
  if (o.version !== FILE_VERSION) {
    fail('version', `${JSON.stringify(o.version)} is not supported (expected ${FILE_VERSION})`);
  }
};

export const serializeScene = (scene: SceneFile): string => JSON.stringify(scene, null, 2);

export const parseSceneFile = (text: string): SceneFile => {
  const o = obj(parseJSON(text), 'scene file');
  checkHeader(o, SCENE_FORMAT, 'scene');
  if (!Array.isArray(o.obstacles)) fail('obstacles', 'must be an array');
  const obstacles = (o.obstacles as unknown[]).map((x, i) => obstacle(x, `obstacles[${i}]`));
  const ids = new Set<string>();
  obstacles.forEach((ob, i) => {
    if (ids.has(ob.id)) fail(`obstacles[${i}].id`, `duplicates id "${ob.id}"`);
    ids.add(ob.id);
  });
  const scene: SceneFile = {
    format: SCENE_FORMAT,
    version: FILE_VERSION,
    robot: robotEntry(o.robot, 'robot'),
    q: numArray(o.q, 'q'),
    obstacles,
    program: validateProgram(o.program, 'program'),
  };
  return matchOrder(scene, o);
};

export const serializeProgram = (p: Program): string => {
  const file: ProgramFile = { format: PROGRAM_FORMAT, version: FILE_VERSION, program: p };
  return JSON.stringify(file, null, 2);
};

/** Accepts a program file ({ format, version, program }) or a bare program object. */
export const parseProgram = (text: string): Program => {
  const o = obj(parseJSON(text), 'program file');
  if ('format' in o) {
    checkHeader(o, PROGRAM_FORMAT, 'program');
    return matchOrder(validateProgram(o.program, 'program'), o.program);
  }
  return matchOrder(validateProgram(o, 'program'), o);
};

/**
 * Rebuilds a RobotModel from a scene file's robot entry, with its gripper
 * mounted (an unmodified built-in is returned by identity).
 */
export const robotFromSceneEntry = (entry: SceneFile['robot']): RobotModel => {
  const model = robotWithoutEntryGripper(entry);
  if (entry.gripper === undefined) return model;
  try {
    return withGripper(model, entry.gripper);
  } catch (e) {
    throw new SceneParseError(
      `The gripper could not be mounted: ${e instanceof Error ? e.message : String(e)}`,
    );
  }
};

const robotWithoutEntryGripper = (entry: SceneFile['robot']): RobotModel => {
  if ('builtin' in entry) {
    const r = getBuiltinRobot(entry.builtin);
    if (!r) throw new SceneParseError(`Unknown built-in robot "${entry.builtin}"`);
    return r;
  }
  const tool = entry.tool && entry.tool.length === 16 ? new Float64Array(entry.tool) : undefined;
  try {
    if (entry.custom.kind === 'dh') {
      return compileDH(entry.custom.convention, entry.custom.rows, {
        name: entry.name,
        ...(tool ? { tool } : {}),
      });
    }
    const model = parseURDF(entry.custom.xml, {
      ...(entry.custom.baseLink !== undefined ? { baseLink: entry.custom.baseLink } : {}),
      ...(entry.custom.tipLink !== undefined ? { tipLink: entry.custom.tipLink } : {}),
    });
    model.name = entry.name;
    if (tool) model.tool = tool;
    return model;
  } catch (e) {
    if (e instanceof SceneParseError) throw e;
    throw new SceneParseError(
      `Custom robot could not be built: ${e instanceof Error ? e.message : String(e)}`,
    );
  }
};

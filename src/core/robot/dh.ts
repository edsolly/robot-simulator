/**
 * Denavit–Hartenberg compilation into the generic joint form.
 *
 * Standard (distal) DH, link transform  A_i = Rz(θ_i) · Tz(d_i) · Tx(a_i) · Rx(α_i):
 *   revolute:  pre = I,     axis = z, offset = θ,  post = Tz(d)·Tx(a)·Rx(α)
 *   prismatic: pre = Rz(θ), axis = z, offset = d,  post = Tx(a)·Rx(α)
 *
 * Modified (proximal, Craig) DH, A_i = Rx(α_{i−1}) · Tx(a_{i−1}) · Rz(θ_i) · Tz(d_i):
 *   revolute:  pre = Rx(α)·Tx(a),        axis = z, offset = θ, post = Tz(d)
 *   prismatic: pre = Rx(α)·Tx(a)·Rz(θ),  axis = z, offset = d, post = I
 *
 * In both cases L_i is the DH frame i, so FK reproduces the textbook products.
 */
import type {
  DHConvention,
  GripperSpec,
  DHRow,
  Joint,
  JointLimits,
  JointVector,
  Mat4,
  RobotModel,
} from '../types';
import {
  mat4Chain,
  mat4FromTranslation,
  mat4Identity,
  mat4RotX,
  mat4RotZ,
  mat4Translation,
} from '../math/mat4';
import { vNorm } from '../math/vec3';
import { autoShapes, computeAllowedPairs, detectSphericalWrist, estimateReach } from './geometry';
import { clampToLimits } from './limits';
import { withGripper } from './mount';

export interface CompileDHOptions {
  id?: string;
  name?: string;
  description?: string;
  base?: Mat4;
  tool?: Mat4;
  home?: JointVector;
  /** Radius used to generate link visuals and collision capsules (m). */
  linkRadius?: number;
  /** Rated payload (kg), stored in meta. */
  payloadKg?: number;
  /**
   * Gripper mounted on the flange (see withGripper). `tool` is then the bare
   * flange's tool, restored if the gripper is removed; the TCP moves to the
   * gripper's grasp point.
   */
  gripper?: GripperSpec;
}

const ZAXIS: [number, number, number] = [0, 0, 1];

/** Generic joint for one DH row. */
export const dhRowToJoint = (convention: DHConvention, row: DHRow, index: number): Joint => {
  const { a, alpha, d, theta, type } = row;
  const name = row.name ?? `joint_${index + 1}`;
  const limits: JointLimits = { ...row.limits };
  if (convention === 'standard') {
    if (type === 'revolute') {
      return {
        name,
        type,
        axis: [...ZAXIS],
        pre: mat4Identity(),
        post: mat4Chain(
          mat4FromTranslation([0, 0, d]),
          mat4FromTranslation([a, 0, 0]),
          mat4RotX(alpha),
        ),
        offset: theta,
        limits,
      };
    }
    return {
      name,
      type,
      axis: [...ZAXIS],
      pre: mat4RotZ(theta),
      post: mat4Chain(mat4FromTranslation([a, 0, 0]), mat4RotX(alpha)),
      offset: d,
      limits,
    };
  }
  if (type === 'revolute') {
    return {
      name,
      type,
      axis: [...ZAXIS],
      pre: mat4Chain(mat4RotX(alpha), mat4FromTranslation([a, 0, 0])),
      post: mat4FromTranslation([0, 0, d]),
      offset: theta,
      limits,
    };
  }
  return {
    name,
    type,
    axis: [...ZAXIS],
    pre: mat4Chain(mat4RotX(alpha), mat4FromTranslation([a, 0, 0]), mat4RotZ(theta)),
    post: mat4Identity(),
    offset: d,
    limits,
  };
};

const validateRows = (rows: DHRow[]): void => {
  if (rows.length === 0) throw new Error('compileDH: at least one joint is required');
  rows.forEach((r, i) => {
    for (const k of ['a', 'alpha', 'd', 'theta'] as const) {
      if (!Number.isFinite(r[k])) throw new Error(`compileDH: row ${i + 1} has a non-finite ${k}`);
    }
    if (r.type !== 'revolute' && r.type !== 'prismatic') {
      throw new Error(`compileDH: row ${i + 1} has an unknown joint type`);
    }
    const l = r.limits;
    if (!(l.min <= l.max)) throw new Error(`compileDH: row ${i + 1} has min > max`);
    if (!(l.maxVelocity > 0) || !(l.maxAcceleration > 0)) {
      throw new Error(`compileDH: row ${i + 1} needs positive velocity and acceleration limits`);
    }
  });
};

/** Default home: 0 clamped into each joint's range. */
const defaultHome = (joints: Joint[]): JointVector =>
  joints.map((j) => Math.min(j.limits.max, Math.max(j.limits.min, 0)));

/** Rough arm size: sum of the offsets between consecutive joint origins. */
export const chainLength = (joints: Joint[], tool: Mat4): number => {
  let len = 0;
  joints.forEach((j, i) => {
    len += vNorm(mat4Translation(j.pre));
    len += vNorm(mat4Translation(j.post));
    if (i === joints.length - 1) len += vNorm(mat4Translation(tool));
  });
  return len;
};

/**
 * Assembles a RobotModel from compiled joints: generates shapes, collision
 * exclusions, reach and wrist metadata.
 */
export const assembleModel = (args: {
  id: string;
  name: string;
  description?: string;
  source: RobotModel['source'];
  joints: Joint[];
  base: Mat4;
  tool: Mat4;
  home?: JointVector;
  linkRadius?: number;
  payloadKg?: number;
  gripper?: GripperSpec;
  linkShapes?: RobotModel['linkShapes'];
  collisionShapes?: RobotModel['collisionShapes'];
}): RobotModel => {
  const { joints, base, tool } = args;
  const size = chainLength(joints, tool);
  const radius = args.linkRadius ?? Math.min(0.07, Math.max(0.015, 0.035 * size));
  const auto = autoShapes(joints, tool, radius);
  const partial: RobotModel = {
    id: args.id,
    name: args.name,
    source: args.source,
    joints,
    base,
    tool,
    home: [],
    linkShapes: args.linkShapes ?? auto.linkShapes,
    collisionShapes: args.collisionShapes ?? auto.collisionShapes,
    allowedCollisionPairs: [],
    meta: { sphericalWrist: false, reach: 0 },
  };
  if (args.description !== undefined) partial.description = args.description;
  partial.home = args.home
    ? clampToLimits({ ...partial, home: defaultHome(joints) }, args.home)
    : defaultHome(joints);
  partial.allowedCollisionPairs = computeAllowedPairs(partial, partial.home);
  partial.meta = {
    sphericalWrist: detectSphericalWrist(partial),
    reach: estimateReach(partial),
  };
  if (args.payloadKg !== undefined) partial.meta.payloadKg = args.payloadKg;
  return args.gripper ? withGripper(partial, args.gripper) : partial;
};

const slug = (s: string) =>
  s
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, '-')
    .replace(/^-+|-+$/g, '') || 'robot';

export const compileDH = (
  convention: DHConvention,
  rows: DHRow[],
  opts: CompileDHOptions = {},
): RobotModel => {
  validateRows(rows);
  const joints = rows.map((r, i) => dhRowToJoint(convention, r, i));
  const name = opts.name ?? 'Custom DH robot';
  return assembleModel({
    id: opts.id ?? `dh-${slug(name)}`,
    name,
    ...(opts.description !== undefined ? { description: opts.description } : {}),
    source: { kind: 'dh', convention, rows: rows.map((r) => ({ ...r, limits: { ...r.limits } })) },
    joints,
    base: opts.base ? new Float64Array(opts.base) : mat4Identity(),
    tool: opts.tool ? new Float64Array(opts.tool) : mat4Identity(),
    ...(opts.home ? { home: opts.home } : {}),
    ...(opts.linkRadius !== undefined ? { linkRadius: opts.linkRadius } : {}),
    ...(opts.payloadKg !== undefined ? { payloadKg: opts.payloadKg } : {}),
    ...(opts.gripper ? { gripper: opts.gripper } : {}),
  });
};

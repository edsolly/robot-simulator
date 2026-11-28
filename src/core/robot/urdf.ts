/**
 * URDF import. The serial chain from `baseLink` to `tipLink` (default: the
 * root link and the deepest leaf) is compiled into generic joints:
 *
 *   pre_k  = (fixed-joint origins since the previous movable joint) · origin_k
 *   axis_k = <axis xyz>,  Motion = rotation (revolute/continuous) or translation (prismatic)
 *   post_k = I, except post_n = fixed-joint origins from the last movable joint to the tip
 *
 * so J_k is exactly the URDF frame of joint k's child link, and joint names are
 * the URDF joint names. Link primitives (box, cylinder, sphere, capsule) from
 * <visual>/<collision> become link shapes; links without primitives (e.g.
 * mesh-only) fall back to automatically generated geometry.
 */
import type {
  Joint,
  JointLimits,
  JointType,
  LinkShape,
  Mat4,
  RobotModel,
  Shape,
  Vec3,
} from '../types';
import { mat4Identity, mat4Multiply } from '../math/mat4';
import { mat4FromRPY } from '../math/rotations';
import { vNorm, vNormalize } from '../math/vec3';
import { autoShapes } from './geometry';
import { assembleModel, chainLength } from './dh';
import { childNamed, childrenNamed, parseXml, type XmlElement } from './xml';

export class URDFParseError extends Error {
  override name = 'URDFParseError';
}

interface UJoint {
  name: string;
  type: string;
  parent: string;
  child: string;
  origin: Mat4;
  axis: Vec3;
  limit?: { lower?: number; upper?: number; velocity?: number };
}

const num = (s: string | undefined, what: string): number | undefined => {
  if (s === undefined || s.trim() === '') return undefined;
  const v = Number(s);
  if (!Number.isFinite(v)) throw new URDFParseError(`${what}: "${s}" is not a number`);
  return v;
};

const vec = (s: string | undefined, what: string, fallback: Vec3): Vec3 => {
  if (s === undefined || s.trim() === '') return [...fallback];
  const parts = s.trim().split(/\s+/).map(Number);
  if (parts.length !== 3 || parts.some((p) => !Number.isFinite(p))) {
    throw new URDFParseError(`${what}: expected three numbers, got "${s}"`);
  }
  return [parts[0]!, parts[1]!, parts[2]!];
};

const originOf = (el: XmlElement | undefined, what: string): Mat4 => {
  const o = el ? childNamed(el, 'origin') : undefined;
  if (!o) return mat4Identity();
  return mat4FromRPY(
    vec(o.attrs.rpy, `${what} origin rpy`, [0, 0, 0]),
    vec(o.attrs.xyz, `${what} origin xyz`, [0, 0, 0]),
  );
};

const shapeOf = (geom: XmlElement | undefined, what: string): Shape | null => {
  if (!geom) return null;
  for (const g of geom.children) {
    switch (g.name) {
      case 'box': {
        const s = vec(g.attrs.size, `${what} box size`, [0, 0, 0]);
        return { kind: 'box', halfExtents: [s[0] / 2, s[1] / 2, s[2] / 2] };
      }
      case 'cylinder':
        return {
          kind: 'cylinder',
          radius: num(g.attrs.radius, `${what} cylinder radius`) ?? 0,
          halfHeight: (num(g.attrs.length, `${what} cylinder length`) ?? 0) / 2,
        };
      case 'capsule':
        return {
          kind: 'capsule',
          radius: num(g.attrs.radius, `${what} capsule radius`) ?? 0,
          halfHeight: (num(g.attrs.length, `${what} capsule length`) ?? 0) / 2,
        };
      case 'sphere':
        return { kind: 'sphere', radius: num(g.attrs.radius, `${what} sphere radius`) ?? 0 };
      default:
        break; // meshes are rendered by the scene layer, not represented here
    }
  }
  return null;
};

const linkPrimitives = (link: XmlElement, tag: 'visual' | 'collision', role: LinkShape['role']) => {
  const out: LinkShape[] = [];
  for (const v of childrenNamed(link, tag)) {
    const what = `link "${link.attrs.name ?? ''}" ${tag}`;
    const shape = shapeOf(childNamed(v, 'geometry'), what);
    if (shape) out.push({ shape, pose: originOf(v, what), ...(role ? { role } : {}) });
  }
  return out;
};

export interface ParseURDFOptions {
  baseLink?: string;
  tipLink?: string;
}

export const parseURDF = (xml: string, opts: ParseURDFOptions = {}): RobotModel => {
  let root: XmlElement;
  try {
    root = parseXml(xml);
  } catch (e) {
    throw new URDFParseError(e instanceof Error ? e.message : String(e));
  }
  if (root.name !== 'robot')
    throw new URDFParseError(`Root element must be <robot>, found <${root.name}>`);
  const robotName = root.attrs.name ?? 'URDF robot';

  const links = new Map<string, XmlElement>();
  for (const l of childrenNamed(root, 'link')) {
    const name = l.attrs.name;
    if (!name) throw new URDFParseError('<link> without a name');
    links.set(name, l);
  }
  if (links.size === 0) throw new URDFParseError('URDF has no links');

  const joints: UJoint[] = childrenNamed(root, 'joint').map((j) => {
    const name = j.attrs.name;
    if (!name) throw new URDFParseError('<joint> without a name');
    const parent = childNamed(j, 'parent')?.attrs.link;
    const child = childNamed(j, 'child')?.attrs.link;
    if (!parent || !child)
      throw new URDFParseError(`Joint "${name}" needs <parent link> and <child link>`);
    if (!links.has(parent))
      throw new URDFParseError(`Joint "${name}" references unknown link "${parent}"`);
    if (!links.has(child))
      throw new URDFParseError(`Joint "${name}" references unknown link "${child}"`);
    const limitEl = childNamed(j, 'limit');
    const uj: UJoint = {
      name,
      type: j.attrs.type ?? '',
      parent,
      child,
      origin: originOf(j, `joint "${name}"`),
      axis: vec(childNamed(j, 'axis')?.attrs.xyz, `joint "${name}" axis`, [1, 0, 0]),
    };
    if (limitEl) {
      const lower = num(limitEl.attrs.lower, `joint "${name}" limit lower`);
      const upper = num(limitEl.attrs.upper, `joint "${name}" limit upper`);
      const velocity = num(limitEl.attrs.velocity, `joint "${name}" limit velocity`);
      uj.limit = {
        ...(lower !== undefined ? { lower } : {}),
        ...(upper !== undefined ? { upper } : {}),
        ...(velocity !== undefined ? { velocity } : {}),
      };
    }
    return uj;
  });

  const parentJoint = new Map<string, UJoint>();
  for (const j of joints) {
    if (parentJoint.has(j.child))
      throw new URDFParseError(`Link "${j.child}" has more than one parent joint`);
    parentJoint.set(j.child, j);
  }
  const childJoints = new Map<string, UJoint[]>();
  for (const j of joints) childJoints.set(j.parent, [...(childJoints.get(j.parent) ?? []), j]);

  const roots = [...links.keys()].filter((l) => !parentJoint.has(l));
  if (roots.length === 0) throw new URDFParseError('URDF kinematic tree has a cycle');
  const baseLink = opts.baseLink ?? roots[0]!;
  if (!links.has(baseLink)) throw new URDFParseError(`Base link "${baseLink}" not found`);

  let tipLink = opts.tipLink;
  if (tipLink === undefined) {
    // Deepest leaf below the base (by number of joints; first in document order on ties).
    let best = { link: baseLink, depth: 0 };
    const visit = (link: string, depth: number) => {
      const kids = childJoints.get(link) ?? [];
      if (kids.length === 0 && depth > best.depth) best = { link, depth };
      for (const k of kids) visit(k.child, depth + 1);
    };
    visit(baseLink, 0);
    tipLink = best.link;
  }
  if (!links.has(tipLink)) throw new URDFParseError(`Tip link "${tipLink}" not found`);

  const chain: UJoint[] = [];
  for (let l = tipLink; l !== baseLink;) {
    const j = parentJoint.get(l);
    if (!j)
      throw new URDFParseError(
        `Tip link "${tipLink}" is not a descendant of base link "${baseLink}"`,
      );
    chain.unshift(j);
    l = j.parent;
  }

  const compiled: Joint[] = [];
  const anchors: string[] = [baseLink];
  let acc = mat4Identity();
  for (const j of chain) {
    if (j.type === 'fixed') {
      acc = mat4Multiply(acc, j.origin);
      continue;
    }
    let type: JointType;
    if (j.type === 'revolute' || j.type === 'continuous') type = 'revolute';
    else if (j.type === 'prismatic') type = 'prismatic';
    else throw new URDFParseError(`Joint "${j.name}" has unsupported type "${j.type}"`);
    if (vNorm(j.axis) < 1e-12) throw new URDFParseError(`Joint "${j.name}" has a zero axis`);
    const defVel = type === 'revolute' ? 2 : 0.5;
    const velocity =
      j.limit?.velocity !== undefined && j.limit.velocity > 0 ? j.limit.velocity : defVel;
    let min: number, max: number;
    if (j.type === 'continuous') {
      min = -2 * Math.PI;
      max = 2 * Math.PI;
    } else if (j.limit && (j.limit.lower !== undefined || j.limit.upper !== undefined)) {
      min = j.limit.lower ?? 0;
      max = j.limit.upper ?? 0;
      if (min > max) throw new URDFParseError(`Joint "${j.name}" has lower > upper`);
    } else {
      min = type === 'revolute' ? -Math.PI : -1;
      max = type === 'revolute' ? Math.PI : 1;
    }
    const limits: JointLimits = { min, max, maxVelocity: velocity, maxAcceleration: 3 * velocity };
    compiled.push({
      name: j.name,
      type,
      axis: vNormalize(j.axis),
      pre: mat4Multiply(acc, j.origin),
      post: mat4Identity(),
      offset: 0,
      limits,
    });
    anchors.push(j.child);
    acc = mat4Identity();
  }
  if (compiled.length === 0) throw new URDFParseError('The selected chain has no movable joints');
  compiled[compiled.length - 1]!.post = acc;

  // Link shapes: each group gathers the anchor link and everything attached to it by fixed joints.
  const groupShapes = (tag: 'visual' | 'collision'): (LinkShape[] | null)[] =>
    anchors.map((anchor, gi) => {
      const out: LinkShape[] = [];
      const visit = (link: string, T: Mat4) => {
        const el = links.get(link)!;
        const role: LinkShape['role'] = gi === 0 ? 'base' : 'link';
        for (const s of linkPrimitives(el, tag, role))
          out.push({ ...s, pose: mat4Multiply(T, s.pose) });
        for (const k of childJoints.get(link) ?? []) {
          if (k.type === 'fixed') visit(k.child, mat4Multiply(T, k.origin));
        }
      };
      visit(anchor, mat4Identity());
      return out.length > 0 ? out : null;
    });

  const tool = mat4Identity();
  const size = chainLength(compiled, tool);
  const radius = Math.min(0.07, Math.max(0.015, 0.035 * size));
  const auto = autoShapes(compiled, tool, radius);
  const visuals = groupShapes('visual');
  const collisions = groupShapes('collision');
  const linkShapes = visuals.map((v, i) => v ?? auto.linkShapes[i]!);
  const collisionShapes = collisions.map((c, i) => c ?? auto.collisionShapes[i]!);

  const slug =
    robotName
      .toLowerCase()
      .replace(/[^a-z0-9]+/g, '-')
      .replace(/^-+|-+$/g, '') || 'robot';
  return assembleModel({
    id: `urdf-${slug}`,
    name: robotName,
    source: {
      kind: 'urdf',
      xml,
      ...(opts.baseLink !== undefined ? { baseLink: opts.baseLink } : {}),
      ...(opts.tipLink !== undefined ? { tipLink: opts.tipLink } : {}),
    },
    joints: compiled,
    base: mat4Identity(),
    tool,
    linkRadius: radius,
    linkShapes,
    collisionShapes,
  });
};

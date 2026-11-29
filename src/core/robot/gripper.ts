/**
 * Two-finger parallel-linkage claw and grasp detection (docs/KINEMATICS.md §10).
 *
 * Flange coordinates: the palm is a cylinder along +Z from 0 to palmLength.
 * Each finger is carried by two parallel links of length ℓ (a four-bar
 * parallelogram) pivoting on the palm, so the finger body stays parallel to
 * flange +Z at every opening and only translates along an arc. With link angle
 * γ ∈ [0, γmax] measured from +Z (outwards positive):
 *
 *   finger x = p0 + ℓ·sin γ,   finger base z = zp + ℓ·cos γ
 *   gap      = 2·(x − t/2)  (inner pad surfaces, uniform along the finger)
 *   p0 = minGap/2 + t/2,  ℓ = (maxGap − minGap)/(2·sin γmax),  γmax = 45°
 *
 * The fingertips move towards the palm by ℓ·(1 − cos γ) as the claw opens.
 */
import type {
  GripperSpec,
  IKTargetMode,
  LinkShape,
  Mat4,
  Obstacle,
  RobotModel,
  Shape,
  Vec3,
} from '../types';
import {
  mat4Column,
  mat4FromTranslation,
  mat4InvertRigid,
  mat4Multiply,
  mat4RotY,
  mat4Translation,
  mat4TransformVectorTransposed,
} from '../math/mat4';
import { mat4FromPose } from '../math/quat';
import { vNorm, vSub } from '../math/vec3';
import { shapeDistance } from '../collision/distance';

/** 'pose' for ≥6 joints, 'position-axis' for 5, 'position' for fewer. */
export const defaultIKTargetMode = (model: RobotModel): IKTargetMode =>
  model.joints.length >= 6 ? 'pose' : model.joints.length === 5 ? 'position-axis' : 'position';

const clamp01 = (x: number) => (Number.isFinite(x) ? Math.max(0, Math.min(1, x)) : 1);

/** Fingertip gap (m) at a normalised opening (0 closed … 1 open). */
export const gripperGap = (spec: GripperSpec, opening: number): number =>
  spec.minGap + (spec.maxGap - spec.minGap) * clamp01(opening);

/** Maximum link angle (fully open). */
const GAMMA_MAX = Math.PI / 4;
/** Axial offset between the two parallel links' pivots (m). */
const LINK_STAGGER = 0.01;
/** Link bar half-thickness (m). */
const LINK_HALF = 0.002;

/** Linkage dimensions derived from the spec. */
const linkage = (spec: GripperSpec) => {
  const t = spec.fingerThickness;
  const p0 = spec.minGap / 2 + t / 2;
  const length = (spec.maxGap - spec.minGap) / (2 * Math.sin(GAMMA_MAX));
  const rise = length * (1 - Math.cos(GAMMA_MAX));
  // Closed finger base sits just beyond the palm and stays beyond it when open.
  const zClosed = spec.palmLength + rise + 0.004;
  const zp = zClosed - length;
  const ySide = spec.fingerWidth / 2 + LINK_HALF;
  return { p0, length, zp, ySide };
};

/** Link length ℓ (m) of the parallel linkage. */
export const gripperLinkLength = (spec: GripperSpec): number => linkage(spec).length;

/** Link angle γ (rad from flange +Z, outwards positive) at an opening. */
export const gripperLinkAngle = (spec: GripperSpec, opening: number): number => {
  const { length } = linkage(spec);
  const s = (gripperGap(spec, opening) - spec.minGap) / (2 * length);
  return Math.asin(Math.max(0, Math.min(1, s)));
};

/**
 * Finger frames [left (+X), right (−X)] in flange coordinates. Each finger body
 * extends from the frame origin along local +Z (parallel to flange +Z) for
 * fingerLength; its inner pad surface is at local x = ∓t/2 (towards the other finger).
 */
export const gripperFingerFrames = (spec: GripperSpec, opening: number): [Mat4, Mat4] => {
  const { p0, length, zp } = linkage(spec);
  const g = gripperLinkAngle(spec, opening);
  const x = p0 + length * Math.sin(g);
  const z = zp + length * Math.cos(g);
  return [mat4FromTranslation([x, 0, z]), mat4FromTranslation([-x, 0, z])];
};

/**
 * Link (bar) frames [left driver, left follower, right driver, right follower]
 * in flange coordinates: origin at the palm pivot, local +Z along the bar,
 * bar length gripperLinkLength(spec). Drivers sit at y = +side, followers at
 * y = −side and LINK_STAGGER further along +Z, forming a parallelogram with
 * the finger.
 */
export const gripperLinkFrames = (spec: GripperSpec, opening: number): Mat4[] => {
  const { p0, zp, ySide } = linkage(spec);
  const g = gripperLinkAngle(spec, opening);
  const out: Mat4[] = [];
  for (const side of [1, -1]) {
    out.push(mat4Multiply(mat4FromTranslation([side * p0, ySide, zp]), mat4RotY(side * g)));
    out.push(
      mat4Multiply(mat4FromTranslation([side * p0, -ySide, zp + LINK_STAGGER]), mat4RotY(side * g)),
    );
  }
  return out;
};

/** Distance along flange +Z from the flange to the fingertips at an opening (default closed). */
export const gripperTipDistance = (spec: GripperSpec, opening = 0): number => {
  const { length, zp } = linkage(spec);
  return zp + length * Math.cos(gripperLinkAngle(spec, opening)) + spec.fingerLength;
};

/** Flange → TCP transform placing the TCP midway between the closed fingertips. */
export const gripperToolTransform = (spec: GripperSpec): Mat4 =>
  mat4FromTranslation([0, 0, gripperTipDistance(spec, 0)]);

/**
 * Palm cylinder, the two finger boxes and the four link bars at an opening,
 * posed in flange coordinates (in that order; all role 'tool').
 */
export const gripperShapes = (spec: GripperSpec, opening: number): LinkShape[] => {
  const t = spec.fingerThickness;
  const shapes: LinkShape[] = [
    {
      shape: { kind: 'cylinder', radius: spec.palmRadius, halfHeight: spec.palmLength / 2 },
      pose: mat4FromTranslation([0, 0, spec.palmLength / 2]),
      role: 'tool',
    },
  ];
  for (const frame of gripperFingerFrames(spec, opening)) {
    shapes.push({
      shape: { kind: 'box', halfExtents: [t / 2, spec.fingerWidth / 2, spec.fingerLength / 2] },
      pose: mat4Multiply(frame, mat4FromTranslation([0, 0, spec.fingerLength / 2])),
      role: 'tool',
    });
  }
  const length = gripperLinkLength(spec);
  for (const frame of gripperLinkFrames(spec, opening)) {
    shapes.push({
      shape: { kind: 'box', halfExtents: [LINK_HALF, LINK_HALF, length / 2] },
      pose: mat4Multiply(frame, mat4FromTranslation([0, 0, length / 2])),
      role: 'tool',
    });
  }
  return shapes;
};

/** Full extent of a shape (posed by `pose`) along the unit world direction d. */
export const shapeExtentAlong = (shape: Shape, pose: Mat4, d: Vec3): number => {
  const l = mat4TransformVectorTransposed(pose, d);
  const az = Math.abs(l[2]);
  switch (shape.kind) {
    case 'sphere':
      return 2 * shape.radius;
    case 'box':
      return (
        2 *
        (Math.abs(l[0]) * shape.halfExtents[0] +
          Math.abs(l[1]) * shape.halfExtents[1] +
          az * shape.halfExtents[2])
      );
    case 'cylinder':
      return 2 * (shape.radius * Math.sqrt(Math.max(0, 1 - az * az)) + shape.halfHeight * az);
    case 'capsule':
      return 2 * (shape.radius + shape.halfHeight * az);
  }
};

/** Smallest signed distance between the two finger boxes (at `opening`) and a posed shape. */
export const fingerClearance = (
  spec: GripperSpec,
  flange: Mat4,
  opening: number,
  shape: Shape,
  pose: Mat4,
): number => {
  const fingers = gripperShapes(spec, opening).slice(1, 3);
  let d = Infinity;
  for (const f of fingers)
    d = Math.min(d, shapeDistance(f.shape, mat4Multiply(flange, f.pose), shape, pose));
  return d;
};

/**
 * Opening at which the finger collision boxes first touch the part while
 * closing (clearance = 0, found by bisection; the clearance decreases
 * monotonically as the claw closes). 0 when the part is narrower than the
 * closed claw; null when the open fingers already intersect it.
 */
export const contactOpeningFor = (
  spec: GripperSpec,
  flange: Mat4,
  shape: Shape,
  pose: Mat4,
): number | null => {
  const clear = (o: number) => fingerClearance(spec, flange, o, shape, pose);
  if (clear(1) < 0) return null;
  if (clear(0) >= 0) return 0;
  // Invariant: clear(lo) < 0 ≤ clear(hi). Return hi so the fingers never penetrate.
  let lo = 0,
    hi = 1;
  for (let it = 0; it < 40; it++) {
    const mid = (lo + hi) / 2;
    if (clear(mid) < 0) lo = mid;
    else hi = mid;
  }
  return hi;
};

export interface GraspTarget {
  obstacleId: string;
  /** TCP → object transform. */
  offset: Mat4;
  /** Opening at which the fingertip gap equals the object's width across the jaws. */
  contactOpening: number;
}

/**
 * The grabbable obstacle lying between the fingers at this TCP pose, or null.
 * `contactOpening` is where the finger collision boxes just touch the part
 * (see contactOpeningFor); for a part whose side faces span the fingertips this
 * equals the opening at which gripperGap equals its width across the jaws.
 * In the TCP frame (z = approach, x = across the jaws) the object's centre c must
 * satisfy: −L ≤ c_z ≤ L/4 (between the pivots and just beyond the tips),
 * |c_x| ≤ maxGap/2, |c_y| ≤ max(fingerWidth, width_y)/2, and its width across
 * the jaws must be ≤ maxGap. The nearest such object (to the TCP) is chosen.
 */
export const findGraspTarget = (
  model: RobotModel,
  tcp: Mat4,
  obstacles: Obstacle[],
): GraspTarget | null => {
  const spec = model.gripper;
  if (!spec) return null;
  const inv = mat4InvertRigid(tcp);
  const x = mat4Column(tcp, 0);
  const y = mat4Column(tcp, 1);
  const L = spec.fingerLength;
  const flange = mat4Multiply(tcp, mat4InvertRigid(model.tool));
  let best: GraspTarget | null = null;
  let bestDist = Infinity;
  for (const o of obstacles) {
    if (!o.grabbable) continue;
    const pose = mat4FromPose(o.pose);
    const c = mat4Translation(mat4Multiply(inv, pose));
    if (c[2] < -L || c[2] > L / 4) continue;
    if (Math.abs(c[0]) > spec.maxGap / 2) continue;
    const width = shapeExtentAlong(o.shape, pose, x);
    if (width > spec.maxGap + 1e-9) continue;
    const widthY = shapeExtentAlong(o.shape, pose, y);
    if (Math.abs(c[1]) > Math.max(spec.fingerWidth, widthY) / 2) continue;
    const dist = vNorm(vSub(mat4Translation(pose), mat4Translation(tcp)));
    if (dist >= bestDist) continue;
    const contactOpening = contactOpeningFor(spec, flange, o.shape, pose);
    if (contactOpening === null) continue;
    bestDist = dist;
    best = { obstacleId: o.id, offset: mat4Multiply(inv, pose), contactOpening };
  }
  return best;
};

/** Centre of an object expressed in the TCP frame. */
export const tcpLocalCentre = (tcp: Mat4, objectPose: Mat4): Vec3 =>
  mat4Translation(mat4Multiply(mat4InvertRigid(tcp), objectPose));

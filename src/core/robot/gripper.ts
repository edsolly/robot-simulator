/**
 * Two-finger claw gripper geometry and grasp detection (docs/KINEMATICS.md §9).
 *
 * Flange coordinates: the palm is a cylinder along +Z from 0 to palmLength.
 * Each finger pivots at (±p, 0, palmLength) and extends along its local +Z,
 * tilted about the flange Y axis by ±β (positive = opening). The tip gap is
 * the distance between the inner contact pads at the fingertips (tip centre
 * offset by t/2 along the finger's local x axis):
 *
 *   gap = 2·(p + L·sin β − (t/2)·cos β),   p = ((minGap + maxGap)/2 + t)/2
 *
 * so β = 0 at the mid gap and the gap is a linear function of the opening.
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
  mat4Chain,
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

/** 'pose' for ≥6 joints, 'position-axis' for 5, 'position' for fewer. */
export const defaultIKTargetMode = (model: RobotModel): IKTargetMode =>
  model.joints.length >= 6 ? 'pose' : model.joints.length === 5 ? 'position-axis' : 'position';

const clamp01 = (x: number) => (Number.isFinite(x) ? Math.max(0, Math.min(1, x)) : 1);

/** Fingertip gap (m) at a normalised opening (0 closed … 1 open). */
export const gripperGap = (spec: GripperSpec, opening: number): number =>
  spec.minGap + (spec.maxGap - spec.minGap) * clamp01(opening);

/** Lateral offset of the finger pivots from the flange axis. */
const pivotOffset = (spec: GripperSpec) =>
  ((spec.minGap + spec.maxGap) / 2 + spec.fingerThickness) / 2;

/** Finger tilt β (rad, positive opens) at an opening. */
export const gripperFingerAngle = (spec: GripperSpec, opening: number): number => {
  // L·sin β − (t/2)·cos β = R·sin(β − φ) = gap/2 − p
  const p = pivotOffset(spec);
  const h = spec.fingerThickness / 2;
  const R = Math.hypot(spec.fingerLength, h);
  const phi = Math.atan2(h, spec.fingerLength);
  const s = (gripperGap(spec, opening) / 2 - p) / R;
  return phi + Math.asin(Math.max(-1, Math.min(1, s)));
};

/** Finger base frames [left (+X), right (−X)] in flange coordinates; each finger extends along local +Z. */
export const gripperFingerFrames = (spec: GripperSpec, opening: number): [Mat4, Mat4] => {
  const p = pivotOffset(spec);
  const beta = gripperFingerAngle(spec, opening);
  return [
    mat4Multiply(mat4FromTranslation([p, 0, spec.palmLength]), mat4RotY(beta)),
    mat4Multiply(mat4FromTranslation([-p, 0, spec.palmLength]), mat4RotY(-beta)),
  ];
};

/** Distance along flange +Z from the flange to the closed fingertips. */
export const gripperTipDistance = (spec: GripperSpec, opening = 0): number =>
  spec.palmLength + spec.fingerLength * Math.cos(gripperFingerAngle(spec, opening));

/** Flange → TCP transform placing the TCP midway between the closed fingertips. */
export const gripperToolTransform = (spec: GripperSpec): Mat4 =>
  mat4FromTranslation([0, 0, gripperTipDistance(spec, 0)]);

/** Palm, cross-bar and finger primitives at an opening, posed in flange coordinates. */
export const gripperShapes = (spec: GripperSpec, opening: number): LinkShape[] => {
  const p = pivotOffset(spec);
  const t = spec.fingerThickness;
  const shapes: LinkShape[] = [
    {
      shape: { kind: 'cylinder', radius: spec.palmRadius, halfHeight: spec.palmLength / 2 },
      pose: mat4FromTranslation([0, 0, spec.palmLength / 2]),
      role: 'tool',
    },
    {
      shape: { kind: 'box', halfExtents: [p + t, spec.fingerWidth / 2, t] },
      pose: mat4FromTranslation([0, 0, spec.palmLength - t]),
      role: 'tool',
    },
  ];
  for (const frame of gripperFingerFrames(spec, opening)) {
    shapes.push({
      shape: { kind: 'box', halfExtents: [t / 2, spec.fingerWidth / 2, spec.fingerLength / 2] },
      pose: mat4Chain(frame, mat4FromTranslation([0, 0, spec.fingerLength / 2])),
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

export interface GraspTarget {
  obstacleId: string;
  /** TCP → object transform. */
  offset: Mat4;
  /** Opening at which the fingertip gap equals the object's width across the jaws. */
  contactOpening: number;
}

/**
 * The grabbable obstacle lying between the fingers at this TCP pose, or null.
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
    if (dist < bestDist) {
      bestDist = dist;
      best = {
        obstacleId: o.id,
        offset: mat4Multiply(inv, pose),
        contactOpening: Math.max(
          0,
          Math.min(1, (width - spec.minGap) / (spec.maxGap - spec.minGap)),
        ),
      };
    }
  }
  return best;
};

/** Centre of an object expressed in the TCP frame. */
export const tcpLocalCentre = (tcp: Mat4, objectPose: Mat4): Vec3 =>
  mat4Translation(mat4Multiply(mat4InvertRigid(tcp), objectPose));

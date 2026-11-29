/**
 * Geometry derived from a generic joint chain: stylised visual primitives,
 * collision capsules, self-collision exclusions, reach and wrist detection.
 */
import type { GripperSpec, Joint, JointVector, LinkShape, Mat4, RobotModel, Vec3 } from '../types';
import { gripperShapes } from './gripper';
import {
  mat4Column,
  mat4FromTranslation,
  mat4FromZAxis,
  mat4Multiply,
  mat4Translation,
  mat4TransformVector,
} from '../math/mat4';
import {
  vAddScaled,
  vDist,
  vDot,
  vLerp,
  vNorm,
  vNormalize,
  vScale,
  vSub,
  vCross,
} from '../math/vec3';
import { matFromRows, solveLinear } from '../math/linalg';
import { createRng } from '../math/prng';
import { forwardKinematics, tcpPose } from '../kinematics/fk';
import { shapeDistance } from '../collision/distance';

/** Radius of link i (1-based); links taper towards the wrist. */
export const linkRadiusAt = (radius: number, i: number, n: number): number => {
  if (n <= 1) return radius;
  return radius * Math.max(0.6, 1 - (0.4 * (i - 1)) / Math.max(1, n - 1));
};

/** Cylinder (or capsule) pose spanning p → q. */
const spanPose = (p: Vec3, q: Vec3): { pose: Mat4; halfHeight: number } => {
  const d = vSub(q, p);
  const len = vNorm(d);
  return { pose: mat4FromZAxis(len > 0 ? d : [0, 0, 1], vLerp(p, q, 0.5)), halfHeight: len / 2 };
};

/**
 * Path from the joint origin to point P (both in the joint frame): first along
 * the joint axis, then perpendicular to it. For DH chains this reproduces the
 * "d then a" offsets.
 */
const linkPath = (axis: Vec3, P: Vec3): Vec3[] => {
  const along = vScale(axis, vDot(P, axis));
  const pts: Vec3[] = [[0, 0, 0]];
  if (vNorm(along) > 1e-4) pts.push(along);
  if (vDist(along, P) > 1e-4) pts.push(P);
  else if (pts.length === 1 && vNorm(P) > 1e-4) pts.push(P);
  return pts;
};

export interface AutoShapes {
  linkShapes: LinkShape[][];
  collisionShapes: LinkShape[][];
}

/**
 * Stylised primitives for every link of the chain: joint housings (cylinders
 * along the joint axis), link tubes following the offsets to the next joint,
 * a base pedestal, the flange and a tool stub. Collision geometry uses capsules
 * that cover the same volumes (the pedestal is a cylinder).
 */
export const autoShapes = (
  joints: Joint[],
  tool: Mat4,
  radius: number,
  opts: { gripper?: boolean } = {},
): AutoShapes => {
  const n = joints.length;
  const linkShapes: LinkShape[][] = [];
  const collisionShapes: LinkShape[][] = [];

  // Base link (L_0 frame).
  const first = joints[0];
  const p1 = first ? mat4Translation(first.pre) : ([0, 0, 0] as Vec3);
  const pedestalH = p1[2] > 0.02 ? p1[2] : 2 * radius;
  const pedestalR = 1.6 * radius;
  const pedestal: LinkShape = {
    shape: { kind: 'cylinder', radius: pedestalR, halfHeight: pedestalH / 2 },
    pose: mat4FromTranslation([0, 0, pedestalH / 2]),
    role: 'base',
  };
  linkShapes.push([
    {
      shape: { kind: 'cylinder', radius: 2.1 * radius, halfHeight: 0.006 },
      pose: mat4FromTranslation([0, 0, 0.006]),
      role: 'base',
    },
    pedestal,
  ]);
  collisionShapes.push([{ ...pedestal, role: 'base' }]);

  for (let i = 1; i <= n; i++) {
    const joint = joints[i - 1]!;
    const r = linkRadiusAt(radius, i, n);
    const visuals: LinkShape[] = [];
    const colliders: LinkShape[] = [];
    const axis = vNormalize(joint.axis);

    // Joint housing.
    const hr = 1.3 * r;
    const hh = 1.25 * r;
    if (joint.type === 'revolute') {
      visuals.push({
        shape: { kind: 'cylinder', radius: hr, halfHeight: hh },
        pose: mat4FromZAxis(axis),
        role: 'housing',
      });
    } else {
      visuals.push({
        shape: { kind: 'box', halfExtents: [hr, hr, hh * 1.4] },
        pose: mat4FromZAxis(axis),
        role: 'housing',
      });
    }
    colliders.push({
      shape: { kind: 'capsule', radius: hr, halfHeight: 0.25 * r },
      pose: mat4FromZAxis(axis),
      role: 'housing',
    });

    // Tubes to the next joint origin (or to the flange for the last link).
    const next = joints[i];
    const T = next ? mat4Multiply(joint.post, next.pre) : joint.post;
    const P = mat4Translation(T);
    const pts = linkPath(axis, P);
    for (let k = 0; k + 1 < pts.length; k++) {
      const { pose, halfHeight } = spanPose(pts[k]!, pts[k + 1]!);
      visuals.push({ shape: { kind: 'cylinder', radius: r, halfHeight }, pose, role: 'link' });
      colliders.push({
        shape: { kind: 'capsule', radius: 1.05 * r, halfHeight },
        pose,
        role: 'link',
      });
    }

    if (i === n && !opts.gripper) {
      // Flange disc at L_n, facing along L_n's z axis, and a stub to the TCP
      // (omitted when a gripper is mounted: the gripper occupies the flange).
      const L = joint.post;
      const z = mat4Column(L, 2);
      const o = mat4Translation(L);
      const fr = Math.max(0.8 * r, 0.02);
      visuals.push({
        shape: { kind: 'cylinder', radius: fr, halfHeight: 0.008 },
        pose: mat4FromZAxis(z, vAddScaled(o, z, -0.008)),
        role: 'flange',
      });
      const tcp = mat4Translation(mat4Multiply(L, tool));
      if (vDist(o, tcp) > 0.002) {
        const { pose, halfHeight } = spanPose(o, tcp);
        visuals.push({
          shape: { kind: 'cylinder', radius: 0.35 * r, halfHeight },
          pose,
          role: 'tool',
        });
        colliders.push({
          shape: { kind: 'capsule', radius: 0.5 * r, halfHeight },
          pose,
          role: 'tool',
        });
      }
    }
    linkShapes.push(visuals);
    collisionShapes.push(colliders);
  }
  return { linkShapes, collisionShapes };
};

/**
 * Collision shapes with the gripper (at `opening`) appended to the last link,
 * posed in J_n (flange = J_n · post_n).
 */
export const shapesWithGripper = (
  shapes: LinkShape[][],
  joints: Joint[],
  spec: GripperSpec | undefined,
  opening: number,
): LinkShape[][] => {
  const last = joints[joints.length - 1];
  if (!spec || !last || shapes.length === 0) return shapes;
  const extra = gripperShapes(spec, opening).map((s) => ({
    ...s,
    pose: mat4Multiply(last.post, s.pose),
  }));
  return shapes.map((list, i) => (i === shapes.length - 1 ? [...list, ...extra] : list));
};

/** World poses of every collision shape, indexed [link][shape]. */
export const posedShapes = (
  shapes: LinkShape[][],
  linkFrames: Mat4[],
  jointFrames: Mat4[],
): Mat4[][] =>
  shapes.map((list, link) => {
    const frame = link === 0 ? linkFrames[0]! : jointFrames[link - 1]!;
    return list.map((s) => mat4Multiply(frame, s.pose));
  });

/**
 * Link pairs excluded from self-collision: adjacent links always, plus every
 * pair whose collision shapes are within `margin` of each other in the home
 * pose (e.g. i, i+2 around compact wrists).
 */
export const computeAllowedPairs = (
  model: Pick<RobotModel, 'joints' | 'base' | 'tool' | 'collisionShapes' | 'gripper'>,
  home: JointVector,
  margin = 0.01,
): [number, number][] => {
  const n = model.joints.length;
  const pairs: [number, number][] = [];
  const fk = forwardKinematics({ ...(model as RobotModel), home }, home);
  // Include the gripper at both extremes of its stroke.
  const shapes = shapesWithGripper(
    shapesWithGripper(model.collisionShapes, model.joints, model.gripper, 1),
    model.joints,
    model.gripper,
    0,
  );
  const posed = posedShapes(shapes, fk.linkFrames, fk.jointFrames);
  for (let i = 0; i <= n; i++) {
    for (let j = i + 1; j <= n; j++) {
      if (j === i + 1) {
        pairs.push([i, j]);
        continue;
      }
      let close = false;
      const si = shapes[i] ?? [];
      const sj = shapes[j] ?? [];
      for (let a = 0; a < si.length && !close; a++) {
        for (let b = 0; b < sj.length && !close; b++) {
          const d = shapeDistance(si[a]!.shape, posed[i]![a]!, sj[b]!.shape, posed[j]![b]!);
          if (d < margin) close = true;
        }
      }
      if (close) pairs.push([i, j]);
    }
  }
  return pairs;
};

/** Uniform random configuration within limits (infinite ranges use ±π). */
export const randomConfiguration = (joints: Joint[], rng: () => number): JointVector =>
  joints.map((j) => {
    const lo = Number.isFinite(j.limits.min) ? j.limits.min : -Math.PI;
    const hi = Number.isFinite(j.limits.max) ? j.limits.max : Math.PI;
    return lo + (hi - lo) * rng();
  });

/** Approximate maximum distance from the base origin to the TCP (sampled). */
export const estimateReach = (model: RobotModel, samples = 4000): number => {
  const rng = createRng(12345);
  const o = mat4Translation(model.base);
  let best = vDist(mat4Translation(tcpPose(model, model.home)), o);
  for (let s = 0; s < samples; s++) {
    const q = randomConfiguration(model.joints, rng);
    best = Math.max(best, vDist(mat4Translation(tcpPose(model, q)), o));
  }
  // Refine: coordinate ascent from the best few is unnecessary for display; pad slightly.
  return best;
};

/** Least-squares point closest to a set of lines (origin o, unit direction a). */
export const nearestPointToLines = (
  lines: { o: Vec3; a: Vec3 }[],
): { point: Vec3; residual: number } | null => {
  const M = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  const b = [0, 0, 0];
  for (const { o, a } of lines) {
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        const v = (r === c ? 1 : 0) - a[r]! * a[c]!;
        M[r]![c]! += v;
        b[r]! += v * o[c]!;
      }
    }
  }
  let point: Vec3;
  try {
    const x = solveLinear(matFromRows(M), b);
    point = [x[0]!, x[1]!, x[2]!];
  } catch {
    return null;
  }
  let residual = 0;
  for (const { o, a } of lines) {
    const d = vSub(point, o);
    residual = Math.max(residual, vNorm(vSub(d, vScale(a, vDot(d, a)))));
  }
  return { point, residual };
};

/** World axis lines of joints (origin of J_i and its axis). */
export const jointAxisLine = (joint: Joint, jointFrame: Mat4): { o: Vec3; a: Vec3 } => ({
  o: mat4Translation(jointFrame),
  a: vNormalize(mat4TransformVector(jointFrame, joint.axis)),
});

/**
 * True when the last three joints are revolute, consecutive axes are not
 * parallel, and the three axes meet in one point, checked at several
 * configurations.
 */
export const detectSphericalWrist = (model: RobotModel): boolean => {
  const n = model.joints.length;
  if (n < 3) return false;
  const wrist = model.joints.slice(n - 3);
  if (wrist.some((j) => j.type !== 'revolute')) return false;
  const rng = createRng(777);
  const configs = [
    model.home,
    randomConfiguration(model.joints, rng),
    randomConfiguration(model.joints, rng),
  ];
  for (const q of configs) {
    const fk = forwardKinematics(model, q);
    const lines = [n - 3, n - 2, n - 1].map((k) =>
      jointAxisLine(model.joints[k]!, fk.jointFrames[k]!),
    );
    if (vNorm(vCross(lines[0]!.a, lines[1]!.a)) < 1e-3) return false;
    if (vNorm(vCross(lines[1]!.a, lines[2]!.a)) < 1e-3) return false;
    const res = nearestPointToLines(lines);
    if (!res || res.residual > 1e-6) return false;
  }
  return true;
};

/**
 * "Wrist point" for singularity analysis: the point on axis n−2 closest to axis
 * n−1 (the wrist centre for a spherical wrist; for 5 joints the point on axis 4
 * closest to axis 5), falling back to the origin of the first of the two axes'
 * joint frames.
 */
export const wristPoint = (model: RobotModel, jointFrames: Mat4[]): Vec3 | null => {
  const n = model.joints.length;
  if (n < 3) return null;
  // Wrist axes: n−3, n−2 for 6+ joints (spherical wrist centre); for a 5-joint
  // roll–pitch wrist the last two axes.
  const i0 = n === 5 ? 3 : n - 3;
  const l1 = jointAxisLine(model.joints[i0]!, jointFrames[i0]!);
  const l2 = jointAxisLine(model.joints[i0 + 1]!, jointFrames[i0 + 1]!);
  const w = vSub(l1.o, l2.o);
  const b = vDot(l1.a, l2.a);
  const denom = 1 - b * b;
  if (denom < 1e-9) return l1.o;
  const d = vDot(l1.a, w);
  const e = vDot(l2.a, w);
  const s = (b * e - d) / denom;
  return vAddScaled(l1.o, l1.a, s);
};

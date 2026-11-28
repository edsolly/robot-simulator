/**
 * Forward kinematics over the generic joint chain (see types.ts `Joint`):
 *
 *   J_i = L_{i-1} · pre_i · Motion(axis_i, q_i + offset_i)
 *   L_i = J_i · post_i,   L_0 = base,   TCP = L_n · tool
 */
import type { FKResult, Joint, JointVector, Mat4, RobotModel } from '../types';
import { mat4AxisAngleInto, mat4Clone, mat4Multiply, mat4MultiplyInto } from '../math/mat4';

/** Writes Motion(axis, x) for the joint into `out`. */
export const jointMotionInto = (out: Mat4, joint: Joint, x: number): Mat4 => {
  if (joint.type === 'revolute') return mat4AxisAngleInto(out, joint.axis, x);
  return mat4AxisAngleInto(
    out,
    joint.axis,
    0,
    joint.axis[0] * x,
    joint.axis[1] * x,
    joint.axis[2] * x,
  );
};

export const forwardKinematics = (model: RobotModel, q: JointVector): FKResult => {
  const joints = model.joints;
  const motion = new Float64Array(16);
  let L = mat4Clone(model.base);
  const linkFrames: Mat4[] = [L];
  const jointFrames: Mat4[] = [];
  for (let i = 0; i < joints.length; i++) {
    const joint = joints[i]!;
    const J = mat4Multiply(L, joint.pre);
    jointMotionInto(motion, joint, (q[i] ?? 0) + joint.offset);
    mat4MultiplyInto(J, J, motion);
    jointFrames.push(J);
    L = mat4Multiply(J, joint.post);
    linkFrames.push(L);
  }
  return { jointFrames, linkFrames, flange: L, tcp: mat4Multiply(L, model.tool) };
};

/** TCP pose only, without allocating intermediate frames. */
export const tcpPose = (model: RobotModel, q: JointVector): Mat4 => {
  const joints = model.joints;
  const motion = new Float64Array(16);
  const T = mat4Clone(model.base);
  for (let i = 0; i < joints.length; i++) {
    const joint = joints[i]!;
    mat4MultiplyInto(T, T, joint.pre);
    jointMotionInto(motion, joint, (q[i] ?? 0) + joint.offset);
    mat4MultiplyInto(T, T, motion);
    mat4MultiplyInto(T, T, joint.post);
  }
  return mat4MultiplyInto(T, T, model.tool);
};

/** Flange pose L_n. */
export const flangePose = (model: RobotModel, q: JointVector): Mat4 => {
  const joints = model.joints;
  const motion = new Float64Array(16);
  const T = mat4Clone(model.base);
  for (let i = 0; i < joints.length; i++) {
    const joint = joints[i]!;
    mat4MultiplyInto(T, T, joint.pre);
    jointMotionInto(motion, joint, (q[i] ?? 0) + joint.offset);
    mat4MultiplyInto(T, T, motion);
    mat4MultiplyInto(T, T, joint.post);
  }
  return T;
};

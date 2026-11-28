/**
 * Geometric Jacobian of the TCP: 6×n, rows [vx vy vz ωx ωy ωz].
 *
 *   revolute i:  [ z_i × (p_tcp − o_i) ; z_i ]
 *   prismatic i: [ z_i ; 0 ]
 *
 * where z_i is joint i's axis and o_i the origin of J_i, both in world
 * coordinates. 'base' expresses both parts in the robot base frame L_0, 'tool'
 * in the TCP frame (the linear part is always the velocity of the TCP point).
 */
import type { FKResult, JointVector, Mat4, Matrix, RobotModel } from '../types';
import { matCreate } from '../math/linalg';
import { mat4Translation, mat4TransformVector, mat4TransformVectorTransposed } from '../math/mat4';
import { vCross, vSub } from '../math/vec3';
import { forwardKinematics } from './fk';

/** Jacobian in world coordinates (about the TCP point), from a precomputed FK. */
export const jacobianFromFK = (model: RobotModel, fk: FKResult): Matrix => {
  const n = model.joints.length;
  const J = matCreate(6, n);
  const p = mat4Translation(fk.tcp);
  const d = J.data;
  for (let i = 0; i < n; i++) {
    const joint = model.joints[i]!;
    const frame = fk.jointFrames[i]!;
    const z = mat4TransformVector(frame, joint.axis);
    if (joint.type === 'revolute') {
      const v = vCross(z, vSub(p, mat4Translation(frame)));
      d[i] = v[0];
      d[n + i] = v[1];
      d[2 * n + i] = v[2];
      d[3 * n + i] = z[0];
      d[4 * n + i] = z[1];
      d[5 * n + i] = z[2];
    } else {
      d[i] = z[0];
      d[n + i] = z[1];
      d[2 * n + i] = z[2];
    }
  }
  return J;
};

/** Re-expresses a world-frame Jacobian in the frame with rotation R (columns rotated by Rᵀ). */
export const rotateJacobianInto = (J: Matrix, frame: Mat4): Matrix => {
  const n = J.cols;
  const out = matCreate(6, n);
  for (let i = 0; i < n; i++) {
    for (const off of [0, 3]) {
      const v = mat4TransformVectorTransposed(frame, [
        J.data[off * n + i]!,
        J.data[(off + 1) * n + i]!,
        J.data[(off + 2) * n + i]!,
      ]);
      out.data[off * n + i] = v[0];
      out.data[(off + 1) * n + i] = v[1];
      out.data[(off + 2) * n + i] = v[2];
    }
  }
  return out;
};

export const jacobianWorld = (model: RobotModel, q: JointVector): Matrix =>
  jacobianFromFK(model, forwardKinematics(model, q));

export const jacobian = (
  model: RobotModel,
  q: JointVector,
  frame: 'base' | 'tool' = 'base',
): Matrix => {
  const fk = forwardKinematics(model, q);
  const Jw = jacobianFromFK(model, fk);
  return rotateJacobianInto(Jw, frame === 'base' ? model.base : fk.tcp);
};

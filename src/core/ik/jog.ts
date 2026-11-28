/**
 * Cartesian jogging: realise a small TCP displacement with a few damped
 * least-squares iterations from the current configuration (no restarts, so
 * the arm never jumps to another configuration).
 */
import type { JointVector, RobotModel, Twist, Vec3 } from '../types';
import { mat4Multiply, mat4Translation, mat4TransformVector } from '../math/mat4';
import { mat4FromRotationVector } from '../math/rotations';
import { tcpPose } from '../kinematics/fk';
import { clampToLimits } from '../robot/limits';
import { DEFAULT_IK_OPTIONS, solveIKInternal } from './dls';

export const jogCartesian = (
  model: RobotModel,
  q: JointVector,
  twist: Twist,
  frame: 'base' | 'tool',
): JointVector => {
  const q0 = clampToLimits(model, q);
  const T = tcpPose(model, q0);
  const ref = frame === 'base' ? model.base : T;
  const lin: Vec3 = mat4TransformVector(ref, twist.linear);
  const ang: Vec3 = mat4TransformVector(ref, twist.angular);
  // Target: translate the TCP by `lin` and rotate it about its own origin by `ang` (world axes).
  const p = mat4Translation(T);
  const R = mat4Multiply(mat4FromRotationVector(ang), T);
  R[12] = p[0] + lin[0];
  R[13] = p[1] + lin[1];
  R[14] = p[2] + lin[2];
  const res = solveIKInternal(
    model,
    R,
    q0,
    {
      ...DEFAULT_IK_OPTIONS,
      maxIterations: 8,
      positionTolerance: 1e-7,
      orientationTolerance: 1e-6,
    },
    { restarts: 0 },
  );
  return res.q;
};

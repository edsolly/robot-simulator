/**
 * Public API of the kinematics core (docs/ARCHITECTURE.md §5). Other folders
 * import src/core only through this barrel (alias `@core`).
 */
export * from './types';

// --- math -------------------------------------------------------------------
export {
  mat4Identity,
  mat4Clone,
  mat4Multiply,
  mat4MultiplyInto,
  mat4Chain,
  mat4Invert,
  mat4InvertRigid,
  mat4FromRotationTranslation,
  mat4Rotation,
  mat4Translation,
  mat4Column,
  mat4TransformPoint,
  mat4TransformVector,
  mat4FromTranslation,
  mat4RotX,
  mat4RotY,
  mat4RotZ,
  mat4AxisAngle,
  mat4FromZAxis,
  mat4ApproxEqual,
  mat4IsRigid,
} from './math/mat4';
export {
  quatFromMat4,
  mat4FromQuat,
  quatSlerp,
  quatMultiply,
  quatConjugate,
  quatNormalize,
  quatCanonical,
  quatFromAxisAngle,
  quatAngleBetween,
  quatRotateVector,
  poseFromMat4,
  mat4FromPose,
} from './math/quat';
export {
  rpyFromMat4,
  mat4FromRPY,
  rotationAngleBetween,
  rotationErrorVector,
  mat4FromRotationVector,
  wrapAngle,
} from './math/rotations';
export {
  matCreate,
  matIdentity,
  matFromRows,
  matToRows,
  matGet,
  matMul,
  matMulVec,
  matTranspose,
  svd,
  symmetricEigen,
  dampedPseudoInverse,
  pseudoInverse,
  solveLinear,
} from './math/linalg';
export type { SVDResult, EigenResult } from './math/linalg';
export { createRng } from './math/prng';

// --- robots -----------------------------------------------------------------
export { compileDH, dhRowToJoint } from './robot/dh';
export type { CompileDHOptions } from './robot/dh';
export { parseURDF, URDFParseError } from './robot/urdf';
export type { ParseURDFOptions } from './robot/urdf';
export { BUILTIN_ROBOTS, getBuiltinRobot } from './robot/library';
export { clampToLimits, withinLimits, normalizeIntoLimits } from './robot/limits';
export { autoShapes, detectSphericalWrist, estimateReach } from './robot/geometry';

// --- kinematics ---------------------------------------------------------------
export { forwardKinematics, tcpPose, flangePose } from './kinematics/fk';
export { jacobian, jacobianFromFK } from './kinematics/jacobian';
export { analyzeJacobian, analyzeJacobianFromFK, singularityMeasures } from './kinematics/analysis';

// --- inverse kinematics -------------------------------------------------------
export { DEFAULT_IK_OPTIONS, solveIK } from './ik/dls';
export { supportsAnalyticIK, solveAnalyticIK } from './ik/analytic';
export { jogCartesian } from './ik/jog';

// --- trajectories -------------------------------------------------------------
export { planProgram } from './trajectory/planner';
export type { PlanOptions } from './trajectory/planner';
export { sampleTrajectory } from './trajectory/sample';
export {
  cubicSegment,
  quinticSegment,
  trapezoidalSegment,
  syncSegment,
  cubicTimeScaling,
  quinticTimeScaling,
  trapezoidalTimeScaling,
} from './trajectory/profiles';
export type { Segment, TimeScaling } from './trajectory/profiles';
export {
  linearCartesianPath,
  circularCartesianPath,
  arcThroughPoints,
} from './trajectory/cartesian';
export type { CartesianPath } from './trajectory/cartesian';

// --- collision ----------------------------------------------------------------
export { checkCollisions, DEFAULT_COLLISION_OPTIONS } from './collision/check';
export { shapeDistance, boundingRadius } from './collision/distance';

// --- workspace ----------------------------------------------------------------
export { sampleWorkspace } from './workspace/sampler';

// --- io -----------------------------------------------------------------------
export {
  SceneParseError,
  serializeScene,
  parseSceneFile,
  serializeProgram,
  parseProgram,
  robotFromSceneEntry,
} from './fileio/scene';
export { trajectoryToCSV } from './fileio/csv';

// --- gripper & 5-axis support (placeholders; see docs/ARCHITECTURE.md §5) -----
// Typed placeholders so the app layers compile while the implementations are
// written. Replace each with a re-export from its implementation module.
import type {
  GripperSpec as PendingGripperSpec,
  IKTargetMode as PendingIKTargetMode,
  LinkShape as PendingLinkShape,
  Mat4 as PendingMat4,
  Obstacle as PendingObstacle,
  RobotModel as PendingRobotModel,
  Trajectory as PendingTrajectory,
} from './types';

const pending = (name: string): never => {
  throw new Error(`core: ${name} is not implemented yet`);
};

/** 'pose' for ≥6 joints, 'position-axis' for 5, 'position' for fewer. */
export const defaultIKTargetMode = (model: PendingRobotModel): PendingIKTargetMode =>
  model.joints.length >= 6 ? 'pose' : model.joints.length === 5 ? 'position-axis' : 'position';
/** Finger base frames [left (+X), right (−X)] in flange coordinates; each finger extends along its local +Z. */
export const gripperFingerFrames = (
  _spec: PendingGripperSpec,
  _opening: number,
): [PendingMat4, PendingMat4] => pending('gripperFingerFrames');
/** Palm and finger collision/visual primitives at an opening, posed in flange coordinates. */
export const gripperShapes = (_spec: PendingGripperSpec, _opening: number): PendingLinkShape[] =>
  pending('gripperShapes');
/** Fingertip gap (m) at a normalised opening. */
export const gripperGap = (spec: PendingGripperSpec, opening: number): number =>
  spec.minGap + (spec.maxGap - spec.minGap) * Math.max(0, Math.min(1, opening));
/**
 * The grabbable obstacle lying between the open fingers at this TCP pose (and
 * narrow enough to fit), with the TCP → object offset and the opening at which
 * the fingers touch it; null when there is none.
 */
export const findGraspTarget = (
  _model: PendingRobotModel,
  _tcp: PendingMat4,
  _obstacles: PendingObstacle[],
): { obstacleId: string; offset: PendingMat4; contactOpening: number } | null => null;
/** Obstacles with carried objects moved to where trajectory sample `index` puts them. */
export const obstaclesAtSample = (
  _traj: PendingTrajectory,
  obstacles: PendingObstacle[],
  _index: number,
): PendingObstacle[] => obstacles;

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
  validateGripper,
} from './fileio/scene';
export { trajectoryToCSV } from './fileio/csv';

// --- gripper & 5-axis support -------------------------------------------------
export {
  defaultIKTargetMode,
  gripperGap,
  gripperFingerFrames,
  gripperFingerShapes,
  hasFingers,
  vacuumLipCompliance,
  VACUUM_REACH,
  gripperLinkAngle,
  gripperLinkFrames,
  gripperLinkLength,
  fingerClearance,
  contactOpeningFor,
  gripperShapes,
  gripperTipDistance,
  gripperToolTransform,
  findGraspTarget,
  shapeExtentAlong,
} from './robot/gripper';
export type { GraspTarget } from './robot/gripper';
export { bareFlange, sameGripper, withGripper } from './robot/mount';
export {
  GRIPPER_KIND_NAMES,
  GRIPPER_PRESETS,
  findGripperPreset,
  getGripperPreset,
} from './robot/grippers';
export type { GripperPreset } from './robot/grippers';
export { obstaclesAtSample } from './trajectory/carry';

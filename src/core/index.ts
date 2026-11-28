/**
 * Public API of the kinematics core (docs/ARCHITECTURE.md §5).
 *
 * SCAFFOLD: every function below is a typed placeholder. The kinematics owner
 * replaces this file with re-exports from the implementation modules, keeping
 * the exact signatures.
 */
import type {
  AnalyticSolution,
  CollisionOptions,
  CollisionReport,
  DHConvention,
  DHRow,
  FKResult,
  IKOptions,
  IKResult,
  JacobianAnalysis,
  JointVector,
  Mat4,
  Matrix,
  Obstacle,
  PlanResult,
  Pose,
  Program,
  Quat,
  RobotModel,
  SceneFile,
  Shape,
  Trajectory,
  TrajectorySample,
  Twist,
  Vec3,
} from './types';

export * from './types';

const todo = (name: string): never => {
  throw new Error(`core: ${name} is not implemented yet`);
};

// --- math -------------------------------------------------------------------
export const mat4Identity = (): Mat4 => todo('mat4Identity');
export const mat4Multiply = (_a: Mat4, _b: Mat4): Mat4 => todo('mat4Multiply');
export const mat4Invert = (_m: Mat4): Mat4 => todo('mat4Invert');
export const mat4FromPose = (_p: Pose): Mat4 => todo('mat4FromPose');
export const poseFromMat4 = (_m: Mat4): Pose => todo('poseFromMat4');
export const mat4Translation = (_m: Mat4): Vec3 => todo('mat4Translation');
export const quatFromMat4 = (_m: Mat4): Quat => todo('quatFromMat4');
export const mat4FromQuat = (_q: Quat, _t?: Vec3): Mat4 => todo('mat4FromQuat');
export const rpyFromMat4 = (_m: Mat4): Vec3 => todo('rpyFromMat4');
export const mat4FromRPY = (_rpy: Vec3, _t?: Vec3): Mat4 => todo('mat4FromRPY');
export const quatSlerp = (_a: Quat, _b: Quat, _t: number): Quat => todo('quatSlerp');
export const rotationAngleBetween = (_a: Mat4, _b: Mat4): number => todo('rotationAngleBetween');

// --- robots -----------------------------------------------------------------
export interface CompileDHOptions {
  id?: string;
  name?: string;
  description?: string;
  base?: Mat4;
  tool?: Mat4;
  home?: JointVector;
  /** Radius used to generate link visuals and collision capsules (m). */
  linkRadius?: number;
}
export const compileDH = (
  _convention: DHConvention,
  _rows: DHRow[],
  _opts?: CompileDHOptions,
): RobotModel => todo('compileDH');
export const parseURDF = (
  _xml: string,
  _opts?: { baseLink?: string; tipLink?: string },
): RobotModel => todo('parseURDF');
export const BUILTIN_ROBOTS: readonly RobotModel[] = [];
export const getBuiltinRobot = (_id: string): RobotModel | undefined => todo('getBuiltinRobot');
export const clampToLimits = (_model: RobotModel, _q: JointVector): JointVector =>
  todo('clampToLimits');
export const withinLimits = (_model: RobotModel, _q: JointVector, _tol?: number): boolean =>
  todo('withinLimits');

// --- kinematics ---------------------------------------------------------------
export const forwardKinematics = (_model: RobotModel, _q: JointVector): FKResult =>
  todo('forwardKinematics');
export const tcpPose = (_model: RobotModel, _q: JointVector): Mat4 => todo('tcpPose');
export const jacobian = (_model: RobotModel, _q: JointVector, _frame?: 'base' | 'tool'): Matrix =>
  todo('jacobian');
export const analyzeJacobian = (_model: RobotModel, _q: JointVector): JacobianAnalysis =>
  todo('analyzeJacobian');

// --- inverse kinematics -------------------------------------------------------
export const DEFAULT_IK_OPTIONS: IKOptions = {
  maxIterations: 100,
  positionTolerance: 1e-5,
  orientationTolerance: 1e-4,
  damping: 0.05,
  orientationWeight: 0.3,
  positionOnly: false,
  respectLimits: true,
};
export const solveIK = (
  _model: RobotModel,
  _target: Mat4,
  _seed: JointVector,
  _opts?: Partial<IKOptions>,
): IKResult => todo('solveIK');
export const supportsAnalyticIK = (_model: RobotModel): boolean => todo('supportsAnalyticIK');
export const solveAnalyticIK = (_model: RobotModel, _target: Mat4): AnalyticSolution[] =>
  todo('solveAnalyticIK');
export const jogCartesian = (
  _model: RobotModel,
  _q: JointVector,
  _twist: Twist,
  _frame: 'base' | 'tool',
): JointVector => todo('jogCartesian');

// --- trajectories -------------------------------------------------------------
export const planProgram = (
  _model: RobotModel,
  _program: Program,
  _opts?: { dt?: number },
): PlanResult => todo('planProgram');
export const sampleTrajectory = (_traj: Trajectory, _t: number): TrajectorySample =>
  todo('sampleTrajectory');

// --- collision ----------------------------------------------------------------
export const checkCollisions = (
  _model: RobotModel,
  _fk: FKResult,
  _obstacles: Obstacle[],
  _opts?: Partial<CollisionOptions>,
): CollisionReport => todo('checkCollisions');
export const shapeDistance = (_a: Shape, _poseA: Mat4, _b: Shape, _poseB: Mat4): number =>
  todo('shapeDistance');

// --- workspace ----------------------------------------------------------------
export const sampleWorkspace = (_model: RobotModel, _count: number, _seed?: number): Float32Array =>
  todo('sampleWorkspace');

// --- io -----------------------------------------------------------------------
export class SceneParseError extends Error {
  override name = 'SceneParseError';
}
export const serializeScene = (_scene: SceneFile): string => todo('serializeScene');
export const parseSceneFile = (_text: string): SceneFile => todo('parseSceneFile');
export const serializeProgram = (_p: Program): string => todo('serializeProgram');
export const parseProgram = (_text: string): Program => todo('parseProgram');
export const trajectoryToCSV = (_traj: Trajectory, _jointNames: string[]): string =>
  todo('trajectoryToCSV');
/** Rebuild a RobotModel from a scene file's robot entry. */
export const robotFromSceneEntry = (_entry: SceneFile['robot']): RobotModel =>
  todo('robotFromSceneEntry');

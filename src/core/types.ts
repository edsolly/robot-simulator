/**
 * Shared types for the simulator. This file is the contract between src/core
 * and the rest of the application (see docs/ARCHITECTURE.md §4).
 *
 * Units: metres, radians, seconds. World frame: right-handed, Z-up.
 */

// ---------------------------------------------------------------------------
// Math primitives
// ---------------------------------------------------------------------------

export type Vec3 = [number, number, number];

/** Unit quaternion in [x, y, z, w] order (same as Three.js). */
export type Quat = [number, number, number, number];

/** 4×4 homogeneous transform, 16 elements, column-major (THREE.Matrix4 layout). */
export type Mat4 = Float64Array;

/** Joint positions (radians for revolute, metres for prismatic). Length = dof. */
export type JointVector = number[];

/** Dense row-major matrix used for Jacobians and small linear algebra. */
export interface Matrix {
  rows: number;
  cols: number;
  /** Row-major, length rows*cols. Element (r, c) is data[r * cols + c]. */
  data: Float64Array;
}

export interface Pose {
  position: Vec3;
  quaternion: Quat;
}

/** Small spatial displacement or velocity: linear part then angular part. */
export interface Twist {
  linear: Vec3;
  angular: Vec3;
}

// ---------------------------------------------------------------------------
// Robot model
// ---------------------------------------------------------------------------

export type JointType = 'revolute' | 'prismatic';

export interface JointLimits {
  /** Lower position limit (rad or m). */
  min: number;
  /** Upper position limit (rad or m). */
  max: number;
  /** Maximum speed (rad/s or m/s), > 0. */
  maxVelocity: number;
  /** Maximum acceleration (rad/s² or m/s²), > 0. */
  maxAcceleration: number;
}

/**
 * Generic joint. Every robot compiles to a serial chain of these:
 *
 *   J_i = L_{i-1} · pre_i · Motion(axis_i, q_i + offset_i)   (joint frame)
 *   L_i = J_i · post_i                                        (link frame)
 *   L_0 = base,   TCP = L_n · tool
 *
 * Motion(axis, x) is a rotation by x about `axis` (revolute) or a translation
 * of x along `axis` (prismatic). For a standard-DH revolute joint, `pre` is
 * identity, axis is +Z, `offset` = θ and `post` = Tz(d)·Tx(a)·Rx(α), so
 * Motion·post = Rz(θ + q)·Tz(d)·Tx(a)·Rx(α). See docs/KINEMATICS.md for the
 * other cases.
 */
export interface Joint {
  name: string;
  type: JointType;
  /** Unit axis expressed in the joint frame J_i (before the motion). */
  axis: Vec3;
  pre: Mat4;
  post: Mat4;
  /** Constant added to the joint variable before applying the motion. */
  offset: number;
  limits: JointLimits;
}

export type DHConvention = 'standard' | 'modified';

/**
 * One row of a DH table. For a revolute joint θ_i = theta + q_i; for a
 * prismatic joint d_i = d + q_i. In the modified convention, `a` and `alpha`
 * are a_{i-1} and α_{i-1} (Craig).
 */
export interface DHRow {
  a: number;
  alpha: number;
  d: number;
  theta: number;
  type: JointType;
  name?: string;
  limits: JointLimits;
}

export type RobotSource =
  | { kind: 'dh'; convention: DHConvention; rows: DHRow[] }
  | { kind: 'urdf'; xml: string; baseLink?: string; tipLink?: string };

export type Shape =
  | { kind: 'sphere'; radius: number }
  | { kind: 'box'; halfExtents: Vec3 }
  /** Axis along local Z. */
  | { kind: 'cylinder'; radius: number; halfHeight: number }
  /** Segment from (0,0,-halfHeight) to (0,0,+halfHeight), swept by radius. */
  | { kind: 'capsule'; radius: number; halfHeight: number };

export type LinkShapeRole = 'base' | 'housing' | 'link' | 'flange' | 'tool';

/** A primitive attached to a link, posed relative to that link's attachment frame. */
export interface LinkShape {
  shape: Shape;
  pose: Mat4;
  role?: LinkShapeRole;
}

export interface RobotMeta {
  /** Last three revolute axes intersect at one point (analytic IK applies). */
  sphericalWrist: boolean;
  /** Approximate maximum reach from the base origin (m). */
  reach: number;
  payloadKg?: number;
}

export interface RobotModel {
  id: string;
  name: string;
  description?: string;
  /** Original description, kept so models can be edited and re-saved. */
  source: RobotSource;
  joints: Joint[];
  /** World pose of the base frame L_0. */
  base: Mat4;
  /** Flange → TCP transform. */
  tool: Mat4;
  home: JointVector;
  /**
   * Visual primitives per link. Index 0 is the base link (posed in L_0);
   * index i (1..n) is the link moved by joint i (posed in J_i).
   */
  linkShapes: LinkShape[][];
  /** Collision primitives, same indexing as linkShapes (typically capsules). */
  collisionShapes: LinkShape[][];
  /** Link index pairs [i, j] (i < j) excluded from self-collision. */
  allowedCollisionPairs: [number, number][];
  meta: RobotMeta;
}

export interface FKResult {
  /** World poses J_1..J_n (length n). */
  jointFrames: Mat4[];
  /** World poses L_0..L_n (length n + 1, L_0 = base). */
  linkFrames: Mat4[];
  /** L_n. */
  flange: Mat4;
  /** L_n · tool. */
  tcp: Mat4;
}

// ---------------------------------------------------------------------------
// Jacobian analysis
// ---------------------------------------------------------------------------

export type SingularityKind = 'none' | 'wrist' | 'elbow' | 'shoulder' | 'boundary' | 'unknown';

export interface JacobianAnalysis {
  /** Singular values of the 6×n geometric Jacobian, descending. */
  singularValues: number[];
  /** Yoshikawa manipulability √det(J·Jᵀ). */
  manipulability: number;
  /** σ_max / σ_min (Infinity at an exact singularity). */
  conditionNumber: number;
  /** Translational manipulability ellipsoid (from Jv·Jvᵀ), base frame. */
  ellipsoid: { axes: [Vec3, Vec3, Vec3]; radii: Vec3 };
  singularity: {
    near: boolean;
    /** 0 = well-conditioned, 1 = exactly singular. */
    severity: number;
    kind: SingularityKind;
  };
}

// ---------------------------------------------------------------------------
// Inverse kinematics
// ---------------------------------------------------------------------------

export interface IKOptions {
  maxIterations: number;
  /** Position tolerance (m). */
  positionTolerance: number;
  /** Orientation tolerance (rad). */
  orientationTolerance: number;
  /** Initial damping factor λ. */
  damping: number;
  /** Relative weight of orientation error vs position error (m per rad). */
  orientationWeight: number;
  /** Solve position only (ignore orientation). */
  positionOnly: boolean;
  /** Clamp to joint limits during iteration. */
  respectLimits: boolean;
}

export interface IKResult {
  q: JointVector;
  success: boolean;
  iterations: number;
  positionError: number;
  orientationError: number;
}

export interface IKBranch {
  shoulder: 'left' | 'right';
  elbow: 'up' | 'down';
  wrist: 'flip' | 'noflip';
}

export interface AnalyticSolution {
  q: JointVector;
  branch: IKBranch;
  withinLimits: boolean;
  /** Residual pose error after verification (position m + orientation rad). */
  error: number;
}

// ---------------------------------------------------------------------------
// Programs and trajectories
// ---------------------------------------------------------------------------

export type JointProfile = 'cubic' | 'quintic' | 'trapezoidal';

/** A taught point: always stores both the joint configuration and the TCP pose. */
export interface Waypoint {
  q: JointVector;
  pose: Pose;
}

interface MoveBase {
  id: string;
  label?: string;
}

export interface JointMove extends MoveBase {
  type: 'joint';
  target: Waypoint;
  profile: JointProfile;
  /** Fraction (0, 1] of joint velocity/acceleration limits. */
  speed: number;
  /** Optional fixed duration (s); overrides speed when longer than the minimum. */
  duration?: number;
}

export interface LinearMove extends MoveBase {
  type: 'linear';
  target: Waypoint;
  /** TCP linear speed (m/s). */
  speed: number;
  /** TCP linear acceleration (m/s²). */
  acceleration: number;
}

export interface CircularMove extends MoveBase {
  type: 'circular';
  via: Waypoint;
  target: Waypoint;
  speed: number;
  acceleration: number;
}

export interface WaitMove extends MoveBase {
  type: 'wait';
  duration: number;
}

export type Move = JointMove | LinearMove | CircularMove | WaitMove;
export type MoveType = Move['type'];

export interface Program {
  name: string;
  /** Joint configuration the program starts from. */
  start: JointVector;
  moves: Move[];
}

export interface TrajectorySegment {
  moveId: string;
  startIndex: number;
  /** Inclusive. */
  endIndex: number;
}

/** Uniformly sampled trajectory. */
export interface Trajectory {
  dt: number;
  duration: number;
  /** Sample times, length N. */
  t: Float64Array;
  /** N rows × dof. */
  q: JointVector[];
  qd: JointVector[];
  qdd: JointVector[];
  /** TCP positions, xyz triples, length 3N. */
  tcp: Float32Array;
  segments: TrajectorySegment[];
}

export type PlanIssueKind =
  | 'unreachable'
  | 'joint-limit'
  | 'velocity-limit'
  | 'configuration-jump'
  | 'singularity'
  | 'invalid-move';

export interface PlanIssue {
  moveId: string;
  kind: PlanIssueKind;
  severity: 'warning' | 'error';
  message: string;
  /** Time (s) in the trajectory where the issue occurs, if applicable. */
  time?: number;
}

export interface PlanResult {
  /** Null when an error prevents producing a trajectory. */
  trajectory: Trajectory | null;
  issues: PlanIssue[];
}

export interface TrajectorySample {
  q: JointVector;
  qd: JointVector;
  qdd: JointVector;
}

// ---------------------------------------------------------------------------
// Collision
// ---------------------------------------------------------------------------

export interface Obstacle {
  id: string;
  name: string;
  shape: Shape;
  /** World pose (Z-up). */
  pose: Pose;
}

export type ColliderRef =
  { kind: 'link'; link: number; shape: number } | { kind: 'obstacle'; id: string };

export interface CollisionPair {
  a: ColliderRef;
  b: ColliderRef;
  /** Signed distance (m); negative means penetration. */
  distance: number;
}

export interface CollisionReport {
  colliding: boolean;
  /** Per link 0..n: in collision with anything. */
  links: boolean[];
  /** Per obstacle id: in collision with the robot. */
  obstacles: Record<string, boolean>;
  /** Only pairs within the margin are listed. */
  pairs: CollisionPair[];
}

export interface CollisionOptions {
  /** Report pairs closer than this (m). Default 0. */
  margin: number;
  selfCollision: boolean;
}

// ---------------------------------------------------------------------------
// Files
// ---------------------------------------------------------------------------

export const SCENE_FORMAT = 'robot-simulator/scene' as const;
export const PROGRAM_FORMAT = 'robot-simulator/program' as const;
export const FILE_VERSION = 1 as const;

export interface SceneFile {
  format: typeof SCENE_FORMAT;
  version: typeof FILE_VERSION;
  /** Built-in robot id, or a full source for custom robots. */
  robot: { builtin: string } | { custom: RobotSource; name: string; tool?: number[] };
  q: JointVector;
  obstacles: Obstacle[];
  program: Program;
}

export interface ProgramFile {
  format: typeof PROGRAM_FORMAT;
  version: typeof FILE_VERSION;
  program: Program;
}

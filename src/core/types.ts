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
  /** End-effector gripper mounted on the flange, if any. */
  gripper?: GripperSpec;
  /**
   * The flange end as it was before a gripper was mounted (tool and shapes),
   * kept so withGripper can detach or swap grippers. Absent on a robot that
   * has never had a gripper mounted.
   */
  bare?: BareFlange;
}

/** Flange → TCP transform and shapes of a robot with nothing mounted on its flange. */
export interface BareFlange {
  tool: Mat4;
  linkShapes: LinkShape[][];
  collisionShapes: LinkShape[][];
}

/** End-effector types; see each spec. */
export type GripperSpec = ClawGripperSpec | ParallelGripperSpec | VacuumGripperSpec;
export type GripperKind = GripperSpec['kind'];
/** Grippers that grasp between two fingers (gaps, finger frames, contact opening). */
export type FingerGripperSpec = ClawGripperSpec | ParallelGripperSpec;

/**
 * Two-finger parallel-linkage claw. The palm is mounted on the flange along
 * flange +Z; each finger is carried by two parallel bars pivoting on the palm,
 * so the fingers stay parallel to flange +Z, symmetric about the flange YZ
 * plane, and close towards each other along flange ±X. For a robot with a
 * gripper, `RobotModel.tool` places the TCP midway between the fingertips when
 * closed, so IK targets are grasp points.
 *
 * `opening` is normalised: 0 = closed (tip gap = minGap), 1 = open (maxGap).
 *
 * Gaps (gripperGap, minGap, maxGap) are measured between the INNER contact
 * (pad) surfaces of the two fingers, not between finger centrelines: a part
 * is touched exactly when the gap equals its width across the jaws. The
 * centrelines are one finger thickness further apart, uniformly along the
 * fingers.
 */
export interface ClawGripperSpec {
  kind: 'claw';
  /** Palm (housing) length along flange +Z and radius (m). */
  palmLength: number;
  palmRadius: number;
  /** Finger body length, width (along Y) and thickness (m). */
  fingerLength: number;
  fingerWidth: number;
  fingerThickness: number;
  /** Gap between the inner pad surfaces of the fingertips when closed / fully open (m). */
  minGap: number;
  maxGap: number;
  /** Time for a full close↔open stroke (s). */
  strokeTime: number;
}

/**
 * Parallel-jaw gripper: a rectangular body on the flange with two fingers that
 * slide straight along flange ±X on a rail at its far end. The fingers stay
 * parallel to flange +Z and their tips keep the same distance from the flange
 * at every opening. Gaps are between the inner pad surfaces, as for the claw.
 */
export interface ParallelGripperSpec {
  kind: 'parallel';
  /** Body length along flange +Z, width along X and depth along Y (m). */
  bodyLength: number;
  bodyWidth: number;
  bodyDepth: number;
  /** Finger length (along Z beyond the body), width (along Y) and thickness (m). */
  fingerLength: number;
  fingerWidth: number;
  fingerThickness: number;
  /** Gap between the inner pad surfaces when closed / fully open (m). */
  minGap: number;
  maxGap: number;
  /** Time for a full close↔open stroke (s). */
  strokeTime: number;
}

/**
 * Vacuum gripper: a stem along flange +Z ending in a compliant suction cup.
 * The TCP sits on the cup lip. "close" turns suction on (opening → 0) and
 * picks up a part whose face rests against the lip; "open" releases it.
 * The bellows compress slightly as suction builds (visual only).
 */
export interface VacuumGripperSpec {
  kind: 'vacuum';
  /** Stem (housing) length along flange +Z and radius (m). */
  stemLength: number;
  stemRadius: number;
  /** Cup lip radius and cup height (m). */
  cupRadius: number;
  cupHeight: number;
  /** Time for suction to build up or release (s). */
  strokeTime: number;
}

/** Gripper action in programs and from the UI. */
export type GripperCommand = 'open' | 'close';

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
  /**
   * Singular values of the 6×n geometric Jacobian, descending. For 5-joint
   * arms: of the 5×5 position + approach-axis task Jacobian (see docs/KINEMATICS.md §9.2).
   */
  singularValues: number[];
  /** Yoshikawa manipulability √det(J·Jᵀ) (product of the singular values above). */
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

/**
 * Which part of a target pose IK must match.
 * - 'pose': position and full orientation (6 constraints).
 * - 'position-axis': position and the TCP +Z (approach) direction; the twist
 *   about that axis is left to the arm (5 constraints). Default for 5-joint arms.
 * - 'position': position only (3 constraints).
 */
export type IKTargetMode = 'pose' | 'position-axis' | 'position';

export interface IKOptions {
  /**
   * Constraint set. When omitted, defaultIKTargetMode(model) is used:
   * 'pose' for ≥6 joints, 'position-axis' for 5, 'position' for fewer.
   * `positionOnly: true` is equivalent to 'position'.
   */
  targetMode?: IKTargetMode;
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

/** Opens or closes the gripper; the arm holds still for `duration` (s). */
export interface GripperMove extends MoveBase {
  type: 'gripper';
  action: GripperCommand;
  /** ≥ the time the stroke takes (from GripperSpec.strokeTime); planner extends if shorter. */
  duration: number;
}

export type Move = JointMove | LinearMove | CircularMove | WaitMove | GripperMove;
export type MoveType = Move['type'];

export interface Program {
  name: string;
  /** Joint configuration the program starts from. */
  start: JointVector;
  /** Gripper opening (0..1) at program start. Default 1 (open). */
  gripperStart?: number;
  moves: Move[];
}

/**
 * An object carried by the gripper during part of a trajectory. Between
 * startIndex and endIndex (inclusive) the obstacle's world pose is
 * TCP(sample) · offset; after endIndex it stays where it was released.
 */
export interface GraspInterval {
  obstacleId: string;
  startIndex: number;
  endIndex: number;
  /** TCP → object transform captured when the gripper closed. */
  offset: Mat4;
  /**
   * World poses of the object for samples startIndex..endIndex, 7 numbers per
   * sample [x, y, z, qx, qy, qz, qw]. Filled by planProgram; used by
   * obstaclesAtSample (which falls back to TCP position + offset when absent).
   */
  poses?: Float64Array;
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
  /** Gripper opening (0..1) per sample, length N (constant 1 for robots without a gripper). */
  gripper: Float32Array;
  /** Objects picked up and carried (only computed when obstacles are passed to planProgram). */
  grasps: GraspInterval[];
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
  /** Can be picked up by a gripper (a "part"). Default false (fixed fixture). */
  grabbable?: boolean;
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
  /**
   * Gripper opening (0..1). When the model has a gripper, its palm and finger
   * shapes at this opening are checked as part of the last link. Default 1.
   */
  gripperOpening: number;
  /**
   * Obstacles currently held by the gripper. They are not checked against the
   * last link or the gripper, but are checked against the other links and
   * against every other obstacle (a carried part can hit a fixture).
   */
  attachedObstacleIds: string[];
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
  /**
   * Built-in robot id, or a full source for custom robots (`tool` is the bare
   * flange's tool). `gripper` is the mounted gripper; for a built-in robot it
   * is omitted when the robot carries its own default gripper (or none), and
   * null when that default gripper has been removed.
   */
  robot: ({ builtin: string } | { custom: RobotSource; name: string; tool?: number[] }) & {
    gripper?: GripperSpec | null;
  };
  q: JointVector;
  obstacles: Obstacle[];
  program: Program;
}

export interface ProgramFile {
  format: typeof PROGRAM_FORMAT;
  version: typeof FILE_VERSION;
  program: Program;
}

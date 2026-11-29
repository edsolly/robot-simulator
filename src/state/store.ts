import { create } from 'zustand';
import {
  BUILTIN_ROBOTS,
  analyzeJacobian,
  bareFlange,
  checkCollisions,
  clampToLimits,
  forwardKinematics,
  getBuiltinRobot,
  findGraspTarget,
  jogCartesian,
  mat4Multiply,
  mat4Translation,
  obstaclesAtSample,
  planProgram,
  poseFromMat4,
  robotFromSceneEntry,
  sameGripper,
  sampleTrajectory,
  sampleWorkspace,
  solveAnalyticIK,
  solveIK,
  supportsAnalyticIK,
  withGripper,
  FILE_VERSION,
  SCENE_FORMAT,
} from '@core';
import type {
  AnalyticSolution,
  CollisionReport,
  FKResult,
  GripperCommand,
  GripperSpec,
  JacobianAnalysis,
  JointVector,
  Mat4,
  Move,
  MoveType,
  Obstacle,
  PlanResult,
  Program,
  RobotModel,
  SceneFile,
  Shape,
  Trajectory,
  Waypoint,
} from '@core';

// ---------------------------------------------------------------------------
// Types owned by the state layer
// ---------------------------------------------------------------------------

/** URDF text plus blob URLs for any mesh files the user supplied. */
export interface UrdfAssets {
  xml: string;
  /** Map from file path as referenced in the URDF (any suffix match) to blob URL. */
  files: Record<string, string>;
}

export type CameraPreset = 'iso' | 'front' | 'side' | 'top' | 'tcp';
export type GizmoMode = 'translate' | 'rotate' | 'off';
export type JogFrame = 'joint' | 'base' | 'tool';
export type IKMode = 'dls' | 'analytic';
export type ObstacleKind = Shape['kind'];

export interface ViewSettings {
  frames: boolean;
  trail: boolean;
  ellipsoid: boolean;
  workspace: boolean;
  collisionShapes: boolean;
  grid: boolean;
  performance: boolean;
  gizmo: GizmoMode;
}

export interface PlaybackState {
  status: 'stopped' | 'playing' | 'paused';
  time: number;
  speed: number;
  loop: boolean;
}

export interface IKStatus {
  ok: boolean;
  positionError: number;
  orientationError: number;
}

export interface RosSettings {
  enabled: boolean;
  url: string;
  status: 'off' | 'connecting' | 'connected' | 'error';
  error?: string;
  /** Topic the simulator publishes sensor_msgs/JointState on. */
  stateTopic: string;
  /** Topic the simulator accepts sensor_msgs/JointState commands on. */
  commandTopic: string;
}

export const TRAIL_CAPACITY = 2000;

export interface GripperState {
  opening: number;
  command: GripperCommand;
}

export interface ManualGrasp {
  obstacleId: string;
  /** TCP → object transform. */
  offset: Mat4;
  /** Opening at which the fingers touch the object. */
  contactOpening: number;
}

export interface SimState {
  // robot ------------------------------------------------------------------
  robot: RobotModel;
  /** True when `robot` is an unmodified built-in (saved by id in scene files). */
  robotIsBuiltin: boolean;
  urdfAssets: UrdfAssets | null;
  q: JointVector;
  fk: FKResult;
  analysis: JacobianAnalysis;
  collision: CollisionReport;
  selectedJoint: number;
  setRobot: (model: RobotModel, assets?: UrdfAssets | null) => void;
  setQ: (q: JointVector) => void;
  setJoint: (index: number, value: number) => void;
  goHome: () => void;
  setSelectedJoint: (index: number) => void;

  // IK / interaction -------------------------------------------------------
  ikMode: IKMode;
  analyticSolutions: AnalyticSolution[];
  selectedBranch: number | null;
  ikStatus: IKStatus;
  /** True while the user drags the TCP gizmo (scene sets this). */
  dragging: boolean;
  setIkMode: (mode: IKMode) => void;
  setTcpTarget: (target: Mat4) => void;
  selectBranch: (index: number) => void;
  setDragging: (dragging: boolean) => void;
  jogFrame: JogFrame;
  jogStep: { linear: number; angular: number };
  setJogFrame: (frame: JogFrame) => void;
  setJogStep: (step: Partial<{ linear: number; angular: number }>) => void;
  /**
   * Joint frame: axis is the joint index. Base/tool frame: axis 0..5 is
   * x, y, z, rx, ry, rz. `frame` overrides the selected jog frame for this call.
   */
  jog: (axis: number, direction: 1 | -1, scale?: number, frame?: JogFrame) => void;

  // gripper ----------------------------------------------------------------
  /**
   * Current claw state. `opening` is 0 (closed) .. 1 (open) and is what the
   * scene renders; during program playback it follows the trajectory.
   */
  gripper: GripperState;
  /** Object held after a manual close (not used during program playback). */
  grasp: ManualGrasp | null;
  setGripper: (command: GripperCommand) => void;
  toggleGripper: () => void;
  /**
   * Mounts `spec` on the current robot's flange (replacing any gripper), or
   * removes the gripper when null. Keeps the joint pose, obstacles and program
   * (which is replanned with the new TCP); stops playback and drops any held
   * part where it is.
   */
  mountGripper: (spec: GripperSpec | null) => void;

  // obstacles --------------------------------------------------------------
  /** Obstacles as authored (edited by the UI, saved in scene files). */
  obstacles: Obstacle[];
  /**
   * Obstacles as currently displayed and collision-checked: authored poses
   * with carried objects moved to the gripper. Render this, not `obstacles`.
   */
  liveObstacles: Obstacle[];
  selectedObstacleId: string | null;
  /** `grabbable: true` creates a small part the gripper can pick up. */
  addObstacle: (kind: ObstacleKind, opts?: { grabbable?: boolean }) => string;
  updateObstacle: (id: string, patch: Partial<Omit<Obstacle, 'id'>>) => void;
  removeObstacle: (id: string) => void;
  selectObstacle: (id: string | null) => void;

  // program & playback -----------------------------------------------------
  program: Program;
  plan: PlanResult | null;
  selectedMoveId: string | null;
  addWaypointFromCurrent: (type: MoveType) => void;
  updateMove: (id: string, patch: Partial<Move>) => void;
  /** Re-teach a waypoint of a move from the current robot pose. */
  touchUpMove: (id: string, field: 'target' | 'via') => void;
  removeMove: (id: string) => void;
  reorderMove: (from: number, to: number) => void;
  selectMove: (id: string | null) => void;
  setProgramStartFromCurrent: () => void;
  setProgram: (program: Program) => void;
  renameProgram: (name: string) => void;
  clearProgram: () => void;
  replan: () => void;
  playback: PlaybackState;
  play: () => void;
  pause: () => void;
  stop: () => void;
  /** Jump to the next (+1) or previous (-1) move boundary and pause. */
  step: (direction: 1 | -1) => void;
  setSpeed: (speed: number) => void;
  setLoop: (loop: boolean) => void;
  seek: (time: number) => void;
  /** Advance playback; called once per rendered frame by the scene. */
  tick: (dt: number) => void;

  // view -------------------------------------------------------------------
  view: ViewSettings;
  setView: (patch: Partial<ViewSettings>) => void;
  cameraPreset: { preset: CameraPreset; nonce: number } | null;
  requestCameraPreset: (preset: CameraPreset) => void;
  workspacePoints: Float32Array | null;
  workspaceBusy: boolean;
  computeWorkspace: (count?: number) => void;

  // trail (ring buffer, mutated in place; watch trailVersion) --------------
  trail: Float32Array;
  trailHead: number;
  trailCount: number;
  trailVersion: number;
  clearTrail: () => void;

  // screenshot -------------------------------------------------------------
  /** Registered by the scene; returns a PNG data URL of the current frame. */
  captureScreenshot: (() => string) | null;
  registerScreenshot: (fn: (() => string) | null) => void;

  // ROS --------------------------------------------------------------------
  ros: RosSettings;
  setRos: (patch: Partial<RosSettings>) => void;

  // scene files ------------------------------------------------------------
  exportScene: () => SceneFile;
  loadScene: (file: SceneFile) => void;
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

let idCounter = 0;
const newId = (prefix: string): string =>
  `${prefix}-${Date.now().toString(36)}-${(idCounter++).toString(36)}`;

const defaultRobot = (): RobotModel => {
  const robot = getBuiltinRobot('kestrel-c6') ?? BUILTIN_ROBOTS[0];
  if (!robot) throw new Error('No built-in robots available');
  return robot;
};

const emptyProgram = (robot: RobotModel): Program => ({
  name: 'Untitled program',
  start: [...robot.home],
  gripperStart: 1,
  moves: [],
});

const derive = (robot: RobotModel, q: JointVector, obstacles: Obstacle[]) => {
  const fk = forwardKinematics(robot, q);
  return {
    fk,
    analysis: analyzeJacobian(robot, q),
    collision: checkCollisions(robot, fk, obstacles, { selfCollision: true }),
  };
};

/** Trajectory sample index nearest to time t. */
const sampleIndex = (traj: Trajectory, t: number): number =>
  Math.max(0, Math.min(traj.t.length - 1, Math.round(t / traj.dt)));

/** Whether the gripper is open after the program's existing moves. */
const programEndsOpen = (program: Program): boolean => {
  let open = (program.gripperStart ?? 1) > 0.5;
  for (const m of program.moves) if (m.type === 'gripper') open = m.action === 'open';
  return open;
};

const partShape = (kind: ObstacleKind): Shape => {
  switch (kind) {
    case 'box':
      return { kind: 'box', halfExtents: [0.02, 0.02, 0.025] };
    case 'sphere':
      return { kind: 'sphere', radius: 0.025 };
    case 'cylinder':
      return { kind: 'cylinder', radius: 0.02, halfHeight: 0.03 };
    case 'capsule':
      return { kind: 'capsule', radius: 0.015, halfHeight: 0.025 };
  }
};

const shapeHalfHeight = (shape: Shape): number => {
  switch (shape.kind) {
    case 'box':
      return shape.halfExtents[2];
    case 'sphere':
      return shape.radius;
    case 'cylinder':
      return shape.halfHeight;
    case 'capsule':
      return shape.halfHeight + shape.radius;
  }
};

/** Fixture shape, scaled by k so it suits the robot's size (k = 1 for a ~1.1 m arm). */
const defaultShape = (kind: ObstacleKind, k = 1): Shape => {
  switch (kind) {
    case 'box':
      return { kind: 'box', halfExtents: [0.1 * k, 0.1 * k, 0.1 * k] };
    case 'sphere':
      return { kind: 'sphere', radius: 0.1 * k };
    case 'cylinder':
      return { kind: 'cylinder', radius: 0.08 * k, halfHeight: 0.15 * k };
    case 'capsule':
      return { kind: 'capsule', radius: 0.06 * k, halfHeight: 0.12 * k };
  }
};

const isPrismatic = (robot: RobotModel, i: number) => robot.joints[i]?.type === 'prismatic';

let workspaceWorker: Worker | null = null;

// ---------------------------------------------------------------------------
// Store
// ---------------------------------------------------------------------------

export const useSimStore = create<SimState>()((set, get) => {
  const robot = defaultRobot();
  const q0 = [...robot.home];
  const initial = derive(robot, q0, []);

  const currentWaypoint = (): Waypoint => {
    const { q, fk } = get();
    return { q: [...q], pose: poseFromMat4(fk.tcp) };
  };

  const pushTrail = (tcp: Mat4) => {
    const s = get();
    const p = mat4Translation(tcp);
    const last = (s.trailHead - 1 + TRAIL_CAPACITY) % TRAIL_CAPACITY;
    if (s.trailCount > 0) {
      const dx = s.trail[last * 3]! - p[0];
      const dy = s.trail[last * 3 + 1]! - p[1];
      const dz = s.trail[last * 3 + 2]! - p[2];
      if (dx * dx + dy * dy + dz * dz < 1e-6) return; // < 1 mm
    }
    s.trail.set(p, s.trailHead * 3);
    set({
      trailHead: (s.trailHead + 1) % TRAIL_CAPACITY,
      trailCount: Math.min(s.trailCount + 1, TRAIL_CAPACITY),
      trailVersion: s.trailVersion + 1,
    });
  };

  /**
   * Recomputes everything derived from q: FK, Jacobian analysis, the gripper
   * opening and carried objects (from the trajectory during playback, from the
   * manual grasp otherwise) and collisions against the live obstacles.
   */
  const refresh = (q: JointVector) => {
    const s = get();
    const fk = forwardKinematics(s.robot, q);
    let opening = s.gripper.opening;
    let live = s.obstacles;
    let attached: string[] = [];
    const traj = s.plan?.trajectory;
    if (traj && s.playback.status !== 'stopped') {
      const i = sampleIndex(traj, s.playback.time);
      opening = traj.gripper[i] ?? opening;
      live = obstaclesAtSample(traj, s.obstacles, i);
      attached = traj.grasps
        .filter((g) => i >= g.startIndex && i <= g.endIndex)
        .map((g) => g.obstacleId);
    } else if (s.grasp) {
      const g = s.grasp;
      const pose = poseFromMat4(mat4Multiply(fk.tcp, g.offset));
      live = s.obstacles.map((o) => (o.id === g.obstacleId ? { ...o, pose } : o));
      attached = [g.obstacleId];
    }
    set({
      q,
      fk,
      analysis: analyzeJacobian(s.robot, q),
      liveObstacles: live,
      gripper: opening === s.gripper.opening ? s.gripper : { ...s.gripper, opening },
      collision: checkCollisions(s.robot, fk, live, {
        selfCollision: true,
        gripperOpening: opening,
        attachedObstacleIds: attached,
      }),
    });
    return fk;
  };

  const applyQ = (qIn: JointVector) => {
    const q = clampToLimits(get().robot, qIn);
    pushTrail(refresh(q).tcp);
  };

  /** Commits a manually held object at its current live pose and lets go of it. */
  const releaseManualGrasp = () => {
    const { grasp, liveObstacles, obstacles } = get();
    if (!grasp) return;
    const held = liveObstacles.find((o) => o.id === grasp.obstacleId);
    set({
      grasp: null,
      obstacles: held ? obstacles.map((o) => (o.id === held.id ? held : o)) : obstacles,
    });
  };

  /** Manual (non-playback) gripper motion towards the commanded state. */
  const animateGripper = (dt: number) => {
    const s = get();
    const spec = s.robot.gripper;
    if (!spec) return;
    const { opening, command } = s.gripper;
    let target = command === 'open' ? 1 : 0;
    let pending: ManualGrasp | null = null;
    if (command === 'close') {
      if (s.grasp) {
        target = s.grasp.contactOpening;
      } else {
        const found = findGraspTarget(s.robot, s.fk.tcp, s.liveObstacles);
        if (found) {
          pending = found;
          target = found.contactOpening;
        }
      }
    }
    if (Math.abs(opening - target) < 1e-6) {
      if (pending) {
        set({ grasp: pending });
        refresh(s.q);
      }
      return;
    }
    const step = Math.min(0.25, dt) / Math.max(0.05, spec.strokeTime);
    const next =
      opening < target ? Math.min(target, opening + step) : Math.max(target, opening - step);
    set({ gripper: { command, opening: next } });
    if (pending && Math.abs(next - target) < 1e-6) set({ grasp: pending });
    refresh(s.q);
  };

  /** Replans when the program's grasps depend on the obstacle layout. */
  const replanIfGripping = () => {
    if (get().program.moves.some((m) => m.type === 'gripper')) get().replan();
  };

  const editProgram = (fn: (p: Program) => Program) => {
    set((s) => ({ program: fn(s.program) }));
    get().replan();
  };

  return {
    // robot ----------------------------------------------------------------
    robot,
    robotIsBuiltin: true,
    urdfAssets: null,
    q: q0,
    ...initial,
    selectedJoint: 0,
    setRobot: (model, assets = null) => {
      // Release mesh blob URLs owned by the robot being replaced.
      const previous = get().urdfAssets;
      if (previous && previous !== assets && typeof URL.revokeObjectURL === 'function') {
        const keep = new Set(Object.values(assets?.files ?? {}));
        for (const url of Object.values(previous.files)) {
          if (!keep.has(url)) URL.revokeObjectURL(url);
        }
      }
      workspaceWorker?.terminate();
      workspaceWorker = null;
      const q = [...model.home];
      set({
        robot: model,
        // A built-in with a swapped gripper (withGripper keeps its source) still counts.
        robotIsBuiltin: BUILTIN_ROBOTS.some((b) => b === model || b.source === model.source),
        urdfAssets: assets,
        q,
        ...derive(model, q, get().obstacles),
        selectedJoint: 0,
        analyticSolutions: [],
        selectedBranch: null,
        ikMode: supportsAnalyticIK(model) ? get().ikMode : 'dls',
        program: emptyProgram(model),
        plan: null,
        selectedMoveId: null,
        playback: { ...get().playback, status: 'stopped', time: 0 },
        workspacePoints: null,
        workspaceBusy: false,
        gripper: { opening: 1, command: 'open' },
        grasp: null,
        liveObstacles: get().obstacles,
      });
      refresh(q);
      get().clearTrail();
    },
    setQ: applyQ,
    setJoint: (index, value) => {
      const q = [...get().q];
      if (index < 0 || index >= q.length) return;
      q[index] = value;
      applyQ(q);
    },
    goHome: () => applyQ([...get().robot.home]),
    setSelectedJoint: (index) =>
      set({ selectedJoint: Math.max(0, Math.min(get().robot.joints.length - 1, index)) }),

    // IK -------------------------------------------------------------------
    ikMode: 'dls',
    analyticSolutions: [],
    selectedBranch: null,
    ikStatus: { ok: true, positionError: 0, orientationError: 0 },
    dragging: false,
    setIkMode: (mode) =>
      set({
        ikMode: mode === 'analytic' && !supportsAnalyticIK(get().robot) ? 'dls' : mode,
        analyticSolutions: [],
        selectedBranch: null,
      }),
    setTcpTarget: (target) => {
      const { robot, q, ikMode, selectedBranch } = get();
      if (ikMode === 'analytic' && supportsAnalyticIK(robot)) {
        const solutions = solveAnalyticIK(robot, target);
        const valid = solutions.map((s, i) => ({ s, i })).filter(({ s }) => s.withinLimits);
        let pick: number | null = null;
        if (selectedBranch !== null && solutions[selectedBranch]?.withinLimits) {
          pick = selectedBranch;
        } else if (valid.length > 0) {
          // Closest valid branch to the current configuration.
          let best = Infinity;
          for (const { s, i } of valid) {
            const d = s.q.reduce((acc, v, j) => acc + (v - q[j]!) ** 2, 0);
            if (d < best) {
              best = d;
              pick = i;
            }
          }
        }
        set({ analyticSolutions: solutions });
        const chosen = pick !== null ? solutions[pick] : undefined;
        if (chosen) {
          set({
            selectedBranch: pick,
            ikStatus: { ok: true, positionError: chosen.error, orientationError: 0 },
          });
          applyQ(chosen.q);
        } else {
          set({ ikStatus: { ok: false, positionError: NaN, orientationError: NaN } });
        }
        return;
      }
      const result = solveIK(robot, target, q);
      set({
        ikStatus: {
          ok: result.success,
          positionError: result.positionError,
          orientationError: result.orientationError,
        },
      });
      // Follow the best effort while dragging so the arm tracks the gizmo smoothly.
      if (result.success || result.positionError < 0.05) applyQ(result.q);
    },
    selectBranch: (index) => {
      const sol = get().analyticSolutions[index];
      if (!sol) return;
      set({ selectedBranch: index });
      applyQ(sol.q);
    },
    setDragging: (dragging) => set({ dragging }),
    jogFrame: 'joint',
    jogStep: { linear: 0.005, angular: (1 * Math.PI) / 180 },
    setJogFrame: (jogFrame) => set({ jogFrame }),
    setJogStep: (step) => set({ jogStep: { ...get().jogStep, ...step } }),
    jog: (axis, direction, scale = 1, frame) => {
      const { robot, q, jogStep } = get();
      const jogFrame = frame ?? get().jogFrame;
      if (jogFrame === 'joint') {
        if (axis < 0 || axis >= q.length) return;
        const step = isPrismatic(robot, axis) ? jogStep.linear : jogStep.angular;
        const next = [...q];
        next[axis] = q[axis]! + direction * step * scale;
        applyQ(next);
        return;
      }
      if (axis < 0 || axis > 5) return;
      const linear: [number, number, number] = [0, 0, 0];
      const angular: [number, number, number] = [0, 0, 0];
      if (axis < 3) linear[axis] = direction * jogStep.linear * scale;
      else angular[axis - 3] = direction * jogStep.angular * scale;
      applyQ(jogCartesian(robot, q, { linear, angular }, jogFrame));
    },

    // gripper --------------------------------------------------------------
    gripper: { opening: 1, command: 'open' },
    grasp: null,
    setGripper: (command) => {
      const s = get();
      if (!s.robot.gripper || s.gripper.command === command) return;
      if (command === 'open') releaseManualGrasp();
      // The opening animates towards the command in tick(); a grasp is
      // attached there once the fingers reach the part.
      set({ gripper: { ...get().gripper, command } });
    },
    toggleGripper: () => get().setGripper(get().gripper.command === 'open' ? 'close' : 'open'),
    mountGripper: (spec) => {
      const s = get();
      if (sameGripper(s.robot.gripper, spec ?? undefined)) return;
      releaseManualGrasp();
      workspaceWorker?.terminate();
      workspaceWorker = null;
      const model = withGripper(s.robot, spec);
      set({
        robot: model,
        playback: { ...s.playback, status: 'stopped', time: 0 },
        gripper: { opening: 1, command: 'open' },
        grasp: null,
        analyticSolutions: [],
        selectedBranch: null,
        ikMode: supportsAnalyticIK(model) ? s.ikMode : 'dls',
        workspacePoints: null,
        workspaceBusy: false,
      });
      refresh(get().q);
      get().replan();
      get().clearTrail();
    },

    // obstacles ------------------------------------------------------------
    obstacles: [],
    liveObstacles: [],
    selectedObstacleId: null,
    addObstacle: (kind, opts = {}) => {
      const id = newId(opts.grabbable ? 'part' : 'obs');
      const existing = get().obstacles;
      const n = existing.filter((o) => !!o.grabbable === !!opts.grabbable).length + 1;
      let obstacle: Obstacle;
      if (opts.grabbable) {
        // Parts sit on the floor within easy reach of the arm.
        const shape = partShape(kind);
        const r = Math.min(0.45, 0.55 * get().robot.meta.reach);
        obstacle = {
          id,
          name: `Part ${n}`,
          shape,
          grabbable: true,
          pose: {
            position: [r, 0.08 * ((n % 3) - 1), shapeHalfHeight(shape)],
            quaternion: [0, 0, 0, 1],
          },
        };
      } else {
        const k = Math.min(1, get().robot.meta.reach / 1.1);
        obstacle = {
          id,
          name: `${kind[0]!.toUpperCase()}${kind.slice(1)} ${n}`,
          shape: defaultShape(kind, k),
          pose: {
            position: [0.45 * k, 0.25 * k * ((n % 3) - 1), 0.15 * k],
            quaternion: [0, 0, 0, 1],
          },
        };
      }
      set({ obstacles: [...existing, obstacle], selectedObstacleId: id });
      refresh(get().q);
      replanIfGripping();
      return id;
    },
    updateObstacle: (id, patch) => {
      set({ obstacles: get().obstacles.map((o) => (o.id === id ? { ...o, ...patch } : o)) });
      refresh(get().q);
      replanIfGripping();
    },
    removeObstacle: (id) => {
      const { selectedObstacleId, grasp } = get();
      set({
        obstacles: get().obstacles.filter((o) => o.id !== id),
        selectedObstacleId: selectedObstacleId === id ? null : selectedObstacleId,
        grasp: grasp?.obstacleId === id ? null : grasp,
      });
      refresh(get().q);
      replanIfGripping();
    },
    selectObstacle: (selectedObstacleId) => set({ selectedObstacleId }),

    // program --------------------------------------------------------------
    program: emptyProgram(robot),
    plan: null,
    selectedMoveId: null,
    addWaypointFromCurrent: (type) => {
      const wp = currentWaypoint();
      const id = newId('mv');
      let move: Move;
      switch (type) {
        case 'joint':
          move = { id, type, target: wp, profile: 'quintic', speed: 0.5 };
          break;
        case 'linear':
          move = { id, type, target: wp, speed: 0.25, acceleration: 1.0 };
          break;
        case 'circular':
          move = { id, type, via: wp, target: wp, speed: 0.2, acceleration: 1.0 };
          break;
        case 'wait':
          move = { id, type, duration: 0.5 };
          break;
        case 'gripper': {
          const stroke = get().robot.gripper?.strokeTime ?? 0.5;
          move = {
            id,
            type,
            action: programEndsOpen(get().program) ? 'close' : 'open',
            duration: Math.round((stroke + 0.2) * 10) / 10,
          };
          break;
        }
      }
      editProgram((p) => ({ ...p, moves: [...p.moves, move] }));
      set({ selectedMoveId: id });
    },
    updateMove: (id, patch) =>
      editProgram((p) => ({
        ...p,
        moves: p.moves.map((m) => (m.id === id ? ({ ...m, ...patch } as Move) : m)),
      })),
    touchUpMove: (id, field) => {
      const wp = currentWaypoint();
      editProgram((p) => ({
        ...p,
        moves: p.moves.map((m) => {
          if (m.id !== id || m.type === 'wait' || m.type === 'gripper') return m;
          if (field === 'via') return m.type === 'circular' ? { ...m, via: wp } : m;
          return { ...m, target: wp };
        }),
      }));
    },
    removeMove: (id) => {
      editProgram((p) => ({ ...p, moves: p.moves.filter((m) => m.id !== id) }));
      if (get().selectedMoveId === id) set({ selectedMoveId: null });
    },
    reorderMove: (from, to) =>
      editProgram((p) => {
        const moves = [...p.moves];
        const [m] = moves.splice(from, 1);
        if (!m) return p;
        moves.splice(Math.max(0, Math.min(moves.length, to)), 0, m);
        return { ...p, moves };
      }),
    selectMove: (selectedMoveId) => set({ selectedMoveId }),
    setProgramStartFromCurrent: () =>
      editProgram((p) => ({ ...p, start: [...get().q], gripperStart: get().gripper.opening })),
    setProgram: (program) => {
      set({
        program,
        selectedMoveId: null,
        playback: { ...get().playback, status: 'stopped', time: 0 },
      });
      get().replan();
    },
    renameProgram: (name) => set({ program: { ...get().program, name } }),
    clearProgram: () => {
      set({
        program: emptyProgram(get().robot),
        plan: null,
        selectedMoveId: null,
        playback: { ...get().playback, status: 'stopped', time: 0 },
      });
    },
    replan: () => {
      const { robot, program } = get();
      if (program.moves.length === 0) {
        set({ plan: null });
        return;
      }
      const plan = planProgram(robot, program, { obstacles: get().obstacles });
      const duration = plan.trajectory?.duration ?? 0;
      set({ plan, playback: { ...get().playback, time: Math.min(get().playback.time, duration) } });
    },

    // playback -------------------------------------------------------------
    playback: { status: 'stopped', time: 0, speed: 1, loop: false },
    play: () => {
      if (get().grasp) {
        // Programs plan grasps from the authored layout, so drop any manual hold first.
        releaseManualGrasp();
        get().replan();
      }
      if (!get().plan) get().replan();
      const traj = get().plan?.trajectory;
      if (!traj) return;
      const time = get().playback.time >= traj.duration ? 0 : get().playback.time;
      set({ playback: { ...get().playback, status: 'playing', time } });
      applyQ(sampleTrajectory(traj, time).q);
    },
    pause: () => set({ playback: { ...get().playback, status: 'paused' } }),
    stop: () => {
      const traj = get().plan?.trajectory;
      const opening = traj?.gripper[0] ?? get().gripper.opening;
      set({
        playback: { ...get().playback, status: 'stopped', time: 0 },
        gripper: { opening, command: opening > 0.5 ? 'open' : 'close' },
        grasp: null,
      });
      if (traj) applyQ(sampleTrajectory(traj, 0).q);
      else refresh(get().q);
    },
    step: (direction) => {
      if (!get().plan) get().replan();
      const traj = get().plan?.trajectory;
      if (!traj) return;
      const t = get().playback.time;
      const eps = traj.dt / 2;
      const bounds = [0, ...traj.segments.map((s) => traj.t[s.endIndex] ?? traj.duration)];
      const next =
        direction > 0
          ? (bounds.find((b) => b > t + eps) ?? traj.duration)
          : ([...bounds].reverse().find((b) => b < t - eps) ?? 0);
      get().seek(next);
      set({ playback: { ...get().playback, status: 'paused' } });
    },
    setSpeed: (speed) =>
      set({ playback: { ...get().playback, speed: Math.max(0.05, Math.min(4, speed)) } }),
    setLoop: (loop) => set({ playback: { ...get().playback, loop } }),
    seek: (time) => {
      if (!get().plan?.trajectory) return;
      if (get().playback.status === 'stopped' && get().grasp) {
        // Programs plan grasps from the authored layout, so drop any manual hold first.
        releaseManualGrasp();
        get().replan();
      }
      const traj = get().plan?.trajectory;
      if (!traj) return;
      const t = Math.max(0, Math.min(traj.duration, time));
      const { playback } = get();
      // Scrubbing from stopped enters paused, so the gripper and carried parts
      // follow the trajectory at the new time instead of the manual state.
      const status = playback.status === 'stopped' ? 'paused' : playback.status;
      set({ playback: { ...playback, time: t, status } });
      applyQ(sampleTrajectory(traj, t).q);
    },
    tick: (dt) => {
      const { playback, plan } = get();
      const traj = plan?.trajectory;
      if (playback.status === 'stopped') animateGripper(dt);
      if (playback.status !== 'playing' || !traj) return;
      let time = playback.time + dt * playback.speed;
      let status: PlaybackState['status'] = 'playing';
      if (time >= traj.duration) {
        if (playback.loop && traj.duration > 0) time %= traj.duration;
        else {
          time = traj.duration;
          status = 'paused';
        }
      }
      set({ playback: { ...playback, time, status } });
      applyQ(sampleTrajectory(traj, time).q);
    },

    // view -----------------------------------------------------------------
    view: {
      frames: false,
      trail: true,
      ellipsoid: false,
      workspace: false,
      collisionShapes: false,
      grid: true,
      performance: false,
      gizmo: 'translate',
    },
    setView: (patch) => {
      set({ view: { ...get().view, ...patch } });
      if (patch.workspace && !get().workspacePoints && !get().workspaceBusy) {
        get().computeWorkspace();
      }
    },
    cameraPreset: null,
    requestCameraPreset: (preset) =>
      set({ cameraPreset: { preset, nonce: (get().cameraPreset?.nonce ?? 0) + 1 } }),
    workspacePoints: null,
    workspaceBusy: false,
    computeWorkspace: (count = 30000) => {
      const model = get().robot;
      set({ workspaceBusy: true });
      const finish = (points: Float32Array) => {
        if (get().robot === model) set({ workspacePoints: points, workspaceBusy: false });
      };
      if (typeof Worker === 'undefined') {
        finish(sampleWorkspace(model, count));
        return;
      }
      workspaceWorker?.terminate();
      // The worker entry lives in core so it can run the pure sampler off the main thread.
      const worker = new Worker(new URL('../core/workspace/worker.ts', import.meta.url), {
        type: 'module',
      });
      workspaceWorker = worker;
      worker.onmessage = (e: MessageEvent<{ points: Float32Array }>) => {
        finish(e.data.points);
        worker.terminate();
        if (workspaceWorker === worker) workspaceWorker = null;
      };
      worker.onerror = () => {
        worker.terminate();
        if (workspaceWorker === worker) workspaceWorker = null;
        finish(sampleWorkspace(model, Math.min(count, 10000)));
      };
      worker.postMessage({ model, count, seed: 1 });
    },

    // trail ----------------------------------------------------------------
    trail: new Float32Array(TRAIL_CAPACITY * 3),
    trailHead: 0,
    trailCount: 0,
    trailVersion: 0,
    clearTrail: () => set({ trailHead: 0, trailCount: 0, trailVersion: get().trailVersion + 1 }),

    // screenshot -----------------------------------------------------------
    captureScreenshot: null,
    registerScreenshot: (captureScreenshot) => set({ captureScreenshot }),

    // ROS ------------------------------------------------------------------
    ros: {
      enabled: false,
      url: 'ws://localhost:9090',
      status: 'off',
      stateTopic: '/joint_states',
      commandTopic: '/joint_command',
    },
    setRos: (patch) => set({ ros: { ...get().ros, ...patch } }),

    // scene files ----------------------------------------------------------
    exportScene: () => {
      const s = get();
      let robotEntry: SceneFile['robot'];
      if (s.robotIsBuiltin) {
        robotEntry = { builtin: s.robot.id };
        // Only record the gripper when it differs from the built-in's own.
        const own = getBuiltinRobot(s.robot.id)?.gripper;
        if (!sameGripper(own, s.robot.gripper)) robotEntry.gripper = s.robot.gripper ?? null;
      } else {
        robotEntry = {
          custom: s.robot.source,
          name: s.robot.name,
          tool: Array.from(bareFlange(s.robot).tool),
        };
        if (s.robot.gripper) robotEntry.gripper = s.robot.gripper;
      }
      return {
        format: SCENE_FORMAT,
        version: FILE_VERSION,
        robot: robotEntry,
        q: [...s.q],
        obstacles: s.obstacles,
        program: s.program,
      };
    },
    loadScene: (file) => {
      const model = robotFromSceneEntry(file.robot);
      get().setRobot(model);
      const opening = file.program.gripperStart ?? 1;
      set({
        obstacles: file.obstacles,
        selectedObstacleId: null,
        grasp: null,
        gripper: { opening, command: opening > 0.5 ? 'open' : 'close' },
      });
      applyQ(file.q.length === model.joints.length ? file.q : model.home);
      get().setProgram(file.program);
    },
  };
});

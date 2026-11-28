import { create } from 'zustand';
import {
  BUILTIN_ROBOTS,
  analyzeJacobian,
  checkCollisions,
  clampToLimits,
  forwardKinematics,
  getBuiltinRobot,
  jogCartesian,
  mat4Translation,
  planProgram,
  poseFromMat4,
  robotFromSceneEntry,
  sampleTrajectory,
  sampleWorkspace,
  solveAnalyticIK,
  solveIK,
  supportsAnalyticIK,
  FILE_VERSION,
  SCENE_FORMAT,
} from '@core';
import type {
  AnalyticSolution,
  CollisionReport,
  FKResult,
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

  // obstacles --------------------------------------------------------------
  obstacles: Obstacle[];
  selectedObstacleId: string | null;
  addObstacle: (kind: ObstacleKind) => string;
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

const defaultShape = (kind: ObstacleKind): Shape => {
  switch (kind) {
    case 'box':
      return { kind: 'box', halfExtents: [0.1, 0.1, 0.1] };
    case 'sphere':
      return { kind: 'sphere', radius: 0.1 };
    case 'cylinder':
      return { kind: 'cylinder', radius: 0.08, halfHeight: 0.15 };
    case 'capsule':
      return { kind: 'capsule', radius: 0.06, halfHeight: 0.12 };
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

  const applyQ = (qIn: JointVector) => {
    const { robot, obstacles } = get();
    const q = clampToLimits(robot, qIn);
    const d = derive(robot, q, obstacles);
    set({ q, ...d });
    pushTrail(d.fk.tcp);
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
        robotIsBuiltin: BUILTIN_ROBOTS.some((b) => b === model),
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
      });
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

    // obstacles ------------------------------------------------------------
    obstacles: [],
    selectedObstacleId: null,
    addObstacle: (kind) => {
      const id = newId('obs');
      const n = get().obstacles.length + 1;
      const shape = defaultShape(kind);
      const obstacle: Obstacle = {
        id,
        name: `${kind[0]!.toUpperCase()}${kind.slice(1)} ${n}`,
        shape,
        pose: { position: [0.45, 0.25 * ((n % 3) - 1), 0.15], quaternion: [0, 0, 0, 1] },
      };
      const obstacles = [...get().obstacles, obstacle];
      set({ obstacles, selectedObstacleId: id });
      const { robot, q } = get();
      set({ collision: derive(robot, q, obstacles).collision });
      return id;
    },
    updateObstacle: (id, patch) => {
      const obstacles = get().obstacles.map((o) => (o.id === id ? { ...o, ...patch } : o));
      const { robot, fk } = get();
      set({ obstacles, collision: checkCollisions(robot, fk, obstacles, { selfCollision: true }) });
    },
    removeObstacle: (id) => {
      const obstacles = get().obstacles.filter((o) => o.id !== id);
      const { robot, fk, selectedObstacleId } = get();
      set({
        obstacles,
        selectedObstacleId: selectedObstacleId === id ? null : selectedObstacleId,
        collision: checkCollisions(robot, fk, obstacles, { selfCollision: true }),
      });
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
          if (m.id !== id || m.type === 'wait') return m;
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
    setProgramStartFromCurrent: () => editProgram((p) => ({ ...p, start: [...get().q] })),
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
      const plan = planProgram(robot, program);
      const duration = plan.trajectory?.duration ?? 0;
      set({ plan, playback: { ...get().playback, time: Math.min(get().playback.time, duration) } });
    },

    // playback -------------------------------------------------------------
    playback: { status: 'stopped', time: 0, speed: 1, loop: false },
    play: () => {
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
      set({ playback: { ...get().playback, status: 'stopped', time: 0 } });
      if (traj) applyQ(sampleTrajectory(traj, 0).q);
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
      const traj = get().plan?.trajectory;
      if (!traj) return;
      const t = Math.max(0, Math.min(traj.duration, time));
      set({ playback: { ...get().playback, time: t } });
      applyQ(sampleTrajectory(traj, t).q);
    },
    tick: (dt) => {
      const { playback, plan } = get();
      const traj = plan?.trajectory;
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
      const robotEntry: SceneFile['robot'] = s.robotIsBuiltin
        ? { builtin: s.robot.id }
        : { custom: s.robot.source, name: s.robot.name, tool: Array.from(s.robot.tool) };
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
      set({ obstacles: file.obstacles, selectedObstacleId: null });
      applyQ(file.q.length === model.joints.length ? file.q : model.home);
      get().setProgram(file.program);
    },
  };
});

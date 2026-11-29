# Architecture

This document is the contract between the four areas of the codebase. Anything
that crosses a folder boundary is defined here; if you need to change one of
these interfaces, raise it with the maintainer first.

## 1. Goals and non-goals

- A static, browser-only single-page app (no backend). Deployable to GitHub Pages.
- Kinematics correctness first: `src/core` is pure TypeScript, framework-free,
  deterministic and exhaustively unit-tested.
- Rendering and UI are thin consumers of `src/core` via one barrel export
  (`src/core/index.ts`) and one shared state store (`src/state`).
- 60 fps on a typical laptop: kinematics per frame is O(dof²); heavy work
  (workspace sampling) runs in a Web Worker.

## 2. Folder structure and ownership

```
robot-simulator/
├── index.html                 lead
├── package.json, tsconfig*.json, vite.config.ts,
│   eslint.config.js, .prettierrc            lead (ask before adding deps)
├── docs/
│   ├── ARCHITECTURE.md        lead
│   └── KINEMATICS.md          kinematics
├── public/                    graphics (static assets, favicon)
├── src/
│   ├── main.tsx, App.tsx      lead (integration only)
│   ├── core/                  kinematics — pure TS, NO React/Three/DOM imports
│   │   ├── index.ts           public API barrel (the only import path for others)
│   │   ├── types.ts           shared types (see §4)
│   │   ├── math/              vec3, mat4, quat, rotations, dense linalg (SVD, eig)
│   │   ├── robot/             DH compile, URDF parse, built-in library, link geometry
│   │   ├── kinematics/        fk, jacobian, manipulability, singularity
│   │   ├── ik/                dls.ts, analytic.ts (spherical wrist)
│   │   ├── trajectory/        polynomial, trapezoid, cartesian, program planner
│   │   ├── collision/         shapes, distance queries, self/obstacle checks
│   │   ├── workspace/         sampler + worker entry
│   │   └── fileio/            scene/program JSON (de)serialisation, CSV export
│   ├── state/                 lead — zustand store, the scene⇄ui contract (§6)
│   ├── scene/                 graphics — R3F canvas, robot rendering, overlays
│   ├── ui/                    ui — panels, controls, plots, program editor
│   └── io/                    ui — browser file I/O, screenshot, ROS 2 bridge
├── tests/                     qa — reference-pose, round-trip, continuity tests
└── .github/workflows/         qa — ci.yml, pages.yml
```

Unit tests that live next to their module (`src/core/**/*.test.ts`) belong to
the module owner. `tests/` holds cross-cutting verification owned by qa.

Import rules (enforced by ESLint `no-restricted-imports`):

| From \ may import | core | state | scene | ui  | io  |
| ----------------- | ---- | ----- | ----- | --- | --- |
| core              | ✔    | ✘     | ✘     | ✘   | ✘   |
| state             | ✔    | ✔     | ✘     | ✘   | ✘   |
| scene             | ✔    | ✔     | ✔     | ✘   | ✘   |
| ui                | ✔    | ✔     | ✘     | ✔   | ✔   |
| io                | ✔    | ✔     | ✘     | ✘   | ✔   |

`App.tsx` composes `scene` and `ui`. Others import `src/core` only through
`src/core/index.ts` (alias `@core`), never deep paths.

Path aliases: `@core` → `src/core/index.ts`, `@state` → `src/state/index.ts`.

## 3. Conventions (summary — full detail in docs/KINEMATICS.md)

- Units: **metres, radians, seconds** everywhere in `core` and `state`. The UI
  may display degrees/millimetres but converts at the boundary.
- World frame: **right-handed, Z-up** (robotics convention). The robot base sits
  at the world origin unless `RobotModel.base` says otherwise. Three.js is
  Y-up, so `scene` wraps all world content in one group rotated −90° about X.
  This rotation exists in exactly one place (`scene/WorldFrame.tsx`).
- Matrices: `Mat4` is a `Float64Array(16)` in **column-major** order (same
  layout as `THREE.Matrix4.elements`, so `matrix.fromArray(m)` works).
- Quaternions: `[x, y, z, w]` (Three.js order), unit, `w ≥ 0` canonicalised on output.
- RPY: roll about X, pitch about Y, yaw about Z, composed `R = Rz(yaw)·Ry(pitch)·Rx(roll)`
  (fixed-axis XYZ / intrinsic ZYX, as in URDF/ROS).
- DH: both **standard** (Denavit–Hartenberg 1955, as in Spong/Craig "distal")
  and **modified** (Craig "proximal") supported; a model declares which.
- Jacobian: geometric, 6×n, rows `[vx vy vz ωx ωy ωz]`, expressed in the base
  frame unless the API says tool frame.
- Core functions are pure: they never mutate their inputs and return new arrays,
  except helpers explicitly named `*Into(out, …)` for hot paths.

## 4. Shared types (`src/core/types.ts`)

The authoritative definitions are in `src/core/types.ts`; this is the summary.

```ts
type Vec3 = [number, number, number];
type Quat = [number, number, number, number]; // x, y, z, w
type Mat4 = Float64Array; // 16, column-major
type JointVector = number[]; // length = dof

interface Pose {
  position: Vec3;
  quaternion: Quat;
}

type JointType = 'revolute' | 'prismatic';
interface JointLimits {
  min;
  max;
  maxVelocity;
  maxAcceleration;
}

// Every robot, whatever its source, compiles to a chain of generic joints:
//   J_i = L_{i-1} · pre_i · Motion(axis_i, q_i + offset_i)   (joint frame)
//   L_i = J_i · post_i                                        (link frame)
//   L_0 = base,   TCP = L_n · tool
interface Joint {
  name: string;
  type: JointType;
  axis: Vec3; // axis in the J_i frame
  pre: Mat4;
  post: Mat4;
  offset: number;
  limits: JointLimits;
}

type DHConvention = 'standard' | 'modified';
interface DHRow {
  a;
  alpha;
  d;
  theta;
  type: JointType;
  name?;
  limits;
}
type RobotSource =
  | { kind: 'dh'; convention: DHConvention; rows: DHRow[] }
  | { kind: 'urdf'; xml: string; baseLink?: string; tipLink?: string };

interface RobotModel {
  id: string;
  name: string;
  description?: string;
  source: RobotSource; // kept so models can be edited / re-saved
  joints: Joint[];
  base: Mat4;
  tool: Mat4;
  home: JointVector;
  linkShapes: LinkShape[][]; // index 0 = base link, i = link moved by joint i,
  // expressed in J_i (base link: in base frame)
  collisionShapes: LinkShape[][]; // usually capsules; same indexing
  meta: { sphericalWrist: boolean; reach: number; payloadKg?: number };
}

type Shape =
  // centred at local origin,
  | { kind: 'sphere'; radius } // cylinder/capsule axis = local Z
  | { kind: 'box'; halfExtents: Vec3 }
  | { kind: 'cylinder'; radius; halfHeight }
  | { kind: 'capsule'; radius; halfHeight };
interface LinkShape {
  shape: Shape;
  pose: Mat4;
  role?: 'housing' | 'link' | 'flange' | 'base';
}

interface FKResult {
  jointFrames: Mat4[]; // J_1..J_n  (world)
  linkFrames: Mat4[]; // L_0..L_n  (L_0 = base)
  flange: Mat4; // L_n
  tcp: Mat4; // L_n · tool
}
```

IK, Jacobian, trajectory, collision and file-format types are also in
`types.ts` (`IKOptions`, `IKResult`, `AnalyticSolution`, `JacobianAnalysis`,
`Move`, `Program`, `Trajectory`, `Obstacle`, `CollisionReport`, `SceneFile`).

## 5. The `src/core` public API (`src/core/index.ts`)

Everything below is exported from `@core`. Signatures are binding; internals are
the kinematics owner's choice.

### Math

```ts
mat4Identity(), mat4Multiply(a,b), mat4Invert(m), mat4FromPose(p), poseFromMat4(m),
mat4FromRotationTranslation(R3x3RowMajor, t), mat4Translation(m): Vec3,
quatFromMat4(m), mat4FromQuat(q, t?), rpyFromMat4(m): Vec3, mat4FromRPY(rpy, t?),
quatSlerp(a,b,t), rotationAngleBetween(a: Mat4, b: Mat4): number
```

### Robots

```ts
compileDH(convention, rows, opts?: { name?, base?, tool?, home?, linkRadius? }): RobotModel
parseURDF(xml, opts?: { baseLink?, tipLink? }): RobotModel   // uses DOMParser
BUILTIN_ROBOTS: readonly RobotModel[]                         // ≥3 arms, see below
getBuiltinRobot(id): RobotModel | undefined
clampToLimits(model, q): JointVector
withinLimits(model, q, tol?): boolean
```

Built-in arms (original names and geometry, no vendor assets):

- `kestrel-c6` — collaborative 6R arm with UR5-like proportions (offset wrist,
  no spherical wrist; DLS IK).
- `corvid-p6` — classic PUMA-style arm with spherical wrist (analytic IK, 8 branches).
- `heron-h6` — industrial arm with shoulder offset `a1` and spherical wrist
  (analytic IK, 8 branches).

### Kinematics

```ts
forwardKinematics(model, q): FKResult
tcpPose(model, q): Mat4                      // fast path, no intermediate frames
jacobian(model, q, frame?: 'base' | 'tool'): Matrix   // 6×n
analyzeJacobian(model, q): JacobianAnalysis
  // { singularValues, manipulability (=√det(JJᵀ)), conditionNumber,
  //   ellipsoid: { axes: [Vec3,Vec3,Vec3], radii: Vec3 } (translational, base frame),
  //   singularity: { near: boolean; severity: 0..1; kind: 'none'|'wrist'|'elbow'|'shoulder'|'boundary'|'unknown' } }
```

### Inverse kinematics

```ts
solveIK(model, target: Mat4, seed: JointVector, opts?: Partial<IKOptions>): IKResult
  // damped least squares, adaptive damping, joint-limit aware,
  // IKResult { q, success, iterations, positionError, orientationError }
supportsAnalyticIK(model): boolean
solveAnalyticIK(model, target: Mat4): AnalyticSolution[]
  // up to 8; each { q, branch: { shoulder: 'left'|'right', elbow: 'up'|'down',
  //   wrist: 'flip'|'noflip' }, withinLimits, error }
  // Every candidate is verified by FK (and polished by ≤5 DLS iterations); candidates
  // with residual > 1e-6 m / 1e-6 rad are discarded.
jogCartesian(model, q, twist: { linear: Vec3; angular: Vec3 }, frame: 'base'|'tool'): JointVector
  // one DLS step realising the small displacement `twist` (metres/radians)
```

### Trajectories

```ts
planProgram(model, program: Program, opts?: { dt?: number }): PlanResult
  // PlanResult { trajectory: Trajectory | null; issues: PlanIssue[] }
sampleTrajectory(traj, t): { q, qd, qdd }   // linear interpolation between samples
// Building blocks, also exported for tests:
cubicSegment, quinticSegment, trapezoidalSegment, linearCartesianPath, circularCartesianPath
```

`Trajectory` is uniformly sampled (`dt`, default 0.01 s) with arrays
`t`, `q`, `qd`, `qdd` (n samples × dof), optional `tcp` positions, and
`segments: { moveId, startIndex, endIndex }[]`. Joint-space moves have analytic
derivatives; Cartesian moves use finite differences of IK solutions and report
a `PlanIssue` on unreachable points, limit violations, or joint jumps
(configuration flips).

Segment indexing: sample 0 is the program start and belongs to no segment;
segment k covers samples `[end_{k-1} + 1, end_k]` (inclusive), so a move's
initial state is the last sample of the previous segment (or sample 0). Every
move starts and ends at rest. A Cartesian move with unreachable points still
yields a best-effort trajectory plus an `unreachable` error issue; the
trajectory is `null` only for invalid moves (e.g. a collinear arc).

### Collision

```ts
checkCollisions(model, fk: FKResult, obstacles: Obstacle[], opts?: { margin?: number;
  selfCollision?: boolean }): CollisionReport
  // { colliding: boolean; links: boolean[] (index = link 0..n);
  //   obstacles: Record<obstacleId, boolean>;
  //   pairs: { a: ColliderRef; b: ColliderRef; distance: number }[] }
shapeDistance(a: Shape, poseA: Mat4, b: Shape, poseB: Mat4): number  // <0 = penetration
```

Adjacent links never self-collide. Links `i` and `i+2` are skipped too when
their shapes overlap in the home pose (`model` can list `allowedPairs` to override).

### Workspace

```ts
sampleWorkspace(model, count, seed?): Float32Array   // xyz triples, TCP positions
// src/core/workspace/worker.ts is a module worker entry: postMessage({ model, count, seed })
// → { points: Float32Array } (transferable).
```

### I/O (pure, no DOM)

```ts
serializeScene(scene: SceneFile): string
parseSceneFile(text: string): SceneFile        // validates, throws SceneParseError
serializeProgram(p: Program): string;  parseProgram(text): Program
trajectoryToCSV(traj, jointNames): string      // t, q_*, qd_*, qdd_*, tcp_x/y/z
```

## 6. State store (`src/state`) — the scene ⇄ ui contract

One zustand store, `useSimStore`, written by the lead. Graphics and UI read and
write it only through its actions. Hot-path rule: anything updated every frame
(`q`, `fk`, `playback.time`) must be read in `useFrame` via
`useSimStore.getState()` or with narrow selectors, never by subscribing a
large component to the whole store.

```ts
interface SimState {
  // robot
  robot: RobotModel;  q: JointVector;  fk: FKResult;
  analysis: JacobianAnalysis;  collision: CollisionReport;
  urdfAssets: UrdfAssets | null;      // xml + blob URLs for meshes (from io)
  setRobot(model, assets?), setQ(q), setJoint(i, value), goHome()

  // IK / interaction
  ikMode: 'dls' | 'analytic';  analyticSolutions: AnalyticSolution[];
  selectedBranch: number | null;
  setTcpTarget(target: Mat4)          // gizmo → IK → setQ (keeps last good q on failure)
  ikStatus: { ok: boolean; positionError: number; orientationError: number }
  jogFrame: 'joint' | 'base' | 'tool';  jogStep: { linear: number; angular: number };
  jog(axis: number, direction: 1 | -1)

  // obstacles
  obstacles: Obstacle[];  selectedObstacleId: string | null;
  addObstacle(kind), updateObstacle(id, patch), removeObstacle(id), selectObstacle(id)

  // program & playback
  program: Program;  plan: PlanResult | null;
  addWaypointFromCurrent(type), updateMove(id, patch), removeMove(id), reorderMove(from, to)
  replan()
  playback: { status: 'stopped' | 'playing' | 'paused'; time: number; speed: number; loop: boolean };
  play(), pause(), stop(), step(dir), setSpeed(s), setLoop(b), seek(t)
  tick(dt)                            // called once per frame by scene

  // view
  view: { frames, trail, ellipsoid, workspace, collisionShapes, grid, performance,
          gizmo: 'translate' | 'rotate' | 'off', cameraPreset: CameraPreset | null }
  setView(patch), requestCameraPreset(p)
  workspacePoints: Float32Array | null;  workspaceBusy: boolean;  computeWorkspace(count)

  // trail
  trail: Float32Array (ring buffer of TCP positions);   // mutated in place, version counter
  // ROS
  ros: { enabled: boolean; url: string; status: 'off'|'connecting'|'connected'|'error'; error? }
  setRos(patch)

  // scene files
  exportScene(): SceneFile;  loadScene(file: SceneFile)
}
```

`setQ` recomputes `fk`, `analysis` and `collision` synchronously (six-joint
arms: well under 0.1 ms) so consumers always see a consistent snapshot.

## 7. Rendering (`src/scene`)

- `<SimCanvas/>` is the only export used by `App.tsx`.
- Robot geometry: for DH robots, meshes are generated from `model.linkShapes`
  with PBR materials (brushed aluminium links, painted housings, dark rubber
  joints). For URDF robots, `urdf-loader` renders the visual meshes and joint
  values are set by joint name; if meshes are missing, fall back to `linkShapes`.
- Each frame: read `fk` from the store, write link matrices directly
  (`matrixAutoUpdate = false`), no React re-render.
- Effects: drei `<Environment>` built from `<Lightformer>`s (no network fetch),
  `<AccumulativeShadows>`/`<ContactShadows>` or soft shadow maps, postprocessing
  `SSAO`/`N8AO`, `Bloom` (subtle), `SMAA`. Performance mode disables AO, bloom and
  shadows and caps DPR at 1.
- Overlays: joint triads, TCP trail, manipulability ellipsoid (singularity tint),
  workspace point cloud, collision highlighting (red emissive), obstacle meshes,
  TransformControls gizmo on the TCP and on the selected obstacle.
- Camera presets: iso, front, side, top, focus-TCP; smooth transitions
  (`CameraControls`).

## 8. UI (`src/ui`, `src/io`)

- Dark theme, CSS modules or a single `ui.css` with CSS variables; no UI kit
  dependency.
- Left dock: Robot (picker, DH table editor, URDF import), Joints (sliders,
  jog), Pose (FK readout: xyz, RPY, quaternion; IK target entry, analytic branches).
  Right dock: Program (teach pendant), Plots, Obstacles, View/Settings, ROS.
  Panels collapse; docks collapse.
- Plots: lightweight canvas plotting (custom, no chart library) of q/qd/qdd vs time
  with a playhead.
- `src/io`: file pickers (scene JSON, program JSON, URDF + mesh folder), downloads
  (JSON/CSV), screenshot (`gl.domElement.toDataURL` via a store-registered callback),
  ROS bridge (`roslib`): publishes `sensor_msgs/JointState` on `/joint_states`,
  subscribes to `/joint_command` (`sensor_msgs/JointState`), off by default.
- Keyboard shortcuts (documented in README and a `?` overlay): Space play/pause,
  `.`/`,` step, `H` home, `W`/`E` gizmo translate/rotate, `1–6` select joint,
  arrows jog, `F` focus TCP, `P` performance mode, `T` frames, `G` grid.

## 9. Quality gates

- `npm run lint` (ESLint flat config + Prettier check), `npm run typecheck`
  (`tsc -b --noEmit`, `strict`, `noUncheckedIndexedAccess`), `npm test`
  (Vitest), `npm run build` must all pass before any push.
- CI (`.github/workflows/ci.yml`) runs the same four steps on Ubuntu, Windows, macOS.
- `pages.yml` builds with `--base=/robot-simulator/` and deploys to GitHub Pages.

## 10. Grippers, grasping and arms with fewer than six joints

### 5-joint arms and IK target modes

`IKOptions.targetMode` (`IKTargetMode`) selects which part of a target pose IK
must match: `'pose'` (6 constraints), `'position-axis'` (position plus the TCP
+Z approach direction, 5 constraints; the twist about that axis follows from
the arm) or `'position'`. When omitted, `defaultIKTargetMode(model)` picks
`'pose'` for ≥6 joints, `'position-axis'` for 5 and `'position'` for fewer, so
`solveIK`, `jogCartesian`, Cartesian program moves and the TCP gizmo all work
for a 5-axis arm without caller changes. `IKResult.orientationError` reports
the error that the active mode constrains (the axis angle in
`'position-axis'`). `supportsAnalyticIK`/`solveAnalyticIK` also cover the
built-in 5-axis geometry (base yaw, shoulder and elbow pitch, forearm roll,
wrist pitch), matching position + approach axis with up to 8 branches.

Built-in: **`finch-f5`**, a compact 5-axis arm with a claw gripper.

### Gripper model

`RobotModel.gripper?: GripperSpec` describes a two-finger claw on the flange.
`RobotModel.tool` puts the TCP midway between the closed fingertips. Opening
is normalised (0 closed … 1 open). Core helpers:

```ts
defaultIKTargetMode(model): IKTargetMode
gripperGap(spec, opening): number                       // fingertip gap (m)
gripperFingerFrames(spec, opening): [Mat4, Mat4]        // flange coords; finger along local +Z
gripperShapes(spec, opening): LinkShape[]               // palm + fingers, flange coords
findGraspTarget(model, tcp, obstacles)
  // → { obstacleId, offset: Mat4 (TCP→object), contactOpening } | null
  // a grabbable obstacle whose centre lies between the fingers and that fits
obstaclesAtSample(traj, obstacles, index): Obstacle[]   // carried objects moved
```

Collision: `checkCollisions` includes the gripper shapes at
`opts.gripperOpening` as part of the last link, and treats
`opts.attachedObstacleIds` as rigidly held (ignored against the last link and
gripper, checked against other links and every other obstacle).

### Programs

`GripperMove` (`type: 'gripper'`, `action: 'open' | 'close'`, `duration`) holds
the arm still while the claw moves; `Program.gripperStart` (default 1) sets the
initial opening. `planProgram(model, program, { obstacles })` fills
`Trajectory.gripper` (opening per sample) and `Trajectory.grasps`: when a close
move finds a grasp target, the claw closes only to `contactOpening` and the
object is carried (`pose = TCP · offset`) until the next open move, after which
it stays where it was released. Gripper moves on a robot without a gripper are
an `invalid-move` warning and act as waits.

### Objects

`Obstacle.grabbable` marks a part that can be picked up (fixtures are not).
The store keeps `obstacles` (authored, edited and saved) and `liveObstacles`
(displayed and collision-checked, with carried parts moved). During playback
`liveObstacles` and `gripper.opening` follow the trajectory, so seeking and
looping are deterministic and stopping restores the authored layout. Outside
playback, `setGripper('close')` animates the claw and attaches the part found
by `findGraspTarget` when the fingers reach it; `setGripper('open')` releases
it where it is and commits that pose to `obstacles`.

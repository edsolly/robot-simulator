# Robot Simulator

[![CI](https://github.com/edsolly/robot-simulator/actions/workflows/ci.yml/badge.svg)](https://github.com/edsolly/robot-simulator/actions/workflows/ci.yml)
[![Deploy](https://github.com/edsolly/robot-simulator/actions/workflows/pages.yml/badge.svg)](https://github.com/edsolly/robot-simulator/actions/workflows/pages.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

An open-source, browser-based 3D simulator for 6-DOF robotic manipulators:
forward and inverse kinematics, Jacobian analysis, trajectory planning,
collision checking and workspace visualisation, with no installation required.

**[Live demo → edsolly.github.io/robot-simulator](https://edsolly.github.io/robot-simulator/)**

![Robot Simulator: Kestrel C6 arm in the studio scene](docs/images/screenshot.png)

![The pick-and-place demo program playing back, with the TCP trail and live joint plots](docs/images/demo.gif)

_The bundled [pick-and-place demo](#demo-program) running on the Kestrel C6._

## Features

### Kinematics

- **Robot models**: four built-in arms defined by DH parameters, all with
  original geometry:
  - **Kestrel C6**: a collaborative 6-axis arm with an offset wrist (UR-style proportions).
  - **Corvid P6**: a classic 6-axis articulated arm with a spherical wrist (PUMA-style).
  - **Heron H6**: an industrial 6-axis arm with a shoulder offset and a spherical wrist.
  - **Finch F5**: a compact tabletop 5-axis arm with a two-finger claw gripper.
- **Custom robots**: edit a DH table in the UI (standard or modified convention,
  revolute or prismatic joints), or import a **URDF** with its meshes.
- **Forward kinematics**: live end-effector pose as position, roll/pitch/yaw and quaternion.
- **Inverse kinematics**:
  - Damped least squares for any arm, with adaptive damping, joint limits and restarts.
  - A closed-form solver for spherical-wrist arms that shows **all 8 solution
    branches** (shoulder left/right, elbow up/down, wrist flip/no-flip). Every
    branch is checked by forward kinematics.
  - **5-axis arms**: a 5-joint arm can't match an arbitrary full pose, so IK
    matches the position and the tool's approach direction, and the twist about
    that axis follows from the arm. The Finch F5 also has a closed-form solver
    with up to 8 branches.
- **Jacobian analysis**: manipulability index, condition number, singular values,
  singularity detection and classification (wrist, elbow, shoulder, boundary),
  and a manipulability ellipsoid overlay.

### Motion

- **Interactive control**:
  - Per-joint sliders.
  - A draggable 3D gizmo on the TCP that drives IK in real time.
  - Jogging in joint space, base frame or tool frame.
- **Trajectory planning**: joint-space moves (cubic, quintic, trapezoidal
  velocity profile) synchronised across axes, plus Cartesian linear and circular
  moves.
- **Teach-pendant program editor**:
  - Add PTP, LIN, CIRC, Wait and Grip moves from the current pose; touch up, reorder and edit them.
  - Play, pause, step, loop, set the speed (5–400%) and scrub the timeline.
- **Grippers and grasping**:
  - Three gripper types, each in two sizes: a parallel-linkage **claw**, a
    **parallel-jaw** gripper whose fingers slide on a rail, and a **vacuum cup**.
  - Mount, swap or remove a gripper on any robot from **Robot → Gripper**. The
    TCP moves to the gripper's grasp point, and the gripper is saved in scene
    files.
  - Operate it from the Joints panel, with the <kbd>C</kbd> key or with Grip
    moves in a program.
  - Parts (grabbable objects) are picked up when the fingers close on them, or
    when suction is turned on with the cup resting on the part's top face. The
    fingers stop at the part's width, the part moves with the gripper, and it
    stays where it's released.
  - Carried parts are collision-checked against fixtures. Playback, scrubbing
    and looping replay the carry exactly, and Stop restores the original layout.
- **Live plots** of joint position, velocity and acceleration, plus the gripper
  opening with carried intervals, all with a playhead.
- **Workspace**: a sampled point cloud of reachable TCP positions, computed in a Web Worker.
- **Collision checking**: self-collision and collisions with boxes, cylinders,
  spheres and capsules you place in the scene. Contacts are highlighted in red.

### Files and integration

- **Import and export**: scenes and programs as JSON, trajectories as CSV, and PNG screenshots.
- **ROS 2 bridge** (optional, off by default): publishes `sensor_msgs/JointState`
  and subscribes to joint commands over [rosbridge](https://github.com/RobotWebTools/rosbridge_suite).

### Graphics

- Physically based materials, studio environment lighting, soft and contact shadows.
- Ambient occlusion, subtle bloom and anti-aliasing.
- Coordinate triads for each joint, a TCP trail, and camera presets with smooth transitions.
- A performance mode for low-end machines.

## Quick start

Requires [Node.js](https://nodejs.org/) 20 or newer. Works on Windows, macOS and Linux.

```bash
git clone https://github.com/edsolly/robot-simulator.git
cd robot-simulator
npm install
npm run dev
```

Then open the URL Vite prints (usually http://localhost:5173).

| Script              | Purpose                              |
| ------------------- | ------------------------------------ |
| `npm run dev`       | Development server with hot reload   |
| `npm run build`     | Type-check and build the static site |
| `npm run preview`   | Serve the production build locally   |
| `npm test`          | Run the Vitest suite                 |
| `npm run coverage`  | Tests with coverage for `src/core`   |
| `npm run lint`      | ESLint and Prettier checks           |
| `npm run typecheck` | Strict TypeScript check              |

## Demo program

[`examples/pick-and-place.scene.json`](examples/pick-and-place.scene.json) is a
ready-made scene for the Kestrel C6: a pick station, a place station and a
pillar between them, plus a nine-move program. The arm makes a joint move to
the pick station, descends and lifts with linear moves, arcs over the pillar
with a circular move (turning the part 90°), places it, and returns home with a
trapezoidal joint move. It runs collision-free, with no planner warnings, in
about 10 seconds.

[`examples/finch-pick-and-place.scene.json`](examples/finch-pick-and-place.scene.json)
is a real pick-and-place for the Finch F5. The claw descends onto an orange part
on Station A, closes on it, lifts it, carries it over a post with a circular
move, lowers it onto Station B and lets go. The part stays where it was placed.
It runs collision-free in about 11 seconds, carried part included.

To run either demo, press <kbd>Ctrl</kbd>+<kbd>O</kbd> (or **File → Open scene**),
choose the file, then press <kbd>Space</kbd>. Turn on loop in the Program panel
to repeat it, and open **Plots** to see the joint profiles.

## Loading a URDF

1. Open **Robot → Import URDF** in the left panel.
2. Choose one of these:
   - **Folder…**: select the robot package folder that contains the `.urdf`
     and its `meshes/` directory. This is recommended.
   - **Files…**: select the `.urdf` together with its mesh files (STL, DAE or OBJ).
   - Drag and drop the files onto the panel.
3. Mesh references such as `package://my_robot/meshes/link1.stl` or relative
   paths are matched to your files by path suffix. Missing meshes are reported,
   and those links fall back to generated geometry.

The kinematic chain runs from the root link to the deepest leaf. Fixed joints
are merged, and revolute, continuous and prismatic joints are supported. Xacro
files must be expanded first, for example
`xacro robot.urdf.xacro > robot.urdf`.

## ROS 2 bridge

1. Start rosbridge with `ros2 launch rosbridge_server rosbridge_websocket_launch.xml`.
2. In the **ROS 2 bridge** panel, set the URL (default `ws://localhost:9090`) and switch it on.
3. The simulator publishes joint states on `/joint_states` at about 30 Hz and
   accepts `sensor_msgs/JointState` commands on `/joint_command`. Both topics
   can be changed in the panel.

## Keyboard shortcuts

Shortcuts are ignored while you're typing in a field. Press <kbd>?</kbd> in the app to see the full list.

| Keys                                                        | Action                                          |
| ----------------------------------------------------------- | ----------------------------------------------- |
| <kbd>Space</kbd>                                            | Play / pause                                    |
| <kbd>.</kbd> / <kbd>,</kbd>                                 | Step to next / previous move                    |
| <kbd>H</kbd>                                                | Home position                                   |
| <kbd>C</kbd>                                                | Open / close the gripper, or toggle suction     |
| <kbd>1</kbd>–<kbd>9</kbd>                                   | Select joint                                    |
| <kbd>←</kbd> / <kbd>→</kbd>                                 | Jog selected joint (<kbd>Shift</kbd> ×10)       |
| <kbd>↑</kbd> / <kbd>↓</kbd>                                 | Jog TCP ±Z in base frame (<kbd>Shift</kbd> ×10) |
| <kbd>W</kbd> / <kbd>E</kbd> / <kbd>Q</kbd>                  | Gizmo translate / rotate / off                  |
| <kbd>F</kbd>                                                | Focus camera on TCP                             |
| <kbd>I</kbd>, Numpad 5 / 0                                  | Isometric view                                  |
| Numpad 1 / 3 / 7                                            | Front / side / top view                         |
| <kbd>T</kbd> / <kbd>G</kbd> / <kbd>L</kbd>                  | Joint frames / grid / trail                     |
| <kbd>P</kbd>                                                | Performance mode                                |
| <kbd>Shift</kbd>+<kbd>P</kbd>                               | Screenshot                                      |
| <kbd>Ctrl</kbd>+<kbd>S</kbd> / <kbd>Ctrl</kbd>+<kbd>O</kbd> | Save / open scene                               |
| <kbd>?</kbd>                                                | Shortcut help (<kbd>Esc</kbd> closes)           |

## Architecture

```
src/
├── core/    Pure TypeScript kinematics library: no React, Three.js or DOM
│            math · robot (DH, URDF, library) · kinematics · ik · trajectory
│            collision · workspace (+ Web Worker) · fileio
├── state/   zustand store: the single contract between scene and UI
├── scene/   React Three Fiber scene: robot, studio, effects, gizmos, overlays
├── ui/      Panels, teach pendant, plots, keyboard shortcuts
└── io/      Browser file I/O, screenshots, ROS 2 bridge
tests/       Independent verification suites (reference poses, round trips, continuity)
```

- `src/core` is deterministic and framework-free. The rest of the app uses it
  only through its public barrel (`@core`). ESLint enforces the boundaries
  between folders.
- The store recomputes forward kinematics, Jacobian analysis and collisions
  together on every joint update, so every consumer sees a consistent snapshot.
- Per-frame rendering reads the store directly in `useFrame`, so React doesn't
  re-render on every frame.

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the module contracts and shared types.

## Kinematics notes

- **Units**: metres, radians and seconds internally. The UI shows millimetres and degrees.
- **Frames**: the world frame is right-handed and **Z-up**. Three.js is Y-up,
  so the scene applies one −90° rotation about X, in one place.
- **DH**: both **standard** (distal) and **modified** (Craig, proximal)
  conventions are supported. Every robot, DH or URDF, compiles to the same
  generic serial-chain form.
- **Orientation**: roll/pitch/yaw is fixed-axis XYZ, `R = Rz(yaw)·Ry(pitch)·Rx(roll)`,
  as in URDF and ROS. Quaternions are stored `[x, y, z, w]` with `w ≥ 0`.
- **Jacobian**: geometric, 6×n, rows `[v; ω]`, in the base frame unless the tool frame is requested.

The equations, derivations (including the analytic IK branches) and the DH
tables for the built-in arms are in [docs/KINEMATICS.md](docs/KINEMATICS.md).

## Testing

- **Unit tests**: about 140 tests next to the code in `src/core`, at around 98% line coverage.
- **Cross-checking suites in `tests/`**:
  - forward kinematics against poses derived by hand and an independent DH implementation;
  - FK → IK → FK round trips;
  - analytic IK branches checked by FK;
  - the Jacobian against finite differences;
  - trajectory boundary conditions, continuity and limits;
  - collision distances against closed-form values;
  - file round trips.
- **CI**: runs lint, typecheck, tests and build on Ubuntu, Windows and macOS,
  then deploys `main` to GitHub Pages.

## Roadmap

- Joint-space path planning around obstacles (RRT-Connect)
- Blended or zone moves between program waypoints
- Tool (TCP) editor and payload definitions
- Dynamics: inverse dynamics and joint-torque plots from URDF inertials
- Additional analytic solvers (offset-wrist arms such as Kestrel C6)
- Recording playback to GIF and video
- Redundant (7-DOF) arm support with null-space control

## Contributing

Issues and pull requests are welcome. Please run `npm run lint`, `npm run typecheck`
and `npm test` before opening a PR.

## License

[MIT](LICENSE) © 2026 Edward Solly

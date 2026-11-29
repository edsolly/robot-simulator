/**
 * Program planner: turns a list of moves into one uniformly sampled joint
 * trajectory. Every move starts and ends at rest, so position and velocity are
 * continuous across move boundaries. Move durations are rounded up to a whole
 * number of samples (a longer duration only lowers velocities and
 * accelerations), so segment boundaries fall exactly on samples.
 */
import type {
  CircularMove,
  GraspInterval,
  GripperMove,
  Obstacle,
  Pose,
  JointMove,
  JointVector,
  LinearMove,
  Mat4,
  PlanIssue,
  PlanResult,
  Program,
  RobotModel,
  Trajectory,
  TrajectorySample,
  TrajectorySegment,
} from '../types';
import { mat4FromPose, poseFromMat4 } from '../math/quat';
import { mat4Multiply, mat4Translation } from '../math/mat4';
import { findGraspTarget } from '../robot/gripper';
import { tcpPose } from '../kinematics/fk';
import { clampToLimits, withinLimits } from '../robot/limits';
import { DEFAULT_IK_OPTIONS, solveIKInternal } from '../ik/dls';
import { syncSegment, trapezoidalTimeScaling } from './profiles';
import { circularCartesianPath, linearCartesianPath, type CartesianPath } from './cartesian';

export interface PlanOptions {
  /** Sample period (s). Default 0.01. */
  dt?: number;
  /** Obstacle layout used to detect grasps (Trajectory.grasps). */
  obstacles?: Obstacle[];
}

/** Gripper opening acceleration in full strokes per strokeTime² (max rate after 5 % of a stroke). */
const GRIPPER_ACCEL = 20;

const stepsFor = (duration: number, dt: number) => Math.max(1, Math.ceil(duration / dt - 1e-9));

const fmtTime = (t: number) => `${t.toFixed(2)} s`;

export const planProgram = (
  model: RobotModel,
  program: Program,
  opts: PlanOptions = {},
): PlanResult => {
  const dt = opts.dt !== undefined && opts.dt > 0 ? opts.dt : 0.01;
  const n = model.joints.length;
  const issues: PlanIssue[] = [];
  let fatal = false;
  const issue = (i: PlanIssue) => {
    issues.push(i);
  };

  if (!Array.isArray(program.start) || program.start.length !== n) {
    issue({
      moveId: '',
      kind: 'invalid-move',
      severity: 'error',
      message: `Program start has ${program.start?.length ?? 0} joint values; the robot has ${n}.`,
    });
    return { trajectory: null, issues };
  }

  let cursor = clampToLimits(model, program.start);
  if (!withinLimits(model, program.start, 1e-6)) {
    issue({
      moveId: '',
      kind: 'joint-limit',
      severity: 'warning',
      message: 'Program start configuration is outside the joint limits and was clamped.',
      time: 0,
    });
  }

  const q: JointVector[] = [cursor];
  const qd: JointVector[] = [new Array<number>(n).fill(0)];
  const qdd: JointVector[] = [new Array<number>(n).fill(0)];
  const segments: TrajectorySegment[] = [];
  const vmax = model.joints.map((j) => j.limits.maxVelocity);
  const amax = model.joints.map((j) => j.limits.maxAcceleration);

  // Gripper channel: opening per sample (constant 1 without a gripper).
  const spec = model.gripper;
  let opening = spec ? Math.max(0, Math.min(1, program.gripperStart ?? 1)) : 1;
  const gripper: number[] = [opening];

  const push = (s: TrajectorySample, g = opening) => {
    q.push(s.q);
    qd.push(s.qd);
    qdd.push(s.qdd);
    gripper.push(g);
  };

  // Grasp bookkeeping: current object poses (releases move them) and the held object.
  const objectPoses = new Map<string, Pose>((opts.obstacles ?? []).map((o) => [o.id, o.pose]));
  const grasps: GraspInterval[] = [];
  interface Holding {
    obstacleId: string;
    offset: Mat4;
    contactOpening: number;
    startIndex: number;
  }
  let holding: Holding | null = null;

  const rest = (): TrajectorySample => ({
    q: [...cursor],
    qd: new Array<number>(n).fill(0),
    qdd: new Array<number>(n).fill(0),
  });

  const planGripper = (m: GripperMove): boolean => {
    if (!(m.duration >= 0) || !Number.isFinite(m.duration)) {
      issue({
        moveId: m.id,
        kind: 'invalid-move',
        severity: 'error',
        message: 'Gripper move duration must be ≥ 0.',
      });
      return false;
    }
    if (m.action !== 'open' && m.action !== 'close') {
      issue({
        moveId: m.id,
        kind: 'invalid-move',
        severity: 'error',
        message: 'Gripper action must be "open" or "close".',
      });
      return false;
    }
    if (!spec) {
      issue({
        moveId: m.id,
        kind: 'invalid-move',
        severity: 'warning',
        message: 'This robot has no gripper; the gripper move acts as a wait.',
      });
      const steps = stepsFor(m.duration, dt);
      for (let k = 1; k <= steps; k++) push(rest());
      return true;
    }
    let target = m.action === 'open' ? 1 : 0;
    let found: ReturnType<typeof findGraspTarget> = null;
    if (m.action === 'close') {
      if (holding) target = holding.contactOpening;
      else if (opts.obstacles && opts.obstacles.length > 0) {
        const current = opts.obstacles.map((o) => ({
          ...o,
          pose: objectPoses.get(o.id) ?? o.pose,
        }));
        found = findGraspTarget(model, tcpPose(model, cursor), current);
        if (found) target = found.contactOpening;
      }
    } else if (holding) {
      // Release: the object stays where the TCP left it.
      const endIndex = q.length - 1;
      grasps.push({
        obstacleId: holding.obstacleId,
        startIndex: holding.startIndex,
        endIndex,
        offset: holding.offset,
      });
      objectPoses.set(
        holding.obstacleId,
        poseFromMat4(mat4Multiply(tcpPose(model, cursor), holding.offset)),
      );
      holding = null;
    }
    const from = opening;
    const delta = Math.abs(target - from);
    // Opening rate never exceeds 1/strokeTime (a full stroke takes strokeTime);
    // a short acceleration phase keeps the ramp smooth.
    const ramp =
      delta > 1e-12
        ? trapezoidalTimeScaling(
            1 / (spec.strokeTime * delta),
            GRIPPER_ACCEL / (spec.strokeTime * spec.strokeTime * delta),
          )
        : null;
    const stroke = ramp?.duration ?? 0;
    const steps = stepsFor(Math.max(m.duration, stroke), dt);
    const first = q.length;
    for (let k = 1; k <= steps; k++) {
      const s = ramp ? ramp.at(k * dt)[0] : 1;
      push(rest(), from + (target - from) * s);
    }
    gripper[gripper.length - 1] = target;
    opening = target;
    if (found) {
      // Attached at the first sample where the opening reaches the contact
      // opening (the finger boxes then just touch the part).
      let contact = q.length - 1;
      for (let i = first; i < q.length; i++) {
        if (Math.abs(gripper[i]! - target) <= 1e-12) {
          contact = i;
          break;
        }
      }
      holding = { ...found, startIndex: contact };
    }
    return true;
  };

  const ikOpts = { ...DEFAULT_IK_OPTIONS, maxIterations: 60 };

  const planJoint = (m: JointMove): boolean => {
    if (!Array.isArray(m.target?.q) || m.target.q.length !== n) {
      issue({
        moveId: m.id,
        kind: 'invalid-move',
        severity: 'error',
        message: `Joint move target needs ${n} joint values.`,
      });
      return false;
    }
    if (!(m.speed > 0)) {
      issue({
        moveId: m.id,
        kind: 'invalid-move',
        severity: 'error',
        message: 'Speed must be > 0.',
      });
      return false;
    }
    let target = m.target.q;
    if (!withinLimits(model, target, 1e-6)) {
      issue({
        moveId: m.id,
        kind: 'joint-limit',
        severity: 'error',
        message: 'Target configuration is outside the joint limits; it was clamped.',
        time: (q.length - 1) * dt,
      });
      target = clampToLimits(model, target);
    }
    const speed = Math.min(1, m.speed);
    const v = vmax.map((x) => x * speed);
    const a = amax.map((x) => x * speed);
    const minDur = m.duration !== undefined && m.duration > 0 ? m.duration : 0;
    const first = syncSegment(cursor, target, v, a, m.profile, minDur);
    const steps = stepsFor(first.duration, dt);
    const seg = syncSegment(cursor, target, v, a, m.profile, steps * dt);
    for (let k = 1; k <= steps; k++) {
      const s = seg.sample(k * dt);
      if (k === steps) push({ q: [...target], qd: s.qd, qdd: s.qdd });
      else push(s);
    }
    cursor = [...target];
    return true;
  };

  const planCartesian = (m: LinearMove | CircularMove): boolean => {
    if (!(m.speed > 0) || !(m.acceleration > 0)) {
      issue({
        moveId: m.id,
        kind: 'invalid-move',
        severity: 'error',
        message: 'Speed and acceleration must be > 0.',
      });
      return false;
    }
    const startT = tcpPose(model, cursor);
    const endT = mat4FromPose(m.target.pose);
    let path: CartesianPath;
    try {
      if (m.type === 'linear') {
        const first = linearCartesianPath(startT, endT, m.speed, m.acceleration);
        path = linearCartesianPath(startT, endT, m.speed, m.acceleration, {
          minDuration: stepsFor(first.duration, dt) * dt,
        });
      } else {
        const via = mat4FromPose(m.via.pose);
        const first = circularCartesianPath(startT, via, endT, m.speed, m.acceleration);
        path = circularCartesianPath(startT, via, endT, m.speed, m.acceleration, {
          minDuration: stepsFor(first.duration, dt) * dt,
        });
      }
    } catch (e) {
      issue({
        moveId: m.id,
        kind: 'invalid-move',
        severity: 'error',
        message: e instanceof Error ? e.message : String(e),
      });
      return false;
    }
    const steps = stepsFor(path.duration, dt);
    const t0 = (q.length - 1) * dt;
    const P: JointVector[] = [cursor];
    let reported = { reach: false, jump: false, vel: false };
    // After a failed sample, use a small iteration budget until IK succeeds
    // again, so long unreachable stretches stay cheap.
    let failing = false;
    for (let k = 1; k <= steps; k++) {
      const pose: Mat4 = path.poseAt(k * dt);
      const prev = P[k - 1]!;
      const res = solveIKInternal(
        model,
        pose,
        prev,
        failing ? { ...ikOpts, maxIterations: 6 } : ikOpts,
        { restarts: 0 },
      );
      failing = !res.success;
      if (!res.success && !reported.reach) {
        reported = { ...reported, reach: true };
        const free = solveIKInternal(
          model,
          pose,
          prev,
          { ...ikOpts, respectLimits: false },
          { restarts: 0 },
        );
        const limited = free.success;
        issue({
          moveId: m.id,
          kind: limited ? 'joint-limit' : 'unreachable',
          severity: 'error',
          message: limited
            ? `Path requires leaving the joint limits at ${fmtTime(t0 + k * dt)}.`
            : `Path point at ${fmtTime(t0 + k * dt)} is unreachable (error ${(res.positionError * 1000).toFixed(1)} mm).`,
          time: t0 + k * dt,
        });
      }
      P.push(res.q);
    }
    // Finite-difference derivatives; the path starts and ends at rest.
    const vel: JointVector[] = P.map(() => new Array<number>(n).fill(0));
    const acc: JointVector[] = P.map(() => new Array<number>(n).fill(0));
    for (let k = 1; k < steps; k++) {
      for (let j = 0; j < n; j++) {
        vel[k]![j] = (P[k + 1]![j]! - P[k - 1]![j]!) / (2 * dt);
        acc[k]![j] = (P[k + 1]![j]! - 2 * P[k]![j]! + P[k - 1]![j]!) / (dt * dt);
      }
    }
    for (let j = 0; j < n; j++) {
      acc[steps]![j] = steps > 1 ? (vel[steps]![j]! - vel[steps - 1]![j]!) / dt : 0;
    }
    for (let k = 1; k <= steps; k++) {
      for (let j = 0; j < n; j++) {
        const dq = Math.abs(P[k]![j]! - P[k - 1]![j]!);
        if (!reported.jump && dq > Math.max(0.25, 10 * vmax[j]! * dt)) {
          reported = { ...reported, jump: true };
          issue({
            moveId: m.id,
            kind: 'configuration-jump',
            severity: 'error',
            message: `Joint ${model.joints[j]!.name} jumps ${dq.toFixed(2)} at ${fmtTime(t0 + k * dt)} (configuration change or singularity).`,
            time: t0 + k * dt,
          });
        }
        if (!reported.vel && Math.abs(vel[k]![j]!) > vmax[j]! * 1.001) {
          reported = { ...reported, vel: true };
          issue({
            moveId: m.id,
            kind: 'velocity-limit',
            severity: 'warning',
            message: `Joint ${model.joints[j]!.name} exceeds its velocity limit at ${fmtTime(t0 + k * dt)}; reduce the move speed.`,
            time: t0 + k * dt,
          });
        }
      }
      push({ q: P[k]!, qd: vel[k]!, qdd: acc[k]! });
    }
    cursor = [...P[steps]!];
    if (
      Array.isArray(m.target.q) &&
      m.target.q.length === n &&
      m.target.q.some((v, j) => Math.abs(v - cursor[j]!) > 1e-2)
    ) {
      issue({
        moveId: m.id,
        kind: 'configuration-jump',
        severity: 'warning',
        message: 'Move ends in a different joint configuration from the taught one.',
        time: t0 + steps * dt,
      });
    }
    return true;
  };

  for (const m of program.moves) {
    const startIndex = q.length;
    let ok: boolean;
    switch (m.type) {
      case 'joint':
        ok = planJoint(m);
        break;
      case 'linear':
      case 'circular':
        ok = planCartesian(m);
        break;
      case 'gripper':
        ok = planGripper(m);
        break;
      case 'wait': {
        ok = m.duration >= 0 && Number.isFinite(m.duration);
        if (!ok) {
          issue({
            moveId: m.id,
            kind: 'invalid-move',
            severity: 'error',
            message: 'Wait duration must be ≥ 0.',
          });
          break;
        }
        const steps = stepsFor(m.duration, dt);
        for (let k = 1; k <= steps; k++) {
          push({
            q: [...cursor],
            qd: new Array<number>(n).fill(0),
            qdd: new Array<number>(n).fill(0),
          });
        }
        break;
      }
      default:
        issue({
          moveId: (m as { id?: string }).id ?? '',
          kind: 'invalid-move',
          severity: 'error',
          message: 'Unknown move type.',
        });
        ok = false;
    }
    if (!ok) {
      fatal = true;
      continue;
    }
    segments.push({ moveId: m.id, startIndex, endIndex: q.length - 1 });
  }

  if (fatal) return { trajectory: null, issues };

  const N = q.length;
  // Assigned inside planGripper; read through a widened alias.
  const stillHeld = holding as Holding | null;
  if (stillHeld) {
    grasps.push({
      obstacleId: stillHeld.obstacleId,
      startIndex: stillHeld.startIndex,
      endIndex: N - 1,
      offset: stillHeld.offset,
    });
  }
  // World poses of carried objects for every sample of each grasp interval.
  for (const g of grasps) {
    const count = g.endIndex - g.startIndex + 1;
    const poses = new Float64Array(7 * count);
    for (let k = 0; k < count; k++) {
      const pose = poseFromMat4(mat4Multiply(tcpPose(model, q[g.startIndex + k]!), g.offset));
      poses.set([...pose.position, ...pose.quaternion], 7 * k);
    }
    g.poses = poses;
  }
  const t = new Float64Array(N);
  const tcp = new Float32Array(3 * N);
  for (let i = 0; i < N; i++) {
    t[i] = i * dt;
    tcp.set(mat4Translation(tcpPose(model, q[i]!)), 3 * i);
  }
  const trajectory: Trajectory = {
    dt,
    duration: (N - 1) * dt,
    t,
    q,
    qd,
    qdd,
    tcp,
    segments,
    gripper: Float32Array.from(gripper),
    grasps,
  };
  return { trajectory, issues };
};

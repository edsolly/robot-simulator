/**
 * Numerical IK by damped least squares (Levenberg–Marquardt style).
 *
 *   e  = [ p* − p ;  w · log(R* Rᵀ) ]           (weighted 6-vector, world frame)
 *   Jw = [ Jv ; w · Jω ]
 *   Δq = Σ_i σ_i / (σ_i² + λ² + μ) · (u_iᵀ e) · v_i      (SVD of Jw)
 *
 * λ² = λ0² (1 − (σ_min/ε)²) when σ_min < ε, else 0 (singular-value-based damping
 * that only engages near singularities); μ is a Levenberg–Marquardt term raised
 * when a step fails to reduce ‖e‖ and relaxed when it succeeds. Steps are
 * scaled so no joint moves more than a fixed amount per iteration, joints that
 * sit on a limit and are pushed outwards are removed from the solve (active
 * set), and a backtracking line search guarantees monotone descent. When an
 * attempt stalls without converging, the solver restarts from deterministic
 * pseudo-random configurations and returns the best result.
 */
import type {
  IKOptions,
  IKResult,
  IKTargetMode,
  JointVector,
  Mat4,
  RobotModel,
  Vec3,
} from '../types';
import { matCreate, svd } from '../math/linalg';
import { mat4Translation } from '../math/mat4';
import { rotationAngleBetween, rotationErrorVector } from '../math/rotations';
import { createRng } from '../math/prng';
import { vCross, vDot, vNorm, vScale, vSub } from '../math/vec3';
import { mat4Column } from '../math/mat4';
import { defaultIKTargetMode } from '../robot/gripper';
import { forwardKinematics, tcpPose } from '../kinematics/fk';
import { jacobianFromFK } from '../kinematics/jacobian';
import { randomConfiguration } from '../robot/geometry';

export const DEFAULT_IK_OPTIONS: IKOptions = {
  maxIterations: 100,
  positionTolerance: 1e-5,
  orientationTolerance: 1e-4,
  damping: 0.05,
  orientationWeight: 0.3,
  positionOnly: false,
  respectLimits: true,
};

export interface DLSExtra {
  /** Restarts after a stalled attempt (default 6): two perturbations of the best configuration, then random ones. */
  restarts?: number;
  /** PRNG seed for restart configurations. */
  seed?: number;
}

/** Singular value below which damping engages (units of the weighted Jacobian, m). */
const EPS_SIGMA = 0.08;
/** Weighted error norm (m) below which the singularity damping is scaled down. */
const ERR_DAMP_SCALE = 0.02;
const MAX_STEP_REVOLUTE = 0.5;
const MAX_STEP_PRISMATIC = 0.15;

const clampQ = (model: RobotModel, q: number[]): number[] =>
  q.map((v, i) => {
    const l = model.joints[i]!.limits;
    return Math.min(l.max, Math.max(l.min, v));
  });

/** Active constraint set: positionOnly ⇒ 'position', else targetMode, else the model default. */
export const resolveTargetMode = (model: RobotModel, opts: Partial<IKOptions>): IKTargetMode =>
  opts.positionOnly ? 'position' : (opts.targetMode ?? defaultIKTargetMode(model));

/** Angle (rad) between the z axes of two transforms. */
export const axisAngleBetween = (a: Mat4, b: Mat4): number => {
  const za = mat4Column(a, 2);
  const zb = mat4Column(b, 2);
  return Math.atan2(vNorm(vCross(za, zb)), vDot(za, zb));
};

/**
 * Rotation vector (world) of the smallest rotation taking the z axis of
 * `from` onto the z axis of `to`; perpendicular to from's z axis.
 */
export const axisErrorVector = (from: Mat4, to: Mat4): Vec3 => {
  const za = mat4Column(from, 2);
  const zb = mat4Column(to, 2);
  const c = vCross(za, zb);
  const s = vNorm(c);
  const angle = Math.atan2(s, vDot(za, zb));
  if (s < 1e-12) {
    // Aligned (no error) or exactly opposite (rotate about from's x axis).
    return angle < 1 ? [0, 0, 0] : vScale(mat4Column(from, 0), angle);
  }
  return vScale(c, angle / s);
};

/**
 * Pose errors of configuration q against target. `orientation` is the full
 * rotation angle for 'pose' and 'position', the approach-axis angle for
 * 'position-axis'.
 */
export const poseErrors = (
  model: RobotModel,
  q: JointVector,
  target: Mat4,
  mode: IKTargetMode = 'pose',
): { position: number; orientation: number } => {
  const T = tcpPose(model, q);
  return {
    position: vNorm(vSub(mat4Translation(target), mat4Translation(T))),
    orientation:
      mode === 'position-axis' ? axisAngleBetween(T, target) : rotationAngleBetween(T, target),
  };
};

interface Attempt {
  q: number[];
  cost: number;
  iterations: number;
  success: boolean;
}

export const solveIKInternal = (
  model: RobotModel,
  target: Mat4,
  seed: JointVector,
  opts: IKOptions,
  extra: DLSExtra = {},
): IKResult => {
  const n = model.joints.length;
  const w = opts.orientationWeight;
  const mode = resolveTargetMode(model, opts);
  const rows = mode === 'pose' ? 6 : mode === 'position-axis' ? 5 : 3;
  const pt = mat4Translation(target);

  const errorOf = (q: number[]) => {
    const fk = forwardKinematics(model, q);
    const p = mat4Translation(fk.tcp);
    const dp = vSub(pt, p);
    const e = [dp[0], dp[1], dp[2]];
    let ori: number;
    if (mode === 'pose') {
      const dw = rotationErrorVector(fk.tcp, target);
      e.push(w * dw[0], w * dw[1], w * dw[2]);
      ori = vNorm(dw);
    } else if (mode === 'position-axis') {
      // Axis error projected on the TCP x and y axes (it is ⊥ to TCP z).
      const a = axisErrorVector(fk.tcp, target);
      e.push(w * vDot(mat4Column(fk.tcp, 0), a), w * vDot(mat4Column(fk.tcp, 1), a));
      ori = vNorm(a);
    } else {
      ori = rotationAngleBetween(fk.tcp, target);
    }
    const pos = vNorm(dp);
    const cost = e.reduce((s, v) => s + v * v, 0);
    const converged =
      pos <= opts.positionTolerance && (mode === 'position' || ori <= opts.orientationTolerance);
    return { fk, e, cost, pos, ori, converged };
  };

  /** Constraint Jacobian rows (weighted) matching errorOf's rows. */
  const constraintJacobian = (fk: ReturnType<typeof errorOf>['fk']) => {
    const Jw = jacobianFromFK(model, fk);
    if (mode !== 'position-axis') return Jw;
    const out = matCreate(5, n);
    out.data.set(Jw.data.subarray(0, 3 * n));
    const x = mat4Column(fk.tcp, 0);
    const y = mat4Column(fk.tcp, 1);
    for (let c = 0; c < n; c++) {
      const wx = Jw.data[3 * n + c]!,
        wy = Jw.data[4 * n + c]!,
        wz = Jw.data[5 * n + c]!;
      // Weighted by w below together with the other angular rows.
      out.data[3 * n + c] = x[0] * wx + x[1] * wy + x[2] * wz;
      out.data[4 * n + c] = y[0] * wx + y[1] * wy + y[2] * wz;
    }
    return out;
  };

  const runAttempt = (start: number[], budget: number): Attempt => {
    let q = opts.respectLimits ? clampQ(model, start) : [...start];
    let cur = errorOf(q);
    let mu = 0;
    let stall = 0;
    let it = 0;
    for (; it < budget && !cur.converged; it++) {
      const Jfull = constraintJacobian(cur.fk);
      const blocked = new Array<boolean>(n).fill(false);
      let dq: number[] = new Array<number>(n).fill(0);
      for (let pass = 0; pass < 3; pass++) {
        const J = matCreate(rows, n);
        for (let r = 0; r < rows; r++)
          for (let c = 0; c < n; c++) {
            J.data[r * n + c] = blocked[c] ? 0 : Jfull.data[r * n + c]! * (r >= 3 ? w : 1);
          }
        const { U, S, V } = svd(J);
        const k = S.length;
        const smin = k < rows ? 0 : S[k - 1]!;
        const ratio = smin / EPS_SIGMA;
        // Damping fades out as the error vanishes so the final steps are
        // Gauss–Newton steps even close to a singularity.
        const errScale = Math.min(1, Math.sqrt(cur.cost) / ERR_DAMP_SCALE);
        const lambda2 =
          smin < EPS_SIGMA ? opts.damping * opts.damping * (1 - ratio * ratio) * errScale : 0;
        dq = new Array<number>(n).fill(0);
        for (let s = 0; s < k; s++) {
          const sigma = S[s]!;
          if (sigma < 1e-12) continue;
          let ue = 0;
          for (let r = 0; r < rows; r++) ue += U.data[r * k + s]! * cur.e[r]!;
          const f = (sigma / (sigma * sigma + lambda2 + mu)) * ue;
          for (let c = 0; c < n; c++) dq[c]! += f * V.data[c * k + s]!;
        }
        if (!opts.respectLimits) break;
        // Active set: drop joints pinned at a limit and pushed further out.
        let changed = false;
        for (let c = 0; c < n; c++) {
          if (blocked[c]) continue;
          const l = model.joints[c]!.limits;
          if ((q[c]! <= l.min + 1e-12 && dq[c]! < 0) || (q[c]! >= l.max - 1e-12 && dq[c]! > 0)) {
            blocked[c] = true;
            changed = true;
          }
        }
        if (!changed) break;
      }
      // Step limiting.
      let scale = 1;
      for (let c = 0; c < n; c++) {
        const lim = model.joints[c]!.type === 'revolute' ? MAX_STEP_REVOLUTE : MAX_STEP_PRISMATIC;
        const a = Math.abs(dq[c]!);
        if (a * scale > lim) scale = lim / a;
      }
      // Backtracking line search.
      let accepted = false;
      let alpha = scale;
      for (let ls = 0; ls < 5; ls++, alpha *= 0.5) {
        let cand = q.map((v, c) => v + alpha * dq[c]!);
        if (opts.respectLimits) cand = clampQ(model, cand);
        const next = errorOf(cand);
        if (next.cost < cur.cost) {
          const improvement = (cur.cost - next.cost) / Math.max(cur.cost, 1e-300);
          q = cand;
          cur = next;
          accepted = true;
          stall = improvement < 1e-5 ? stall + 1 : 0;
          break;
        }
      }
      if (accepted) mu = mu * 0.3;
      else {
        mu = Math.max(mu * 10, 1e-6);
        stall++;
      }
      if (stall >= 12 || mu > 1e3) {
        it++;
        break;
      }
    }
    return { q, cost: cur.cost, iterations: it, success: cur.converged };
  };

  const restarts = extra.restarts ?? 6;
  const rng = createRng(extra.seed ?? 0x5eed);
  const seedQ = model.joints.map((_, i) => seed[i] ?? model.home[i] ?? 0);
  let best = runAttempt(seedQ, opts.maxIterations);
  let iterations = best.iterations;
  for (let r = 0; r < restarts && !best.success; r++) {
    const start =
      r < 2 ? best.q.map((v) => v + (rng() - 0.5) * 1.2) : randomConfiguration(model.joints, rng);
    const att = runAttempt(start, opts.maxIterations);
    iterations += att.iterations;
    if (att.success || att.cost < best.cost) best = att;
  }
  const err = poseErrors(model, best.q, target, mode);
  const success =
    err.position <= opts.positionTolerance &&
    (mode === 'position' || err.orientation <= opts.orientationTolerance);
  return {
    q: best.q,
    success,
    iterations,
    positionError: err.position,
    orientationError: err.orientation,
  };
};

export const solveIK = (
  model: RobotModel,
  target: Mat4,
  seed: JointVector,
  opts: Partial<IKOptions> = {},
): IKResult => solveIKInternal(model, target, seed, { ...DEFAULT_IK_OPTIONS, ...opts });

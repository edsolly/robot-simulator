/**
 * Closed-form IK for 6R arms with a spherical wrist in the common industrial
 * layout (standard DH after conversion):
 *
 *   row 1: α1 = ±π/2, any a1, d1        row 4: a4 = 0, α4 = ±π/2, any d4
 *   row 2: α2 = 0 (axes 2 ∥ 3), a2 ≠ 0  row 5: a5 = 0, d5 = 0, α5 = ±π/2
 *   row 3: any a3, α3, d3               row 6: any a6, α6, d6
 *
 * Modified-DH tables are converted to this standard form first. The position
 * of the wrist centre depends on q1..q3 only and decouples into
 *   (1) joint 1 from the lateral-offset constraint,
 *   (2) a planar two-link problem for q2, q3,
 * and the wrist angles q4..q6 follow from R36 = R03ᵀ · R06 (Z–X–Z-type
 * decomposition). Every candidate is verified by forward kinematics and
 * polished with at most five DLS iterations; candidates with a residual above
 * 1e-6 m / 1e-6 rad are discarded.
 *
 * 5R arms (yaw, pitch, pitch, roll, pitch) use the same rows 1-4; the target
 * is position + approach axis. The wrist centre (intersection of axes 4 and 5)
 * lies on the TCP approach axis, so p_wc = p − d·a fixes joints 1-3, and
 * joints 4, 5 turn the hand's approach direction onto the target axis.
 */
import type {
  AnalyticSolution,
  IKBranch,
  IKOptions,
  IKTargetMode,
  Mat4,
  RobotModel,
  Vec3,
} from '../types';
import {
  mat4Chain,
  mat4FromTranslation,
  mat4Identity,
  mat4InvertRigid,
  mat4Multiply,
  mat4RotX,
  mat4RotZ,
  mat4Translation,
  mat4TransformPoint,
  mat4TransformVector,
  mat4TransformVectorTransposed,
} from '../math/mat4';
import { vCross, vDot, vNorm, vScale, vSub } from '../math/vec3';
import { forwardKinematics } from '../kinematics/fk';
import { normalizeIntoLimits } from '../robot/limits';
import { wristPoint } from '../robot/geometry';
import { DEFAULT_IK_OPTIONS, poseErrors, solveIKInternal } from './dls';

interface StdRow {
  a: number;
  alpha: number;
  d: number;
  theta: number;
}

interface Canonical {
  /** Transform from the base frame L_0 to the frame of joint 1 (standard form). */
  P: Mat4;
  rows: StdRow[];
}

const TOL = 1e-9;
const near = (x: number, y: number, tol = 1e-9) => Math.abs(x - y) <= tol;

/** Standard-DH description of the model's chain, or null if it has no DH source. */
const canonicalOf = (model: RobotModel): Canonical | null => {
  const src = model.source;
  if (src.kind !== 'dh' || (src.rows.length !== 6 && src.rows.length !== 5)) return null;
  if (src.rows.some((r) => r.type !== 'revolute')) return null;
  if (src.convention === 'standard') {
    return {
      P: mat4Identity(),
      rows: src.rows.map(({ a, alpha, d, theta }) => ({ a, alpha, d, theta })),
    };
  }
  // Modified: Π Rx(α_{i−1})Tx(a_{i−1})Rz(θ_i)Tz(d_i) = Rx(α0)Tx(a0) · Π Rz(θ_i)Tz(d_i)Tx(a_i)Rx(α_i)
  // with (a_i, α_i) taken from the next row and zero for the last one.
  const r0 = src.rows[0]!;
  return {
    P: mat4Chain(mat4RotX(r0.alpha), mat4FromTranslation([r0.a, 0, 0])),
    rows: src.rows.map((r, i) => {
      const next = src.rows[i + 1];
      return { a: next?.a ?? 0, alpha: next?.alpha ?? 0, d: r.d, theta: r.theta };
    }),
  };
};

const sinIsUnit = (a: number) => near(Math.abs(Math.sin(a)), 1, 1e-9);

/** Checks shared by both layouts: rows 1-4 (shoulder, parallel elbow, wrist centre on axis 4). */
const checkArm = (c: Canonical): boolean => {
  const [r1, r2, r3, r4] = c.rows as [StdRow, StdRow, StdRow, StdRow];
  if (!sinIsUnit(r1.alpha) || !sinIsUnit(r4.alpha)) return false;
  if (!near(Math.sin(r2.alpha), 0) || Math.cos(r2.alpha) < 0) return false;
  if (!near(r4.a, 0)) return false;
  if (Math.abs(r2.a) < 1e-6) return false;
  const v = forearmVector(r3, r4);
  return Math.hypot(v[0], v[1]) > 1e-6;
};

/** Geometry check for the 6-joint spherical-wrist layout (independent of joint limits). */
const checkLayout6 = (c: Canonical): boolean => {
  const r5 = c.rows[4]!;
  return checkArm(c) && sinIsUnit(r5.alpha) && near(r5.a, 0) && near(r5.d, 0);
};

/**
 * 5-joint hand: transform from frame 4 (after joint 5's rotation) to the TCP,
 * G = Tz(d5)·Tx(a5)·Rx(α5)·tool. Returns the wrist centre in TCP coordinates
 * and the TCP approach axis in frame-4 coordinates.
 */
const hand5 = (c: Canonical, tool: Mat4) => {
  const r5 = c.rows[4]!;
  const G = mat4Chain(
    mat4FromTranslation([0, 0, r5.d]),
    mat4FromTranslation([r5.a, 0, 0]),
    mat4RotX(r5.alpha),
    tool,
  );
  return { centre: mat4Translation(mat4InvertRigid(G)), h: [G[8]!, G[9]!, G[10]!] as Vec3 };
};

/** Geometry check for the 5-joint layout: the wrist centre lies on the TCP approach axis. */
const checkLayout5 = (c: Canonical, tool: Mat4): boolean => {
  if (!checkArm(c)) return false;
  const { centre, h } = hand5(c, tool);
  return Math.hypot(centre[0], centre[1]) < 1e-9 && Math.hypot(h[0], h[1]) > 1e-6;
};

/** Wrist centre expressed in frame 2 after joint 3's rotation: Tz(d3)Tx(a3)Rx(α3)·(0,0,d4). */
const forearmVector = (r3: StdRow, r4: StdRow): Vec3 => [
  r3.a,
  -Math.sin(r3.alpha) * r4.d,
  r3.d + Math.cos(r3.alpha) * r4.d,
];

export const supportsAnalyticIK = (model: RobotModel): boolean => {
  const n = model.joints.length;
  if (!model.joints.every((j) => j.type === 'revolute')) return false;
  const c = canonicalOf(model);
  if (!c || c.rows.length !== n) return false;
  if (n === 6) return model.meta.sphericalWrist && checkLayout6(c);
  if (n === 5) return checkLayout5(c, model.tool);
  return false;
};

/** Row-major 3×3 helpers on the rotation block of Mat4s. */
const rot = (m: Mat4, r: number, c: number) => m[c * 4 + r]!;

const sign = (x: number) => (x >= 0 ? 1 : -1);

interface RawCandidate {
  phi: number[];
  shoulder: IKBranch['shoulder'];
}

interface ArmSolution {
  phi1: number;
  phi2: number;
  phi3: number;
  shoulder: IKBranch['shoulder'];
  /** Rotation of frame 3 in frame P. */
  R03: Mat4;
}

/** Joints 1-3 placing the wrist centre (frame P coordinates) at p; up to 4 solutions. */
const armSolutions = (c: Canonical, p: Vec3): ArmSolution[] => {
  const [r1, r2, r3, r4] = c.rows as [StdRow, StdRow, StdRow, StdRow];
  const v = forearmVector(r3, r4);
  const h = r2.d + v[2];
  const ell = Math.hypot(v[0], v[1]);
  const gamma = Math.atan2(v[1], v[0]);
  const s1 = Math.sin(r1.alpha);
  const k = -s1 * h;

  const r = Math.hypot(p[0], p[1]);
  const psi = Math.atan2(p[1], p[0]);
  const phi1s: { phi1: number; shoulder: IKBranch['shoulder'] }[] = [];
  if (r < 1e-9 && Math.abs(k) < 1e-9) {
    // Wrist centre on axis 1: joint 1 is free; report two representative values.
    phi1s.push({ phi1: 0, shoulder: 'right' }, { phi1: Math.PI, shoulder: 'left' });
  } else {
    if (r < Math.abs(k) - TOL) return [];
    const asn = Math.asin(Math.max(-1, Math.min(1, k / r)));
    phi1s.push(
      { phi1: psi - asn, shoulder: 'right' },
      { phi1: psi - Math.PI + asn, shoulder: 'left' },
    );
  }

  const out: ArmSolution[] = [];
  for (const { phi1, shoulder } of phi1s) {
    const c1 = Math.cos(phi1),
      sn1 = Math.sin(phi1);
    const ux = c1 * p[0] + sn1 * p[1] - r1.a;
    const uy = -sn1 * p[0] + c1 * p[1];
    const uz = p[2] - r1.d;
    const ca = Math.cos(r1.alpha);
    const X = ux;
    const Y = ca * uy + s1 * uz;
    const D = (X * X + Y * Y - r2.a * r2.a - ell * ell) / (2 * r2.a * ell);
    if (Math.abs(D) > 1 + 1e-9) continue;
    const acosD = Math.acos(Math.max(-1, Math.min(1, D)));
    const betas = acosD < 1e-12 ? [0] : Math.PI - acosD < 1e-12 ? [Math.PI] : [acosD, -acosD];
    for (const beta of betas) {
      const phi2 = Math.atan2(Y, X) - Math.atan2(ell * Math.sin(beta), r2.a + ell * Math.cos(beta));
      const phi3 = beta - gamma;
      const R03 = mat4Chain(
        mat4RotZ(phi1),
        mat4RotX(r1.alpha),
        mat4RotZ(phi2),
        mat4RotX(r2.alpha),
        mat4RotZ(phi3),
        mat4RotX(r3.alpha),
      );
      out.push({ phi1, phi2, phi3, shoulder, R03 });
    }
  }
  return out;
};

/** 6-joint candidates (φ = q + θ) for a flange pose F expressed in frame P. */
const candidates6 = (c: Canonical, F: Mat4): RawCandidate[] => {
  const [, , , r4, r5, r6] = c.rows as [StdRow, StdRow, StdRow, StdRow, StdRow, StdRow];
  const T6 = mat4Chain(
    mat4FromTranslation([0, 0, r6.d]),
    mat4FromTranslation([r6.a, 0, 0]),
    mat4RotX(r6.alpha),
  );
  const p = mat4TransformPoint(F, mat4Translation(mat4InvertRigid(T6)));
  const s4 = sign(Math.sin(r4.alpha));
  const s5 = sign(Math.sin(r5.alpha));
  const out: RawCandidate[] = [];
  for (const { phi1, phi2, phi3, shoulder, R03 } of armSolutions(c, p)) {
    // M = R03ᵀ · R06 · Rx(α6)ᵀ = Rz(φ4) Rx(α4) Rz(φ5) Rx(α5) Rz(φ6)
    const M = mat4Multiply(mat4Multiply(mat4InvertRigid(R03), F), mat4RotX(-r6.alpha));
    const m13 = rot(M, 0, 2),
      m23 = rot(M, 1, 2),
      m33 = rot(M, 2, 2);
    const m31 = rot(M, 2, 0),
      m32 = rot(M, 2, 1);
    const hyp = Math.hypot(m13, m23);
    const c5 = -s4 * s5 * m33;
    if (hyp < 1e-9) {
      // Wrist singular: only φ4 + φ6 (or φ4 − φ6) is determined; choose φ4 = 0.
      const phi5 = Math.atan2(0, c5);
      const W = mat4Chain(mat4RotX(r4.alpha), mat4RotZ(phi5), mat4RotX(r5.alpha));
      const R = mat4Multiply(mat4InvertRigid(W), M);
      const phi6 = Math.atan2(rot(R, 1, 0), rot(R, 0, 0));
      out.push({ phi: [phi1, phi2, phi3, 0, phi5, phi6], shoulder });
      continue;
    }
    for (const s of [1, -1]) {
      const phi5 = Math.atan2(s * hyp, c5);
      const sg = s5 * s;
      const phi4 = Math.atan2(sg * m23, sg * m13);
      const tau = s4 * s;
      const phi6 = Math.atan2(-tau * m32, tau * m31);
      out.push({ phi: [phi1, phi2, phi3, phi4, phi5, phi6], shoulder });
    }
  }
  return out;
};

/**
 * 5-joint candidates for a TCP pose T expressed in frame P: the wrist centre
 * is fixed on the approach axis, joints 1-3 place it, then joints 4 (roll) and
 * 5 (pitch) turn the hand's approach direction h onto the target axis:
 * Rz(φ4)·Rx(α4)·Rz(φ5)·h = a₃ (target axis in frame 3).
 */
const candidates5 = (c: Canonical, T: Mat4, tool: Mat4): RawCandidate[] => {
  const r4 = c.rows[3]!;
  const { centre, h } = hand5(c, tool);
  const p = mat4TransformPoint(T, centre);
  const aP: Vec3 = [T[8]!, T[9]!, T[10]!];
  const s4 = sign(Math.sin(r4.alpha));
  const rho = Math.hypot(h[0], h[1]);
  const delta = Math.atan2(h[1], h[0]);
  const out: RawCandidate[] = [];
  for (const { phi1, phi2, phi3, shoulder, R03 } of armSolutions(c, p)) {
    const a3 = mat4TransformVectorTransposed(R03, aP);
    const sv = (s4 * a3[2]) / rho;
    if (Math.abs(sv) > 1 + 1e-9) continue;
    const as = Math.asin(Math.max(-1, Math.min(1, sv)));
    const phi5s =
      Math.abs(Math.abs(as) - Math.PI / 2) < 1e-12
        ? [as - delta]
        : [as - delta, Math.PI - as - delta];
    for (const phi5 of phi5s) {
      const ux = Math.cos(phi5) * h[0] - Math.sin(phi5) * h[1];
      const uy = -s4 * h[2];
      // Approach parallel to the roll axis (wrist singular): φ4 is free, choose 0.
      const phi4 = Math.hypot(ux, uy) < 1e-9 ? 0 : Math.atan2(a3[1], a3[0]) - Math.atan2(uy, ux);
      out.push({ phi: [phi1, phi2, phi3, phi4, phi5], shoulder });
    }
  }
  return out;
};

/** Elbow label from the geometry of a solved configuration (world frame, Z up). */
const elbowLabel = (model: RobotModel, q: number[]): IKBranch['elbow'] => {
  const fk = forwardKinematics(model, q);
  const s = mat4Translation(fk.jointFrames[1]!);
  const e = mat4Translation(fk.jointFrames[2]!);
  const w = wristPoint(model, fk.jointFrames) ?? mat4Translation(fk.flange);
  const n = mat4TransformVector(fk.jointFrames[1]!, model.joints[1]!.axis);
  const d = vSub(w, s);
  let perp = vCross(n, d);
  if (Math.abs(perp[2]) > 1e-9 * Math.max(vNorm(perp), 1e-300)) {
    if (perp[2] < 0) perp = vScale(perp, -1);
  } else {
    // Line shoulder→wrist is vertical: "up" means away from axis 1.
    const o1 = mat4Translation(fk.jointFrames[0]!);
    const z1 = mat4TransformVector(fk.jointFrames[0]!, model.joints[0]!.axis);
    const rel = vSub(s, o1);
    const radial = vSub(rel, vScale(z1, vDot(rel, z1)));
    if (vDot(perp, radial) < 0) perp = vScale(perp, -1);
  }
  return vDot(vSub(e, s), perp) >= 0 ? 'up' : 'down';
};

const BRANCH_ORDER = (b: IKBranch) =>
  (b.shoulder === 'right' ? 0 : 4) + (b.elbow === 'up' ? 0 : 2) + (b.wrist === 'noflip' ? 0 : 1);

export const solveAnalyticIK = (model: RobotModel, target: Mat4): AnalyticSolution[] => {
  if (!supportsAnalyticIK(model)) return [];
  const c = canonicalOf(model)!;
  const five = model.joints.length === 5;
  const mode: IKTargetMode = five ? 'position-axis' : 'pose';
  const toP = mat4InvertRigid(mat4Multiply(model.base, c.P));
  const raw = five
    ? candidates5(c, mat4Multiply(toP, target), model.tool)
    : candidates6(c, mat4Multiply(toP, mat4Multiply(target, mat4InvertRigid(model.tool))));
  const polishOpts: IKOptions = {
    ...DEFAULT_IK_OPTIONS,
    targetMode: mode,
    maxIterations: 5,
    positionTolerance: 1e-12,
    orientationTolerance: 1e-12,
    respectLimits: false,
  };
  const out: AnalyticSolution[] = [];
  for (const cand of raw) {
    let q = cand.phi.map((phi, i) => phi - model.joints[i]!.offset);
    let err = poseErrors(model, q, target, mode);
    if (err.position > 1e-12 || err.orientation > 1e-12) {
      const polished = solveIKInternal(model, target, q, polishOpts, { restarts: 0 });
      if (polished.positionError + polished.orientationError < err.position + err.orientation) {
        q = polished.q;
        err = { position: polished.positionError, orientation: polished.orientationError };
      }
    }
    if (!(err.position <= 1e-6 && err.orientation <= 1e-6)) continue;
    const norm = normalizeIntoLimits(model, q, model.home);
    q = norm.q;
    const phi5 = q[4]! + model.joints[4]!.offset;
    const branch: IKBranch = {
      shoulder: cand.shoulder,
      elbow: elbowLabel(model, q),
      wrist: Math.sin(phi5) >= 0 ? 'noflip' : 'flip',
    };
    const dup = out.some((s) => s.q.every((v, i) => Math.abs(v - q[i]!) < 1e-6));
    if (dup) continue;
    out.push({ q, branch, withinLimits: norm.within, error: err.position + err.orientation });
  }
  return out.sort((a, b) => BRANCH_ORDER(a.branch) - BRANCH_ORDER(b.branch));
};

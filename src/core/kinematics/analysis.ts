/**
 * Jacobian analysis: singular values, manipulability, condition number,
 * translational manipulability ellipsoid and singularity classification.
 */
import type {
  FKResult,
  JacobianAnalysis,
  JointVector,
  Mat4,
  Matrix,
  RobotModel,
  SingularityKind,
  Vec3,
} from '../types';
import { matCreate, svd, symmetricEigen } from '../math/linalg';
import { mat4Column, mat4Translation } from '../math/mat4';
import { vCross, vDot, vNorm, vScale, vSub } from '../math/vec3';
import { forwardKinematics } from './fk';
import { jacobianFromFK } from './jacobian';
import { jointAxisLine, wristPoint } from '../robot/geometry';

/** Threshold below which a geometric singularity measure counts as "near". */
const SIN_15 = Math.sin((15 * Math.PI) / 180);

const ramp = (m: number, m0: number) => Math.min(1, Math.max(0, 1 - m / m0));

export interface SingularityMeasures {
  /** |det[z4 z5 z6]| (1 = orthogonal wrist axes, 0 = wrist singular). */
  wrist: number | null;
  /** |sin| of the elbow angle in the arm plane (0 = stretched or folded). */
  elbow: number | null;
  /** True when the arm is stretched (elbow between shoulder and wrist). */
  stretched: boolean;
  /** Distance (m) of the wrist point from the shoulder-singular surface. */
  shoulder: number | null;
}

/** Geometric singularity measures for 6R-like and 5R arms (null when not applicable). */
export const singularityMeasures = (model: RobotModel, fk: FKResult): SingularityMeasures => {
  const n = model.joints.length;
  const out: SingularityMeasures = { wrist: null, elbow: null, stretched: false, shoulder: null };
  if (n < 5) return out;
  const lines = model.joints.map((j, i) => jointAxisLine(j, fk.jointFrames[i]!));
  const revolute = (i: number) => model.joints[i]!.type === 'revolute';

  if (n === 5) {
    // Roll–pitch wrist: singular when the approach axis (TCP z) is parallel to
    // the roll axis (joint 4), so joint 4 no longer moves it.
    if (revolute(3) && revolute(4)) {
      out.wrist = vNorm(vCross(lines[3]!.a, mat4Column(fk.tcp, 2)));
    }
  } else if (revolute(n - 3) && revolute(n - 2) && revolute(n - 1)) {
    const [a, b, c] = [lines[n - 3]!.a, lines[n - 2]!.a, lines[n - 1]!.a];
    out.wrist = Math.abs(vDot(a, vCross(b, c)));
  }

  const w = wristPoint(model, fk.jointFrames);
  const z1 = lines[0]!.a;
  const z2 = lines[1]!.a;
  const z3 = lines[2]!.a;
  if (w && revolute(1) && revolute(2) && vNorm(vCross(z2, z3)) < 1e-3) {
    const s = lines[1]!.o;
    const e = lines[2]!.o;
    const proj = (v: Vec3) => vSub(v, vScale(z2, vDot(v, z2)));
    const u = proj(vSub(s, e));
    const v = proj(vSub(w, e));
    const nu = vNorm(u);
    const nv = vNorm(v);
    if (nu > 1e-9 && nv > 1e-9) {
      out.elbow = Math.abs(vDot(z2, vCross(u, v))) / (nu * nv);
      out.stretched = vDot(u, v) < 0;
    }
  }

  // Shoulder: the point on the last axis (J_n origin; the wrist centre for a
  // spherical wrist) reaches the surface where joint 1's tangential motion lies
  // in the arm plane: (z1 × r) · z2 = 0, r = horizontal offset from axis 1.
  if (revolute(0) && revolute(1) && Math.abs(vDot(z1, z2)) < 1e-3) {
    const p = lines[n - 1]!.o;
    const rel = vSub(p, lines[0]!.o);
    const r = vSub(rel, vScale(z1, vDot(rel, z1)));
    out.shoulder = Math.abs(vDot(vCross(z1, r), z2));
  }
  return out;
};

/**
 * Position + approach-axis task Jacobian of a 6×n geometric Jacobian:
 * [Jv ; scale·x̂ᵀJω ; scale·ŷᵀJω] with x̂, ŷ the TCP x and y axes.
 */
export const taskJacobian5 = (J: Matrix, tcp: Mat4, scale: number): Matrix => {
  const n = J.cols;
  const x = mat4Column(tcp, 0);
  const y = mat4Column(tcp, 1);
  const Jc = matCreate(5, n);
  Jc.data.set(J.data.subarray(0, 3 * n));
  for (let c = 0; c < n; c++) {
    const w: Vec3 = [J.data[3 * n + c]!, J.data[4 * n + c]!, J.data[5 * n + c]!];
    Jc.data[3 * n + c] = scale * vDot(x, w);
    Jc.data[4 * n + c] = scale * vDot(y, w);
  }
  return Jc;
};

export const analyzeJacobianFromFK = (
  model: RobotModel,
  fk: FKResult,
  Jw?: Matrix,
): JacobianAnalysis => {
  const J = Jw ?? jacobianFromFK(model, fk);
  const n = J.cols;
  // For 5 joints the arm controls position + approach axis, so singular values
  // come from that 5×5 task Jacobian (angular rows projected on the TCP x and y
  // axes): it loses rank at the 5-axis wrist and elbow singularities, which the
  // 6×5 geometric Jacobian does not.
  const { S } = svd(n === 5 ? taskJacobian5(J, fk.tcp, 1) : J);
  const singularValues = S;
  const manipulability = S.reduce((p, s) => p * s, 1);
  const smax = S[0] ?? 0;
  const smin = S[S.length - 1] ?? 0;
  const conditionNumber = smin > 1e-12 * Math.max(1, smax) ? smax / smin : Infinity;

  // Translational ellipsoid from Jv·Jvᵀ (world frame, equal to the base frame
  // for robots mounted with an identity base).
  const A = matCreate(3, 3);
  for (let r = 0; r < 3; r++)
    for (let c = 0; c < 3; c++) {
      let s = 0;
      for (let k = 0; k < n; k++) s += J.data[r * n + k]! * J.data[c * n + k]!;
      A.data[r * 3 + c] = s;
    }
  const eig = symmetricEigen(A);
  const axis = (k: number): Vec3 => [
    eig.vectors.data[k]!,
    eig.vectors.data[3 + k]!,
    eig.vectors.data[6 + k]!,
  ];
  const ellipsoid = {
    axes: [axis(0), axis(1), axis(2)] as [Vec3, Vec3, Vec3],
    radii: eig.values.map((v) => Math.sqrt(Math.max(0, v))) as Vec3,
  };

  // Generic measure: inverse condition number of the Jacobian with angular rows
  // scaled by the reach (so both blocks are in metres).
  const L = Math.max(model.meta.reach, 1e-3);
  const Js = matCreate(6, n);
  for (let i = 0; i < 6 * n; i++) Js.data[i] = J.data[i]! * (i >= 3 * n ? L : 1);
  const Ss = svd(Js).S;
  const invCond = (Ss[0] ?? 0) > 0 ? (Ss[Ss.length - 1] ?? 0) / Ss[0]! : 0;
  let generic = 0;
  if (n >= 6) generic = ramp(invCond, 0.01);
  else if (n === 5) {
    // 5 joints: inverse condition of the position + approach-axis constraint
    // Jacobian (angular rows projected on TCP x and y, scaled by the reach).
    const Sc = svd(taskJacobian5(J, fk.tcp, L)).S;
    generic = ramp((Sc[0] ?? 0) > 0 ? (Sc[Sc.length - 1] ?? 0) / Sc[0]! : 0, 0.01);
  }

  const m = singularityMeasures(model, fk);
  const candidates: { kind: SingularityKind; severity: number }[] = [];
  if (m.wrist !== null) candidates.push({ kind: 'wrist', severity: ramp(m.wrist, SIN_15) });
  if (m.elbow !== null) {
    let kind: SingularityKind = 'elbow';
    if (m.stretched) {
      const dist = vNorm(vSub(mat4Translation(fk.tcp), mat4Translation(model.base)));
      if (dist >= 0.97 * model.meta.reach) kind = 'boundary';
    }
    candidates.push({ kind, severity: ramp(m.elbow, SIN_15) });
  }
  if (m.shoulder !== null) {
    candidates.push({ kind: 'shoulder', severity: ramp(m.shoulder, 0.05 * L) });
  }
  let best: { kind: SingularityKind; severity: number } = { kind: 'none', severity: 0 };
  for (const c of candidates) if (c.severity > best.severity) best = c;
  if (generic > best.severity + 0.25) best = { kind: 'unknown', severity: generic };
  if (conditionNumber === Infinity && best.severity < 1) {
    best = { kind: best.severity > 0 ? best.kind : 'unknown', severity: 1 };
  }
  const severity = best.severity;
  return {
    singularValues,
    manipulability,
    conditionNumber,
    ellipsoid,
    singularity: {
      near: severity >= 0.5,
      severity,
      kind: severity < 0.2 ? 'none' : best.kind,
    },
  };
};

export const analyzeJacobian = (model: RobotModel, q: JointVector): JacobianAnalysis =>
  analyzeJacobianFromFK(model, forwardKinematics(model, q));

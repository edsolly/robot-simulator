/**
 * Geometric Jacobian verification against central finite differences of FK,
 * plus manipulability and singularity classification checks.
 */
import { describe, expect, it } from 'vitest';
import {
  analyzeJacobian,
  compileDH,
  forwardKinematics,
  getBuiltinRobot,
  jacobian,
  tcpPose,
} from '@core';
import type { JointVector, Matrix, RobotModel } from '@core';
import {
  BUILTIN_IDS,
  distance,
  limits,
  mulberry32,
  position,
  randomConfig,
  randomWellConditioned,
  rot3,
  rotationLog,
} from './helpers';

function builtin(id: string): RobotModel {
  const m = getBuiltinRobot(id);
  if (!m) throw new Error(`built-in robot ${id} missing`);
  return m;
}

function at(J: Matrix, r: number, c: number): number {
  return J.data[r * J.cols + c] ?? Number.NaN;
}

/** Central-difference geometric Jacobian of the TCP, base frame. */
function numericJacobian(model: RobotModel, q: JointVector, h = 1e-6): number[][] {
  const n = q.length;
  const J: number[][] = Array.from({ length: 6 }, () => new Array<number>(n).fill(0));
  for (let i = 0; i < n; i++) {
    const qp = [...q];
    const qm = [...q];
    qp[i] = (qp[i] ?? 0) + h;
    qm[i] = (qm[i] ?? 0) - h;
    const Tp = tcpPose(model, qp);
    const Tm = tcpPose(model, qm);
    const pp = position(Tp);
    const pm = position(Tm);
    // Angular velocity: R(q+h) ≈ exp([ω]·2h)·R(q−h)  ⇒  ω ≈ log(R₊·R₋ᵀ) / 2h.
    const Rp = rot3(Tp);
    const Rm = rot3(Tm);
    const rel = [0, 1, 2].map((r) =>
      [0, 1, 2].map((c) =>
        [0, 1, 2].reduce((s, k) => s + (Rp[r]?.[k] ?? 0) * (Rm[c]?.[k] ?? 0), 0),
      ),
    );
    const w = rotationLog(rel);
    for (let k = 0; k < 3; k++) {
      const row = J[k];
      const rowW = J[k + 3];
      if (row) row[i] = ((pp[k] ?? 0) - (pm[k] ?? 0)) / (2 * h);
      if (rowW) rowW[i] = (w[k] ?? 0) / (2 * h);
    }
  }
  return J;
}

/** Determinant by Gaussian elimination with partial pivoting. */
function det(M: number[][]): number {
  const A = M.map((r) => [...r]);
  const n = A.length;
  let d = 1;
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(A[r]?.[c] ?? 0) > Math.abs(A[p]?.[c] ?? 0)) p = r;
    const pivotRow = A[p];
    const curRow = A[c];
    if (!pivotRow || !curRow) return 0;
    const pv = pivotRow[c] ?? 0;
    if (pv === 0) return 0;
    if (p !== c) {
      A[p] = curRow;
      A[c] = pivotRow;
      d = -d;
    }
    d *= pv;
    for (let r = c + 1; r < n; r++) {
      const row = A[r];
      if (!row) continue;
      const f = (row[c] ?? 0) / pv;
      for (let k = c; k < n; k++) row[k] = (row[k] ?? 0) - f * (pivotRow[k] ?? 0);
    }
  }
  return d;
}

function jjT(J: Matrix): number[][] {
  return Array.from({ length: J.rows }, (_, r) =>
    Array.from({ length: J.rows }, (_, c) => {
      let s = 0;
      for (let k = 0; k < J.cols; k++) s += at(J, r, k) * at(J, c, k);
      return s;
    }),
  );
}

describe.each(BUILTIN_IDS)('%s Jacobian', (id) => {
  it('is 6×n with row-major data', () => {
    const model = builtin(id);
    const J = jacobian(model, model.home);
    expect(J.rows).toBe(6);
    expect(J.cols).toBe(model.joints.length);
    expect(J.data).toHaveLength(6 * model.joints.length);
  });

  it('matches central finite differences of FK (base frame)', () => {
    const model = builtin(id);
    const rng = mulberry32(2024 + id.length);
    for (let k = 0; k < 20; k++) {
      const q = randomConfig(model, rng);
      const J = jacobian(model, q);
      const N = numericJacobian(model, q);
      for (let r = 0; r < 6; r++) {
        for (let c = 0; c < J.cols; c++) {
          const e = N[r]?.[c] ?? Number.NaN;
          expect(Math.abs(at(J, r, c) - e), `#${k} J[${r}][${c}]`).toBeLessThan(1e-6);
        }
      }
    }
  });

  it('tool-frame Jacobian = blockdiag(Rᵀ, Rᵀ) · base-frame Jacobian', () => {
    const model = builtin(id);
    const rng = mulberry32(11);
    for (let k = 0; k < 10; k++) {
      const q = randomConfig(model, rng);
      const Jb = jacobian(model, q, 'base');
      const Jt = jacobian(model, q, 'tool');
      const R = rot3(tcpPose(model, q));
      for (let c = 0; c < Jb.cols; c++) {
        for (const off of [0, 3]) {
          for (let r = 0; r < 3; r++) {
            // (Rᵀ v)_r = Σ_k R[k][r] v_k
            let e = 0;
            for (let kk = 0; kk < 3; kk++) e += (R[kk]?.[r] ?? 0) * at(Jb, off + kk, c);
            expect(Math.abs(at(Jt, off + r, c) - e)).toBeLessThan(1e-12);
          }
        }
      }
    }
  });

  it('default frame is base', () => {
    const model = builtin(id);
    const q = model.home.map((v, i) => v + 0.1 * (i + 1));
    expect(Array.from(jacobian(model, q).data)).toEqual(
      Array.from(jacobian(model, q, 'base').data),
    );
  });

  it('manipulability = Π σ = √det(J·Jᵀ); Σσ² = ‖J‖²_F; κ = σmax/σmin', () => {
    const model = builtin(id);
    const rng = mulberry32(5);
    for (let k = 0; k < 10; k++) {
      const q = randomConfig(model, rng);
      const J = jacobian(model, q);
      const a = analyzeJacobian(model, q);
      const sv = a.singularValues;
      expect(sv).toHaveLength(Math.min(6, J.cols));
      for (let i = 1; i < sv.length; i++)
        expect(sv[i] ?? 0).toBeLessThanOrEqual((sv[i - 1] ?? 0) + 1e-12);
      expect(sv.every((s) => s >= 0)).toBe(true);
      const prod = sv.reduce((p, s) => p * s, 1);
      expect(Math.abs(a.manipulability - prod)).toBeLessThan(1e-9 * Math.max(1, prod));
      const d = Math.sqrt(Math.max(0, det(jjT(J))));
      expect(Math.abs(a.manipulability - d)).toBeLessThan(1e-8);
      const fro = Array.from(J.data).reduce((s, x) => s + x * x, 0);
      const sumSq = sv.reduce((s, x) => s + x * x, 0);
      expect(Math.abs(fro - sumSq)).toBeLessThan(1e-9 * fro);
      const last = sv[sv.length - 1] ?? 0;
      if (last > 1e-9) expect(a.conditionNumber).toBeCloseTo((sv[0] ?? 0) / last, 6);
      expect(a.singularity.severity).toBeGreaterThanOrEqual(0);
      expect(a.singularity.severity).toBeLessThanOrEqual(1);
      expect(a.ellipsoid.radii.every((r) => r >= 0)).toBe(true);
    }
  });

  it('well-conditioned configurations are not flagged', () => {
    const model = builtin(id);
    const rng = mulberry32(8);
    const q = randomWellConditioned(model, rng, 0.05);
    const a = analyzeJacobian(model, q);
    expect(a.singularity.near).toBe(false);
    expect(a.singularity.kind).toBe('none');
  });

  it('wrist singularity (θ5 = 0, axes 4 and 6 aligned) is flagged', () => {
    const model = builtin(id);
    if (model.source.kind !== 'dh') throw new Error('expected DH source');
    const r5 = model.source.rows[4];
    if (!r5) throw new Error('missing row 5');
    // Joint 5 at total angle 0 makes Z3 and Z5 collinear for alternating ±π/2
    // twists on rows 4 and 5 (both spherical and UR-style offset wrists).
    const q = [0.3, -0.8, 0.9, 0.4, -r5.theta, 0.2];
    const a = analyzeJacobian(model, q);
    const last = a.singularValues[a.singularValues.length - 1] ?? 1;
    expect(last).toBeLessThan(1e-9);
    expect(a.singularity.near).toBe(true);
    expect(a.singularity.severity).toBeGreaterThan(0.9);
    expect(a.singularity.kind).toBe('wrist');
    expect(a.manipulability).toBeLessThan(1e-9);
  });

  it('stretched elbow is flagged as elbow/boundary', () => {
    const model = builtin(id);
    if (model.source.kind !== 'dh') throw new Error('expected DH source');
    const r5 = model.source.rows[4];
    // Keep the wrist bent so it cannot cause the rank drop, then find the q3
    // that stretches the arm: the distance from the shoulder (origin of J_2,
    // on axis 2) to L_4 (wrist centre; for an offset wrist, a point whose
    // offset along axis 2 is constant) is maximal exactly when the upper arm
    // and forearm are collinear. Searching for the maximum distance avoids the
    // folded-elbow solution, which can coincide with a shoulder singularity.
    const base = [0.2, -0.6, 0, 0.3, -(r5?.theta ?? 0) + 0.8, 0.1];
    const reachAt = (q3: number) => {
      const q = [...base];
      q[2] = q3;
      const fk = forwardKinematics(model, q);
      const s = fk.jointFrames[1];
      const w = fk.linkFrames[4];
      if (!s || !w) throw new Error('missing frames');
      return distance(position(s), position(w));
    };
    let bestQ3 = 0;
    let bestReach = -Infinity;
    const steps = 720;
    for (let k = 0; k <= steps; k++) {
      const q3 = -Math.PI + (2 * Math.PI * k) / steps;
      const r = reachAt(q3);
      if (r > bestReach) {
        bestReach = r;
        bestQ3 = q3;
      }
    }
    // Golden-section refinement around the best grid point.
    let a = bestQ3 - (2 * Math.PI) / steps;
    let b = bestQ3 + (2 * Math.PI) / steps;
    for (let it = 0; it < 80; it++) {
      const m1 = b - (b - a) / 1.618;
      const m2 = a + (b - a) / 1.618;
      if (reachAt(m1) > reachAt(m2)) b = m2;
      else a = m1;
    }
    const q = [...base];
    q[2] = (a + b) / 2;
    const res = analyzeJacobian(model, q);
    expect(res.singularValues[res.singularValues.length - 1] ?? 1).toBeLessThan(1e-6);
    expect(res.singularity.near).toBe(true);
    expect(['elbow', 'boundary']).toContain(res.singularity.kind);
  });
});

describe('planar arm Jacobian (closed form)', () => {
  it('matches the analytic 2R Jacobian', () => {
    const a1 = 0.5;
    const a2 = 0.3;
    const model = compileDH('standard', [
      { a: a1, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: limits(-4, 4) },
      { a: a2, alpha: 0, d: 0, theta: 0, type: 'revolute', limits: limits(-4, 4) },
    ]);
    const q1 = 0.7;
    const q2 = -1.1;
    const s1 = Math.sin(q1);
    const c1 = Math.cos(q1);
    const s12 = Math.sin(q1 + q2);
    const c12 = Math.cos(q1 + q2);
    // Rows vx, vy, vz, ωx, ωy, ωz for joints rotating about base Z.
    const expected = [
      [-a1 * s1 - a2 * s12, -a2 * s12],
      [a1 * c1 + a2 * c12, a2 * c12],
      [0, 0],
      [0, 0],
      [0, 0],
      [1, 1],
    ];
    const J = jacobian(model, [q1, q2]);
    expect(J.rows).toBe(6);
    expect(J.cols).toBe(2);
    for (let r = 0; r < 6; r++) {
      for (let c = 0; c < 2; c++) expect(at(J, r, c)).toBeCloseTo(expected[r]?.[c] ?? NaN, 12);
    }
  });

  it('prismatic column is [axis; 0]', () => {
    const model = compileDH('standard', [
      { a: 0, alpha: Math.PI / 2, d: 0.5, theta: 0, type: 'revolute', limits: limits(-4, 4) },
      { a: 0, alpha: 0, d: 0, theta: 0, type: 'prismatic', limits: limits(0, 1) },
    ]);
    const q1 = 0.4;
    const J = jacobian(model, [q1, 0.3]);
    // Slide axis Z1 = (sin q1, −cos q1, 0).
    const col = [0, 1, 2, 3, 4, 5].map((r) => at(J, r, 1));
    const exp = [Math.sin(q1), -Math.cos(q1), 0, 0, 0, 0];
    col.forEach((v, i) => expect(v).toBeCloseTo(exp[i] ?? NaN, 12));
  });
});

/**
 * Small dense linear algebra on row-major matrices: products, SVD (one-sided
 * Jacobi), symmetric eigendecomposition (cyclic Jacobi), damped pseudo-inverse
 * and Gaussian elimination. Sized for 6×n Jacobians; all routines are O(n³).
 */
import type { Matrix } from '../types';

export const matCreate = (rows: number, cols: number): Matrix => ({
  rows,
  cols,
  data: new Float64Array(rows * cols),
});

export const matIdentity = (n: number): Matrix => {
  const m = matCreate(n, n);
  for (let i = 0; i < n; i++) m.data[i * n + i] = 1;
  return m;
};

export const matFromRows = (rows: number[][]): Matrix => {
  const r = rows.length;
  const c = rows[0]?.length ?? 0;
  const m = matCreate(r, c);
  rows.forEach((row, i) => {
    if (row.length !== c) throw new Error('matFromRows: ragged rows');
    row.forEach((v, j) => (m.data[i * c + j] = v));
  });
  return m;
};

export const matToRows = (m: Matrix): number[][] => {
  const out: number[][] = [];
  for (let i = 0; i < m.rows; i++)
    out.push(Array.from(m.data.subarray(i * m.cols, (i + 1) * m.cols)));
  return out;
};

export const matGet = (m: Matrix, r: number, c: number): number => m.data[r * m.cols + c]!;

export const matSet = (m: Matrix, r: number, c: number, v: number): void => {
  m.data[r * m.cols + c] = v;
};

export const matClone = (m: Matrix): Matrix => ({
  rows: m.rows,
  cols: m.cols,
  data: new Float64Array(m.data),
});

export const matTranspose = (m: Matrix): Matrix => {
  const t = matCreate(m.cols, m.rows);
  for (let i = 0; i < m.rows; i++)
    for (let j = 0; j < m.cols; j++) t.data[j * m.rows + i] = m.data[i * m.cols + j]!;
  return t;
};

export const matMul = (a: Matrix, b: Matrix): Matrix => {
  if (a.cols !== b.rows) throw new Error(`matMul: ${a.rows}×${a.cols} · ${b.rows}×${b.cols}`);
  const out = matCreate(a.rows, b.cols);
  for (let i = 0; i < a.rows; i++) {
    for (let k = 0; k < a.cols; k++) {
      const aik = a.data[i * a.cols + k]!;
      if (aik === 0) continue;
      for (let j = 0; j < b.cols; j++) {
        out.data[i * b.cols + j]! += aik * b.data[k * b.cols + j]!;
      }
    }
  }
  return out;
};

export const matMulVec = (a: Matrix, v: ArrayLike<number>): number[] => {
  if (v.length !== a.cols) throw new Error('matMulVec: dimension mismatch');
  const out = new Array<number>(a.rows).fill(0);
  for (let i = 0; i < a.rows; i++) {
    let s = 0;
    for (let j = 0; j < a.cols; j++) s += a.data[i * a.cols + j]! * v[j]!;
    out[i] = s;
  }
  return out;
};

export const matSub = (a: Matrix, b: Matrix): Matrix => {
  const out = matClone(a);
  for (let i = 0; i < out.data.length; i++) out.data[i]! -= b.data[i]!;
  return out;
};

/** Largest absolute element. */
export const matMaxAbs = (m: Matrix): number => {
  let mx = 0;
  for (const v of m.data) mx = Math.max(mx, Math.abs(v));
  return mx;
};

export interface SVDResult {
  /** rows × k, orthonormal columns (columns for zero singular values are zero). */
  U: Matrix;
  /** Singular values, descending, length k = min(rows, cols). */
  S: number[];
  /** cols × k, orthonormal columns. */
  V: Matrix;
}

/** One-sided Jacobi SVD for rows ≥ cols. */
const svdTall = (a: Matrix): SVDResult => {
  const m = a.rows;
  const n = a.cols;
  const U = matClone(a);
  const V = matIdentity(n);
  const u = U.data;
  const v = V.data;
  const eps = 1e-15;
  for (let sweep = 0; sweep < 80; sweep++) {
    let rotated = false;
    for (let p = 0; p < n - 1; p++) {
      for (let q = p + 1; q < n; q++) {
        let alpha = 0,
          beta = 0,
          gamma = 0;
        for (let i = 0; i < m; i++) {
          const up = u[i * n + p]!,
            uq = u[i * n + q]!;
          alpha += up * up;
          beta += uq * uq;
          gamma += up * uq;
        }
        if (gamma === 0 || Math.abs(gamma) <= eps * Math.sqrt(alpha * beta)) continue;
        rotated = true;
        const zeta = (beta - alpha) / (2 * gamma);
        const t = (zeta >= 0 ? 1 : -1) / (Math.abs(zeta) + Math.sqrt(1 + zeta * zeta));
        const c = 1 / Math.sqrt(1 + t * t);
        const s = c * t;
        for (let i = 0; i < m; i++) {
          const up = u[i * n + p]!,
            uq = u[i * n + q]!;
          u[i * n + p] = c * up - s * uq;
          u[i * n + q] = s * up + c * uq;
        }
        for (let i = 0; i < n; i++) {
          const vp = v[i * n + p]!,
            vq = v[i * n + q]!;
          v[i * n + p] = c * vp - s * vq;
          v[i * n + q] = s * vp + c * vq;
        }
      }
    }
    if (!rotated) break;
  }
  const sv: number[] = [];
  for (let j = 0; j < n; j++) {
    let s = 0;
    for (let i = 0; i < m; i++) s += u[i * n + j]! ** 2;
    sv.push(Math.sqrt(s));
  }
  // Sort descending and normalise U's columns.
  const order = sv.map((_, j) => j).sort((x, y) => sv[y]! - sv[x]!);
  const Us = matCreate(m, n);
  const Vs = matCreate(n, n);
  const S: number[] = [];
  const smax = Math.max(0, ...sv);
  order.forEach((j, k) => {
    const s = sv[j]!;
    S.push(s);
    const inv = s > smax * 1e-300 && s > 0 ? 1 / s : 0;
    for (let i = 0; i < m; i++) Us.data[i * n + k] = u[i * n + j]! * inv;
    for (let i = 0; i < n; i++) Vs.data[i * n + k] = v[i * n + j]!;
  });
  return { U: Us, S, V: Vs };
};

/** Thin SVD A = U·diag(S)·Vᵀ of any matrix. */
export const svd = (a: Matrix): SVDResult => {
  if (a.rows >= a.cols) return svdTall(a);
  const r = svdTall(matTranspose(a));
  return { U: r.V, S: r.S, V: r.U };
};

export interface EigenResult {
  /** Eigenvalues, descending. */
  values: number[];
  /** n × n, column k is the unit eigenvector for values[k]. */
  vectors: Matrix;
}

/** Cyclic Jacobi eigendecomposition of a symmetric matrix. */
export const symmetricEigen = (a: Matrix): EigenResult => {
  const n = a.rows;
  if (a.cols !== n) throw new Error('symmetricEigen: matrix must be square');
  const A = matClone(a);
  const V = matIdentity(n);
  const d = A.data;
  const v = V.data;
  for (let sweep = 0; sweep < 100; sweep++) {
    let off = 0;
    let diag = 0;
    for (let p = 0; p < n; p++) {
      diag += d[p * n + p]! ** 2;
      for (let q = p + 1; q < n; q++) off += d[p * n + q]! ** 2;
    }
    if (off <= 1e-30 * Math.max(diag, 1e-300)) break;
    for (let p = 0; p < n - 1; p++) {
      for (let q = p + 1; q < n; q++) {
        const apq = d[p * n + q]!;
        if (apq === 0) continue;
        const app = d[p * n + p]!;
        const aqq = d[q * n + q]!;
        const theta = (aqq - app) / (2 * apq);
        const t = (theta >= 0 ? 1 : -1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
        const c = 1 / Math.sqrt(t * t + 1);
        const s = t * c;
        // A ← Jᵀ A J with the rotation in the (p, q) plane.
        for (let k = 0; k < n; k++) {
          const akp = d[k * n + p]!,
            akq = d[k * n + q]!;
          d[k * n + p] = c * akp - s * akq;
          d[k * n + q] = s * akp + c * akq;
        }
        for (let k = 0; k < n; k++) {
          const apk = d[p * n + k]!,
            aqk = d[q * n + k]!;
          d[p * n + k] = c * apk - s * aqk;
          d[q * n + k] = s * apk + c * aqk;
        }
        for (let k = 0; k < n; k++) {
          const vkp = v[k * n + p]!,
            vkq = v[k * n + q]!;
          v[k * n + p] = c * vkp - s * vkq;
          v[k * n + q] = s * vkp + c * vkq;
        }
      }
    }
  }
  const vals = Array.from({ length: n }, (_, i) => d[i * n + i]!);
  const order = vals.map((_, i) => i).sort((x, y) => vals[y]! - vals[x]!);
  const vectors = matCreate(n, n);
  order.forEach((j, k) => {
    for (let i = 0; i < n; i++) vectors.data[i * n + k] = v[i * n + j]!;
  });
  return { values: order.map((j) => vals[j]!), vectors };
};

/**
 * Damped least-squares pseudo-inverse A⁺_λ = V·diag(σ/(σ² + λ²))·Uᵀ (cols × rows).
 * λ = 0 gives the Moore–Penrose pseudo-inverse with singular values below
 * `rcond·σ_max` treated as zero.
 */
export const dampedPseudoInverse = (a: Matrix, lambda = 0, rcond = 1e-12): Matrix => {
  const { U, S, V } = svd(a);
  const k = S.length;
  const out = matCreate(a.cols, a.rows);
  const smax = S[0] ?? 0;
  const l2 = lambda * lambda;
  for (let s = 0; s < k; s++) {
    const sigma = S[s]!;
    let f: number;
    if (l2 > 0) f = sigma / (sigma * sigma + l2);
    else f = sigma > rcond * smax && sigma > 0 ? 1 / sigma : 0;
    if (f === 0) continue;
    for (let i = 0; i < a.cols; i++) {
      const vi = V.data[i * k + s]! * f;
      if (vi === 0) continue;
      for (let j = 0; j < a.rows; j++) out.data[i * a.rows + j]! += vi * U.data[j * k + s]!;
    }
  }
  return out;
};

export const pseudoInverse = (a: Matrix): Matrix => dampedPseudoInverse(a, 0);

/**
 * Solves A·x = b for square A by Gaussian elimination with partial pivoting.
 * Throws if A is (numerically) singular.
 */
export const solveLinear = (a: Matrix, b: ArrayLike<number>): number[] => {
  const n = a.rows;
  if (a.cols !== n || b.length !== n) throw new Error('solveLinear: dimension mismatch');
  const M = new Float64Array(a.data);
  const x = Array.from(b);
  const scale = Math.max(matMaxAbs(a), 1e-300);
  for (let col = 0; col < n; col++) {
    let piv = col;
    let best = Math.abs(M[col * n + col]!);
    for (let r = col + 1; r < n; r++) {
      const v = Math.abs(M[r * n + col]!);
      if (v > best) {
        best = v;
        piv = r;
      }
    }
    if (best <= 1e-14 * scale) throw new Error('solveLinear: matrix is singular');
    if (piv !== col) {
      for (let c = 0; c < n; c++) {
        const tmp = M[col * n + c]!;
        M[col * n + c] = M[piv * n + c]!;
        M[piv * n + c] = tmp;
      }
      const tb = x[col]!;
      x[col] = x[piv]!;
      x[piv] = tb;
    }
    const d = M[col * n + col]!;
    for (let r = col + 1; r < n; r++) {
      const f = M[r * n + col]! / d;
      if (f === 0) continue;
      for (let c = col; c < n; c++) M[r * n + c]! -= f * M[col * n + c]!;
      x[r]! -= f * x[col]!;
    }
  }
  for (let r = n - 1; r >= 0; r--) {
    let s = x[r]!;
    for (let c = r + 1; c < n; c++) s -= M[r * n + c]! * x[c]!;
    x[r] = s / M[r * n + r]!;
  }
  return x;
};

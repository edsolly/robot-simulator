import type { JointVector, RobotModel } from '../types';

/**
 * Clamps each joint into [min, max]. Missing entries are taken from the home
 * pose; non-finite entries are replaced by the clamped home value; extra entries
 * are dropped. Always returns a vector of length dof.
 */
export const clampToLimits = (model: RobotModel, q: JointVector): JointVector =>
  model.joints.map((j, i) => {
    let v = q[i];
    if (v === undefined || !Number.isFinite(v)) v = model.home[i] ?? 0;
    return Math.min(j.limits.max, Math.max(j.limits.min, v));
  });

/** True when q has length dof, is finite and lies within limits (± tol). */
export const withinLimits = (model: RobotModel, q: JointVector, tol = 1e-9): boolean => {
  if (q.length !== model.joints.length) return false;
  return model.joints.every((j, i) => {
    const v = q[i]!;
    return Number.isFinite(v) && v >= j.limits.min - tol && v <= j.limits.max + tol;
  });
};

const TWO_PI = 2 * Math.PI;

/**
 * For revolute joints, picks the 2π-equivalent of each angle that lies within
 * the limits and is closest to `reference` (or to the limit midpoint). Returns
 * the adjusted vector and whether every joint could be placed within limits.
 */
export const normalizeIntoLimits = (
  model: RobotModel,
  q: JointVector,
  reference?: JointVector,
): { q: JointVector; within: boolean } => {
  let within = true;
  const out = model.joints.map((j, i) => {
    const v = q[i] ?? 0;
    const { min, max } = j.limits;
    if (j.type !== 'revolute') {
      if (v < min - 1e-9 || v > max + 1e-9) within = false;
      return v;
    }
    const ref = reference?.[i] ?? (Number.isFinite(min + max) ? (min + max) / 2 : 0);
    // Candidates v + 2πk inside [min, max].
    const kMin = Math.ceil((min - 1e-9 - v) / TWO_PI);
    const kMax = Math.floor((max + 1e-9 - v) / TWO_PI);
    if (kMin > kMax) {
      within = false;
      // Fall back to the equivalent closest to the range.
      const k = Math.round(((min + max) / 2 - v) / TWO_PI);
      return v + k * TWO_PI;
    }
    let best = v + kMin * TWO_PI;
    for (let k = kMin + 1; k <= kMax; k++) {
      const c = v + k * TWO_PI;
      if (Math.abs(c - ref) < Math.abs(best - ref)) best = c;
    }
    return Math.min(max, Math.max(min, best));
  });
  return { q: out, within };
};

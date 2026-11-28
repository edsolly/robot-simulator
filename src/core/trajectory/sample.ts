import type { Trajectory, TrajectorySample } from '../types';

/** Linear interpolation of q, q̇, q̈ between samples; t is clamped to [0, duration]. */
export const sampleTrajectory = (traj: Trajectory, t: number): TrajectorySample => {
  const N = traj.q.length;
  if (N === 0) return { q: [], qd: [], qdd: [] };
  const tc = Number.isFinite(t) ? Math.min(Math.max(t, 0), traj.duration) : 0;
  const f = traj.dt > 0 ? tc / traj.dt : 0;
  const i = Math.min(N - 1, Math.max(0, Math.floor(f)));
  const j = Math.min(N - 1, i + 1);
  const u = i === j ? 0 : Math.min(1, Math.max(0, f - i));
  const lerp = (a: number[], b: number[]) => a.map((v, k) => v + (b[k]! - v) * u);
  return {
    q: lerp(traj.q[i]!, traj.q[j]!),
    qd: lerp(traj.qd[i]!, traj.qd[j]!),
    qdd: lerp(traj.qdd[i]!, traj.qdd[j]!),
  };
};

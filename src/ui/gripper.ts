/** Selectors for gripper / grasp state shared by several panels. */
import type { SimState } from '@state';

/** Nearest trajectory sample index for the current playback time. */
export function playbackSampleIndex(s: SimState): number | null {
  const traj = s.plan?.trajectory;
  if (!traj || s.playback.status === 'stopped' || traj.t.length === 0) return null;
  return Math.max(0, Math.min(traj.t.length - 1, Math.round(s.playback.time / (traj.dt || 1))));
}

/**
 * Id of the part currently held: the trajectory's grasp interval during
 * playback, the manual grasp otherwise. Returns a primitive so it is cheap to
 * subscribe to.
 */
export function heldPartId(s: SimState): string | null {
  const i = playbackSampleIndex(s);
  if (i !== null) {
    const g = s.plan?.trajectory?.grasps.find((x) => i >= x.startIndex && i <= x.endIndex);
    return g?.obstacleId ?? null;
  }
  return s.grasp?.obstacleId ?? null;
}

/** Display name of the held part, or null. */
export function heldPartName(s: SimState): string | null {
  const id = heldPartId(s);
  if (!id) return null;
  return (
    (s.liveObstacles.find((o) => o.id === id) ?? s.obstacles.find((o) => o.id === id))?.name ?? id
  );
}

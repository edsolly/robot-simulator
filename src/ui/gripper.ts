/** Selectors for gripper / grasp state shared by several panels. */
import type { GripperKind } from '@core';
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

export interface GripperLabels {
  /** What the open / close commands are called for this gripper. */
  open: string;
  close: string;
  /** Short noun for the gripper ("claw", "jaws", "vacuum cup"). */
  noun: string;
  /** What closing does. */
  closeHint: string;
  openHint: string;
}

/** UI wording for the open / close commands of a gripper type. */
export function gripperLabels(kind: GripperKind | undefined): GripperLabels {
  switch (kind) {
    case 'vacuum':
      return {
        open: 'Release',
        close: 'Suction',
        noun: 'vacuum cup',
        closeHint: 'Turn suction on; picks up a part resting against the cup',
        openHint: 'Turn suction off and release any held part',
      };
    case 'parallel':
      return {
        open: 'Open',
        close: 'Close',
        noun: 'jaws',
        closeHint: 'Close the jaws; grasps a part between the fingers',
        openHint: 'Open the jaws and release any held part',
      };
    default:
      return {
        open: 'Open',
        close: 'Close',
        noun: 'claw',
        closeHint: 'Close the claw; grasps a part between the fingers',
        openHint: 'Open the claw and release any held part',
      };
  }
}

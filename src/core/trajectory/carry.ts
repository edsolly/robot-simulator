import type { GraspInterval, Obstacle, Pose, Trajectory } from '../types';
import { mat4FromQuat, poseFromMat4 } from '../math/quat';
import { mat4Multiply } from '../math/mat4';

/** Pose stored in a grasp interval for sample `index` (clamped to the interval). */
const intervalPose = (traj: Trajectory, g: GraspInterval, index: number): Pose => {
  const i = Math.min(Math.max(index, g.startIndex), g.endIndex);
  const k = i - g.startIndex;
  if (g.poses && g.poses.length >= 7 * (k + 1)) {
    const p = g.poses;
    return {
      position: [p[7 * k]!, p[7 * k + 1]!, p[7 * k + 2]!],
      quaternion: [p[7 * k + 3]!, p[7 * k + 4]!, p[7 * k + 5]!, p[7 * k + 6]!],
    };
  }
  // Fallback without stored poses: TCP position with the offset applied in an
  // axis-aligned TCP frame (orientation is not recorded in the trajectory).
  const tcp = mat4FromQuat(
    [0, 0, 0, 1],
    [traj.tcp[3 * i]!, traj.tcp[3 * i + 1]!, traj.tcp[3 * i + 2]!],
  );
  return poseFromMat4(mat4Multiply(tcp, g.offset));
};

/**
 * Obstacles with carried objects moved to where trajectory sample `index` puts
 * them: during a grasp interval at TCP · offset, after it where it was released.
 * Later intervals for the same object override earlier ones.
 */
export const obstaclesAtSample = (
  traj: Trajectory,
  obstacles: Obstacle[],
  index: number,
): Obstacle[] => {
  if (traj.grasps.length === 0) return obstacles;
  const moved = new Map<string, Pose>();
  for (const g of traj.grasps) {
    if (index < g.startIndex) continue;
    moved.set(g.obstacleId, intervalPose(traj, g, index));
  }
  if (moved.size === 0) return obstacles;
  return obstacles.map((o) => {
    const pose = moved.get(o.id);
    return pose ? { ...o, pose } : o;
  });
};

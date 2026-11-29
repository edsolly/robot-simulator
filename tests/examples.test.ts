/**
 * The bundled example scenes parse, plan without issues and run collision-free
 * (carried parts included), as the README promises.
 */
import { describe, expect, it } from 'vitest';
import {
  checkCollisions,
  forwardKinematics,
  getBuiltinRobot,
  obstaclesAtSample,
  parseSceneFile,
  planProgram,
} from '@core';
import type { Obstacle, RobotModel, SceneFile, Trajectory } from '@core';
import finchScene from '../examples/finch-pick-and-place.scene.json?raw';
import kestrelScene from '../examples/pick-and-place.scene.json?raw';

function load(text: string): { scene: SceneFile; model: RobotModel; traj: Trajectory } {
  const scene = parseSceneFile(text);
  if (!('builtin' in scene.robot)) throw new Error('example uses a custom robot');
  const model = getBuiltinRobot(scene.robot.builtin);
  if (!model) throw new Error(`unknown robot ${scene.robot.builtin}`);
  const plan = planProgram(model, scene.program, { obstacles: scene.obstacles });
  expect(plan.issues).toEqual([]);
  if (!plan.trajectory) throw new Error('no trajectory');
  return { scene, model, traj: plan.trajectory };
}

/** First sample index that collides, mirroring the store's per-sample check. */
function firstCollision(model: RobotModel, traj: Trajectory, obstacles: Obstacle[]): number {
  for (let i = 0; i < traj.t.length; i++) {
    const attached = traj.grasps
      .filter((g) => i >= g.startIndex && i <= g.endIndex)
      .map((g) => g.obstacleId);
    const rep = checkCollisions(
      model,
      forwardKinematics(model, traj.q[i] ?? []),
      obstaclesAtSample(traj, obstacles, i),
      { selfCollision: true, gripperOpening: traj.gripper[i] ?? 1, attachedObstacleIds: attached },
    );
    if (rep.colliding) return i;
  }
  return -1;
}

const insideBox = (p: number[], o: Obstacle, slack: number) => {
  if (o.shape.kind !== 'box') throw new Error('expected a box');
  const [hx, hy] = o.shape.halfExtents;
  const r = Math.hypot((p[0] ?? 0) - o.pose.position[0], (p[1] ?? 0) - o.pose.position[1]);
  return r <= Math.min(hx, hy) + slack;
};

describe('example scenes', () => {
  it('Kestrel pick-and-place plans cleanly and runs collision-free in about 10 s', () => {
    const { scene, model, traj } = load(kestrelScene);
    expect(traj.duration).toBeGreaterThan(8);
    expect(traj.duration).toBeLessThan(12);
    expect(firstCollision(model, traj, scene.obstacles)).toBe(-1);
  });

  it('Finch pick-and-place carries the part to Station B collision-free in about 11 s', () => {
    const { scene, model, traj } = load(finchScene);
    expect(traj.duration).toBeGreaterThan(9);
    expect(traj.duration).toBeLessThan(13);
    expect(traj.grasps.map((g) => g.obstacleId)).toEqual(['part']);
    expect(firstCollision(model, traj, scene.obstacles)).toBe(-1);

    const end = obstaclesAtSample(traj, scene.obstacles, traj.t.length - 1);
    const part = end.find((o) => o.id === 'part');
    const stationB = scene.obstacles.find((o) => o.id === 'station-b');
    if (!part || !stationB) throw new Error('missing part or station');
    expect(insideBox(part.pose.position, stationB, 0.005)).toBe(true);
    // Resting on top of the station, not floating or sunk into it.
    const top = stationB.pose.position[2] + 0.02;
    const bottom = part.pose.position[2] - 0.025;
    expect(Math.abs(bottom - top)).toBeLessThan(0.003);
  });
});

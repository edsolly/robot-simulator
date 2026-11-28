/**
 * Robot–obstacle and self-collision checks over the collision shapes of a
 * model, with a bounding-sphere broad phase.
 */
import type {
  CollisionOptions,
  CollisionPair,
  CollisionReport,
  FKResult,
  Mat4,
  Obstacle,
  RobotModel,
  Shape,
} from '../types';
import { mat4FromPose } from '../math/quat';
import { posedShapes } from '../robot/geometry';
import { boundingRadius, shapeDistance } from './distance';

interface Posed {
  shape: Shape;
  pose: Mat4;
  bound: number;
}

const centreDistance = (a: Mat4, b: Mat4) =>
  Math.hypot(a[12]! - b[12]!, a[13]! - b[13]!, a[14]! - b[14]!);

export const DEFAULT_COLLISION_OPTIONS: CollisionOptions = { margin: 0, selfCollision: true };

export const checkCollisions = (
  model: RobotModel,
  fk: FKResult,
  obstacles: Obstacle[],
  opts: Partial<CollisionOptions> = {},
): CollisionReport => {
  const margin = opts.margin ?? DEFAULT_COLLISION_OPTIONS.margin;
  const selfCollision = opts.selfCollision ?? DEFAULT_COLLISION_OPTIONS.selfCollision;
  const nLinks = model.joints.length + 1;
  const links = new Array<boolean>(nLinks).fill(false);
  const obstacleFlags: Record<string, boolean> = {};
  const pairs: CollisionPair[] = [];

  const poses = posedShapes(model.collisionShapes, fk.linkFrames, fk.jointFrames);
  const robot: Posed[][] = model.collisionShapes.map((list, li) =>
    list.map((s, si) => ({
      shape: s.shape,
      pose: poses[li]![si]!,
      bound: boundingRadius(s.shape),
    })),
  );

  for (const o of obstacles) {
    obstacleFlags[o.id] = false;
    const pose = mat4FromPose(o.pose);
    const bound = boundingRadius(o.shape);
    for (let li = 0; li < robot.length; li++) {
      const list = robot[li]!;
      for (let si = 0; si < list.length; si++) {
        const p = list[si]!;
        if (centreDistance(p.pose, pose) - p.bound - bound >= Math.max(margin, 0)) continue;
        const d = shapeDistance(p.shape, p.pose, o.shape, pose);
        if (d < margin) {
          pairs.push({
            a: { kind: 'link', link: li, shape: si },
            b: { kind: 'obstacle', id: o.id },
            distance: d,
          });
        }
        if (d < 0) {
          links[li] = true;
          obstacleFlags[o.id] = true;
        }
      }
    }
  }

  if (selfCollision) {
    const allowed = new Set(model.allowedCollisionPairs.map(([i, j]) => i * 1000 + j));
    for (let i = 0; i < robot.length; i++) {
      for (let j = i + 2; j < robot.length; j++) {
        if (allowed.has(i * 1000 + j)) continue;
        const li = robot[i]!;
        const lj = robot[j]!;
        for (let a = 0; a < li.length; a++) {
          for (let b = 0; b < lj.length; b++) {
            const pa = li[a]!;
            const pb = lj[b]!;
            if (centreDistance(pa.pose, pb.pose) - pa.bound - pb.bound >= Math.max(margin, 0))
              continue;
            const d = shapeDistance(pa.shape, pa.pose, pb.shape, pb.pose);
            if (d < margin) {
              pairs.push({
                a: { kind: 'link', link: i, shape: a },
                b: { kind: 'link', link: j, shape: b },
                distance: d,
              });
            }
            if (d < 0) {
              links[i] = true;
              links[j] = true;
            }
          }
        }
      }
    }
  }

  return {
    colliding: links.some(Boolean),
    links,
    obstacles: obstacleFlags,
    pairs,
  };
};

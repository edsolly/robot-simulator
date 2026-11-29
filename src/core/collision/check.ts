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
import { posedShapes, shapesWithGripper } from '../robot/geometry';
import { boundingRadius, shapeDistance } from './distance';

interface Posed {
  shape: Shape;
  pose: Mat4;
  bound: number;
}

const centreDistance = (a: Mat4, b: Mat4) =>
  Math.hypot(a[12]! - b[12]!, a[13]! - b[13]!, a[14]! - b[14]!);

export const DEFAULT_COLLISION_OPTIONS: CollisionOptions = {
  margin: 0,
  selfCollision: true,
  gripperOpening: 1,
  attachedObstacleIds: [],
};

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

  const gripperOpening = opts.gripperOpening ?? DEFAULT_COLLISION_OPTIONS.gripperOpening;
  const attached = new Set(opts.attachedObstacleIds ?? []);
  const lastLink = model.joints.length;
  // Gripper shapes are appended to the last link (shape indices continue after
  // the link's own collision shapes).
  const shapes = shapesWithGripper(
    model.collisionShapes,
    model.joints,
    model.gripper,
    gripperOpening,
  );
  const poses = posedShapes(shapes, fk.linkFrames, fk.jointFrames);
  const robot: Posed[][] = shapes.map((list, li) =>
    list.map((s, si) => ({
      shape: s.shape,
      pose: poses[li]![si]!,
      bound: boundingRadius(s.shape),
    })),
  );

  let obstacleContact = false;
  const posedObstacles = obstacles.map((o) => ({
    o,
    pose: mat4FromPose(o.pose),
    bound: boundingRadius(o.shape),
  }));
  for (const { o, pose, bound } of posedObstacles) {
    obstacleFlags[o.id] = false;
    const held = attached.has(o.id);
    for (let li = 0; li < robot.length; li++) {
      if (held && li === lastLink) continue;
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

  // Held objects against every other obstacle (a carried part can hit a fixture).
  for (let i = 0; i < posedObstacles.length; i++) {
    const A = posedObstacles[i]!;
    for (let j = 0; j < posedObstacles.length; j++) {
      const B = posedObstacles[j]!;
      if (i === j || !attached.has(A.o.id)) continue;
      // Each held/held pair once.
      if (attached.has(B.o.id) && j < i) continue;
      if (centreDistance(A.pose, B.pose) - A.bound - B.bound >= Math.max(margin, 0)) continue;
      const d = shapeDistance(A.o.shape, A.pose, B.o.shape, B.pose);
      if (d < margin) {
        pairs.push({
          a: { kind: 'obstacle', id: A.o.id },
          b: { kind: 'obstacle', id: B.o.id },
          distance: d,
        });
      }
      if (d < 0) {
        obstacleFlags[A.o.id] = true;
        obstacleFlags[B.o.id] = true;
        obstacleContact = true;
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
    colliding: obstacleContact || links.some(Boolean),
    links,
    obstacles: obstacleFlags,
    pairs,
  };
};

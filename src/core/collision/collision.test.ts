import { describe, expect, it } from 'vitest';
import type { Mat4, Obstacle, Shape, Vec3 } from '../types';
import { boundingRadius, closestPointsSegmentSegment, shapeDistance } from './distance';
import { checkCollisions } from './check';
import { getBuiltinRobot, BUILTIN_ROBOTS } from '../robot/library';
import { forwardKinematics } from '../kinematics/fk';
import {
  mat4AxisAngle,
  mat4FromTranslation,
  mat4Identity,
  mat4Multiply,
  mat4RotX,
  mat4RotY,
  mat4TransformPoint,
  mat4Translation,
} from '../math/mat4';
import { createRng } from '../math/prng';
import { vNormalize } from '../math/vec3';
import { posedShapes } from '../robot/geometry';

const T = (x: number, y: number, z: number) => mat4FromTranslation([x, y, z]);
const sphere = (radius: number): Shape => ({ kind: 'sphere', radius });
const box = (x: number, y: number, z: number): Shape => ({ kind: 'box', halfExtents: [x, y, z] });
const capsule = (radius: number, halfHeight: number): Shape => ({
  kind: 'capsule',
  radius,
  halfHeight,
});
const cylinder = (radius: number, halfHeight: number): Shape => ({
  kind: 'cylinder',
  radius,
  halfHeight,
});

describe('closed-form distances', () => {
  it('sphere–sphere', () => {
    expect(shapeDistance(sphere(0.1), T(0, 0, 0), sphere(0.2), T(1, 0, 0))).toBeCloseTo(0.7, 12);
    expect(shapeDistance(sphere(0.6), T(0, 0, 0), sphere(0.6), T(1, 0, 0))).toBeCloseTo(-0.2, 12);
  });

  it('sphere–capsule (side and cap)', () => {
    // Capsule along z from -0.5 to 0.5.
    expect(shapeDistance(sphere(0.1), T(1, 0, 0.2), capsule(0.2, 0.5), mat4Identity())).toBeCloseTo(
      0.7,
      12,
    );
    expect(shapeDistance(sphere(0.1), T(0, 0, 1.5), capsule(0.2, 0.5), mat4Identity())).toBeCloseTo(
      0.7,
      12,
    );
  });

  it('capsule–capsule parallel, crossing and skew', () => {
    expect(shapeDistance(capsule(0.1, 0.5), T(0, 0, 0), capsule(0.1, 0.5), T(1, 0, 0))).toBeCloseTo(
      0.8,
      12,
    );
    // Crossing at right angles, offset 0.5 in y.
    expect(
      shapeDistance(
        capsule(0.1, 1),
        mat4Identity(),
        capsule(0.1, 1),
        mat4Multiply(T(0.5, 0, 0), mat4RotX(Math.PI / 2)),
      ),
    ).toBeCloseTo(0.3, 12);
    const skew = mat4Multiply(T(0, 0.5, 0), mat4RotY(Math.PI / 2));
    expect(shapeDistance(capsule(0.05, 1), mat4Identity(), capsule(0.05, 1), skew)).toBeCloseTo(
      0.4,
      12,
    );
  });

  it('segment closest points handle degenerate segments', () => {
    const r = closestPointsSegmentSegment([0, 0, 0], [0, 0, 0], [1, -1, 0], [1, 1, 0]);
    expect(r.distance).toBeCloseTo(1, 12);
    expect(r.c2).toEqual([1, 0, 0]);
    const p = closestPointsSegmentSegment([0, 0, 0], [0, 0, 1], [1, 0, 0], [1, 0, 0]);
    expect(p.distance).toBeCloseTo(1, 12);
  });
});

describe('GJK-based distances', () => {
  it('sphere–box outside faces, edges and corners', () => {
    const b = box(0.5, 0.5, 0.5);
    expect(shapeDistance(sphere(0.1), T(1, 0, 0), b, mat4Identity())).toBeCloseTo(0.4, 9);
    expect(shapeDistance(sphere(0.1), T(1, 1, 0), b, mat4Identity())).toBeCloseTo(
      Math.SQRT2 * 0.5 - 0.1,
      9,
    );
    expect(shapeDistance(sphere(0.1), T(1, 1, 1), b, mat4Identity())).toBeCloseTo(
      Math.sqrt(3) * 0.5 - 0.1,
      9,
    );
  });

  it('sphere inside a box reports penetration depth', () => {
    expect(
      shapeDistance(sphere(0.1), T(0.3, 0, 0), box(0.5, 0.5, 0.5), mat4Identity()),
    ).toBeCloseTo(-0.3, 6);
  });

  it('box–box separated, rotated and overlapping', () => {
    const b = box(0.5, 0.5, 0.5);
    expect(shapeDistance(b, mat4Identity(), b, T(1.5, 0, 0))).toBeCloseTo(0.5, 9);
    // Rotate the second box 45° about z: its corner points at the first box.
    const rot = mat4Multiply(T(2, 0, 0), mat4AxisAngle([0, 0, 1], Math.PI / 4));
    expect(shapeDistance(b, mat4Identity(), b, rot)).toBeCloseTo(2 - 0.5 - Math.SQRT1_2, 9);
    expect(shapeDistance(b, mat4Identity(), b, T(0.8, 0, 0))).toBeCloseTo(-0.2, 6);
  });

  it('cylinder–sphere and cylinder–box', () => {
    const c = cylinder(0.2, 0.5);
    expect(shapeDistance(c, mat4Identity(), sphere(0.1), T(1, 0, 0))).toBeCloseTo(0.7, 9);
    expect(shapeDistance(c, mat4Identity(), sphere(0.1), T(0, 0, 1))).toBeCloseTo(0.4, 9);
    // Above the rim edge.
    expect(shapeDistance(c, mat4Identity(), sphere(0.1), T(0.5, 0, 0.8))).toBeCloseTo(
      Math.hypot(0.3, 0.3) - 0.1,
      7,
    );
    expect(shapeDistance(c, mat4Identity(), box(0.1, 0.1, 0.1), T(0, 0, 0.7))).toBeCloseTo(0.1, 9);
    expect(shapeDistance(c, mat4Identity(), sphere(0.1), T(0.15, 0, 0))).toBeCloseTo(-0.15, 4);
  });

  it('capsule–box', () => {
    expect(
      shapeDistance(capsule(0.1, 0.5), T(1, 0, 0), box(0.5, 0.5, 0.5), mat4Identity()),
    ).toBeCloseTo(0.4, 9);
    expect(
      shapeDistance(
        capsule(0.1, 0.5),
        mat4Multiply(T(0, 0, 1.2), mat4RotY(Math.PI / 2)),
        box(0.5, 0.5, 0.5),
        mat4Identity(),
      ),
    ).toBeCloseTo(0.6, 9);
  });

  it('is symmetric and agrees with brute-force sampling for random separated pairs', () => {
    const rng = createRng(3);
    const shapes: Shape[] = [
      box(0.2, 0.1, 0.3),
      cylinder(0.15, 0.25),
      capsule(0.1, 0.2),
      sphere(0.12),
    ];
    const randPose = (): Mat4 =>
      mat4AxisAngle(vNormalize([rng() - 0.5, rng() - 0.5, rng() - 0.5]), rng() * 6, [
        rng() * 2 - 1,
        rng() * 2 - 1,
        rng() * 2 - 1,
      ]);
    // Sample surface points of a shape to upper-bound the distance.
    const samplePoints = (s: Shape, pose: Mat4): Vec3[] => {
      const pts: Vec3[] = [];
      for (let k = 0; k < 1500; k++) {
        let p: Vec3;
        const u = rng() * 2 - 1,
          v = rng() * 2 - 1,
          w = rng() * 2 - 1;
        switch (s.kind) {
          case 'box':
            p = [u * s.halfExtents[0], v * s.halfExtents[1], w * s.halfExtents[2]];
            break;
          case 'cylinder': {
            const a = rng() * 2 * Math.PI;
            const r = Math.sqrt(rng()) * s.radius;
            p = [r * Math.cos(a), r * Math.sin(a), w * s.halfHeight];
            break;
          }
          case 'capsule': {
            const d = vNormalize([u, v, w]);
            const rr = s.radius * Math.cbrt(rng());
            p = [d[0] * rr, d[1] * rr, d[2] * rr + (rng() * 2 - 1) * s.halfHeight];
            break;
          }
          case 'sphere': {
            const d = vNormalize([u, v, w]);
            const rr = s.radius * Math.cbrt(rng());
            p = [d[0] * rr, d[1] * rr, d[2] * rr];
            break;
          }
        }
        pts.push(mat4TransformPoint(pose, p));
      }
      return pts;
    };
    let tested = 0;
    for (let trial = 0; trial < 40 && tested < 12; trial++) {
      const a = shapes[trial % 4]!;
      const b = shapes[(trial + 1 + (trial >> 2)) % 4]!;
      const pa = randPose();
      const pb = randPose();
      const d = shapeDistance(a, pa, b, pb);
      expect(shapeDistance(b, pb, a, pa)).toBeCloseTo(d, 6);
      if (d < 0.05) continue;
      tested++;
      const A = samplePoints(a, pa);
      const B = samplePoints(b, pb);
      let best = Infinity;
      for (const p of A)
        for (const q of B) best = Math.min(best, Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]));
      expect(d).toBeLessThanOrEqual(best + 1e-9);
      expect(best - d).toBeLessThan(0.06);
    }
    expect(tested).toBeGreaterThan(5);
  });

  it('bounding radii enclose the shapes', () => {
    expect(boundingRadius(box(1, 2, 2))).toBeCloseTo(3, 12);
    expect(boundingRadius(capsule(0.1, 0.5))).toBeCloseTo(0.6, 12);
    expect(boundingRadius(cylinder(0.3, 0.4))).toBeCloseTo(0.5, 12);
    expect(boundingRadius(sphere(0.2))).toBe(0.2);
  });
});

const obstacleAt = (id: string, shape: Shape, p: Vec3): Obstacle => ({
  id,
  name: id,
  shape,
  pose: { position: p, quaternion: [0, 0, 0, 1] },
});

describe('checkCollisions', () => {
  const r = getBuiltinRobot('heron-h6')!;
  const fk = forwardKinematics(r, r.home);

  it('detects an obstacle placed on the TCP and flags the right link', () => {
    const tcp = mat4Translation(fk.tcp);
    const far = obstacleAt('far', box(0.1, 0.1, 0.1), [-2, -2, 0.1]);
    const hit = obstacleAt('hit', sphere(0.05), tcp);
    const rep = checkCollisions(r, fk, [far, hit]);
    expect(rep.colliding).toBe(true);
    expect(rep.obstacles).toEqual({ far: false, hit: true });
    expect(rep.links[6]).toBe(true);
    expect(rep.links[0]).toBe(false);
    expect(rep.pairs.every((p) => p.distance < 0)).toBe(true);
    expect(rep.pairs.some((p) => p.b.kind === 'obstacle' && p.b.id === 'hit')).toBe(true);
  });

  it('lists near pairs within the margin without flagging a collision', () => {
    const tcp = mat4Translation(fk.tcp);
    const near = obstacleAt('near', sphere(0.05), [tcp[0], tcp[1], tcp[2] - 0.12]);
    const rep0 = checkCollisions(r, fk, [near]);
    expect(rep0.colliding).toBe(false);
    expect(rep0.pairs.length).toBe(0);
    const rep = checkCollisions(r, fk, [near], { margin: 0.2 });
    expect(rep.colliding).toBe(false);
    expect(rep.pairs.length).toBeGreaterThan(0);
    expect(rep.pairs.every((p) => p.distance >= 0 && p.distance < 0.2)).toBe(true);
  });

  it('detects self-collision when the arm folds onto itself and respects the switch', () => {
    // Kestrel forearm folded back onto the upper arm (elbow at ~180°).
    const k = getBuiltinRobot('kestrel-c6')!;
    const fk2 = forwardKinematics(k, [0, -1.57, 3.1, 0, 1.57, 0]);
    const rep = checkCollisions(k, fk2, []);
    expect(rep.colliding).toBe(true);
    expect(rep.links[4]).toBe(true);
    expect(rep.pairs.every((p) => p.a.kind === 'link' && p.b.kind === 'link')).toBe(true);
    for (const p of rep.pairs) {
      if (p.a.kind === 'link' && p.b.kind === 'link') {
        expect(Math.abs(p.a.link - p.b.link)).toBeGreaterThan(1);
        expect(k.allowedCollisionPairs).not.toContainEqual([p.a.link, p.b.link]);
      }
    }
    expect(checkCollisions(k, fk2, [], { selfCollision: false }).colliding).toBe(false);
  });

  it('home poses of all built-ins are free of self-collision with exclusions applied', () => {
    for (const m of BUILTIN_ROBOTS) {
      const rep = checkCollisions(m, forwardKinematics(m, m.home), [], { selfCollision: true });
      expect(rep.colliding).toBe(false);
      expect(rep.links.length).toBe(m.joints.length + 1);
    }
  });

  it('is fast enough to run every frame (7 links × 10 obstacles)', () => {
    const obstacles: Obstacle[] = [];
    for (let k = 0; k < 10; k++) {
      const shape: Shape = [
        box(0.1, 0.1, 0.1),
        sphere(0.1),
        cylinder(0.08, 0.15),
        capsule(0.06, 0.12),
      ][k % 4]!;
      obstacles.push(
        obstacleAt(`o${k}`, shape, [0.3 + 0.1 * k, 0.2 * ((k % 3) - 1), 0.3 + 0.05 * k]),
      );
    }
    const t0 = performance.now();
    const runs = 200;
    for (let k = 0; k < runs; k++) checkCollisions(r, fk, obstacles);
    const per = (performance.now() - t0) / runs;
    expect(per).toBeLessThan(2);
  });

  it('collision shapes are posed in J_i for links ≥ 1 and in L_0 for the base', () => {
    const posed = posedShapes(r.collisionShapes, fk.linkFrames, fk.jointFrames);
    expect(posed.length).toBe(7);
    expect(Array.from(posed[1]![0]!)).toEqual(
      Array.from(mat4Multiply(fk.jointFrames[0]!, r.collisionShapes[1]![0]!.pose)),
    );
  });
});

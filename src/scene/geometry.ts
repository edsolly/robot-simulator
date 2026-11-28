import { CapsuleGeometry, CylinderGeometry, SphereGeometry, type BufferGeometry } from 'three';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import type { Shape } from '@core';

export type GeometryDetail = 'high' | 'low';

const MIN = 1e-4;

/**
 * Builds a BufferGeometry for a core Shape, centred at the local origin with
 * cylinder and capsule axes along local Z (the core convention). The caller
 * owns the returned geometry and must dispose it.
 */
export function shapeGeometry(shape: Shape, detail: GeometryDetail = 'high'): BufferGeometry {
  const radial = detail === 'high' ? 56 : 20;
  switch (shape.kind) {
    case 'sphere':
      return new SphereGeometry(Math.max(shape.radius, MIN), radial, detail === 'high' ? 36 : 14);
    case 'box': {
      const [hx, hy, hz] = shape.halfExtents.map((v) => Math.max(v, MIN)) as [
        number,
        number,
        number,
      ];
      if (detail === 'low') {
        return new RoundedBoxGeometry(hx * 2, hy * 2, hz * 2, 1, 0);
      }
      const bevel = Math.min(hx, hy, hz) * 0.18;
      return new RoundedBoxGeometry(hx * 2, hy * 2, hz * 2, 3, bevel);
    }
    case 'cylinder': {
      const g = new CylinderGeometry(
        Math.max(shape.radius, MIN),
        Math.max(shape.radius, MIN),
        Math.max(shape.halfHeight * 2, MIN),
        radial,
        1,
      );
      g.rotateX(Math.PI / 2);
      return g;
    }
    case 'capsule': {
      const g = new CapsuleGeometry(
        Math.max(shape.radius, MIN),
        Math.max(shape.halfHeight * 2, MIN),
        detail === 'high' ? 14 : 6,
        radial,
      );
      g.rotateX(Math.PI / 2);
      return g;
    }
  }
}

/** Short hollow band around local Z, used for joint seams and accent rings. */
export function ringGeometry(radius: number, height: number): BufferGeometry {
  const g = new CylinderGeometry(radius, radius, Math.max(height, MIN), 64, 1, true);
  g.rotateX(Math.PI / 2);
  return g;
}

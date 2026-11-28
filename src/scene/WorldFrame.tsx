import type { ReactNode } from 'react';
import { WORLD_ROTATION_X } from './frame';

/**
 * Maps core's Z-up world into Three.js' Y-up world. This is the only place the
 * rotation is applied; children are authored directly in core coordinates.
 */
export function WorldFrame({ children }: { children?: ReactNode }) {
  return <group rotation={[WORLD_ROTATION_X, 0, 0]}>{children}</group>;
}

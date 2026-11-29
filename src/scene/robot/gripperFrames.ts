import { Matrix4 } from 'three';
import {
  gripperFingerFrames,
  gripperGap,
  gripperShapes,
  type GripperSpec,
  type LinkShape,
} from '@core';

/**
 * Finger frames from core, or (if the helper is unavailable) a parallel-jaw
 * approximation from the fingertip gap: fingers at the palm end, ±X.
 */
export function fingerFrames(spec: GripperSpec, opening: number): [Matrix4, Matrix4] {
  try {
    const [a, b] = gripperFingerFrames(spec, opening);
    return [new Matrix4().fromArray(a), new Matrix4().fromArray(b)];
  } catch {
    const x = gripperGap(spec, opening) / 2 + spec.fingerThickness / 2;
    return [
      new Matrix4().makeTranslation(x, 0, spec.palmLength),
      new Matrix4().makeTranslation(-x, 0, spec.palmLength),
    ];
  }
}

/** Gripper collision primitives in flange coordinates, or none if unavailable. */
export function safeGripperShapes(spec: GripperSpec, opening: number): LinkShape[] {
  try {
    return gripperShapes(spec, opening);
  } catch {
    return [];
  }
}

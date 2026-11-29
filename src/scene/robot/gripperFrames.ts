import { Matrix4 } from 'three';
import {
  gripperFingerFrames,
  gripperLinkFrames,
  gripperLinkLength,
  gripperShapes,
  type FingerGripperSpec,
  type GripperSpec,
  type LinkShape,
} from '@core';

/** Finger frames [left, right] from core as three.js matrices (flange coordinates). */
export function fingerFrames(spec: FingerGripperSpec, opening: number): [Matrix4, Matrix4] {
  const [a, b] = gripperFingerFrames(spec, opening);
  return [new Matrix4().fromArray(a), new Matrix4().fromArray(b)];
}

/** Gripper collision primitives in flange coordinates, or none if unavailable. */
export function safeGripperShapes(spec: GripperSpec, opening: number): LinkShape[] {
  try {
    return gripperShapes(spec, opening);
  } catch {
    return [];
  }
}

/**
 * Claw linkage bar frames (origin at the palm pivot, bar along +Z) and bar
 * length; none for other gripper types or if the linkage is unavailable.
 */
export function linkFrames(
  spec: GripperSpec,
  opening: number,
): { frames: Matrix4[]; length: number } {
  if (spec.kind !== 'claw') return { frames: [], length: 0 };
  try {
    return {
      frames: gripperLinkFrames(spec, opening).map((m) => new Matrix4().fromArray(m)),
      length: gripperLinkLength(spec),
    };
  } catch {
    return { frames: [], length: 0 };
  }
}

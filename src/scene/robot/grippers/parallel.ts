import { CylinderGeometry } from 'three';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import type { ParallelGripperSpec } from '@core';
import { fingerFrames } from '../gripperFrames';
import { inwardSign } from './claw';
import { alongZ, at, createKit, setPose, type GripperVisual } from './kit';

/**
 * Parallel-jaw gripper: round flange adaptor, painted body with an accent
 * band, a graphite rail across its far end, and two carriages that slide on
 * the rail carrying straight fingers with rubber pads. Everything stays inside
 * the core's collision box (body) and finger boxes.
 */
export function buildParallel(spec: ParallelGripperSpec): GripperVisual {
  const kit = createKit();
  const { root, material, accent, add } = kit;
  const BW = spec.bodyWidth;
  const BD = spec.bodyDepth;
  const BL = spec.bodyLength;
  const T = spec.fingerThickness;
  const W = spec.fingerWidth;
  const L = spec.fingerLength;

  const mountH = Math.max(BL * 0.1, 0.004);
  const mountR = Math.min(BW, BD) * 0.48;
  add(
    root,
    alongZ(new CylinderGeometry(mountR, mountR, mountH, 48)),
    material('anodised'),
    at(0, 0, mountH / 2),
  );
  const railH = Math.max(Math.min(BL * 0.2, 0.014), 0.004);
  const bodyH = Math.max(BL - mountH - railH, 0.004);
  const bevel = Math.min(BW, BD, bodyH) * 0.12;
  add(
    root,
    new RoundedBoxGeometry(BW * 0.96, BD * 0.96, bodyH, 3, bevel),
    material('painted'),
    at(0, 0, mountH + bodyH / 2),
  );
  const bandH = Math.max(bodyH * 0.1, 0.0012);
  add(
    root,
    new RoundedBoxGeometry(BW * 0.97, BD * 0.97, bandH, 2, bandH * 0.3),
    accent,
    at(0, 0, mountH + bodyH * 0.62),
  );
  // Rail across the far end, with end stops.
  const railD = BD * 0.5;
  add(
    root,
    new RoundedBoxGeometry(BW, railD, railH, 2, Math.min(railD, railH) * 0.2),
    material('graphite'),
    at(0, 0, BL - railH / 2),
  );
  for (const sx of [1, -1]) {
    add(
      root,
      new RoundedBoxGeometry(BW * 0.03, BD * 0.9, railH, 1, 0.0005),
      material('anodised'),
      at(sx * BW * 0.485, 0, BL - railH / 2),
    );
  }

  // Fingers: origin at the rail face (z = bodyLength); body from 0 to L.
  const fingers = fingerFrames(spec, 0).map((frame) => {
    const s = inwardSign(frame);
    const g = kit.group();
    // Carriage straddling the rail; its inner edge is flush with the pad plane.
    const carW = T * 2;
    add(
      g,
      new RoundedBoxGeometry(carW, BD * 0.66, railH * 0.9, 2, Math.min(carW, railH) * 0.15),
      material('anodised'),
      at(-s * (carW / 2 - T / 2), 0, -railH * 0.45),
    );
    add(
      g,
      new RoundedBoxGeometry(T, W, L, 2, Math.min(T, W) * 0.15),
      material('brushed'),
      at(0, 0, L / 2),
    );
    const padT = Math.min(0.0016, T * 0.22);
    add(
      g,
      new RoundedBoxGeometry(padT, W * 0.8, L * 0.55, 2, padT * 0.4),
      material('rubber'),
      at(s * (T / 2 - padT / 2 + 0.0002), 0, L * 0.68),
    );
    g.matrix.copy(frame);
    return g;
  });

  return kit.finish((opening) => {
    fingerFrames(spec, opening).forEach((m, i) => setPose(fingers[i], m));
  });
}

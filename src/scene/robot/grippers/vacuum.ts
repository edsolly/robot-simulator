import { Color, CylinderGeometry, LatheGeometry, Vector2 } from 'three';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import type { VacuumGripperSpec } from '@core';
import { createSurfaceMaterial } from '../../materials';
import { ringGeometry } from '../../geometry';
import { alongZ, at, createKit, type GripperVisual } from './kit';

const SUCTION = new Color('#38d9a9');

/**
 * Vacuum gripper: flange adaptor, valve block with an air fitting, brushed
 * stem with an accent ring and a suction indicator, and a rubber bellows cup
 * whose lip is at the TCP. The indicator lights up as suction builds
 * (opening 1 → 0).
 */
export function buildVacuum(spec: VacuumGripperSpec): GripperVisual {
  const kit = createKit();
  const { root, material, accent, add } = kit;
  const SL = spec.stemLength;
  const SR = spec.stemRadius;
  const CR = spec.cupRadius;
  const CH = spec.cupHeight;

  const mountH = Math.max(SL * 0.1, 0.004);
  const mountR = Math.max(SR * 2.2, CR * 0.8);
  add(
    root,
    alongZ(new CylinderGeometry(mountR, mountR, mountH, 48)),
    material('anodised'),
    at(0, 0, mountH / 2),
  );
  // Valve block with a side air fitting.
  const blockH = Math.max(SL * 0.3, 0.008);
  const blockW = Math.max(SR * 2.6, 0.012);
  add(
    root,
    new RoundedBoxGeometry(blockW, blockW, blockH, 2, blockW * 0.12),
    material('painted'),
    at(0, 0, mountH + blockH / 2),
  );
  const fitR = Math.max(SR * 0.45, 0.002);
  const fitL = blockW * 0.45;
  add(
    root,
    new CylinderGeometry(fitR, fitR, fitL, 20).rotateZ(Math.PI / 2),
    material('brushed'),
    at(blockW / 2 + fitL / 2, 0, mountH + blockH * 0.55),
  );
  add(
    root,
    new CylinderGeometry(fitR * 1.5, fitR * 1.5, fitL * 0.35, 20).rotateZ(Math.PI / 2),
    accent,
    at(blockW / 2 + fitL * 0.85, 0, mountH + blockH * 0.55),
  );
  // Suction indicator on the opposite face.
  const led = kit.own(createSurfaceMaterial('graphite'));
  led.emissive.copy(SUCTION);
  led.emissiveIntensity = 0;
  add(
    root,
    new RoundedBoxGeometry(0.0012, blockW * 0.32, blockH * 0.28, 1, 0.0004),
    led,
    at(-blockW / 2 - 0.0004, 0, mountH + blockH * 0.55),
  );

  // Stem.
  const stemStart = mountH + blockH;
  const stemH = Math.max(SL - stemStart, 0.002);
  add(
    root,
    alongZ(new CylinderGeometry(SR, SR, stemH, 32)),
    material('brushed'),
    at(0, 0, stemStart + stemH / 2),
  );
  add(
    root,
    ringGeometry(SR * 1.02, Math.max(stemH * 0.08, 0.001)),
    accent,
    at(0, 0, stemStart + stemH * 0.3),
  );

  // Bellows cup: two convolutions flaring out to the lip at z = SL + CH.
  const r0 = Math.min(SR * 1.15, CR * 0.7);
  const profile = [
    [0, 0],
    [r0, 0],
    [r0 * 1.3, CH * 0.12],
    [r0 * 1.02, CH * 0.24],
    [r0 * 1.4, CH * 0.38],
    [r0 * 1.08, CH * 0.5],
    [CR * 0.72, CH * 0.72],
    [CR * 0.94, CH * 0.9],
    [CR, CH],
    [CR * 0.9, CH],
    [CR * 0.62, CH * 0.88],
    [0, CH * 0.8],
  ].map(([x, y]) => new Vector2(x, y));
  add(root, alongZ(new LatheGeometry(profile, 48)), material('rubber'), at(0, 0, SL));

  return kit.finish((opening) => {
    led.emissiveIntensity = 2.2 * Math.max(0, Math.min(1, 1 - opening));
  });
}

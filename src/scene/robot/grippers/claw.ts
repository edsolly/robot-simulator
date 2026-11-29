import { CylinderGeometry, ExtrudeGeometry, Matrix4, Shape, Vector3, type Group } from 'three';
import type { BufferGeometry } from 'three';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import type { ClawGripperSpec } from '@core';
import { ringGeometry } from '../../geometry';
import { fingerFrames, linkFrames } from '../gripperFrames';
import { alongZ, at, createKit, setPose, type GripperVisual, type Kit } from './kit';

/** Visual cross-section of a linkage bar (m) and pin radii. */
const BAR_X = 0.0042;
const BAR_Y = 0.0036;
const PIN_R = 0.0016;
const CAP_R = 0.0026;
const CAP_H = 0.0014;

/** Sign (±1) of the finger-local X direction that points towards the grip centre. */
export function inwardSign(frame: Matrix4): number {
  const px = frame.elements[12] ?? 0;
  const toCentre = new Vector3(px >= 0 ? -1 : 1, 0, 0);
  const local = toCentre.transformDirection(frame.clone().setPosition(0, 0, 0).invert());
  if (Math.abs(local.x) < 1e-3) return px >= 0 ? -1 : 1;
  return local.x > 0 ? 1 : -1;
}

/**
 * Finger body: a bevelled profile whose inner face is flat at local
 * x = s·T/2 (the core's pad surface) and whose outer face tapers towards the
 * inner side over the last quarter, giving an inward-hooked claw tip without
 * protruding past the contact plane.
 */
function fingerGeometry(T: number, W: number, L: number, s: number): BufferGeometry {
  const b = Math.min(T, W) * 0.12;
  const profile = new Shape();
  profile.moveTo(b, b);
  profile.lineTo(T - b, b);
  profile.lineTo(T - b, L * 0.72);
  profile.lineTo(T * 0.38, L - b);
  profile.lineTo(b, L - b);
  profile.closePath();
  const g = new ExtrudeGeometry(profile, {
    depth: Math.max(W - 2 * b, 1e-4),
    bevelEnabled: true,
    bevelThickness: b,
    bevelSize: b,
    bevelSegments: 2,
    curveSegments: 4,
  });
  // Profile (w, v, depth) → finger (x = s·(T/2 − w), y = ±(depth − W/2 + b), z = v);
  // the y sign follows s so the transform never mirrors.
  g.applyMatrix4(
    new Matrix4().set(-s, 0, 0, (s * T) / 2, 0, 0, s, -s * (W / 2 - b), 0, 1, 0, 0, 0, 0, 0, 1),
  );
  g.computeVertexNormals();
  return g;
}

/** Pin along Y through (x, z) spanning ±halfSpan, with dark caps on both ends. */
function pin(kit: Kit, parent: Group, x: number, z: number, halfSpan: number) {
  kit.add(
    parent,
    new CylinderGeometry(PIN_R, PIN_R, halfSpan * 2, 16),
    kit.material('brushed'),
    at(x, 0, z),
  );
  for (const side of [1, -1]) {
    kit.add(
      parent,
      new CylinderGeometry(CAP_R, CAP_R, CAP_H, 20),
      kit.material('anodised'),
      at(x, side * (halfSpan + CAP_H / 2), z),
    );
  }
}

/** Parallel-linkage claw: palm, yoke, four bars and two hooked fingers. */
export function buildClaw(spec: ClawGripperSpec): GripperVisual {
  const kit = createKit();
  const { root, material, accent, add } = kit;

  const T = spec.fingerThickness;
  const W = spec.fingerWidth;
  const L = spec.fingerLength;
  const R = spec.palmRadius;

  // Linkage geometry at the closed pose: pivot spacing, height and stagger.
  const closedLinks = linkFrames(spec, 0);
  const p = (i: number) => {
    const m = closedLinks.frames[i];
    return m ? new Vector3().setFromMatrixPosition(m) : null;
  };
  const driver = p(0);
  const follower = p(1);
  const pivotX = driver ? Math.abs(driver.x) : 0;
  const pivotZ = driver ? driver.z : spec.palmLength;
  const stagger = driver && follower ? follower.z - driver.z : 0;
  const ySide = driver ? Math.abs(driver.y) : W / 2 + BAR_Y;
  const pinSpan = ySide + BAR_Y / 2 + 0.0005;
  const hasLinks = closedLinks.frames.length >= 4;

  // Palm: anodised flange adaptor, painted collar with accent ring, and a
  // narrow machined yoke that carries the four pivot pins between the bars.
  const mountH = Math.max(spec.palmLength * 0.16, 0.004);
  add(
    root,
    alongZ(new CylinderGeometry(R * 0.92, R * 0.92, mountH, 48)),
    material('anodised'),
    at(0, 0, mountH / 2),
  );
  const yokeTop = hasLinks ? pivotZ - 0.006 : spec.palmLength * 0.7;
  const collarH = Math.max(yokeTop - mountH, 0.004);
  add(
    root,
    alongZ(new CylinderGeometry(R * 0.8, R * 0.86, collarH, 48)),
    material('painted'),
    at(0, 0, mountH + collarH / 2),
  );
  add(
    root,
    ringGeometry(R * 0.81, Math.max(collarH * 0.12, 0.0012)),
    accent,
    at(0, 0, mountH + collarH * 0.55),
  );
  const yokeStart = mountH + collarH;
  const yokeEnd = hasLinks ? pivotZ + stagger + 0.006 : spec.palmLength;
  const yokeH = Math.max(yokeEnd - yokeStart, 0.004);
  const yokeW = hasLinks ? 2 * (pivotX + 0.0055) : R * 1.6;
  const yokeD = hasLinks ? Math.max(2 * (ySide - BAR_Y / 2 - 0.0008), W * 0.5) : W * 1.2;
  add(
    root,
    new RoundedBoxGeometry(yokeW, yokeD, yokeH, 3, Math.min(yokeW, yokeD, yokeH) * 0.2),
    material('anodised'),
    at(0, 0, yokeStart + yokeH / 2),
  );
  add(
    root,
    new RoundedBoxGeometry(R * 1.5, yokeD * 0.7, Math.max(yokeH * 0.18, 0.0015), 2, 0.0006),
    material('graphite'),
    at(0, 0, yokeStart + 0.001),
  );
  if (hasLinks) {
    for (const sx of [1, -1]) {
      pin(kit, root, sx * pivotX, pivotZ, pinSpan);
      pin(kit, root, sx * pivotX, pivotZ + stagger, pinSpan);
    }
  }

  // Bars: brushed links from the yoke pins to the finger pins.
  const bars: Group[] = [];
  if (hasLinks) {
    for (const frame of closedLinks.frames) {
      const g = kit.group();
      g.matrix.copy(frame);
      const len = closedLinks.length;
      add(
        g,
        new RoundedBoxGeometry(BAR_X, BAR_Y, len + CAP_R * 2, 2, Math.min(BAR_X, BAR_Y) * 0.35),
        material('brushed'),
        at(0, 0, len / 2),
      );
      bars.push(g);
    }
  }

  // Fingers: tapered claw body, rubber grip pad flush with the contact plane,
  // and the two pins the bars attach to.
  const fingers = fingerFrames(spec, 0).map((frame) => {
    const s = inwardSign(frame);
    const g = kit.group();
    add(g, fingerGeometry(T, W, L, s), material('brushed'), new Matrix4());
    const padT = Math.min(0.0016, T * 0.22);
    add(
      g,
      new RoundedBoxGeometry(padT, W * 0.8, L * 0.6, 2, padT * 0.4),
      material('rubber'),
      at(s * (T / 2 - padT / 2 + 0.0002), 0, L * 0.62),
    );
    if (hasLinks) {
      pin(kit, g, 0, 0, pinSpan);
      pin(kit, g, 0, stagger, pinSpan);
    }
    g.matrix.copy(frame);
    return g;
  });

  return kit.finish((opening) => {
    fingerFrames(spec, opening).forEach((m, i) => setPose(fingers[i], m));
    linkFrames(spec, opening).frames.forEach((m, i) => setPose(bars[i], m));
  });
}

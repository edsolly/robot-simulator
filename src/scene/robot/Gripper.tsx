import { useEffect, useMemo } from 'react';
import { useFrame } from '@react-three/fiber';
import {
  BoxGeometry,
  Color,
  CylinderGeometry,
  Group,
  Matrix4,
  Mesh,
  Vector3,
  type BufferGeometry,
  type MeshPhysicalMaterial,
} from 'three';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import type { GripperSpec, Mat4 } from '@core';
import { useSimStore } from '@state';
import { ringGeometry } from '../geometry';
import { fingerFrames } from './gripperFrames';
import { COLORS, createSurfaceMaterial, type SurfaceKind } from '../materials';

const COLLISION = new Color(COLORS.collision);
const ACCENT = new Color(COLORS.accent);

/** Sign (±1) of the finger-local X direction that points towards the grip centre. */
function inwardSign(frame: Matrix4): number {
  const px = frame.elements[12] ?? 0;
  const toCentre = new Vector3(px >= 0 ? -1 : 1, 0, 0);
  const local = toCentre.transformDirection(frame.clone().setPosition(0, 0, 0).invert());
  if (Math.abs(local.x) < 1e-3) return px >= 0 ? -1 : 1;
  return local.x > 0 ? 1 : -1;
}

interface ClawVisual {
  root: Group;
  fingers: [Group, Group];
  materials: MeshPhysicalMaterial[];
  accent: MeshPhysicalMaterial;
  glow: number;
  opening: number;
  dispose: () => void;
}

function buildClaw(spec: GripperSpec): ClawVisual {
  const root = new Group();
  root.name = 'gripper';
  root.matrixAutoUpdate = false;
  const geometries: BufferGeometry[] = [];
  const cache = new Map<SurfaceKind, MeshPhysicalMaterial>();
  const material = (kind: SurfaceKind) => {
    let m = cache.get(kind);
    if (!m) {
      m = createSurfaceMaterial(kind);
      cache.set(kind, m);
    }
    return m;
  };
  const accent = createSurfaceMaterial('accent');

  const add = (
    parent: Group,
    geometry: BufferGeometry,
    mat: MeshPhysicalMaterial,
    pose: Matrix4,
  ) => {
    geometries.push(geometry);
    const mesh = new Mesh(geometry, mat);
    mesh.matrixAutoUpdate = false;
    mesh.matrix.copy(pose);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    parent.add(mesh);
    return mesh;
  };
  const alongZ = (g: BufferGeometry) => g.rotateX(Math.PI / 2);
  const at = (x: number, y: number, z: number) => new Matrix4().makeTranslation(x, y, z);

  // Palm: anodised mounting disc, painted housing, accent ring, machined knuckle block.
  const Lp = spec.palmLength;
  const R = spec.palmRadius;
  const T = spec.fingerThickness;
  const W = spec.fingerWidth;
  const mountH = Lp * 0.14;
  add(
    root,
    alongZ(new CylinderGeometry(R * 1.04, R * 1.04, mountH, 48)),
    material('anodised'),
    at(0, 0, mountH / 2),
  );
  const bodyH = Lp * 0.62;
  add(
    root,
    alongZ(new CylinderGeometry(R * 0.96, R, bodyH, 48)),
    material('painted'),
    at(0, 0, mountH + bodyH / 2),
  );
  add(
    root,
    ringGeometry(R * 1.012, Math.max(Lp * 0.04, 0.0015)),
    accent,
    at(0, 0, mountH + bodyH * 0.25),
  );
  add(root, ringGeometry(R * 1.008, Lp * 0.1), material('rubber'), at(0, 0, mountH + bodyH * 0.25));
  const blockH = Lp - mountH - bodyH;
  const initial = fingerFrames(spec, 1);
  const pivotX = Math.max(...initial.map((f) => Math.abs(f.elements[12] ?? 0)));
  const blockW = Math.max(R * 2.1, 2 * (pivotX + T * 1.2));
  const blockD = Math.max(W * 1.25, R * 1.2);
  add(
    root,
    new RoundedBoxGeometry(blockW, blockD, blockH, 3, Math.min(blockH, blockD) * 0.22),
    material('anodised'),
    at(0, 0, Lp - blockH / 2),
  );
  // Guide rail the fingers ride on.
  add(
    root,
    new RoundedBoxGeometry(blockW * 1.02, W * 0.4, blockH * 0.35, 2, blockH * 0.08),
    material('brushed'),
    at(0, 0, Lp - blockH * 0.2),
  );

  // Fingers: carriage pin, main body, inward-hooked tip and rubber grip pads.
  const L = spec.fingerLength;
  const fingers = initial.map((frame) => {
    const s = inwardSign(frame);
    const g = new Group();
    g.matrixAutoUpdate = false;
    const pin = new CylinderGeometry(T * 0.55, T * 0.55, W * 1.15, 24);
    add(g, pin, material('brushed'), new Matrix4());
    const bodyLen = L * 0.78;
    add(
      g,
      new RoundedBoxGeometry(T, W, bodyLen, 3, Math.min(T, W) * 0.25),
      material('brushed'),
      at(0, 0, bodyLen / 2),
    );
    const tipLen = L * 0.24;
    const hook = s * 0.24;
    const tipPose = at(0, 0, bodyLen - T * 0.25)
      .multiply(new Matrix4().makeRotationY(hook))
      .multiply(at(0, 0, tipLen / 2));
    add(
      g,
      new RoundedBoxGeometry(T * 0.9, W * 0.92, tipLen, 3, Math.min(T, W) * 0.22),
      material('brushed'),
      tipPose,
    );
    const padT = Math.max(T * 0.22, 0.0008);
    add(
      g,
      new RoundedBoxGeometry(padT, W * 0.82, bodyLen * 0.55, 2, padT * 0.45),
      material('rubber'),
      at(s * (T / 2 + padT / 2), 0, bodyLen * 0.6),
    );
    add(
      g,
      new BoxGeometry(padT, W * 0.76, tipLen * 0.7),
      material('rubber'),
      tipPose.clone().multiply(at(s * (T * 0.45 + padT / 2), 0, 0)),
    );
    g.matrix.copy(frame);
    root.add(g);
    return g;
  }) as [Group, Group];

  const materials = [...cache.values()];
  return {
    root,
    fingers,
    materials,
    accent,
    glow: 0,
    opening: 1,
    dispose: () => {
      for (const geo of geometries) geo.dispose();
      for (const m of materials) m.dispose();
      accent.dispose();
    },
  };
}

/**
 * Two-finger claw on the flange. Finger poses follow `gripper.opening` every
 * frame; the claw glows red when the last link is in collision.
 */
export function Gripper({ spec }: { spec: GripperSpec }) {
  const visual = useMemo(() => buildClaw(spec), [spec]);
  useEffect(() => () => visual.dispose(), [visual]);

  useFrame((state, dt) => {
    const s = useSimStore.getState();
    const flange: Mat4 = s.fk.flange;
    visual.root.matrix.fromArray(flange);
    visual.root.matrixWorldNeedsUpdate = true;
    const opening = s.gripper.opening;
    if (opening !== visual.opening) {
      visual.opening = opening;
      const frames = fingerFrames(spec, opening);
      visual.fingers.forEach((f, i) => {
        const m = frames[i];
        if (!m) return;
        f.matrix.copy(m);
        f.matrixWorldNeedsUpdate = true;
      });
    }
    const last = s.collision.links[s.robot.joints.length] === true;
    const prev = visual.glow;
    visual.glow += ((last ? 1 : 0) - visual.glow) * Math.min(1, dt * 12);
    if (!last && visual.glow < 1e-3) visual.glow = 0;
    if (visual.glow === 0 && prev === 0) return;
    const glow = visual.glow * (0.75 + 0.25 * Math.sin(state.clock.elapsedTime * 9));
    for (const m of visual.materials) {
      m.emissive.copy(COLLISION);
      m.emissiveIntensity = glow * 1.6;
    }
    visual.accent.emissive.copy(ACCENT).lerp(COLLISION, visual.glow);
    visual.accent.color.copy(ACCENT).lerp(COLLISION, visual.glow);
  });

  return <primitive object={visual.root} />;
}

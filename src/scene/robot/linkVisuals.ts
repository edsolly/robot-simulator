import { Color, Group, Matrix4, Mesh, Quaternion, Vector3, type MeshPhysicalMaterial } from 'three';
import type { FKResult, Joint, LinkShape, RobotModel, Vec3 } from '@core';
import { ringGeometry, shapeGeometry } from '../geometry';
import { COLORS, createSurfaceMaterial, surfaceForRole, type SurfaceKind } from '../materials';

/** One rigid link: a group posed each frame from FK plus the materials it owns. */
export interface LinkVisual {
  group: Group;
  /** All materials of this link except accents (receive the collision glow). */
  materials: MeshPhysicalMaterial[];
  /** Accent ring materials (joint indicator). */
  accents: MeshPhysicalMaterial[];
  /** Index of the joint that moves this link (0-based), or null for the base. */
  joint: number | null;
  /** Smoothed collision glow 0..1. */
  glow: number;
  /** Smoothed selection highlight 0..1. */
  select: number;
}

export interface LinkShapeRobotVisual {
  root: Group;
  links: LinkVisual[];
  dispose: () => void;
}

const COLLISION = new Color(COLORS.collision);
const ACCENT = new Color(COLORS.accent);
const Z = new Vector3(0, 0, 1);

/** World frame a link's shapes are expressed in: L_0 for the base, J_i otherwise. */
export function linkAttachFrame(fk: FKResult, link: number) {
  return link === 0 ? fk.linkFrames[0] : fk.jointFrames[link - 1];
}

function isAxial(s: LinkShape): boolean {
  return s.shape.kind === 'cylinder' || s.shape.kind === 'capsule';
}

function originDistance(s: LinkShape): number {
  const p = s.pose;
  return Math.hypot(p[12] ?? 0, p[13] ?? 0, p[14] ?? 0);
}

/** Estimates a sensible joint-ring radius for links without explicit housings. */
function fallbackRadius(shapes: LinkShape[]): number {
  let r = 0;
  for (const s of shapes) {
    if (s.shape.kind === 'sphere' || isAxial(s)) {
      r = Math.max(r, (s.shape as { radius: number }).radius);
    }
  }
  return r > 0 ? r * 1.15 : 0.035;
}

function axisAlign(axis: Vec3): Matrix4 {
  const dir = new Vector3(axis[0], axis[1], axis[2]);
  if (dir.lengthSq() < 1e-12) dir.copy(Z);
  dir.normalize();
  return new Matrix4().makeRotationFromQuaternion(new Quaternion().setFromUnitVectors(Z, dir));
}

/**
 * Builds the visual hierarchy for a robot from its linkShapes: painted
 * housings, brushed metal links, rubber joint seams and an accent ring per joint.
 */
export function buildLinkShapeRobot(robot: RobotModel): LinkShapeRobotVisual {
  const root = new Group();
  root.name = 'robot';
  const geometries: { dispose: () => void }[] = [];
  const allMaterials: MeshPhysicalMaterial[] = [];
  const links: LinkVisual[] = [];

  robot.linkShapes.forEach((shapes, linkIndex) => {
    const group = new Group();
    group.name = `link-${linkIndex}`;
    group.matrixAutoUpdate = false;
    const cache = new Map<SurfaceKind, MeshPhysicalMaterial>();
    const material = (kind: SurfaceKind) => {
      let m = cache.get(kind);
      if (!m) {
        m = createSurfaceMaterial(kind);
        cache.set(kind, m);
        allMaterials.push(m);
      }
      return m;
    };
    const accents: MeshPhysicalMaterial[] = [];

    const addMesh = (
      geometry: ReturnType<typeof shapeGeometry>,
      mat: MeshPhysicalMaterial,
      pose: Matrix4,
    ) => {
      geometries.push(geometry);
      const mesh = new Mesh(geometry, mat);
      mesh.matrixAutoUpdate = false;
      mesh.matrix.copy(pose);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      group.add(mesh);
      return mesh;
    };

    for (const s of shapes) {
      const kind = surfaceForRole(s.role, s.shape.kind, linkIndex);
      addMesh(shapeGeometry(s.shape), material(kind), new Matrix4().fromArray(s.pose));
    }

    const joint: Joint | undefined = linkIndex > 0 ? robot.joints[linkIndex - 1] : undefined;
    if (joint) {
      const accent = createSurfaceMaterial('accent');
      accents.push(accent);
      allMaterials.push(accent);
      const housings = shapes
        .filter((s) => (s.role === 'housing' || s.role === undefined) && isAxial(s))
        .sort((a, b) => originDistance(a) - originDistance(b));
      const housing = housings[0];
      if (housing && (housing.shape.kind === 'cylinder' || housing.shape.kind === 'capsule')) {
        const { radius, halfHeight } = housing.shape;
        const pose = new Matrix4().fromArray(housing.pose);
        const span = halfHeight * 2;
        const band = Math.max(Math.min(span * 0.22, radius * 0.7), radius * 0.18);
        addMesh(ringGeometry(radius * 1.012, band), material('rubber'), pose);
        addMesh(ringGeometry(radius * 1.02, Math.max(band * 0.16, 0.0025)), accent, pose);
      } else {
        const sphere = shapes.find((s) => s.shape.kind === 'sphere');
        const radius =
          sphere && sphere.shape.kind === 'sphere' ? sphere.shape.radius : fallbackRadius(shapes);
        const pose = axisAlign(joint.axis);
        if (sphere)
          pose.premultiply(new Matrix4().copyPosition(new Matrix4().fromArray(sphere.pose)));
        addMesh(ringGeometry(radius * 1.015, radius * 0.22), material('rubber'), pose);
        addMesh(ringGeometry(radius * 1.025, Math.max(radius * 0.04, 0.0025)), accent, pose);
      }
    }

    root.add(group);
    links.push({
      group,
      materials: [...cache.values()],
      accents,
      joint: linkIndex > 0 ? linkIndex - 1 : null,
      glow: 0,
      select: 0,
    });
  });

  return {
    root,
    links,
    dispose: () => {
      for (const g of geometries) g.dispose();
      for (const m of allMaterials) m.dispose();
    },
  };
}

/** Per-frame update: link poses from FK, collision glow and joint selection. */
export function updateLinkShapeRobot(
  visual: LinkShapeRobotVisual,
  fk: FKResult,
  collidingLinks: readonly boolean[],
  selectedJoint: number,
  dt: number,
  time: number,
): void {
  const k = Math.min(1, dt * 12);
  const pulse = 0.75 + 0.25 * Math.sin(time * 9);
  visual.links.forEach((link, i) => {
    const frame = linkAttachFrame(fk, i);
    if (frame) {
      link.group.matrix.fromArray(frame);
      link.group.matrixWorldNeedsUpdate = true;
    }
    const glowTarget = collidingLinks[i] ? 1 : 0;
    const selTarget = link.joint !== null && link.joint === selectedJoint ? 1 : 0;
    const prevGlow = link.glow;
    const prevSel = link.select;
    link.glow += (glowTarget - link.glow) * k;
    link.select += (selTarget - link.select) * k;
    if (link.glow < 1e-3 && glowTarget === 0) link.glow = 0;
    const animating = link.glow > 0 || prevGlow !== link.glow || prevSel !== link.select;
    if (!animating) return;
    const glow = link.glow * pulse;
    for (const m of link.materials) {
      m.emissive.copy(COLLISION);
      m.emissiveIntensity = glow * 1.6;
    }
    for (const m of link.accents) {
      m.emissive.copy(ACCENT).lerp(COLLISION, link.glow);
      m.color.copy(ACCENT).lerp(COLLISION, link.glow);
      m.emissiveIntensity = 0.6 + link.select * 1.6 + glow * 1.5;
    }
  });
}

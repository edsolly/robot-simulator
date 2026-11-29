/**
 * Shared building blocks for gripper visuals: a root group in flange
 * coordinates, a per-gripper material cache, mesh helpers and the common
 * visual interface the <Gripper> component animates.
 */
import { Group, Matrix4, Mesh, type BufferGeometry, type MeshPhysicalMaterial } from 'three';
import { createSurfaceMaterial, type SurfaceKind } from '../../materials';

export interface GripperVisual {
  root: Group;
  /** Materials that glow red on collision (the accent glows separately). */
  materials: MeshPhysicalMaterial[];
  accent: MeshPhysicalMaterial;
  /** Poses the moving parts for a normalised opening (0 closed … 1 open). */
  update: (opening: number) => void;
  dispose: () => void;
}

export interface Kit {
  root: Group;
  material: (kind: SurfaceKind) => MeshPhysicalMaterial;
  accent: MeshPhysicalMaterial;
  /** Adds a shadow-casting mesh with a fixed local pose to `parent`. */
  add: (
    parent: Group,
    geometry: BufferGeometry,
    material: MeshPhysicalMaterial,
    pose: Matrix4,
  ) => Mesh;
  /** Registers a material outside the cache (no collision glow) for disposal. */
  own: <M extends { dispose: () => void }>(m: M) => M;
  /** A child group whose matrix is set by hand (for moving parts). */
  group: (parent?: Group) => Group;
  /** Finishes the visual: collects the materials and the dispose function. */
  finish: (update: (opening: number) => void) => GripperVisual;
}

export const at = (x: number, y: number, z: number) => new Matrix4().makeTranslation(x, y, z);

/** Rotates a Y-axis geometry (three's cylinders) to lie along +Z. */
export const alongZ = <T extends BufferGeometry>(g: T): T => g.rotateX(Math.PI / 2) as T;

export function createKit(): Kit {
  const root = new Group();
  root.name = 'gripper';
  root.matrixAutoUpdate = false;
  const geometries: BufferGeometry[] = [];
  const owned: { dispose: () => void }[] = [];
  const cache = new Map<SurfaceKind, MeshPhysicalMaterial>();
  const accent = createSurfaceMaterial('accent');
  const material = (kind: SurfaceKind) => {
    let m = cache.get(kind);
    if (!m) {
      m = createSurfaceMaterial(kind);
      cache.set(kind, m);
    }
    return m;
  };
  return {
    root,
    material,
    accent,
    add: (parent, geometry, mat, pose) => {
      geometries.push(geometry);
      const mesh = new Mesh(geometry, mat);
      mesh.matrixAutoUpdate = false;
      mesh.matrix.copy(pose);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      parent.add(mesh);
      return mesh;
    },
    own: (m) => {
      owned.push(m);
      return m;
    },
    group: (parent = root) => {
      const g = new Group();
      g.matrixAutoUpdate = false;
      parent.add(g);
      return g;
    },
    finish: (update) => {
      const materials = [...cache.values()];
      return {
        root,
        materials,
        accent,
        update,
        dispose: () => {
          for (const geo of geometries) geo.dispose();
          for (const m of materials) m.dispose();
          for (const m of owned) m.dispose();
          accent.dispose();
        },
      };
    },
  };
}

/** Copies a pose into a hand-posed group. */
export function setPose(g: Group | undefined, m: Matrix4 | undefined) {
  if (!g || !m) return;
  g.matrix.copy(m);
  g.matrixWorldNeedsUpdate = true;
}

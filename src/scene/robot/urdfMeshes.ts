import {
  Color,
  Mesh,
  MeshPhysicalMaterial,
  type LoadingManager,
  type Material,
  type Object3D,
  type Texture,
} from 'three';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import { ColladaLoader } from 'three/examples/jsm/loaders/ColladaLoader.js';
import { OBJLoader } from 'three/examples/jsm/loaders/OBJLoader.js';
import { urdfMeshMaterial } from '../materials';

function segments(path: string): string[] {
  return path
    .replace(/\\/g, '/')
    .replace(/^package:\/\//, '')
    .replace(/^blob:[^/]*\/\/[^/]+\//, '')
    .replace(/^[a-z]+:\/\/[^/]+\//i, '')
    .split('/')
    .filter((p) => p !== '' && p !== '.' && p !== '..')
    .map((p) => decodeURIComponent(p).toLowerCase());
}

/**
 * Finds the user-supplied file whose path shares the longest suffix with
 * `path` (handles package:// URIs, relative paths and differing roots).
 */
export function resolveAsset(path: string, files: Record<string, string>): string | null {
  const values = Object.values(files);
  if (values.includes(path)) return path;
  const want = segments(path);
  if (want.length === 0) return null;
  let best: string | null = null;
  let bestScore = 0;
  for (const [key, url] of Object.entries(files)) {
    const have = segments(key);
    let score = 0;
    while (
      score < want.length &&
      score < have.length &&
      want[want.length - 1 - score] === have[have.length - 1 - score]
    ) {
      score++;
    }
    if (score > bestScore) {
      bestScore = score;
      best = url;
    }
  }
  return bestScore > 0 ? best : null;
}

/** URL modifier so textures referenced from meshes resolve to supplied files. */
export function assetUrlModifier(files: Record<string, string>) {
  return (url: string): string => {
    if (url.startsWith('data:')) return url;
    return resolveAsset(url, files) ?? url;
  };
}

type Done = (mesh: Object3D | null, err?: Error) => void;

/** Loads one URDF mesh (STL, DAE or OBJ) by original path, resolving it against `files`. */
export function loadUrdfMesh(
  path: string,
  files: Record<string, string>,
  manager: LoadingManager,
  material: Material | null,
  done: Done,
): void {
  const resolved = resolveAsset(path, files) ?? (/^(https?:|blob:|data:)/.test(path) ? path : null);
  if (!resolved) {
    done(null, new Error(`Mesh not found: ${path}`));
    return;
  }
  const fail = (err: unknown) =>
    done(null, err instanceof Error ? err : new Error(`Failed to load ${path}`));
  const ext = /\.([a-z0-9]+)(?:[?#].*)?$/i.exec(path)?.[1]?.toLowerCase();
  switch (ext) {
    case 'stl':
      new STLLoader(manager).load(
        resolved,
        (geometry) => {
          geometry.computeVertexNormals();
          done(new Mesh(geometry, material ?? new MeshPhysicalMaterial()));
        },
        undefined,
        fail,
      );
      return;
    case 'dae':
      new ColladaLoader(manager).load(
        resolved,
        (dae) => (dae ? done(dae.scene) : fail(null)),
        undefined,
        fail,
      );
      return;
    case 'obj':
      new OBJLoader(manager).load(resolved, (obj) => done(obj), undefined, fail);
      return;
    default:
      done(null, new Error(`Unsupported mesh format: ${path}`));
  }
}

interface ColoredMaterial extends Material {
  color?: Color;
  map?: Texture | null;
}

/**
 * Replaces legacy materials (Phong/Lambert/Basic/Standard) in a loaded URDF
 * subtree with physically based ones and enables shadows. Idempotent.
 */
export function upgradeUrdfMaterials(root: Object3D): void {
  root.traverse((obj) => {
    if (!(obj instanceof Mesh)) return;
    obj.castShadow = true;
    obj.receiveShadow = true;
    const convert = (m: Material): Material => {
      if (m instanceof MeshPhysicalMaterial && m.userData.upgraded === true) return m;
      const src = m as ColoredMaterial;
      const next = urdfMeshMaterial(src.color?.clone() ?? new Color('#d8d8d8'), src.map ?? null);
      next.userData.upgraded = true;
      next.side = m.side;
      m.dispose();
      return next;
    };
    const mat = obj.material as Material | Material[];
    obj.material = Array.isArray(mat) ? mat.map(convert) : convert(mat);
  });
}

/** Disposes geometries and materials of a subtree. */
export function disposeObject(root: Object3D): void {
  root.traverse((obj) => {
    if (!(obj instanceof Mesh)) return;
    (obj.geometry as { dispose: () => void }).dispose();
    const mat = obj.material as Material | Material[];
    for (const m of Array.isArray(mat) ? mat : [mat]) m.dispose();
  });
}

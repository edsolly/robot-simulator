/**
 * URDF import: picks the .urdf among the selected files, creates blob URLs for
 * mesh files and builds the store's UrdfAssets.
 */
import { parseURDF } from '@core';
import type { RobotModel } from '@core';
import { useSimStore } from '@state';
import type { UrdfAssets } from '@state';
import { relativePath } from './files';

export const URDF_ACCEPT = '.urdf,.xml,.stl,.dae,.obj,.glb,.gltf,.png,.jpg,.jpeg';

const MESH_EXT = /\.(stl|dae|obj|glb|gltf|ply|png|jpe?g|tga|bmp|mtl|bin)$/i;

export interface UrdfImportResult {
  model: RobotModel;
  assets: UrdfAssets;
  urdfPath: string;
  meshCount: number;
  /** Mesh references in the URDF with no matching selected file. */
  missingMeshes: string[];
}

/** Blob URLs owned by the currently loaded URDF robot. */
let activeUrls: string[] = [];

function revoke(urls: string[]): void {
  for (const u of urls) URL.revokeObjectURL(u);
}

const depth = (path: string) => path.split('/').length;
const basename = (path: string) => path.split('/').pop()?.toLowerCase() ?? path;

/** Mesh file references (`filename="..."`) found in the URDF text. */
export function meshReferences(xml: string): string[] {
  const refs = new Set<string>();
  const re = /filename\s*=\s*["']([^"']+)["']/g;
  let m: RegExpExecArray | null;
  while ((m = re.exec(xml)) !== null) {
    if (m[1]) refs.add(m[1]);
  }
  return [...refs];
}

/**
 * Builds UrdfAssets from a set of picked files (single files or a folder).
 * Throws an Error with a user-facing message when no URDF is present or it
 * fails to parse. Created blob URLs are released on failure.
 */
export async function buildUrdfImport(files: File[]): Promise<UrdfImportResult> {
  if (files.length === 0) throw new Error('No files selected.');
  const urdfFiles = files
    .filter((f) => /\.urdf$/i.test(f.name))
    .sort((a, b) => depth(relativePath(a)) - depth(relativePath(b)));
  const xacro = files.find((f) => /\.xacro$/i.test(f.name));
  const urdfFile =
    urdfFiles[0] ?? (files.length === 1 && /\.xml$/i.test(files[0]!.name) ? files[0] : undefined);
  if (!urdfFile) {
    throw new Error(
      xacro
        ? 'Found a .xacro file but no .urdf. Expand it first: `xacro robot.urdf.xacro > robot.urdf`.'
        : 'No .urdf file found in the selection.',
    );
  }
  const xml = await urdfFile.text();
  if (!/<robot[\s>]/.test(xml)) {
    throw new Error(`${urdfFile.name} does not contain a <robot> element.`);
  }

  const urls: string[] = [];
  const map: Record<string, string> = {};
  let meshCount = 0;
  for (const f of files) {
    if (f === urdfFile || !MESH_EXT.test(f.name)) continue;
    const url = URL.createObjectURL(f);
    urls.push(url);
    map[relativePath(f)] = url;
    meshCount++;
  }

  let model: RobotModel;
  try {
    model = parseURDF(xml);
  } catch (err) {
    revoke(urls);
    const msg = err instanceof Error ? err.message : String(err);
    throw new Error(`Could not parse ${urdfFile.name}: ${msg}`, { cause: err });
  }

  const available = new Set(Object.keys(map).map(basename));
  const missingMeshes = meshReferences(xml).filter((ref) => !available.has(basename(ref)));

  return {
    model,
    assets: { xml, files: map },
    urdfPath: relativePath(urdfFile),
    meshCount,
    missingMeshes,
  };
}

/** Imports a URDF into the store, replacing the current robot. */
export async function importUrdf(files: File[]): Promise<UrdfImportResult> {
  const result = await buildUrdfImport(files);
  const previous = activeUrls;
  useSimStore.getState().setRobot(result.model, result.assets);
  activeUrls = Object.values(result.assets.files);
  revoke(previous);
  return result;
}

/** Releases mesh blob URLs when switching away from a URDF robot. */
export function releaseUrdfAssets(): void {
  revoke(activeUrls);
  activeUrls = [];
}

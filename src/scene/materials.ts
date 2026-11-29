import {
  CanvasTexture,
  Color,
  MeshPhysicalMaterial,
  RepeatWrapping,
  SRGBColorSpace,
  type Texture,
} from 'three';
import type { LinkShapeRole } from '@core';

/** Palette shared by the scene. Colours are sRGB hex. */
export const COLORS = {
  background: '#14171c',
  floor: '#1b1f25',
  gridCell: '#5a6576',
  gridSection: '#56657a',
  accent: '#22c3c9',
  collision: '#ff3b30',
  ok: '#3ddc84',
  warn: '#ffb020',
  bad: '#ff4d4f',
  obstacle: '#c9b48a',
  part: '#ff7d1f',
  selection: '#7cc4ff',
} as const;

export type SurfaceKind = 'painted' | 'graphite' | 'brushed' | 'anodised' | 'rubber' | 'accent';

let brushedRoughness: Texture | null = null;

/**
 * Procedural roughness map with fine directional streaks, giving metal links a
 * brushed look without shipping image assets. Created once and shared.
 */
function brushedTexture(): Texture | null {
  if (brushedRoughness) return brushedRoughness;
  if (typeof document === 'undefined') return null;
  const w = 512;
  const h = 64;
  const canvas = document.createElement('canvas');
  canvas.width = w;
  canvas.height = h;
  const ctx = canvas.getContext('2d');
  if (!ctx) return null;
  const img = ctx.createImageData(w, h);
  // Deterministic LCG so every load looks identical.
  let seed = 1234567;
  const rand = () => {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 4294967296;
  };
  const rows = new Float32Array(h);
  for (let y = 0; y < h; y++) rows[y] = rand();
  for (let y = 0; y < h; y++) {
    const row = rows[y] ?? 0.5;
    for (let x = 0; x < w; x++) {
      const v = 150 + row * 50 + (rand() - 0.5) * 22;
      const i = (y * w + x) * 4;
      img.data[i] = v;
      img.data[i + 1] = v;
      img.data[i + 2] = v;
      img.data[i + 3] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
  const tex = new CanvasTexture(canvas);
  tex.wrapS = RepeatWrapping;
  tex.wrapT = RepeatWrapping;
  tex.repeat.set(1, 6);
  tex.anisotropy = 8;
  brushedRoughness = tex;
  return tex;
}

/** Creates a fresh material for a surface kind; caller owns and disposes it. */
export function createSurfaceMaterial(kind: SurfaceKind): MeshPhysicalMaterial {
  switch (kind) {
    case 'painted':
      return new MeshPhysicalMaterial({
        color: '#e8e6e1',
        roughness: 0.38,
        metalness: 0,
        clearcoat: 0.7,
        clearcoatRoughness: 0.22,
        sheen: 0.15,
        sheenRoughness: 0.6,
        sheenColor: new Color('#ffffff'),
      });
    case 'graphite':
      return new MeshPhysicalMaterial({
        color: '#34383f',
        roughness: 0.5,
        metalness: 0.15,
        clearcoat: 0.4,
        clearcoatRoughness: 0.35,
      });
    case 'brushed': {
      const map = brushedTexture();
      return new MeshPhysicalMaterial({
        color: '#c4c8cd',
        roughness: 0.34,
        metalness: 1,
        roughnessMap: map,
        anisotropy: 0.65,
        anisotropyRotation: Math.PI / 2,
        clearcoat: 0.1,
        clearcoatRoughness: 0.4,
      });
    }
    case 'anodised':
      return new MeshPhysicalMaterial({
        color: '#2b2f36',
        roughness: 0.3,
        metalness: 0.85,
        clearcoat: 0.5,
        clearcoatRoughness: 0.2,
      });
    case 'rubber':
      return new MeshPhysicalMaterial({
        color: '#141518',
        roughness: 0.82,
        metalness: 0,
        sheen: 0.4,
        sheenRoughness: 0.8,
        sheenColor: new Color('#2a2c31'),
      });
    case 'accent':
      return new MeshPhysicalMaterial({
        color: COLORS.accent,
        emissive: new Color(COLORS.accent),
        emissiveIntensity: 0.6,
        roughness: 0.25,
        metalness: 0,
        clearcoat: 1,
        clearcoatRoughness: 0.1,
        toneMapped: true,
      });
  }
}

/** Surface used for a link shape, from its role (falls back on shape kind). */
export function surfaceForRole(
  role: LinkShapeRole | undefined,
  shapeKind: string,
  linkIndex: number,
): SurfaceKind {
  switch (role) {
    case 'base':
      return 'graphite';
    case 'housing':
      return 'painted';
    case 'link':
      return 'brushed';
    case 'flange':
      return 'anodised';
    case 'tool':
      return 'anodised';
    default:
      if (linkIndex === 0) return 'graphite';
      if (shapeKind === 'sphere') return 'painted';
      return 'brushed';
  }
}

/** Material for user-supplied URDF meshes, preserving their base colour/map. */
export function urdfMeshMaterial(color: Color, map: Texture | null): MeshPhysicalMaterial {
  const hsl = { h: 0, s: 0, l: 0 };
  color.getHSL(hsl);
  const m = new MeshPhysicalMaterial({
    color,
    map,
    roughness: 0.42,
    metalness: hsl.s < 0.08 && hsl.l > 0.3 && hsl.l < 0.85 ? 0.55 : 0.05,
    clearcoat: 0.45,
    clearcoatRoughness: 0.28,
  });
  if (map) map.colorSpace = SRGBColorSpace;
  return m;
}

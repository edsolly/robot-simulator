import { useEffect, useMemo } from 'react';
import {
  AdditiveBlending,
  BufferAttribute,
  BufferGeometry,
  CanvasTexture,
  Color,
  Points,
  PointsMaterial,
  SRGBColorSpace,
  type Texture,
} from 'three';
import { useSimStore } from '@state';
import { toOverlayLayer } from '../layers';

const STOPS = ['#1f4fff', '#14b8c4', '#7be08a', '#ffb020'].map((c) => new Color(c));

function rampColor(t: number, out: Color): Color {
  const x = Math.min(1, Math.max(0, t)) * (STOPS.length - 1);
  const i = Math.min(STOPS.length - 2, Math.floor(x));
  const a = STOPS[i];
  const b = STOPS[i + 1];
  if (!a || !b) return out.set(1, 1, 1);
  return out.copy(a).lerp(b, x - i);
}

function discTexture(): Texture | null {
  if (typeof document === 'undefined') return null;
  const size = 64;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');
  if (!ctx) return null;
  const g = ctx.createRadialGradient(size / 2, size / 2, 0, size / 2, size / 2, size / 2);
  g.addColorStop(0, 'rgba(255,255,255,1)');
  g.addColorStop(0.45, 'rgba(255,255,255,0.75)');
  g.addColorStop(1, 'rgba(255,255,255,0)');
  ctx.fillStyle = g;
  ctx.fillRect(0, 0, size, size);
  const tex = new CanvasTexture(canvas);
  tex.colorSpace = SRGBColorSpace;
  return tex;
}

/** Sampled reachable TCP positions as soft additive points, coloured by height. */
export function WorkspaceCloud() {
  const points = useSimStore((s) => s.workspacePoints);
  const reach = useSimStore((s) => s.robot.meta.reach);

  const material = useMemo(
    () =>
      new PointsMaterial({
        size: 1,
        sizeAttenuation: true,
        vertexColors: true,
        map: discTexture(),
        transparent: true,
        opacity: 0.55,
        depthWrite: false,
        blending: AdditiveBlending,
        toneMapped: false,
      }),
    [],
  );
  useEffect(
    () => () => {
      material.map?.dispose();
      material.dispose();
    },
    [material],
  );

  const object = useMemo(() => {
    if (!points || points.length < 3) return null;
    const count = Math.floor(points.length / 3);
    const geometry = new BufferGeometry();
    geometry.setAttribute('position', new BufferAttribute(points, 3));
    let zMin = Infinity;
    let zMax = -Infinity;
    for (let i = 0; i < count; i++) {
      const z = points[i * 3 + 2] ?? 0;
      if (z < zMin) zMin = z;
      if (z > zMax) zMax = z;
    }
    const range = Math.max(zMax - zMin, 1e-6);
    const colors = new Float32Array(count * 3);
    const c = new Color();
    for (let i = 0; i < count; i++) {
      rampColor(((points[i * 3 + 2] ?? 0) - zMin) / range, c);
      colors[i * 3] = c.r;
      colors[i * 3 + 1] = c.g;
      colors[i * 3 + 2] = c.b;
    }
    geometry.setAttribute('color', new BufferAttribute(colors, 3));
    geometry.computeBoundingSphere();
    const p = new Points(geometry, material);
    p.renderOrder = 3;
    return toOverlayLayer(p);
  }, [points, material]);

  useEffect(() => () => object?.geometry.dispose(), [object]);

  useEffect(() => {
    material.size = Math.max(reach, 0.3) * 0.0075;
    const n = points ? points.length / 3 : 0;
    material.opacity = n > 40000 ? 0.3 : 0.45;
  }, [material, reach, points]);

  if (!object) return null;
  return <primitive object={object} />;
}

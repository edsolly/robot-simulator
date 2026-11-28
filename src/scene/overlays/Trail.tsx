import { useEffect, useMemo } from 'react';
import { useFrame } from '@react-three/fiber';
import {
  AdditiveBlending,
  BufferAttribute,
  BufferGeometry,
  Color,
  DynamicDrawUsage,
  Line,
  LineBasicMaterial,
} from 'three';
import { TRAIL_CAPACITY, useSimStore } from '@state';
import { COLORS } from '../materials';
import { toOverlayLayer } from '../layers';

const HEAD = new Color('#7ff3f7');
const TAIL = new Color(COLORS.accent);

/**
 * TCP trail drawn from the store's ring buffer, oldest to newest, fading out
 * towards the tail. Geometry is rewritten only when trailVersion changes.
 */
export function Trail() {
  const line = useMemo(() => {
    const geometry = new BufferGeometry();
    geometry.setAttribute(
      'position',
      new BufferAttribute(new Float32Array(TRAIL_CAPACITY * 3), 3).setUsage(DynamicDrawUsage),
    );
    geometry.setAttribute(
      'color',
      new BufferAttribute(new Float32Array(TRAIL_CAPACITY * 4), 4).setUsage(DynamicDrawUsage),
    );
    geometry.setDrawRange(0, 0);
    const material = new LineBasicMaterial({
      vertexColors: true,
      transparent: true,
      depthWrite: false,
      blending: AdditiveBlending,
      toneMapped: false,
      fog: false,
    });
    const l = new Line(geometry, material);
    l.frustumCulled = false;
    l.renderOrder = 5;
    l.userData.version = -1;
    return toOverlayLayer(l);
  }, []);

  useEffect(
    () => () => {
      line.geometry.dispose();
      (line.material as LineBasicMaterial).dispose();
    },
    [line],
  );

  useFrame(() => {
    const s = useSimStore.getState();
    if (s.trailVersion === line.userData.version) return;
    line.userData.version = s.trailVersion;
    const pos = line.geometry.getAttribute('position') as BufferAttribute;
    const col = line.geometry.getAttribute('color') as BufferAttribute;
    const p = pos.array as Float32Array;
    const c = col.array as Float32Array;
    const count = Math.min(s.trailCount, TRAIL_CAPACITY);
    const start = (s.trailHead - count + TRAIL_CAPACITY) % TRAIL_CAPACITY;
    const tmp = new Color();
    for (let i = 0; i < count; i++) {
      const src = ((start + i) % TRAIL_CAPACITY) * 3;
      p[i * 3] = s.trail[src] ?? 0;
      p[i * 3 + 1] = s.trail[src + 1] ?? 0;
      p[i * 3 + 2] = s.trail[src + 2] ?? 0;
      const f = count > 1 ? i / (count - 1) : 1;
      tmp.copy(TAIL).lerp(HEAD, f);
      const a = Math.pow(f, 1.6) * 0.9;
      c[i * 4] = tmp.r;
      c[i * 4 + 1] = tmp.g;
      c[i * 4 + 2] = tmp.b;
      c[i * 4 + 3] = a;
    }
    pos.needsUpdate = true;
    col.needsUpdate = true;
    pos.clearUpdateRanges();
    col.clearUpdateRanges();
    pos.addUpdateRange(0, count * 3);
    col.addUpdateRange(0, count * 4);
    line.geometry.setDrawRange(0, count);
  });

  return <primitive object={line} />;
}

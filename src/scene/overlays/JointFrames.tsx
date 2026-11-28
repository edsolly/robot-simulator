import { useEffect, useMemo, useRef, type CSSProperties } from 'react';
import { useFrame } from '@react-three/fiber';
import { Html } from '@react-three/drei';
import {
  ConeGeometry,
  CylinderGeometry,
  Group,
  Mesh,
  MeshBasicMaterial,
  type BufferGeometry,
} from 'three';
import { useSimStore } from '@state';
import { toOverlayLayer } from '../layers';

const AXIS_COLORS = ['#ff4a4a', '#3ee07a', '#4a8dff'] as const;

const labelStyle: CSSProperties = {
  font: '600 10px/1 ui-monospace, SFMono-Regular, Menlo, Consolas, monospace',
  color: '#e6edf5',
  background: 'rgba(16, 19, 24, 0.72)',
  padding: '2px 4px',
  borderRadius: 3,
  pointerEvents: 'none',
  userSelect: 'none',
  whiteSpace: 'nowrap',
  transform: 'translate(6px, -14px)',
};

interface TriadAssets {
  shaft: BufferGeometry;
  tip: BufferGeometry;
  materials: MeshBasicMaterial[];
}

/** Builds a unit RGB triad (X red, Y green, Z blue) drawn on top of the robot. */
function buildTriad(assets: TriadAssets): Group {
  const g = new Group();
  const rotations: [number, number, number][] = [
    [0, 0, -Math.PI / 2],
    [0, 0, 0],
    [Math.PI / 2, 0, 0],
  ];
  rotations.forEach((rot, i) => {
    const mat = assets.materials[i];
    if (!mat) return;
    const axis = new Group();
    axis.rotation.set(rot[0], rot[1], rot[2]);
    const shaft = new Mesh(assets.shaft, mat);
    shaft.position.y = 0.42;
    const tip = new Mesh(assets.tip, mat);
    tip.position.y = 0.9;
    shaft.renderOrder = 10;
    tip.renderOrder = 10;
    axis.add(shaft, tip);
    g.add(axis);
  });
  return toOverlayLayer(g);
}

/** RGB coordinate triads for every joint frame J_i and the TCP, with labels. */
export function JointFrames() {
  const robot = useSimStore((s) => s.robot);
  const n = robot.joints.length;
  const reach = Math.max(robot.meta.reach, 0.3);
  const groups = useRef<(Group | null)[]>([]);

  const assets = useMemo<TriadAssets>(
    () => ({
      shaft: new CylinderGeometry(0.018, 0.018, 0.84, 8),
      tip: new ConeGeometry(0.055, 0.2, 14),
      materials: AXIS_COLORS.map(
        (c) =>
          new MeshBasicMaterial({
            color: c,
            depthTest: false,
            depthWrite: false,
            transparent: true,
            opacity: 0.95,
            toneMapped: false,
            fog: false,
          }),
      ),
    }),
    [],
  );
  useEffect(
    () => () => {
      assets.shaft.dispose();
      assets.tip.dispose();
      for (const m of assets.materials) m.dispose();
    },
    [assets],
  );

  const triads = useMemo(
    () => Array.from({ length: n + 1 }, () => buildTriad(assets)),
    [assets, n],
  );

  useFrame(() => {
    const { fk } = useSimStore.getState();
    for (let i = 0; i <= n; i++) {
      const g = groups.current[i];
      const m = i < n ? fk.jointFrames[i] : fk.tcp;
      if (!g || !m) continue;
      g.matrix.fromArray(m);
      g.matrixWorldNeedsUpdate = true;
    }
  });

  return (
    <>
      {triads.map((triad, i) => {
        const size = (i < n ? 0.075 : 0.11) * reach;
        return (
          <group
            key={i}
            ref={(el) => {
              groups.current[i] = el;
            }}
            matrixAutoUpdate={false}
          >
            <primitive object={triad} scale={size} />
            <Html zIndexRange={[5, 0]} style={labelStyle}>
              {i < n ? `J${i + 1}` : 'TCP'}
            </Html>
          </group>
        );
      })}
    </>
  );
}

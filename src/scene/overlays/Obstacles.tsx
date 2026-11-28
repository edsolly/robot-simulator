import { useEffect, useMemo, useRef, useState, type ComponentRef } from 'react';
import { createPortal, useFrame, useThree, type ThreeEvent } from '@react-three/fiber';
import { TransformControls } from '@react-three/drei';
import { Color, type Group, type MeshPhysicalMaterial } from 'three';
import type { Obstacle } from '@core';
import { useSimStore } from '@state';
import { poseFrom } from '../frame';
import { shapeGeometry } from '../geometry';
import { COLORS } from '../materials';
import { registerGizmo } from '../interaction';
import { gizmoToOverlayLayer } from '../layers';

const COLLISION = new Color(COLORS.collision);
const SELECTION = new Color(COLORS.selection);

interface ObstacleHandles {
  outer: Group;
  inner: Group;
}

function ObstacleMesh({
  obstacle,
  selected,
  onHandles,
}: {
  obstacle: Obstacle;
  selected: boolean;
  onHandles: (id: string, h: ObstacleHandles | null) => void;
}) {
  const outer = useRef<Group>(null);
  const inner = useRef<Group>(null);
  const material = useRef<MeshPhysicalMaterial>(null);
  const glow = useRef(0);
  const shapeKey = JSON.stringify(obstacle.shape);
  // shapeKey captures every field of the shape, so it is a complete dependency.
  // eslint-disable-next-line react-hooks/exhaustive-deps
  const geometry = useMemo(() => shapeGeometry(obstacle.shape), [shapeKey]);
  useEffect(() => () => geometry.dispose(), [geometry]);

  const { id } = obstacle;
  useEffect(() => {
    if (outer.current && inner.current) {
      onHandles(id, { outer: outer.current, inner: inner.current });
    }
    return () => onHandles(id, null);
  }, [id, onHandles]);

  useFrame((state, dt) => {
    const m = material.current;
    if (!m) return;
    const colliding = useSimStore.getState().collision.obstacles[id] === true;
    glow.current += ((colliding ? 1 : 0) - glow.current) * Math.min(1, dt * 12);
    const pulse = 0.75 + 0.25 * Math.sin(state.clock.elapsedTime * 9);
    if (glow.current > 0.01) {
      m.emissive.copy(COLLISION);
      m.emissiveIntensity = glow.current * pulse * 0.9;
    } else if (selected) {
      m.emissive.copy(SELECTION);
      m.emissiveIntensity = 0.18;
    } else {
      m.emissiveIntensity = 0;
    }
  });

  const [px, py, pz] = obstacle.pose.position;
  const [qx, qy, qz, qw] = obstacle.pose.quaternion;
  return (
    <group ref={outer} position={[px, py, pz]} name={`obstacle-${id}`}>
      <group ref={inner} quaternion={[qx, qy, qz, qw]}>
        <mesh
          geometry={geometry}
          castShadow
          receiveShadow
          onClick={(e: ThreeEvent<MouseEvent>) => {
            e.stopPropagation();
            useSimStore.getState().selectObstacle(id);
          }}
          onPointerOver={(e: ThreeEvent<PointerEvent>) => {
            e.stopPropagation();
            document.body.style.cursor = 'pointer';
          }}
          onPointerOut={() => {
            document.body.style.cursor = '';
          }}
        >
          <meshPhysicalMaterial
            ref={material}
            color={COLORS.obstacle}
            roughness={0.55}
            metalness={0}
            clearcoat={0.35}
            clearcoatRoughness={0.4}
            emissive={COLORS.selection}
            emissiveIntensity={0}
          />
        </mesh>
      </group>
    </group>
  );
}

type GizmoImpl = ComponentRef<typeof TransformControls>;

/**
 * Obstacle meshes (authored in core coordinates inside WorldFrame). The
 * selected obstacle gets a transform gizmo: translation moves an unrotated
 * outer group so the handles follow core world axes, rotation turns the inner
 * group about the obstacle's own axes. Changes are written back as Z-up poses.
 */
export function Obstacles() {
  const obstacles = useSimStore((s) => s.obstacles);
  const selectedId = useSimStore((s) => s.selectedObstacleId);
  const gizmo = useSimStore((s) => s.view.gizmo);
  const scene = useThree((s) => s.scene);
  const [handles, setHandles] = useState<Record<string, ObstacleHandles>>({});
  const controls = useRef<GizmoImpl>(null);

  const onHandles = useMemo(
    () => (id: string, h: ObstacleHandles | null) =>
      setHandles((prev) => {
        if (h) return prev[id] === h ? prev : { ...prev, [id]: h };
        if (!(id in prev)) return prev;
        const next = { ...prev };
        delete next[id];
        return next;
      }),
    [],
  );

  useEffect(() => registerGizmo(() => controls.current), []);

  useEffect(() => gizmoToOverlayLayer(controls.current));

  const selected = selectedId ? handles[selectedId] : undefined;
  const mode = gizmo === 'rotate' ? 'rotate' : 'translate';
  const target = selected ? (mode === 'translate' ? selected.outer : selected.inner) : undefined;

  const commit = () => {
    if (!selected || !selectedId) return;
    useSimStore.getState().updateObstacle(selectedId, {
      pose: poseFrom(selected.outer.position, selected.inner.quaternion),
    });
  };

  return (
    <>
      {obstacles.map((o) => (
        <ObstacleMesh
          key={o.id}
          obstacle={o}
          selected={o.id === selectedId}
          onHandles={onHandles}
        />
      ))}
      {target &&
        createPortal(
          <TransformControls
            ref={controls}
            object={target}
            mode={mode}
            space="local"
            size={0.75}
            onObjectChange={commit}
          />,
          scene,
        )}
    </>
  );
}

import { useEffect, useMemo, useRef, useState, type ComponentRef } from 'react';
import { createPortal, useFrame, useThree, type ThreeEvent } from '@react-three/fiber';
import { TransformControls } from '@react-three/drei';
import { BackSide, Color, type Group, type Mesh, type MeshPhysicalMaterial } from 'three';
import type { Obstacle, Pose } from '@core';
import { useSimStore } from '@state';
import { poseFrom } from '../frame';
import { shapeGeometry } from '../geometry';
import { COLORS } from '../materials';
import { registerGizmo } from '../interaction';
import { gizmoToOverlayLayer, toOverlayLayer } from '../layers';

const COLLISION = new Color(COLORS.collision);
const SELECTION = new Color(COLORS.selection);
const HELD = new Color(COLORS.accent);

const noRaycast = () => {};

/** True when two poses differ by more than a tiny tolerance. */
function poseDiffers(a: Pose, b: Pose): boolean {
  for (let i = 0; i < 3; i++) {
    if (Math.abs((a.position[i] ?? 0) - (b.position[i] ?? 0)) > 1e-6) return true;
  }
  for (let i = 0; i < 4; i++) {
    if (Math.abs((a.quaternion[i] ?? 0) - (b.quaternion[i] ?? 0)) > 1e-6) return true;
  }
  return false;
}

/** Whether an obstacle is currently carried: held manually, or moved by playback. */
function isCarried(
  id: string,
  s: { grasp: { obstacleId: string } | null; obstacles: Obstacle[]; liveObstacles: Obstacle[] },
): boolean {
  if (s.grasp?.obstacleId === id) return true;
  const live = s.liveObstacles.find((o) => o.id === id);
  const authored = s.obstacles.find((o) => o.id === id);
  return !!live && !!authored && live !== authored && poseDiffers(live.pose, authored.pose);
}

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
  const outline = useRef<Mesh>(null);
  const glow = useRef(0);
  const part = obstacle.grabbable === true;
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

  useEffect(() => {
    if (outline.current) toOverlayLayer(outline.current);
  }, []);

  useFrame((state, dt) => {
    const s = useSimStore.getState();
    // Poses come from the live list so carried parts follow the claw and playback.
    const live = s.liveObstacles.find((o) => o.id === id) ?? obstacle;
    const o = outer.current;
    const n = inner.current;
    if (o && n) {
      const [px, py, pz] = live.pose.position;
      const [qx, qy, qz, qw] = live.pose.quaternion;
      o.position.set(px, py, pz);
      n.quaternion.set(qx, qy, qz, qw);
    }
    const m = material.current;
    if (!m) return;
    const carried = part && isCarried(id, s);
    if (outline.current) outline.current.visible = carried;
    const colliding = s.collision.obstacles[id] === true;
    glow.current += ((colliding ? 1 : 0) - glow.current) * Math.min(1, dt * 12);
    const pulse = 0.75 + 0.25 * Math.sin(state.clock.elapsedTime * 9);
    if (glow.current > 0.01) {
      m.emissive.copy(COLLISION);
      m.emissiveIntensity = glow.current * pulse * 0.9;
    } else if (carried) {
      m.emissive.copy(HELD);
      m.emissiveIntensity = 0.12 + 0.06 * Math.sin(state.clock.elapsedTime * 4);
    } else if (selected) {
      m.emissive.copy(SELECTION);
      m.emissiveIntensity = 0.18;
    } else {
      m.emissiveIntensity = 0;
    }
  });

  return (
    <group ref={outer} name={`obstacle-${id}`}>
      <group ref={inner}>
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
          {part ? (
            <meshPhysicalMaterial
              ref={material}
              color={COLORS.part}
              roughness={0.3}
              metalness={0}
              clearcoat={0.9}
              clearcoatRoughness={0.15}
              sheen={0.3}
              sheenColor="#ffd2a8"
              emissive={COLORS.selection}
              emissiveIntensity={0}
            />
          ) : (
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
          )}
        </mesh>
        {part && (
          <mesh ref={outline} geometry={geometry} scale={1.09} visible={false} raycast={noRaycast}>
            <meshBasicMaterial
              color={COLORS.accent}
              side={BackSide}
              transparent
              opacity={0.85}
              depthWrite={false}
              toneMapped={false}
            />
          </mesh>
        )}
      </group>
    </group>
  );
}

type GizmoImpl = ComponentRef<typeof TransformControls>;

/**
 * Obstacle meshes in core coordinates inside WorldFrame, posed every frame
 * from the store's live obstacles (carried parts move with the claw).
 * Grabbable parts use a saturated plastic finish; a carried part gets an
 * accent outline. The
 * selected obstacle gets a transform gizmo: translation moves an unrotated
 * outer group so the handles follow core world axes, rotation turns the inner
 * group about the obstacle's own axes. Changes are written back as Z-up poses.
 */
export function Obstacles() {
  const obstacles = useSimStore((s) => s.obstacles);
  const selectedId = useSimStore((s) => s.selectedObstacleId);
  const playing = useSimStore((s) => s.playback.status !== 'stopped');
  const selectedCarried = useSimStore((s) =>
    s.selectedObstacleId ? isCarried(s.selectedObstacleId, s) : false,
  );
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

  // The gizmo edits the authored pose, so it is unavailable while a part is
  // carried or a program is playing (live poses then differ from authored ones).
  const editable = !playing && !selectedCarried;
  const selected = selectedId && editable ? handles[selectedId] : undefined;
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

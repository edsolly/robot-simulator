import { useEffect, useMemo, useRef, type ComponentRef } from 'react';
import { createPortal, useFrame, useThree } from '@react-three/fiber';
import { TransformControls } from '@react-three/drei';
import {
  Color,
  Group,
  Matrix4,
  Mesh,
  MeshBasicMaterial,
  Quaternion,
  SphereGeometry,
  TorusGeometry,
  Vector3,
} from 'three';
import { useSimStore } from '@state';
import { registerGizmo } from './interaction';
import { toMat4 } from './frame';
import { COLORS } from './materials';
import { gizmoToOverlayLayer, toOverlayLayer } from './layers';

type GizmoImpl = ComponentRef<typeof TransformControls>;

const OK = new Color(COLORS.accent);
const BAD = new Color(COLORS.bad);

/**
 * Transform gizmo on the TCP. A proxy object inside WorldFrame follows FK
 * while idle; while dragging, each change is converted to a core (Z-up)
 * target matrix and sent to setTcpTarget. Translation uses handles aligned
 * with the core world axes and keeps the orientation from drag start;
 * rotation turns about the tool axes. A ghost marks the requested target and
 * turns red while IK cannot reach it.
 */
export function TcpGizmo() {
  const mode = useSimStore((s) => s.view.gizmo);
  const obstacleSelected = useSimStore((s) => s.selectedObstacleId !== null);
  const reach = useSimStore((s) => s.robot.meta.reach);
  const scene = useThree((s) => s.scene);
  const controls = useRef<GizmoImpl>(null);
  const dragging = useRef(false);
  const visible = mode !== 'off' && !obstacleSelected;

  const proxy = useMemo(() => {
    const g = new Group();
    g.name = 'tcp-proxy';
    return g;
  }, []);

  const ghost = useMemo(() => {
    const mat = new MeshBasicMaterial({
      color: COLORS.accent,
      transparent: true,
      opacity: 0.5,
      depthTest: false,
      depthWrite: false,
      toneMapped: false,
      fog: false,
    });
    const sphere = new Mesh(new SphereGeometry(1, 24, 16), mat);
    const ring = new Mesh(new TorusGeometry(2.2, 0.12, 8, 48), mat);
    sphere.renderOrder = 30;
    ring.renderOrder = 30;
    const g = new Group();
    g.add(sphere, ring);
    g.visible = false;
    toOverlayLayer(g);
    return { group: g, mat, sphere, ring };
  }, []);

  useEffect(
    () => () => {
      ghost.sphere.geometry.dispose();
      ghost.ring.geometry.dispose();
      ghost.mat.dispose();
    },
    [ghost],
  );

  useEffect(() => registerGizmo(() => controls.current), []);

  useEffect(() => gizmoToOverlayLayer(controls.current));

  const tmp = useMemo(
    () => ({
      m: new Matrix4(),
      pos: new Vector3(),
      quat: new Quaternion(),
      scale: new Vector3(),
      startQuat: new Quaternion(),
      one: new Vector3(1, 1, 1),
    }),
    [],
  );

  useFrame(() => {
    const s = useSimStore.getState();
    const size = Math.max(reach, 0.3) * 0.012;
    ghost.group.scale.setScalar(size);
    if (dragging.current) {
      ghost.group.visible = true;
      ghost.group.position.copy(proxy.position);
      ghost.group.quaternion.copy(mode === 'rotate' ? proxy.quaternion : tmp.startQuat);
      ghost.mat.color.copy(s.ikStatus.ok ? OK : BAD);
      ghost.mat.opacity = s.ikStatus.ok ? 0.45 : 0.8;
      return;
    }
    ghost.group.visible = false;
    tmp.m.fromArray(s.fk.tcp).decompose(tmp.pos, tmp.quat, tmp.scale);
    proxy.position.copy(tmp.pos);
    if (mode === 'rotate') proxy.quaternion.copy(tmp.quat);
    else proxy.quaternion.identity();
  });

  const onDown = () => {
    const s = useSimStore.getState();
    tmp.m.fromArray(s.fk.tcp).decompose(tmp.pos, tmp.startQuat, tmp.scale);
    dragging.current = true;
    s.setDragging(true);
  };
  const onUp = () => {
    dragging.current = false;
    useSimStore.getState().setDragging(false);
  };
  const onChange = () => {
    if (!dragging.current) return;
    const rot = mode === 'rotate' ? proxy.quaternion : tmp.startQuat;
    tmp.m.compose(proxy.position, rot, tmp.one);
    useSimStore.getState().setTcpTarget(toMat4(tmp.m));
  };

  useEffect(() => {
    if (!visible && dragging.current) onUp();
  });

  return (
    <>
      <primitive object={proxy} />
      <primitive object={ghost.group} />
      {visible &&
        createPortal(
          <TransformControls
            ref={controls}
            object={proxy}
            mode={mode === 'rotate' ? 'rotate' : 'translate'}
            space="local"
            size={0.9}
            onMouseDown={onDown}
            onMouseUp={onUp}
            onObjectChange={onChange}
          />,
          scene,
        )}
    </>
  );
}

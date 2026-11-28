import { useEffect, useMemo } from 'react';
import { useFrame } from '@react-three/fiber';
import { Group, Matrix4, Mesh, MeshBasicMaterial, type BufferGeometry } from 'three';
import type { RobotModel } from '@core';
import { useSimStore } from '@state';
import { shapeGeometry } from '../geometry';
import { COLORS } from '../materials';
import { linkAttachFrame } from '../robot/linkVisuals';
import { toOverlayLayer } from '../layers';

interface CollisionLink {
  group: Group;
  wires: Mesh[];
  shells: Mesh[];
  wireMat: MeshBasicMaterial;
  shellMat: MeshBasicMaterial;
}

function build(robot: RobotModel) {
  const root = new Group();
  const geometries: BufferGeometry[] = [];
  const links: CollisionLink[] = robot.collisionShapes.map((shapes) => {
    const group = new Group();
    group.matrixAutoUpdate = false;
    const wireMat = new MeshBasicMaterial({
      color: COLORS.selection,
      wireframe: true,
      transparent: true,
      opacity: 0.4,
      depthWrite: false,
      toneMapped: false,
    });
    const shellMat = new MeshBasicMaterial({
      color: COLORS.collision,
      transparent: true,
      opacity: 0.3,
      depthWrite: false,
      toneMapped: false,
    });
    const wires: Mesh[] = [];
    const shells: Mesh[] = [];
    for (const s of shapes) {
      const pose = new Matrix4().fromArray(s.pose);
      const wireGeo = shapeGeometry(s.shape, 'low');
      const shellGeo = shapeGeometry(s.shape, 'high');
      geometries.push(wireGeo, shellGeo);
      const wire = new Mesh(wireGeo, wireMat);
      const shell = new Mesh(shellGeo, shellMat);
      for (const m of [wire, shell]) {
        m.matrixAutoUpdate = false;
        m.matrix.copy(pose);
        m.renderOrder = 8;
        group.add(m);
      }
      wires.push(wire);
      shells.push(shell);
    }
    root.add(group);
    return { group, wires, shells, wireMat, shellMat };
  });
  toOverlayLayer(root);
  return {
    root,
    links,
    dispose: () => {
      for (const g of geometries) g.dispose();
      for (const l of links) {
        l.wireMat.dispose();
        l.shellMat.dispose();
      }
    },
  };
}

/**
 * Collision geometry overlay. Wireframes show when `showWire` is set; links
 * that are in collision always get a pulsing translucent red shell, which also
 * provides collision feedback for URDF meshes.
 */
export function CollisionShapes({ showWire }: { showWire: boolean }) {
  const robot = useSimStore((s) => s.robot);
  const visual = useMemo(() => build(robot), [robot]);
  useEffect(() => () => visual.dispose(), [visual]);

  useFrame((state) => {
    const s = useSimStore.getState();
    if (s.robot !== robot) return;
    const pulse = 0.22 + 0.12 * Math.sin(state.clock.elapsedTime * 9);
    visual.links.forEach((link, i) => {
      const colliding = s.collision.links[i] === true;
      const show = showWire || colliding;
      link.group.visible = show;
      if (!show) return;
      const frame = linkAttachFrame(s.fk, i);
      if (frame) {
        link.group.matrix.fromArray(frame);
        link.group.matrixWorldNeedsUpdate = true;
      }
      for (const w of link.wires) w.visible = showWire;
      for (const sh of link.shells) sh.visible = colliding;
      link.wireMat.color.set(colliding ? COLORS.collision : COLORS.selection);
      link.shellMat.opacity = pulse;
    });
  });

  return <primitive object={visual.root} />;
}

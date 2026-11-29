import { useEffect, useMemo } from 'react';
import { useFrame } from '@react-three/fiber';
import { Group, Matrix4, Mesh, MeshBasicMaterial, type BufferGeometry } from 'three';
import type { LinkShape, RobotModel } from '@core';
import { useSimStore } from '@state';
import { shapeGeometry } from '../geometry';
import { COLORS } from '../materials';
import { safeGripperShapes } from '../robot/gripperFrames';
import { linkAttachFrame } from '../robot/linkVisuals';
import { toOverlayLayer } from '../layers';

interface CollisionLink {
  group: Group;
  wires: Mesh[];
  shells: Mesh[];
  wireMat: MeshBasicMaterial;
  shellMat: MeshBasicMaterial;
}

interface GripperEntry {
  key: string;
  wire: Mesh;
  shell: Mesh;
}

/**
 * Collision primitives of the claw (flange coordinates). Shapes come from core
 * at the current opening; meshes are rebuilt only when a shape's size changes.
 */
class GripperColliders {
  readonly group = new Group();
  private entries: GripperEntry[] = [];
  private opening = NaN;
  constructor(
    private readonly wireMat: MeshBasicMaterial,
    private readonly shellMat: MeshBasicMaterial,
  ) {
    this.group.matrixAutoUpdate = false;
  }

  update(shapes: LinkShape[], opening: number, showWire: boolean, colliding: boolean) {
    if (opening !== this.opening || shapes.length !== this.entries.length) {
      this.opening = opening;
      shapes.forEach((s, i) => {
        const key = JSON.stringify(s.shape);
        let e = this.entries[i];
        if (!e || e.key !== key) {
          if (e) this.remove(e);
          const wire = new Mesh(shapeGeometry(s.shape, 'low'), this.wireMat);
          const shell = new Mesh(shapeGeometry(s.shape, 'high'), this.shellMat);
          for (const m of [wire, shell]) {
            m.matrixAutoUpdate = false;
            m.renderOrder = 8;
            toOverlayLayer(m);
            this.group.add(m);
          }
          e = { key, wire, shell };
          this.entries[i] = e;
        }
        e.wire.matrix.fromArray(s.pose);
        e.shell.matrix.fromArray(s.pose);
      });
      for (const e of this.entries.splice(shapes.length)) this.remove(e);
    }
    for (const e of this.entries) {
      e.wire.visible = showWire;
      e.shell.visible = colliding;
    }
  }

  private remove(e: GripperEntry) {
    this.group.remove(e.wire, e.shell);
    e.wire.geometry.dispose();
    e.shell.geometry.dispose();
  }

  dispose() {
    for (const e of this.entries) this.remove(e);
    this.entries = [];
  }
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
  const lastLink = links[links.length - 1];
  const gripper =
    robot.gripper && lastLink ? new GripperColliders(lastLink.wireMat, lastLink.shellMat) : null;
  if (gripper) root.add(gripper.group);
  toOverlayLayer(root);
  return {
    root,
    links,
    gripper,
    dispose: () => {
      gripper?.dispose();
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
    const spec = robot.gripper;
    const g = visual.gripper;
    if (spec && g) {
      const colliding = s.collision.links[visual.links.length - 1] === true;
      g.group.visible = showWire || colliding;
      if (g.group.visible) {
        g.group.matrix.fromArray(s.fk.flange);
        g.group.matrixWorldNeedsUpdate = true;
        const opening = s.gripper.opening;
        g.update(safeGripperShapes(spec, opening), opening, showWire, colliding);
      }
    }
  });

  return <primitive object={visual.root} />;
}

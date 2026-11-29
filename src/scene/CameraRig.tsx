import { useEffect, useRef } from 'react';
import { useFrame, useThree } from '@react-three/fiber';
import { CameraControls } from '@react-three/drei';
import { Box3, MathUtils, PerspectiveCamera, Vector3, type Object3D } from 'three';
import type { Vec3 } from '@core';
import { useSimStore, type CameraPreset } from '@state';
import { coreToThree, translationOf } from './frame';

/** View directions in the core Z-up frame, pointing from the target towards the camera. */
const DIRECTIONS: Record<Exclude<CameraPreset, 'tcp'>, Vec3> = {
  iso: [1.2, -1.0, 0.62],
  front: [1, 0, 0.12],
  side: [0, -1, 0.12],
  top: [0.0001, 0, 1],
};

/**
 * Fraction of the viewport the robot's world-aligned bounding box may span.
 * A box's projected outline is larger than the arm's silhouette in oblique
 * views, so these are set above the intended ~50% visual fill.
 */
const FILL_HEIGHT = 0.8;
const FILL_WIDTH = 0.6;

/** Names of the robot roots built by the robot renderers. */
const ROBOT_ROOTS = ['robot', 'urdf-holder', 'gripper'];

const tmp = {
  box: new Box3(),
  center: new Vector3(),
  corner: new Vector3(),
  right: new Vector3(),
  up: new Vector3(),
  fwd: new Vector3(),
  worldUp: new Vector3(0, 1, 0),
};

function robotBounds(scene: Object3D): Box3 | null {
  tmp.box.makeEmpty();
  for (const name of ROBOT_ROOTS) {
    const obj = scene.getObjectByName(name);
    if (!obj) continue;
    obj.updateWorldMatrix(true, true);
    tmp.box.expandByObject(obj);
  }
  return tmp.box.isEmpty() ? null : tmp.box;
}

/**
 * Places the camera along `dir` (Three.js world, target → camera) so the box
 * fills the requested fraction of the view, accounting for its projected extent.
 */
function frameBox(
  controls: CameraControls,
  camera: PerspectiveCamera,
  box: Box3,
  dir: Vector3,
  animate: boolean,
) {
  const center = box.getCenter(tmp.center);
  const f = tmp.fwd.copy(dir).normalize().negate();
  const right = tmp.right.crossVectors(f, tmp.worldUp);
  if (right.lengthSq() < 1e-8) right.set(1, 0, 0);
  right.normalize();
  const up = tmp.up.crossVectors(right, f).normalize();
  let halfW = 0;
  let halfH = 0;
  let halfD = 0;
  for (let i = 0; i < 8; i++) {
    tmp.corner
      .set(
        i & 1 ? box.max.x : box.min.x,
        i & 2 ? box.max.y : box.min.y,
        i & 4 ? box.max.z : box.min.z,
      )
      .sub(center);
    halfW = Math.max(halfW, Math.abs(tmp.corner.dot(right)));
    halfH = Math.max(halfH, Math.abs(tmp.corner.dot(up)));
    halfD = Math.max(halfD, Math.abs(tmp.corner.dot(f)));
  }
  const tanV = Math.tan(MathUtils.degToRad(camera.fov) / 2);
  const tanH = tanV * camera.aspect;
  const dist =
    halfD * 0.5 + Math.max(halfH / (FILL_HEIGHT * tanV), halfW / (FILL_WIDTH * tanH), 0.25);
  const pos = center.clone().addScaledVector(f, -dist);
  void controls.setLookAt(pos.x, pos.y, pos.z, center.x, center.y, center.z, animate);
}

function applyPreset(
  controls: CameraControls,
  camera: PerspectiveCamera,
  scene: Object3D,
  preset: CameraPreset,
  animate: boolean,
) {
  const s = useSimStore.getState();
  const reach = Math.max(s.robot.meta.reach, 0.3);
  if (preset === 'tcp') {
    const tcp = coreToThree(translationOf(s.fk.tcp));
    const cam = controls.getPosition(new Vector3());
    const tgt = controls.getTarget(new Vector3());
    const dir = cam.sub(tgt);
    if (dir.lengthSq() < 1e-8) dir.set(1, 0.6, 1);
    dir.setLength(Math.max(reach * 0.45, 0.3));
    const pos = tcp.clone().add(dir);
    void controls.setLookAt(pos.x, pos.y, pos.z, tcp.x, tcp.y, tcp.z, animate);
    return;
  }
  const dir = coreToThree(DIRECTIONS[preset]);
  const box = robotBounds(scene);
  if (box) {
    frameBox(controls, camera, box, dir, animate);
    return;
  }
  // No geometry yet: frame a box sized from the reach above the base.
  const base = s.fk.linkFrames[0];
  const baseZ = base ? (base[14] ?? 0) : 0;
  const lo = coreToThree([-reach * 0.35, -reach * 0.35, baseZ]);
  const hi = coreToThree([reach * 0.35, reach * 0.35, baseZ + reach * 0.8]);
  frameBox(controls, camera, new Box3().setFromPoints([lo, hi]), dir, animate);
}

/**
 * Orbit camera with smooth transitions. Responds to store camera preset
 * requests and re-frames the robot (iso view) whenever the robot changes.
 */
export function CameraRig() {
  const ref = useRef<CameraControls>(null);
  const preset = useSimStore((s) => s.cameraPreset);
  const robot = useSimStore((s) => s.robot);
  const camera = useThree((s) => s.camera);
  const scene = useThree((s) => s.scene);
  const reach = Math.max(robot.meta.reach, 0.3);
  /** Frames left before the initial framing runs (lets meshes get posed first). */
  const pendingFrames = useRef(2);

  useEffect(() => {
    pendingFrames.current = 2;
  }, [robot]);

  useFrame(() => {
    if (pendingFrames.current <= 0) return;
    pendingFrames.current--;
    const c = ref.current;
    if (pendingFrames.current === 0 && c && camera instanceof PerspectiveCamera) {
      applyPreset(c, camera, scene, 'iso', false);
    }
  });

  useEffect(() => {
    const c = ref.current;
    if (c && preset && camera instanceof PerspectiveCamera) {
      applyPreset(c, camera, scene, preset.preset, true);
    }
  }, [preset, camera, scene]);

  return (
    <CameraControls
      ref={ref}
      makeDefault
      smoothTime={0.32}
      draggingSmoothTime={0.08}
      minDistance={0.15}
      maxDistance={reach * 12}
      maxPolarAngle={Math.PI * 0.497}
      dollyToCursor
    />
  );
}

import { useEffect, useRef } from 'react';
import { CameraControls } from '@react-three/drei';
import { Vector3 } from 'three';
import type { Vec3 } from '@core';
import { useSimStore, type CameraPreset } from '@state';
import { coreToThree, translationOf } from './frame';

/** View directions (core Z-up frame, from target towards camera) and distance factors. */
const PRESETS: Record<Exclude<CameraPreset, 'tcp'>, { dir: Vec3; dist: number }> = {
  iso: { dir: [1.15, -1.0, 0.72], dist: 2.35 },
  front: { dir: [1, 0, 0.12], dist: 2.4 },
  side: { dir: [0, -1, 0.12], dist: 2.4 },
  top: { dir: [0.0001, 0, 1], dist: 2.7 },
};

function applyPreset(controls: CameraControls, preset: CameraPreset, animate: boolean) {
  const s = useSimStore.getState();
  const reach = Math.max(s.robot.meta.reach, 0.3);
  const base = s.fk.linkFrames[0];
  const baseZ = base ? (base[14] ?? 0) : 0;
  if (preset === 'tcp') {
    const tcp = coreToThree(translationOf(s.fk.tcp));
    const cam = controls.getPosition(new Vector3());
    const tgt = controls.getTarget(new Vector3());
    const dir = cam.sub(tgt);
    if (dir.lengthSq() < 1e-8) dir.set(1, 0.6, 1);
    dir.setLength(Math.max(reach * 0.55, 0.35));
    const pos = tcp.clone().add(dir);
    void controls.setLookAt(pos.x, pos.y, pos.z, tcp.x, tcp.y, tcp.z, animate);
    return;
  }
  const { dir, dist } = PRESETS[preset];
  const target = coreToThree([0, 0, baseZ + reach * 0.42]);
  const d = new Vector3(dir[0], dir[1], dir[2]).normalize().multiplyScalar(reach * dist);
  const offset = coreToThree(d);
  const pos = target.clone().add(offset);
  void controls.setLookAt(pos.x, pos.y, pos.z, target.x, target.y, target.z, animate);
}

/**
 * Orbit camera with smooth transitions. Responds to store camera preset
 * requests and re-frames when the robot changes.
 */
export function CameraRig() {
  const ref = useRef<CameraControls>(null);
  const preset = useSimStore((s) => s.cameraPreset);
  const robot = useSimStore((s) => s.robot);
  const reach = Math.max(robot.meta.reach, 0.3);

  useEffect(() => {
    const c = ref.current;
    if (c) applyPreset(c, 'iso', false);
  }, [robot]);

  useEffect(() => {
    const c = ref.current;
    if (c && preset) applyPreset(c, preset.preset, true);
  }, [preset]);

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

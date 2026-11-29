import { useEffect, useMemo } from 'react';
import { useFrame } from '@react-three/fiber';
import { Color } from 'three';
import type { GripperSpec, Mat4 } from '@core';
import { useSimStore } from '@state';
import { COLORS } from '../materials';
import { buildClaw } from './grippers/claw';
import type { GripperVisual } from './grippers/kit';
import { buildParallel } from './grippers/parallel';
import { buildVacuum } from './grippers/vacuum';

const COLLISION = new Color(COLORS.collision);
const ACCENT = new Color(COLORS.accent);

function buildGripper(spec: GripperSpec): GripperVisual {
  switch (spec.kind) {
    case 'claw':
      return buildClaw(spec);
    case 'parallel':
      return buildParallel(spec);
    case 'vacuum':
      return buildVacuum(spec);
  }
}

/**
 * The gripper mounted on the flange. Moving parts follow `gripper.opening`
 * every frame; the gripper glows red when the last link is in collision.
 */
export function Gripper({ spec }: { spec: GripperSpec }) {
  // Animation state lives with the visual so a rebuilt gripper starts fresh.
  const { visual, state } = useMemo(
    () => ({ visual: buildGripper(spec), state: { opening: NaN, glow: 0 } }),
    [spec],
  );
  useEffect(() => () => visual.dispose(), [visual]);

  useFrame((frame, dt) => {
    const s = useSimStore.getState();
    const flange: Mat4 = s.fk.flange;
    visual.root.matrix.fromArray(flange);
    visual.root.matrixWorldNeedsUpdate = true;
    const opening = s.gripper.opening;
    if (opening !== state.opening) {
      state.opening = opening;
      visual.update(opening);
    }
    const last = s.collision.links[s.robot.joints.length] === true;
    const prev = state.glow;
    state.glow += ((last ? 1 : 0) - state.glow) * Math.min(1, dt * 12);
    if (!last && state.glow < 1e-3) state.glow = 0;
    if (state.glow === 0 && prev === 0) return;
    const glow = state.glow * (0.75 + 0.25 * Math.sin(frame.clock.elapsedTime * 9));
    for (const m of visual.materials) {
      m.emissive.copy(COLLISION);
      m.emissiveIntensity = glow * 1.6;
    }
    visual.accent.emissive.copy(ACCENT).lerp(COLLISION, state.glow);
    visual.accent.color.copy(ACCENT).lerp(COLLISION, state.glow);
  });

  return <primitive object={visual.root} />;
}

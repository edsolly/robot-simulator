import { useEffect, useMemo } from 'react';
import { useFrame } from '@react-three/fiber';
import type { RobotModel } from '@core';
import { useSimStore } from '@state';
import { buildLinkShapeRobot, updateLinkShapeRobot } from './linkVisuals';

/** Renders a robot from its primitive linkShapes, posed every frame from FK. */
export function LinkShapeRobot({ robot }: { robot: RobotModel }) {
  const visual = useMemo(() => buildLinkShapeRobot(robot), [robot]);

  useEffect(() => () => visual.dispose(), [visual]);

  useFrame((state, dt) => {
    const s = useSimStore.getState();
    if (s.robot !== robot) return;
    updateLinkShapeRobot(
      visual,
      s.fk,
      s.collision.links,
      s.selectedJoint,
      dt,
      state.clock.elapsedTime,
    );
  });

  return <primitive object={visual.root} />;
}

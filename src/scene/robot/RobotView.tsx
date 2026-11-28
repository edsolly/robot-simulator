import { useSimStore } from '@state';
import { LinkShapeRobot } from './LinkShapeRobot';
import { UrdfRobot } from './UrdfRobot';

/** Chooses URDF mesh rendering or primitive rendering for the current robot. */
export function RobotView() {
  const robot = useSimStore((s) => s.robot);
  const assets = useSimStore((s) => s.urdfAssets);
  if (robot.source.kind === 'urdf') {
    return <UrdfRobot key={robot.id} robot={robot} assets={assets} />;
  }
  return <LinkShapeRobot key={robot.id} robot={robot} />;
}

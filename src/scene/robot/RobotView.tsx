import { useSimStore } from '@state';
import { Gripper } from './Gripper';
import { LinkShapeRobot } from './LinkShapeRobot';
import { UrdfRobot } from './UrdfRobot';

/** Chooses URDF mesh rendering or primitive rendering for the current robot. */
export function RobotView() {
  const robot = useSimStore((s) => s.robot);
  const assets = useSimStore((s) => s.urdfAssets);
  return (
    <>
      {robot.source.kind === 'urdf' ? (
        <UrdfRobot key={robot.id} robot={robot} assets={assets} />
      ) : (
        <LinkShapeRobot key={robot.id} robot={robot} />
      )}
      {robot.gripper && (
        <Gripper key={`${robot.id}-gripper-${robot.gripper.kind}`} spec={robot.gripper} />
      )}
    </>
  );
}

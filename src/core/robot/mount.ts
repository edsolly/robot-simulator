/**
 * Mounting, swapping and removing end-effectors on any robot
 * (docs/KINEMATICS.md §10.6).
 *
 * A gripper is mounted on the flange (L_n): the TCP moves to the gripper's
 * grasp point (gripperToolTransform), the flange disc and tool stub drawn on a
 * bare flange are removed from the last link, and the self-collision exclusions and reach are
 * recomputed with the gripper in place. The bare flange (tool and shapes) is
 * kept on the model so the gripper can later be swapped or removed, restoring
 * the robot exactly.
 */
import type { BareFlange, GripperSpec, LinkShape, RobotModel } from '../types';
import { mat4Clone } from '../math/mat4';
import { computeAllowedPairs, estimateReach } from './geometry';
import { gripperToolTransform } from './gripper';

/**
 * Removes the bare-flange disc and tool stub (roles 'flange' and 'tool') from
 * the last link's shapes; the gripper's own adaptor takes their place.
 */
const withoutToolStub = (shapes: LinkShape[][]): LinkShape[][] =>
  shapes.map((list, i) =>
    i === shapes.length - 1 ? list.filter((s) => s.role !== 'tool' && s.role !== 'flange') : list,
  );

/** The model's flange with nothing mounted on it. */
export const bareFlange = (model: RobotModel): BareFlange =>
  model.bare ?? {
    tool: model.tool,
    linkShapes: model.linkShapes,
    collisionShapes: model.collisionShapes,
  };

/**
 * A copy of `model` with `spec` mounted on its flange, or with its gripper
 * removed when `spec` is null. The input model is not modified. Removing from
 * a robot without a gripper returns it unchanged.
 */
export const withGripper = (model: RobotModel, spec: GripperSpec | null): RobotModel => {
  if (!spec && !model.gripper) return model;
  const bare = bareFlange(model);
  const next: RobotModel = {
    ...model,
    meta: { ...model.meta },
    tool: mat4Clone(bare.tool),
    linkShapes: bare.linkShapes,
    collisionShapes: bare.collisionShapes,
  };
  delete next.gripper;
  delete next.bare;
  if (spec) {
    next.gripper = { ...spec };
    next.bare = bare;
    next.tool = gripperToolTransform(spec);
    next.linkShapes = withoutToolStub(bare.linkShapes);
    next.collisionShapes = withoutToolStub(bare.collisionShapes);
  }
  next.allowedCollisionPairs = computeAllowedPairs(next, next.home);
  next.meta.reach = estimateReach(next);
  return next;
};

/** Structural equality of two gripper specs (either may be absent). */
export const sameGripper = (a: GripperSpec | undefined, b: GripperSpec | undefined): boolean => {
  if (!a || !b) return a === b;
  if (a.kind !== b.kind) return false;
  const ka = Object.keys(a) as (keyof GripperSpec)[];
  return (
    ka.length === Object.keys(b).length &&
    ka.every(
      (k) =>
        (a as unknown as Record<string, unknown>)[k] ===
        (b as unknown as Record<string, unknown>)[k],
    )
  );
};

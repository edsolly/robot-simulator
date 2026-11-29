/**
 * Built-in gripper catalogue: two sizes of each end-effector type, all with
 * original geometry. "S" sizes suit tabletop arms like the Finch F5; "L" sizes
 * suit the 6-axis industrial and collaborative arms.
 */
import type {
  ClawGripperSpec,
  GripperKind,
  GripperSpec,
  ParallelGripperSpec,
  VacuumGripperSpec,
} from '../types';
import { sameGripper } from './mount';

export interface GripperPreset {
  id: string;
  name: string;
  description: string;
  spec: GripperSpec;
}

/** Claw for 5–70 mm parts (the Finch F5's own gripper). */
export const CLAW_S: ClawGripperSpec = {
  kind: 'claw',
  palmLength: 0.045,
  palmRadius: 0.028,
  fingerLength: 0.055,
  fingerWidth: 0.018,
  fingerThickness: 0.008,
  minGap: 0.005,
  maxGap: 0.07,
  strokeTime: 0.5,
};

const CLAW_L: ClawGripperSpec = {
  kind: 'claw',
  palmLength: 0.07,
  palmRadius: 0.042,
  fingerLength: 0.085,
  fingerWidth: 0.028,
  fingerThickness: 0.012,
  minGap: 0.008,
  maxGap: 0.12,
  strokeTime: 0.7,
};

const PARALLEL_S: ParallelGripperSpec = {
  kind: 'parallel',
  bodyLength: 0.05,
  bodyWidth: 0.075,
  bodyDepth: 0.036,
  fingerLength: 0.04,
  fingerWidth: 0.016,
  fingerThickness: 0.008,
  minGap: 0.002,
  maxGap: 0.05,
  strokeTime: 0.4,
};

const PARALLEL_L: ParallelGripperSpec = {
  kind: 'parallel',
  bodyLength: 0.075,
  bodyWidth: 0.15,
  bodyDepth: 0.056,
  fingerLength: 0.06,
  fingerWidth: 0.025,
  fingerThickness: 0.012,
  minGap: 0.004,
  maxGap: 0.11,
  strokeTime: 0.6,
};

const VACUUM_S: VacuumGripperSpec = {
  kind: 'vacuum',
  stemLength: 0.05,
  stemRadius: 0.008,
  cupRadius: 0.012,
  cupHeight: 0.012,
  strokeTime: 0.2,
};

const VACUUM_L: VacuumGripperSpec = {
  kind: 'vacuum',
  stemLength: 0.08,
  stemRadius: 0.014,
  cupRadius: 0.025,
  cupHeight: 0.02,
  strokeTime: 0.3,
};

export const GRIPPER_PRESETS: readonly GripperPreset[] = Object.freeze([
  {
    id: 'claw-s',
    name: 'Claw S',
    description: 'Parallel-linkage claw, 5–70 mm parts.',
    spec: CLAW_S,
  },
  {
    id: 'claw-l',
    name: 'Claw L',
    description: 'Parallel-linkage claw, 8–120 mm parts.',
    spec: CLAW_L,
  },
  {
    id: 'parallel-s',
    name: 'Parallel jaw S',
    description: 'Sliding parallel jaws, 2–50 mm parts. The fingertips stay at a fixed depth.',
    spec: PARALLEL_S,
  },
  {
    id: 'parallel-l',
    name: 'Parallel jaw L',
    description: 'Sliding parallel jaws, 4–110 mm parts. The fingertips stay at a fixed depth.',
    spec: PARALLEL_L,
  },
  {
    id: 'vacuum-s',
    name: 'Vacuum cup S',
    description: '24 mm suction cup. Picks up parts at least 12 mm across by their top face.',
    spec: VACUUM_S,
  },
  {
    id: 'vacuum-l',
    name: 'Vacuum cup L',
    description: '50 mm suction cup. Picks up parts at least 25 mm across by their top face.',
    spec: VACUUM_L,
  },
]);

export const getGripperPreset = (id: string): GripperPreset | undefined =>
  GRIPPER_PRESETS.find((p) => p.id === id);

/** The preset whose spec equals `spec`, if any. */
export const findGripperPreset = (spec: GripperSpec | undefined): GripperPreset | undefined =>
  spec ? GRIPPER_PRESETS.find((p) => sameGripper(p.spec, spec)) : undefined;

export const GRIPPER_KIND_NAMES: Record<GripperKind, string> = {
  claw: 'Claw',
  parallel: 'Parallel jaw',
  vacuum: 'Vacuum cup',
};

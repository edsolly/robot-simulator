import type { RobotModel } from '../types';
import { createRng } from '../math/prng';
import { tcpPose } from '../kinematics/fk';
import { randomConfiguration } from '../robot/geometry';

/**
 * TCP positions (xyz triples) for `count` configurations drawn uniformly within
 * the joint limits from a seeded PRNG (deterministic for a given seed).
 */
export const sampleWorkspace = (model: RobotModel, count: number, seed = 1): Float32Array => {
  const n = Math.max(0, Math.floor(count));
  const out = new Float32Array(n * 3);
  const rng = createRng(seed);
  for (let i = 0; i < n; i++) {
    const T = tcpPose(model, randomConfiguration(model.joints, rng));
    out[3 * i] = T[12]!;
    out[3 * i + 1] = T[13]!;
    out[3 * i + 2] = T[14]!;
  }
  return out;
};

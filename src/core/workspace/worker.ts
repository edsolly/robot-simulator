/**
 * Module worker entry: receives { model, count, seed } and replies with
 * { points } (Float32Array of xyz triples), transferring the buffer.
 */
import type { RobotModel } from '../types';
import { sampleWorkspace } from './sampler';

interface WorkspaceRequest {
  model: RobotModel;
  count: number;
  seed?: number;
}

self.onmessage = (e: MessageEvent<WorkspaceRequest>) => {
  const { model, count, seed } = e.data;
  const points = sampleWorkspace(model, count, seed ?? 1);
  self.postMessage({ points }, { transfer: [points.buffer] });
};

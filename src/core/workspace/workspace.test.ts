import { describe, expect, it } from 'vitest';
import { sampleWorkspace } from './sampler';
import { BUILTIN_ROBOTS, getBuiltinRobot } from '../robot/library';

describe('sampleWorkspace', () => {
  it('returns count xyz triples within the reach', () => {
    for (const r of BUILTIN_ROBOTS) {
      const pts = sampleWorkspace(r, 2000, 5);
      expect(pts).toBeInstanceOf(Float32Array);
      expect(pts.length).toBe(6000);
      for (let i = 0; i < pts.length; i += 3) {
        const d = Math.hypot(pts[i]!, pts[i + 1]!, pts[i + 2]!);
        expect(d).toBeLessThanOrEqual(r.meta.reach * 1.02);
      }
    }
  });

  it('is deterministic for a seed and differs across seeds', () => {
    const r = getBuiltinRobot('corvid-p6')!;
    expect(Array.from(sampleWorkspace(r, 100, 3))).toEqual(Array.from(sampleWorkspace(r, 100, 3)));
    expect(Array.from(sampleWorkspace(r, 100, 3))).not.toEqual(
      Array.from(sampleWorkspace(r, 100, 4)),
    );
    expect(sampleWorkspace(r, 0).length).toBe(0);
    expect(sampleWorkspace(r, -5).length).toBe(0);
  });

  it('works on a structured clone of the model (worker transport)', () => {
    const r = getBuiltinRobot('heron-h6')!;
    const clone = structuredClone(r);
    expect(clone.base).toBeInstanceOf(Float64Array);
    expect(Array.from(sampleWorkspace(clone, 50, 9))).toEqual(
      Array.from(sampleWorkspace(r, 50, 9)),
    );
  });
});

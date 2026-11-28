// @vitest-environment jsdom
import { describe, expect, it } from 'vitest';
import { parseURDF } from './urdf';
import { parseXml } from './xml';
import { TEST_URDF } from './urdf.fixture';
import { tcpPose } from '../kinematics/fk';
import { mat4Translation } from '../math/mat4';

describe('parseURDF with the platform DOMParser', () => {
  it('is available in this environment', () => {
    expect(typeof DOMParser).toBe('function');
  });

  it('produces the same model as the built-in parser', () => {
    const m = parseURDF(TEST_URDF);
    expect(m.joints.map((j) => j.name)).toEqual(['j_yaw', 'j_pitch', 'j_slide']);
    expect(mat4Translation(tcpPose(m, [0, 0, 0])).map((v) => +v.toFixed(12))).toEqual([
      0.35, 0, 0.6,
    ]);
  });

  it('reports XML syntax errors', () => {
    expect(() => parseXml('<a><b></a>')).toThrow();
    expect(() => parseURDF('<robot name="x"><link name="a">')).toThrow();
  });
});

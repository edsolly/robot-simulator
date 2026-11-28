// @vitest-environment jsdom
/**
 * URDF import: a small inline robot with fixed, revolute, prismatic and
 * continuous joints, checked against hand-derived forward kinematics.
 */
import { describe, expect, it } from 'vitest';
import { forwardKinematics, parseURDF, tcpPose } from '@core';
import type { JointVector } from '@core';
import { chain, expectPoseClose, rotX, rotZ, trans } from './helpers';

const URDF = `<?xml version="1.0"?>
<robot name="test_arm">
  <link name="base_link"/>
  <link name="pedestal"/>
  <link name="link1"/>
  <link name="link2"/>
  <link name="link3"/>
  <link name="tool0"/>

  <joint name="pedestal_mount" type="fixed">
    <parent link="base_link"/>
    <child link="pedestal"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
  </joint>

  <joint name="j1" type="revolute">
    <parent link="pedestal"/>
    <child link="link1"/>
    <origin xyz="0 0 0.2" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="10" velocity="1.5"/>
  </joint>

  <joint name="j2" type="prismatic">
    <parent link="link1"/>
    <child link="link2"/>
    <origin xyz="0.3 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="0" upper="0.5" effort="10" velocity="0.25"/>
  </joint>

  <joint name="j3" type="continuous">
    <parent link="link2"/>
    <child link="link3"/>
    <origin xyz="0 0 -0.1" rpy="1.5707963267948966 0 0"/>
    <axis xyz="0 0 1"/>
  </joint>

  <joint name="flange" type="fixed">
    <parent link="link3"/>
    <child link="tool0"/>
    <origin xyz="0.1 0 0" rpy="0 0 0"/>
  </joint>
</robot>`;

/**
 * Hand derivation (all parents start at the world origin):
 *   pedestal = Tz(0.1)
 *   link1    = Tz(0.3)·Rz(q1)
 *   link2    = link1·Tx(0.3 + q2)
 *   link3    = link2·Tz(−0.1)·Rx(π/2)·Rz(q3)
 *   tool0    = link3·Tx(0.1)
 * which gives TCP position
 *   ( c1 (0.3 + q2 + 0.1 c3),  s1 (0.3 + q2 + 0.1 c3),  0.2 + 0.1 s3 )
 * and orientation Rz(q1)·Rx(π/2)·Rz(q3).
 */
function expectedTcp(q: JointVector) {
  const [q1 = 0, q2 = 0, q3 = 0] = q;
  const r = 0.3 + q2 + 0.1 * Math.cos(q3);
  return chain(
    trans(Math.cos(q1) * r, Math.sin(q1) * r, 0.2 + 0.1 * Math.sin(q3)),
    rotZ(q1),
    rotX(Math.PI / 2),
    rotZ(q3),
  );
}

describe('parseURDF', () => {
  const model = parseURDF(URDF, { baseLink: 'base_link', tipLink: 'tool0' });

  it('extracts the movable joints in chain order with their limits', () => {
    expect(model.joints.map((j) => j.name)).toEqual(['j1', 'j2', 'j3']);
    expect(model.joints.map((j) => j.type)).toEqual(['revolute', 'prismatic', 'revolute']);
    expect(model.joints[0]?.limits.min).toBeCloseTo(-3, 12);
    expect(model.joints[0]?.limits.max).toBeCloseTo(3, 12);
    expect(model.joints[0]?.limits.maxVelocity).toBeCloseTo(1.5, 12);
    expect(model.joints[1]?.limits.min).toBeCloseTo(0, 12);
    expect(model.joints[1]?.limits.max).toBeCloseTo(0.5, 12);
    // Continuous joints are unbounded revolute joints (at least a full turn).
    const j3 = model.joints[2]?.limits;
    expect(j3).toBeDefined();
    expect((j3?.max ?? 0) - (j3?.min ?? 0)).toBeGreaterThanOrEqual(2 * Math.PI - 1e-9);
    expect(model.source.kind).toBe('urdf');
    expect(model.home).toHaveLength(3);
  });

  it.each([
    [0, 0, 0],
    [Math.PI / 2, 0.2, 0],
    [0, 0.5, Math.PI / 2],
    [-1.1, 0.13, 2.4],
    [2.9, 0.37, -0.8],
    [0.5, 0.05, 7.0],
  ])('TCP matches the hand derivation at q = [%f, %f, %f]', (...q) => {
    expectPoseClose(tcpPose(model, q), expectedTcp(q), 1e-12, 1e-12);
    expectPoseClose(forwardKinematics(model, q).tcp, expectedTcp(q), 1e-12, 1e-12);
  });

  it('link frames follow the chain', () => {
    const q = [0.7, 0.2, -0.4];
    const fk = forwardKinematics(model, q);
    expect(fk.linkFrames).toHaveLength(4);
    const l1 = fk.linkFrames[1];
    const l2 = fk.linkFrames[2];
    if (!l1 || !l2) throw new Error('missing frames');
    expectPoseClose(l1, chain(trans(0, 0, 0.3), rotZ(0.7)), 1e-12, 1e-12, 'link1');
    expectPoseClose(
      l2,
      chain(trans(0, 0, 0.3), rotZ(0.7), trans(0.5, 0, 0)),
      1e-12,
      1e-12,
      'link2',
    );
  });

  it('defaults to the full chain when no base/tip is given', () => {
    const auto = parseURDF(URDF);
    expect(auto.joints).toHaveLength(3);
    const q = [0.3, 0.1, 1.0];
    expectPoseClose(tcpPose(auto, q), expectedTcp(q), 1e-12, 1e-12);
  });

  it('rejects malformed XML', () => {
    expect(() => parseURDF('<robot><joint')).toThrow();
    expect(() => parseURDF('<notarobot/>')).toThrow();
  });
});

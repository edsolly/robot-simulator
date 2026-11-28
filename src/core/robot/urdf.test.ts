import { describe, expect, it } from 'vitest';
import { parseURDF, URDFParseError } from './urdf';
import { parseXmlFallback, XmlParseError } from './xml';
import { TEST_URDF } from './urdf.fixture';
import { tcpPose, forwardKinematics } from '../kinematics/fk';
import { mat4Translation } from '../math/mat4';
import { jacobian } from '../kinematics/jacobian';

const pos = (m: Float64Array) => mat4Translation(m);

describe('parseURDF (built-in XML parser)', () => {
  const model = parseURDF(TEST_URDF);

  it('selects the chain from the root to the deepest leaf, collapsing fixed joints', () => {
    expect(model.joints.map((j) => j.name)).toEqual(['j_yaw', 'j_pitch', 'j_slide']);
    expect(model.joints.map((j) => j.type)).toEqual(['revolute', 'revolute', 'prismatic']);
    expect(model.name).toBe('test arm');
    expect(model.id).toBe('urdf-test-arm');
    expect(model.source).toEqual({ kind: 'urdf', xml: TEST_URDF });
  });

  it('reads limits; continuous joints get ±2π and default accelerations', () => {
    const [yaw, pitch, slide] = model.joints;
    expect(yaw!.limits.min).toBeCloseTo(-2 * Math.PI);
    expect(yaw!.limits.max).toBeCloseTo(2 * Math.PI);
    expect(yaw!.limits.maxVelocity).toBe(1.5);
    expect(pitch!.limits).toMatchObject({ min: -2, max: 2, maxVelocity: 2 });
    expect(slide!.limits).toMatchObject({ min: 0, max: 0.2, maxVelocity: 0.25 });
    for (const j of model.joints) expect(j.limits.maxAcceleration).toBeGreaterThan(0);
  });

  it('forward kinematics matches the hand calculation', () => {
    expect(pos(tcpPose(model, [0, 0, 0])).map((v) => +v.toFixed(12))).toEqual([0.35, 0, 0.6]);
    const p1 = pos(tcpPose(model, [Math.PI / 2, 0, 0.1]));
    expect(p1[0]).toBeCloseTo(0, 12);
    expect(p1[1]).toBeCloseTo(0.45, 12);
    expect(p1[2]).toBeCloseTo(0.6, 12);
    const th = 0.7;
    const p2 = pos(tcpPose(model, [0, th, 0]));
    expect(p2[0]).toBeCloseTo(0.35 * Math.cos(th), 12);
    expect(p2[2]).toBeCloseTo(0.6 + 0.35 * Math.sin(th), 12);
  });

  it('joint frames equal the URDF child link frames', () => {
    const fk = forwardKinematics(model, [0.3, 0.2, 0.05]);
    // J_1 = frame of link "upper": world→base (0.1) + origin (0.1)
    expect(pos(fk.jointFrames[0]!)[2]).toBeCloseTo(0.2, 12);
    expect(fk.linkFrames.length).toBe(4);
    // Prismatic Jacobian column is the slide axis, no angular part.
    const J = jacobian(model, [0, 0, 0]);
    expect(J.data[2]).toBeCloseTo(1, 12); // vx from slide
    expect(J.data[3 * 3 + 2]).toBe(0);
  });

  it('uses primitive visuals where present and auto geometry otherwise', () => {
    // Base group: base cylinder (world link has no visuals).
    expect(model.linkShapes[0]!.map((s) => s.shape.kind)).toEqual(['cylinder']);
    // Upper link box (camera link attached by a fixed joint has no visuals).
    expect(model.linkShapes[1]!.map((s) => s.shape.kind)).toEqual(['box']);
    // Fore link is mesh-only → auto geometry with a housing.
    expect(model.linkShapes[2]!.some((s) => s.role === 'housing')).toBe(true);
    // Slider sphere.
    expect(model.linkShapes[3]!.map((s) => s.shape.kind)).toEqual(['sphere']);
    // Collisions: base has a primitive, others fall back to capsules.
    expect(model.collisionShapes[0]!.map((s) => s.shape.kind)).toEqual(['cylinder']);
    expect(model.collisionShapes[1]!.some((s) => s.shape.kind === 'capsule')).toBe(true);
    // Last link post contains the fixed tool offset.
    expect(pos(model.joints[2]!.post)[0]).toBeCloseTo(0.05, 12);
  });

  it('honours explicit base and tip links', () => {
    const sub = parseURDF(TEST_URDF, { baseLink: 'upper', tipLink: 'fore' });
    expect(sub.joints.map((j) => j.name)).toEqual(['j_pitch']);
    expect(sub.source).toMatchObject({ baseLink: 'upper', tipLink: 'fore' });
  });

  it('reports helpful errors', () => {
    expect(() => parseURDF('<robot name="x"></robot>')).toThrow(URDFParseError);
    expect(() => parseURDF('<notrobot/>')).toThrow(/<robot>/);
    expect(() => parseURDF(TEST_URDF, { tipLink: 'missing' })).toThrow(/not found/);
    expect(() => parseURDF(TEST_URDF, { baseLink: 'fore', tipLink: 'upper' })).toThrow(
      /descendant/,
    );
    expect(() => parseURDF(TEST_URDF, { baseLink: 'world', tipLink: 'base' })).toThrow(
      /no movable/,
    );
    expect(() =>
      parseURDF(
        '<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="floating"><parent link="a"/><child link="b"/></joint></robot>',
      ),
    ).toThrow(/unsupported/);
    expect(() =>
      parseURDF(
        '<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="c"/></joint></robot>',
      ),
    ).toThrow(/unknown link/);
    expect(() =>
      parseURDF(
        '<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="b"/><origin xyz="1 2"/></joint></robot>',
      ),
    ).toThrow(/three numbers/);
    expect(() => parseURDF('<robot name="r"><link name="a">')).toThrow(URDFParseError);
  });

  it('defaults revolute joints without <limit> to ±π', () => {
    const m = parseURDF(
      '<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="b"/><axis xyz="0 0 2"/></joint></robot>',
    );
    expect(m.joints[0]!.limits.min).toBeCloseTo(-Math.PI);
    expect(m.joints[0]!.axis).toEqual([0, 0, 1]);
  });
});

describe('XML fallback parser', () => {
  it('parses attributes, entities, comments, CDATA and DOCTYPE', () => {
    const el = parseXmlFallback(
      `<?xml version="1.0"?><!DOCTYPE r [<!ENTITY x "y">]><r a='1' b="&lt;&amp;&#65;"><!-- c --><s/><![CDATA[<t>]]><u k="v"></u></r>`,
    );
    expect(el.name).toBe('r');
    expect(el.attrs).toEqual({ a: '1', b: '<&A' });
    expect(el.children.map((c) => c.name)).toEqual(['s', 'u']);
  });

  it('rejects malformed documents', () => {
    expect(() => parseXmlFallback('<a><b></a>')).toThrow(XmlParseError);
    expect(() => parseXmlFallback('<a>')).toThrow(/Unclosed/);
    expect(() => parseXmlFallback('<a/><b/>')).toThrow(/Multiple/);
    expect(() => parseXmlFallback('')).toThrow(/No root/);
    expect(() => parseXmlFallback('<a b=1/>')).toThrow(/attribute/);
  });
});

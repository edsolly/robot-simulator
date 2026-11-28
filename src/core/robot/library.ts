/**
 * Built-in robot library. All three arms are original designs described by
 * standard DH tables (see docs/KINEMATICS.md for the tables and frame sketches).
 */
import type { DHRow, JointLimits, RobotModel } from '../types';
import { mat4FromTranslation } from '../math/mat4';
import { compileDH } from './dh';

const deg = (d: number) => (d * Math.PI) / 180;
const H = Math.PI / 2;

const lim = (minDeg: number, maxDeg: number, velDeg: number, accDeg: number): JointLimits => ({
  min: deg(minDeg),
  max: deg(maxDeg),
  maxVelocity: deg(velDeg),
  maxAcceleration: deg(accDeg),
});

const row = (
  name: string,
  a: number,
  alpha: number,
  d: number,
  theta: number,
  limits: JointLimits,
): DHRow => ({ name, a, alpha, d, theta, type: 'revolute', limits });

/** Kestrel C6 — collaborative 6R arm with an offset (non-spherical) wrist. */
const KESTREL_ROWS: DHRow[] = [
  row('base', 0, H, 0.16, 0, lim(-360, 360, 180, 600)),
  row('shoulder', -0.42, 0, 0, 0, lim(-360, 360, 180, 600)),
  row('elbow', -0.39, 0, 0, 0, lim(-360, 360, 180, 600)),
  row('wrist_1', 0, H, 0.13, 0, lim(-360, 360, 225, 900)),
  row('wrist_2', 0, -H, 0.102, 0, lim(-360, 360, 225, 900)),
  row('wrist_3', 0, 0, 0.098, 0, lim(-360, 360, 225, 900)),
];

/** Corvid P6 — classic articulated arm with lateral shoulder offset and spherical wrist. */
const CORVID_ROWS: DHRow[] = [
  row('waist', 0, H, 0.62, 0, lim(-165, 165, 130, 400)),
  row('shoulder', 0.43, 0, 0, H, lim(-120, 120, 130, 400)),
  row('elbow', 0.02, H, 0.135, 0, lim(-45, 225, 150, 450)),
  row('wrist_roll', 0, -H, 0.43, 0, lim(-170, 170, 280, 800)),
  row('wrist_pitch', 0, H, 0, 0, lim(-115, 115, 280, 800)),
  row('flange_roll', 0, 0, 0.075, 0, lim(-266, 266, 380, 1000)),
];

/** Heron H6 — industrial arm with shoulder offset a1 and spherical wrist. */
const HERON_ROWS: DHRow[] = [
  row('axis_1', 0.16, -H, 0.475, 0, lim(-180, 180, 170, 360)),
  row('axis_2', 0.68, 0, 0, -H, lim(-95, 150, 165, 340)),
  row('axis_3', 0.12, -H, 0, 0, lim(-200, 75, 170, 380)),
  row('axis_4', 0, H, 0.72, 0, lim(-300, 300, 320, 900)),
  row('axis_5', 0, -H, 0, 0, lim(-120, 120, 330, 900)),
  row('axis_6', 0, 0, 0.088, 0, lim(-360, 360, 450, 1200)),
];

const kestrel = compileDH('standard', KESTREL_ROWS, {
  id: 'kestrel-c6',
  name: 'Kestrel C6',
  description:
    'Collaborative 6-axis arm with parallel shoulder/elbow joints and an offset wrist. ' +
    '±360° joints; the wrist is not spherical, so IK uses damped least squares.',
  tool: mat4FromTranslation([0, 0, 0.025]),
  home: [0, deg(-80), deg(-100), deg(-90), deg(90), 0],
  payloadKg: 5,
});

const corvid = compileDH('standard', CORVID_ROWS, {
  id: 'corvid-p6',
  name: 'Corvid P6',
  description:
    'Articulated 6-axis arm with a lateral shoulder offset and a spherical wrist. ' +
    'Closed-form IK with up to eight configurations.',
  tool: mat4FromTranslation([0, 0, 0.03]),
  home: [0, deg(-25), deg(-20), 0, deg(-45), 0],
  payloadKg: 3,
});

const heron = compileDH('standard', HERON_ROWS, {
  id: 'heron-h6',
  name: 'Heron H6',
  description:
    'Industrial 6-axis arm with a shoulder offset and a spherical wrist, 12 kg payload. ' +
    'Closed-form IK with up to eight configurations.',
  tool: mat4FromTranslation([0, 0, 0.04]),
  home: [0, deg(10), deg(20), 0, deg(60), 0],
  payloadKg: 12,
});

export const BUILTIN_ROBOTS: readonly RobotModel[] = Object.freeze([kestrel, corvid, heron]);

export const getBuiltinRobot = (id: string): RobotModel | undefined =>
  BUILTIN_ROBOTS.find((r) => r.id === id);

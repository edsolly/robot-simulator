/**
 * Unit conversions between the store (SI: m, rad, s) and the display units
 * (mm, deg). Conversions happen only at the UI boundary.
 */
import type { Joint, JointType } from '@core';

export const RAD2DEG = 180 / Math.PI;
export const DEG2RAD = Math.PI / 180;
export const M2MM = 1000;
export const MM2M = 1 / 1000;

export const deg = (rad: number) => rad * RAD2DEG;
export const rad = (degrees: number) => degrees * DEG2RAD;
export const mm = (m: number) => m * M2MM;
export const m = (millimetres: number) => millimetres * MM2M;

export interface JointUnit {
  /** Multiply an SI value by this to get the display value. */
  scale: number;
  unit: string;
  /** Typical input step in display units. */
  step: number;
  digits: number;
}

export function jointUnit(type: JointType): JointUnit {
  return type === 'prismatic'
    ? { scale: M2MM, unit: 'mm', step: 1, digits: 1 }
    : { scale: RAD2DEG, unit: '°', step: 1, digits: 1 };
}

export const jointUnitOf = (joint: Joint | undefined): JointUnit =>
  jointUnit(joint?.type ?? 'revolute');

/** Fixed-point formatting that never prints "-0.00". */
export function fmt(value: number, digits = 2): string {
  if (!Number.isFinite(value)) return value > 0 ? '∞' : value < 0 ? '−∞' : '—';
  const s = value.toFixed(digits);
  return /^-0\.?0*$/.test(s) ? s.slice(1) : s;
}

/** Signed fixed-point formatting with a typographic minus, for readouts. */
export function fmtSigned(value: number, digits = 2): string {
  const s = fmt(value, digits);
  if (s.startsWith('-')) return `−${s.slice(1)}`;
  return Number.isFinite(value) ? `+${s}` : s;
}

/** Compact number for large/small magnitudes (condition numbers, manipulability). */
export function fmtCompact(value: number, digits = 3): string {
  if (!Number.isFinite(value)) return value > 0 ? '∞' : '—';
  const a = Math.abs(value);
  if (a !== 0 && (a < 1e-3 || a >= 1e5)) return value.toExponential(2);
  return value.toPrecision(digits);
}

export function fmtTime(seconds: number): string {
  if (!Number.isFinite(seconds)) return '—';
  return `${seconds.toFixed(2)} s`;
}

/** Fraction of the way through the limit range nearest a bound (0 = centred, 1 = at limit). */
export function limitProximity(value: number, min: number, max: number): number {
  const span = max - min;
  if (!(span > 0)) return 0;
  const t = (value - min) / span;
  return Math.max(0, Math.min(1, Math.abs(t - 0.5) * 2));
}

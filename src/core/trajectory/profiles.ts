/**
 * Point-to-point time scalings s(t): [0, T] → [0, 1] with s(0) = 0, s(T) = 1,
 * ṡ(0) = ṡ(T) = 0, and vector segments q(t) = q0 + (q1 − q0)·s(t).
 *
 *   cubic:     s = 3τ² − 2τ³                     peak ṡ = 1.5/T,   peak s̈ = 6/T²
 *   quintic:   s = 10τ³ − 15τ⁴ + 6τ⁵ (s̈(0)=s̈(T)=0) peak ṡ = 1.875/T, peak s̈ = 5.7735/T²
 *   trapezoid: constant acceleration a for t_a, cruise at V, decelerate for t_a;
 *              triangular when V cannot be reached (V²/a > 1).
 *
 * Multi-joint moves share one normalised scaling so all joints start and stop
 * together; its duration is the smallest that keeps every joint within its
 * (scaled) velocity and acceleration limits.
 */
import type { JointProfile, TrajectorySample } from '../types';

export interface TimeScaling {
  duration: number;
  /** [s, ṡ, s̈] at time t (clamped to [0, duration]). */
  at(t: number): [number, number, number];
}

/** Peak |ṡ|·T and peak |s̈|·T² of the polynomial profiles. */
export const PROFILE_PEAKS = {
  cubic: { v: 1.5, a: 6 },
  quintic: { v: 1.875, a: 10 / Math.sqrt(3) },
} as const;

const clampT = (t: number, T: number) => (t <= 0 ? 0 : t >= T ? T : t);

const restScaling = (T = 0): TimeScaling => ({
  duration: T,
  at: (t) => (T > 0 && t < T ? [0, 0, 0] : [1, 0, 0]),
});

export const cubicTimeScaling = (T: number): TimeScaling => {
  if (!(T > 0)) return restScaling();
  return {
    duration: T,
    at(t) {
      const tau = clampT(t, T) / T;
      return [
        3 * tau * tau - 2 * tau ** 3,
        (6 * tau - 6 * tau * tau) / T,
        (6 - 12 * tau) / (T * T),
      ];
    },
  };
};

export const quinticTimeScaling = (T: number): TimeScaling => {
  if (!(T > 0)) return restScaling();
  return {
    duration: T,
    at(t) {
      const u = clampT(t, T) / T;
      const u2 = u * u,
        u3 = u2 * u;
      return [
        10 * u3 - 15 * u3 * u + 6 * u3 * u2,
        (30 * u2 - 60 * u3 + 30 * u3 * u) / T,
        (60 * u - 180 * u2 + 120 * u3) / (T * T),
      ];
    },
  };
};

/**
 * Trapezoidal scaling of a unit displacement with velocity bound V and
 * acceleration bound A. The result takes max(minimum time, minDuration); a
 * longer duration keeps the acceleration A and lowers the cruise velocity.
 */
export const trapezoidalTimeScaling = (V: number, A: number, minDuration = 0): TimeScaling => {
  if (!(V > 0) || !(A > 0)) throw new Error('trapezoidalTimeScaling: V and A must be positive');
  let ta: number, T: number;
  if (V * V >= A) {
    // Triangular: accelerate for half the distance.
    ta = Math.sqrt(1 / A);
    T = 2 * ta;
  } else {
    ta = V / A;
    T = 1 / V + V / A;
  }
  if (minDuration > T) {
    T = minDuration;
    ta = (T - Math.sqrt(Math.max(0, T * T - 4 / A))) / 2;
  }
  const vp = 1 / (T - ta);
  const a = vp / ta;
  return {
    duration: T,
    at(tIn) {
      const t = clampT(tIn, T);
      if (t < ta) return [0.5 * a * t * t, a * t, a];
      if (t <= T - ta) return [0.5 * vp * ta + vp * (t - ta), vp, 0];
      const tr = T - t;
      return [1 - 0.5 * a * tr * tr, a * tr, -a];
    },
  };
};

export interface Segment {
  duration: number;
  sample(t: number): TrajectorySample;
}

/** Vector segment q0 → q1 driven by a time scaling. */
export const segmentFromScaling = (q0: number[], q1: number[], ts: TimeScaling): Segment => {
  const delta = q1.map((v, i) => v - q0[i]!);
  return {
    duration: ts.duration,
    sample(t) {
      const [s, sd, sdd] = ts.at(t);
      return {
        q: q0.map((v, i) => v + delta[i]! * s),
        qd: delta.map((d) => d * sd),
        qdd: delta.map((d) => d * sdd),
      };
    },
  };
};

export const cubicSegment = (q0: number[], q1: number[], duration: number): Segment =>
  segmentFromScaling(q0, q1, cubicTimeScaling(duration));

export const quinticSegment = (q0: number[], q1: number[], duration: number): Segment =>
  segmentFromScaling(q0, q1, quinticTimeScaling(duration));

/**
 * Synchronised trapezoidal segment: the fastest common trapezoid that keeps
 * every joint within maxVelocity[i] and maxAcceleration[i].
 */
export const trapezoidalSegment = (
  q0: number[],
  q1: number[],
  maxVelocity: number[],
  maxAcceleration: number[],
  minDuration = 0,
): Segment => syncSegment(q0, q1, maxVelocity, maxAcceleration, 'trapezoidal', minDuration);

/**
 * Normalised velocity and acceleration bounds of a synchronised move:
 * V = min_i v_i/|Δ_i|, A = min_i a_i/|Δ_i| (Infinity when nothing moves).
 */
const normalisedBounds = (delta: number[], vmax: number[], amax: number[]) => {
  let V = Infinity,
    A = Infinity;
  delta.forEach((d, i) => {
    const ad = Math.abs(d);
    if (ad < 1e-12) return;
    V = Math.min(V, vmax[i]! / ad);
    A = Math.min(A, amax[i]! / ad);
  });
  return { V, A };
};

/** Synchronised multi-joint segment with the given profile. */
export const syncSegment = (
  q0: number[],
  q1: number[],
  maxVelocity: number[],
  maxAcceleration: number[],
  profile: JointProfile,
  minDuration = 0,
): Segment => {
  const delta = q1.map((v, i) => v - q0[i]!);
  const { V, A } = normalisedBounds(delta, maxVelocity, maxAcceleration);
  if (!Number.isFinite(V) || !Number.isFinite(A)) {
    return segmentFromScaling(q0, q1, restScaling(Math.max(0, minDuration)));
  }
  if (profile === 'trapezoidal') {
    return segmentFromScaling(q0, q1, trapezoidalTimeScaling(V, A, minDuration));
  }
  const pk = PROFILE_PEAKS[profile];
  const T = Math.max(pk.v / V, Math.sqrt(pk.a / A), minDuration);
  return segmentFromScaling(
    q0,
    q1,
    profile === 'cubic' ? cubicTimeScaling(T) : quinticTimeScaling(T),
  );
};

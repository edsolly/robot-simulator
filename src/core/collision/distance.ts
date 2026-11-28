/**
 * Signed distance between posed primitive shapes.
 *
 * Every shape is treated as a convex "core" swept by a radius: a sphere is a
 * point + radius, a capsule a segment + radius, a box or cylinder is its own
 * core with radius 0. Point/segment pairs are solved in closed form. Pairs that
 * involve a box or cylinder use GJK on the cores for the separation distance
 * and, when the cores overlap, the minimum of the Minkowski-difference support
 * function over a set of candidate directions (refined locally) for the
 * penetration depth.
 */
import type { Mat4, Shape, Vec3 } from '../types';
import {
  vAdd,
  vAddScaled,
  vCross,
  vDot,
  vNorm,
  vNormSq,
  vNormalize,
  vPerpendicular,
  vScale,
  vSub,
} from '../math/vec3';
import { mat4Column, mat4Translation } from '../math/mat4';

type CoreKind = 'point' | 'segment' | 'box' | 'cylinder';

interface Core {
  kind: CoreKind;
  /** World pose of the shape. */
  pose: Mat4;
  center: Vec3;
  /** Half-length (segment, cylinder). */
  h: number;
  /** Cylinder radius. */
  r: number;
  /** Box half extents. */
  he: Vec3;
}

const coreOf = (s: Shape, pose: Mat4): { core: Core; radius: number } => {
  const base = { pose, center: mat4Translation(pose), h: 0, r: 0, he: [0, 0, 0] as Vec3 };
  switch (s.kind) {
    case 'sphere':
      return { core: { ...base, kind: 'point' }, radius: s.radius };
    case 'capsule':
      return { core: { ...base, kind: 'segment', h: s.halfHeight }, radius: s.radius };
    case 'box':
      return { core: { ...base, kind: 'box', he: s.halfExtents }, radius: 0 };
    case 'cylinder':
      return { core: { ...base, kind: 'cylinder', h: s.halfHeight, r: s.radius }, radius: 0 };
  }
};

/** Radius of a sphere about the shape's origin that encloses it. */
export const boundingRadius = (s: Shape): number => {
  switch (s.kind) {
    case 'sphere':
      return s.radius;
    case 'capsule':
      return s.halfHeight + s.radius;
    case 'box':
      return Math.hypot(s.halfExtents[0], s.halfExtents[1], s.halfExtents[2]);
    case 'cylinder':
      return Math.hypot(s.radius, s.halfHeight);
  }
};

/** Support point of a core in world direction d. */
const support = (c: Core, d: Vec3): Vec3 => {
  const m = c.pose;
  if (c.kind === 'point') return c.center;
  // Local direction = Rᵀ d.
  const lx = m[0]! * d[0] + m[1]! * d[1] + m[2]! * d[2];
  const ly = m[4]! * d[0] + m[5]! * d[1] + m[6]! * d[2];
  const lz = m[8]! * d[0] + m[9]! * d[1] + m[10]! * d[2];
  let sx = 0,
    sy = 0,
    sz = 0;
  switch (c.kind) {
    case 'segment':
      sz = lz >= 0 ? c.h : -c.h;
      break;
    case 'box':
      sx = lx >= 0 ? c.he[0] : -c.he[0];
      sy = ly >= 0 ? c.he[1] : -c.he[1];
      sz = lz >= 0 ? c.he[2] : -c.he[2];
      break;
    case 'cylinder': {
      const n = Math.hypot(lx, ly);
      if (n > 1e-12) {
        sx = (c.r * lx) / n;
        sy = (c.r * ly) / n;
      }
      sz = lz >= 0 ? c.h : -c.h;
      break;
    }
  }
  return [
    m[0]! * sx + m[4]! * sy + m[8]! * sz + m[12]!,
    m[1]! * sx + m[5]! * sy + m[9]! * sz + m[13]!,
    m[2]! * sx + m[6]! * sy + m[10]! * sz + m[14]!,
  ];
};

/** Endpoints of a point/segment core. */
const segmentOf = (c: Core): [Vec3, Vec3] => {
  if (c.kind === 'point') return [c.center, c.center];
  const z = mat4Column(c.pose, 2);
  return [vAddScaled(c.center, z, -c.h), vAddScaled(c.center, z, c.h)];
};

const clamp01 = (x: number) => (x < 0 ? 0 : x > 1 ? 1 : x);

/**
 * Closest points between segments p1q1 and p2q2 (Ericson, Real-Time Collision
 * Detection §5.1.9). Degenerate segments (points) are handled.
 */
export const closestPointsSegmentSegment = (
  p1: Vec3,
  q1: Vec3,
  p2: Vec3,
  q2: Vec3,
): { c1: Vec3; c2: Vec3; distance: number } => {
  const d1 = vSub(q1, p1);
  const d2 = vSub(q2, p2);
  const r = vSub(p1, p2);
  const a = vDot(d1, d1);
  const e = vDot(d2, d2);
  const f = vDot(d2, r);
  const eps = 1e-18;
  let s: number, t: number;
  if (a <= eps && e <= eps) {
    s = t = 0;
  } else if (a <= eps) {
    s = 0;
    t = clamp01(f / e);
  } else {
    const c = vDot(d1, r);
    if (e <= eps) {
      t = 0;
      s = clamp01(-c / a);
    } else {
      const b = vDot(d1, d2);
      const denom = a * e - b * b;
      s = denom > eps * a * e ? clamp01((b * f - c * e) / denom) : 0;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = clamp01(-c / a);
      } else if (t > 1) {
        t = 1;
        s = clamp01((b - c) / a);
      }
    }
  }
  const c1 = vAddScaled(p1, d1, s);
  const c2 = vAddScaled(p2, d2, t);
  return { c1, c2, distance: vNorm(vSub(c1, c2)) };
};

// ---------------------------------------------------------------------------
// GJK distance between convex cores
// ---------------------------------------------------------------------------

interface SimplexResult {
  v: Vec3;
  simplex: Vec3[];
}

const closestOnSegment = (a: Vec3, b: Vec3): SimplexResult => {
  const ab = vSub(b, a);
  const denom = vDot(ab, ab);
  if (denom < 1e-30) return { v: a, simplex: [a] };
  const t = -vDot(a, ab) / denom;
  if (t <= 0) return { v: a, simplex: [a] };
  if (t >= 1) return { v: b, simplex: [b] };
  return { v: vAddScaled(a, ab, t), simplex: [a, b] };
};

const closestOnTriangle = (a: Vec3, b: Vec3, c: Vec3): SimplexResult => {
  const ab = vSub(b, a);
  const ac = vSub(c, a);
  const ap = vScale(a, -1);
  const d1 = vDot(ab, ap);
  const d2 = vDot(ac, ap);
  if (d1 <= 0 && d2 <= 0) return { v: a, simplex: [a] };
  const bp = vScale(b, -1);
  const d3 = vDot(ab, bp);
  const d4 = vDot(ac, bp);
  if (d3 >= 0 && d4 <= d3) return { v: b, simplex: [b] };
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const v = d1 / (d1 - d3);
    return { v: vAddScaled(a, ab, v), simplex: [a, b] };
  }
  const cp = vScale(c, -1);
  const d5 = vDot(ab, cp);
  const d6 = vDot(ac, cp);
  if (d6 >= 0 && d5 <= d6) return { v: c, simplex: [c] };
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const w = d2 / (d2 - d6);
    return { v: vAddScaled(a, ac, w), simplex: [a, c] };
  }
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const w = (d4 - d3) / (d4 - d3 + (d5 - d6));
    return { v: vAddScaled(b, vSub(c, b), w), simplex: [b, c] };
  }
  const sum = va + vb + vc;
  if (Math.abs(sum) < 1e-300) return closestOnSegment(a, b);
  const v = vb / sum;
  const w = vc / sum;
  return { v: vAdd(vAddScaled(a, ab, v), vScale(ac, w)), simplex: [a, b, c] };
};

const closestOnTetrahedron = (a: Vec3, b: Vec3, c: Vec3, d: Vec3): SimplexResult | null => {
  const faces: [Vec3, Vec3, Vec3, Vec3][] = [
    [a, b, c, d],
    [a, c, d, b],
    [a, d, b, c],
    [b, d, c, a],
  ];
  let best: SimplexResult | null = null;
  let bestD = Infinity;
  let anyOutside = false;
  const scale = Math.max(vNormSq(vSub(b, a)), vNormSq(vSub(c, a)), vNormSq(vSub(d, a)), 1e-300);
  for (const [p, q, r, opp] of faces) {
    const n = vCross(vSub(q, p), vSub(r, p));
    const signO = -vDot(p, n);
    const signD = vDot(vSub(opp, p), n);
    const degenerate = Math.abs(signD) < 1e-12 * scale * Math.sqrt(scale);
    if (degenerate || signO * signD < 0) {
      anyOutside = true;
      const res = closestOnTriangle(p, q, r);
      const dd = vNormSq(res.v);
      if (dd < bestD) {
        bestD = dd;
        best = res;
      }
    }
  }
  return anyOutside ? best : null;
};

/** Euclidean distance between two convex cores (0 if they intersect). */
const gjkDistance = (A: Core, B: Core): number => {
  const sup = (d: Vec3): Vec3 => vSub(support(A, d), support(B, vScale(d, -1)));
  const cd = vSub(A.center, B.center);
  if (vNormSq(cd) < 1e-24) return 0;
  let v = sup(cd);
  let simplex: Vec3[] = [v];
  for (let iter = 0; iter < 64; iter++) {
    const vv = vDot(v, v);
    if (vv < 1e-20) return 0;
    const w = sup(vScale(v, -1));
    if (vv - vDot(v, w) <= 1e-12 * vv) break;
    if (simplex.some((s) => vNormSq(vSub(s, w)) < 1e-24)) break;
    simplex.push(w);
    let res: SimplexResult | null;
    switch (simplex.length) {
      case 2:
        res = closestOnSegment(simplex[0]!, simplex[1]!);
        break;
      case 3:
        res = closestOnTriangle(simplex[0]!, simplex[1]!, simplex[2]!);
        break;
      default:
        res = closestOnTetrahedron(simplex[0]!, simplex[1]!, simplex[2]!, simplex[3]!);
    }
    if (!res) return 0;
    if (vNormSq(res.v) >= vv) break; // no progress (numerical floor)
    v = res.v;
    simplex = res.simplex;
    if (vNormSq(v) < 1e-20) return 0;
  }
  return vNorm(v);
};

/** Support function of the Minkowski difference A − B in unit direction d. */
const hDiff = (A: Core, B: Core, d: Vec3): number =>
  vDot(support(A, d), d) - vDot(support(B, vScale(d, -1)), d);

const LATTICE: Vec3[] = (() => {
  const out: Vec3[] = [];
  for (let x = -1; x <= 1; x++)
    for (let y = -1; y <= 1; y++)
      for (let z = -1; z <= 1; z++) if (x || y || z) out.push(vNormalize([x, y, z]));
  return out;
})();

const axesOf = (c: Core): Vec3[] => {
  switch (c.kind) {
    case 'point':
      return [];
    case 'segment':
    case 'cylinder':
      return [mat4Column(c.pose, 2)];
    case 'box':
      return [mat4Column(c.pose, 0), mat4Column(c.pose, 1), mat4Column(c.pose, 2)];
  }
};

/**
 * Penetration depth of two overlapping cores: min over unit d of h_{A−B}(d).
 * Exact for polytope pairs (candidate set contains all face and edge-edge
 * normals); for cylinders the local refinement converges to the minimum.
 */
const penetrationDepth = (A: Core, B: Core): number => {
  const dirs: Vec3[] = [...LATTICE];
  const axA = axesOf(A);
  const axB = axesOf(B);
  for (const a of [...axA, ...axB]) dirs.push(a, vScale(a, -1));
  for (const a of axA)
    for (const b of axB) {
      const c = vCross(a, b);
      if (vNormSq(c) > 1e-12) {
        const n = vNormalize(c);
        dirs.push(n, vScale(n, -1));
      }
    }
  const cd = vSub(A.center, B.center);
  if (vNormSq(cd) > 1e-20) {
    const n = vNormalize(cd);
    dirs.push(n, vScale(n, -1));
  }
  // Radial directions of cylinders toward the other centre.
  for (const [c, other] of [
    [A, B],
    [B, A],
  ] as const) {
    if (c.kind !== 'cylinder') continue;
    const z = mat4Column(c.pose, 2);
    const rel = vSub(other.center, c.center);
    const radial = vSub(rel, vScale(z, vDot(rel, z)));
    if (vNormSq(radial) > 1e-20) {
      const n = vNormalize(radial);
      dirs.push(n, vScale(n, -1));
    }
  }
  let best = dirs[0]!;
  let bestH = Infinity;
  for (const d of dirs) {
    const h = hDiff(A, B, d);
    if (h < bestH) {
      bestH = h;
      best = d;
    }
  }
  // Local refinement on the unit sphere.
  let step = 0.2;
  for (let it = 0; it < 60 && step > 1e-6; it++) {
    const t1 = vPerpendicular(best);
    const t2 = vCross(best, t1);
    let improved = false;
    for (const [u, s] of [
      [t1, step],
      [t1, -step],
      [t2, step],
      [t2, -step],
    ] as const) {
      const d = vNormalize(vAddScaled(best, u, s));
      const h = hDiff(A, B, d);
      if (h < bestH - 1e-15) {
        bestH = h;
        best = d;
        improved = true;
      }
    }
    if (!improved) step *= 0.5;
  }
  return Math.max(0, bestH);
};

/**
 * Signed distance between two posed shapes (m). Positive: separation;
 * negative: penetration depth.
 */
export const shapeDistance = (a: Shape, poseA: Mat4, b: Shape, poseB: Mat4): number => {
  const A = coreOf(a, poseA);
  const B = coreOf(b, poseB);
  const rr = A.radius + B.radius;
  const simpleA = A.core.kind === 'point' || A.core.kind === 'segment';
  const simpleB = B.core.kind === 'point' || B.core.kind === 'segment';
  if (simpleA && simpleB) {
    const [p1, q1] = segmentOf(A.core);
    const [p2, q2] = segmentOf(B.core);
    return closestPointsSegmentSegment(p1, q1, p2, q2).distance - rr;
  }
  const d = gjkDistance(A.core, B.core);
  if (d > 1e-9) return d - rr;
  return -penetrationDepth(A.core, B.core) - rr;
};

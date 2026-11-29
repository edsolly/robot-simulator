# Kinematics reference

This document defines the conventions and algorithms in `src/core`. The code is
the implementation of record. Each section names the module it describes.

## 1. Units, frames and storage

| Quantity       | Convention                                                      |
| -------------- | --------------------------------------------------------------- |
| Length         | metres                                                          |
| Angle          | radians                                                         |
| Time           | seconds                                                         |
| World frame    | right-handed, **Z up**; the floor is the plane z = 0            |
| `Mat4`         | `Float64Array(16)`, **column-major** (`THREE.Matrix4.elements`) |
| Quaternion     | `[x, y, z, w]`, unit, canonicalised to `w ≥ 0` on output        |
| Joint vector   | radians (revolute) or metres (prismatic), one entry per joint   |
| Dense `Matrix` | row-major, `data[r * cols + c]`                                 |

In a `Mat4`, element (row r, column c) is `m[c*4 + r]`. The translation is
`m[12..14]`. Columns 0, 1 and 2 are the frame's x, y and z axes expressed in
the parent frame.

**Three.js wrapping.** Three.js is Y-up. The scene puts all world content in
one group rotated −90° about X, which maps robotics +Z to Three.js +Y. Inside
that group every core matrix can be used as is: `matrix.fromArray(m)`. That
rotation exists only in `scene/WorldFrame.tsx`. Core code never sees Y-up.

## 2. Rotations (`math/rotations.ts`, `math/quat.ts`)

**RPY** (URDF/ROS): `R = Rz(yaw) · Ry(pitch) · Rx(roll)`. This is the same as
rotations about the fixed X, Y and Z axes in that order, or intrinsic Z–Y′–X″.
`rpyFromMat4` returns `pitch = atan2(−r20, √(r00² + r10²)) ∈ [−π/2, π/2]`,
`roll = atan2(r21, r22)` and `yaw = atan2(r10, r00)`. At gimbal lock
(`cos pitch < 1e−9`) only yaw − roll (pitch = +π/2) or yaw + roll
(pitch = −π/2) is defined. The function then reports `roll = 0` and
`yaw = atan2(−r01, r11)`, which reproduces the same matrix.

**Quaternions** are extracted with Shepperd's method, which branches on the
largest of the trace and the diagonal entries so it is stable near 180°. The
result is normalised and canonicalised. `quatSlerp` takes the shorter arc,
negating `b` when `a·b < 0`. It switches to normalised lerp when `a·b > 0.9995`.

**Rotation distance.** `rotationAngleBetween(A, B)` is the geodesic angle
`atan2(½‖vee(R − Rᵀ)‖, ½(tr R − 1))` of `R = R_Aᵀ R_B`, which is accurate over
all of `[0, π]`. `rotationErrorVector(from, to)` is the world-frame rotation
vector ω with `Exp(ω) · R_from = R_to`, computed through the quaternion of
`R_to R_fromᵀ`. It is robust near both 0 and π.

## 3. Robot models

### 3.1 Generic joint form (`types.ts`, `kinematics/fk.ts`)

Every robot, from a DH table or a URDF file, compiles to a serial chain of
generic joints:

```
J_i = L_{i−1} · pre_i · Motion(axis_i, q_i + offset_i)     joint frame
L_i = J_i · post_i                                          link frame
L_0 = base,      flange = L_n,      TCP = L_n · tool
```

`Motion` is a rotation about `axis` through the origin (revolute) or a
translation along `axis` (prismatic). A rotation about an axis through the
origin leaves that axis fixed. So in world coordinates the joint axis line
always passes through the origin of `J_i` along `R(J_i)·axis_i`. The Jacobian
and the singularity analysis rely on this.

Link shapes for link `i ≥ 1` are posed in `J_i`. The base link's shapes are
posed in `L_0`.

### 3.2 Denavit–Hartenberg (`robot/dh.ts`)

**Standard (distal) DH**, Denavit–Hartenberg 1955, as used by Spong and Corke:

```
A_i = Rz(θ_i) · Tz(d_i) · Tx(a_i) · Rx(α_i)

      ⎡ cθ  −sθ·cα   sθ·sα   a·cθ ⎤
A_i = ⎢ sθ   cθ·cα  −cθ·sα   a·sθ ⎥
      ⎢ 0     sα      cα      d   ⎥
      ⎣ 0     0       0       1   ⎦
```

**Modified (proximal) DH** (Craig). Row i stores `a_{i−1}` and `α_{i−1}`:

```
A_i = Rx(α_{i−1}) · Tx(a_{i−1}) · Rz(θ_i) · Tz(d_i)

      ⎡ cθ      −sθ      0     a_{i−1}     ⎤
A_i = ⎢ sθ·cα   cθ·cα   −sα   −sα·d_i      ⎥     (α = α_{i−1})
      ⎢ sθ·sα   cθ·sα    cα    cα·d_i      ⎥
      ⎣ 0        0       0     1           ⎦
```

For a revolute row θ_i = `theta` + q_i. For a prismatic row d_i = `d` + q_i.
Mapping to the generic form (axis is always +Z):

| Convention | Type      | `pre`             | `offset` | `post`            |
| ---------- | --------- | ----------------- | -------- | ----------------- |
| standard   | revolute  | I                 | θ        | Tz(d)·Tx(a)·Rx(α) |
| standard   | prismatic | Rz(θ)             | d        | Tx(a)·Rx(α)       |
| modified   | revolute  | Rx(α)·Tx(a)       | θ        | Tz(d)             |
| modified   | prismatic | Rx(α)·Tx(a)·Rz(θ) | d        | I                 |

In both conventions `L_i` is DH frame i, so FK reproduces the textbook product
exactly. Tests check this against the closed-form matrices above.

### 3.3 URDF (`robot/urdf.ts`)

The chain runs from `baseLink` (default: the root link) to `tipLink`
(default: the deepest leaf, first in document order on ties). For each movable
joint k:

- `pre_k` is the product of the fixed-joint origins since the previous movable
  joint, times `origin_k`. Origins use `xyz` and `rpy` as in §2.
- `axis_k` is the normalised `<axis xyz>`, default `1 0 0`.
- `post_k = I`, except `post_n`, which holds the fixed origins from the last
  movable joint to the tip link.

As a result `J_k` is exactly the URDF frame of joint k's child link, and joint
names equal URDF joint names. `continuous` joints get limits ±2π. A missing
`velocity` defaults to 2 rad/s (revolute) or 0.5 m/s (prismatic), and
`maxAcceleration` is 3 × velocity. `fixed` joints are collapsed into `pre`
and `post`. `floating` and `planar` joints are rejected.

Primitive `<visual>`/`<collision>` geometry (box, cylinder, sphere, and
capsule as an extension) becomes link shapes. Each shape group gathers the
anchor link plus everything attached to it by fixed joints. A group with no
primitives, such as a mesh-only link, falls back to auto geometry.
`DOMParser` is used when available. Otherwise a small built-in XML parser is
used, as in Node tests and workers.

### 3.4 Derived metadata (`robot/geometry.ts`)

- **Auto shapes.** A housing cylinder sits along each joint axis at the origin
  of `J_i`. Link tubes run from the origin of `J_i` to the origin of `J_{i+1}`
  (or to the flange), first along the joint axis and then perpendicular to
  it. For DH chains this is exactly "d, then a". There is also a base
  pedestal, a flange disc and a tool stub. Collision shapes are capsules (the
  pedestal is a cylinder). The radius is `0.035 × Σ‖offsets‖`, clamped to
  [0.015, 0.07] m, and tapers to 60 % at the wrist.
- **Allowed collision pairs.** Adjacent links are always allowed. So is every
  pair of links whose collision shapes are within 1 cm of each other in the
  home pose. This covers i, i+2 around compact wrists, and longer-range pairs
  that touch at home.
- **Reach.** The maximum distance from the base origin to the TCP over 4000
  seeded uniform samples within the limits.
- **Spherical wrist.** True when the last three joints are revolute, axes 4–5
  and 5–6 are not parallel, and the least-squares point nearest the three axis
  lines is within 1 µm of all of them. This is checked at the home pose and at
  two pseudo-random configurations.

## 4. Jacobian and singularities (`kinematics/`)

The geometric Jacobian is 6 × n with rows `[vx vy vz ωx ωy ωz]`:

```
revolute i:   J_i = [ z_i × (p_tcp − o_i) ;  z_i ]
prismatic i:  J_i = [ z_i ;  0 ]
```

Here `z_i` and `o_i` are the axis and origin of `J_i` in world coordinates.
`jacobian(model, q, 'base')` rotates both blocks into the base frame L_0 (the
same as world when `base` is identity). `'tool'` rotates them into the TCP
frame. The linear part is always the velocity of the TCP point. Tests check
it against central differences of FK.

`analyzeJacobian`:

- `singularValues`: the SVD (one-sided Jacobi) of J, in descending order.
- `manipulability = Π σ_i` (√det(J·Jᵀ) for n ≥ 6).
- `conditionNumber = σ_max / σ_min`, or `Infinity` when σ_min ≈ 0.
- `ellipsoid`: the eigen-decomposition (Jacobi) of `Jv·Jvᵀ`. Axes are the
  eigenvectors and radii are √λ. They are in world coordinates, which is the
  base frame for an identity base, so the scene can draw them directly at the
  TCP.
- `singularity`: geometric measures for 6R-type arms, each mapped to a
  severity `clamp(1 − m/m0, 0, 1)`:

| Kind     | Measure m                                                         | m0            |
| -------- | ----------------------------------------------------------------- | ------------- |
| wrist    | `                                                                 | det[z4 z5 z6] | ` (axes 4 and 6 align)                                                                                                                                                             | sin 15°      |
| elbow    | `                                                                 | sin           | ` of the angle at the elbow (origin of J_3) between the shoulder (J_2) and the wrist point, in the plane ⊥ z2                                                                      | sin 15°      |
| shoulder | `                                                                 | (z1 × r)·z2   | `, where r is the offset of the last joint's origin from axis 1 (zero when the wrist centre reaches the shoulder-singular surface; for zero shoulder offset, when it is on axis 1) | 0.05 · reach |
| boundary | elbow measure with a stretched arm and the TCP at ≥ 97 % of reach | sin 15°       |

The wrist point is the point on axis n−2 closest to axis n−1. That is the
wrist centre for a spherical wrist, and O₄ for Kestrel's offset wrist. A
generic measure (the inverse condition number of J with the angular rows
scaled by the reach) is reported as `unknown` when it clearly dominates.
`near = severity ≥ 0.5`, and `kind = 'none'` when severity < 0.2.

## 5. Inverse kinematics (`ik/`)

### 5.1 Damped least squares (`ik/dls.ts`)

The weighted error is `e = [p* − p ; w·log(R* Rᵀ)]`, with `w` =
`orientationWeight` in m/rad. With `positionOnly`, only the first three rows
are used. Each iteration takes the SVD of the weighted Jacobian
`Jw = [Jv ; w·Jω]` and computes

```
Δq = Σ_i  σ_i / (σ_i² + λ² + μ) · (u_iᵀ e) · v_i
λ² = λ0² · (1 − (σ_min/ε)²) · min(1, ‖e‖/0.02)   if σ_min < ε (= 0.08), else 0
```

- **Adaptive damping.** λ only engages near singularities, and it fades as the
  error vanishes so the last steps are Gauss–Newton steps. λ0 is
  `opts.damping`. μ is a Levenberg–Marquardt term: it grows 10× when a step is
  rejected and shrinks 0.3× when a step is accepted.
- **Step limiting.** Δq is scaled so no revolute joint moves more than 0.5 rad
  per iteration, and no prismatic joint more than 0.15 m.
- **Joint limits** (`respectLimits`). Iterates are clamped. Joints that sit on
  a limit and are pushed further out are removed from the solve (active set).
- **Line search.** α ∈ {1, ½, …, 1/16}. A step is accepted only if ‖e‖
  decreases.
- **Restarts.** If an attempt stalls (12 consecutive tiny improvements or
  rejections) or runs out of iterations, the solver tries again, up to 6
  times. The first two restarts perturb the best configuration so far; the
  rest start from deterministic pseudo-random configurations within limits.
  The best result is returned, so the solver is fully deterministic.

Success means `positionError ≤ positionTolerance`, and also
`orientationError ≤ orientationTolerance` unless `positionOnly`.

`jogCartesian` builds the displaced target (translate by `linear`, rotate
about the TCP by `angular`, both in the base or tool frame). It then runs at
most 8 DLS iterations from the current q with no restarts, so the arm never
jumps between configurations and repeated jogs do not drift.

### 5.2 Analytic IK for spherical wrists (`ik/analytic.ts`)

**Supported layout.** Six revolute joints, standard DH after conversion:
`α1 = ±π/2`; `α2 = 0`, so axes 2 and 3 are parallel; `a2 ≠ 0`; any `a1`, `d1`,
`a3`, `α3`, `d2`, `d3`; `a4 = 0` and `α4 = ±π/2`; `a5 = d5 = 0` and
`α5 = ±π/2`; any `a6`, `α6`, `d6`. A modified-DH table is converted with
`Π Rx(α_{i−1})Tx(a_{i−1})Rz(θ_i)Tz(d_i) = Rx(α0)Tx(a0) · Π Rz(θ_i)Tz(d_i)Tx(a_i)Rx(α_i)`.
The leading `Rx(α0)Tx(a0)` becomes a pre-base transform P, and the trailing
`(a_n, α_n)` is zero.

Write φ_i = q_i + θ_i. The derivation, in frame P:

1. **Wrist centre.** `F = (base·P)⁻¹ · target · tool⁻¹` is the flange. The
   wrist centre is `p = F · T6⁻¹ · 0` with `T6 = Tz(d6)Tx(a6)Rx(α6)`.
2. **Joint 1.** The wrist centre in frame 2, after joint 3's rotation, is
   `v = (a3, −sin α3 · d4, d3 + cos α3 · d4)`. Its out-of-plane offset is
   `h = d2 + v_z`. Joint 1 must satisfy `−sin φ1 · px + cos φ1 · py = k` with
   `k = −sin α1 · h`. With `r = √(px² + py²)` and `ψ = atan2(py, px)`:
   `φ1 = ψ − asin(k/r)` (shoulder **right**) or `φ1 = ψ − π + asin(k/r)`
   (shoulder **left**). When `r < |k|` the target is unreachable.
3. **Joints 2 and 3** form a planar 2R problem in the shoulder frame. The
   coordinates are `X = u_x` and `Y = cos α1 · u_y + sin α1 · u_z`, where
   `u = Rz(−φ1)p − (a1, 0, d1)`. The link lengths are `a2` and
   `ℓ = √(vx² + vy²)`, with phase `γ = atan2(vy, vx)`.
   `D = (X² + Y² − a2² − ℓ²) / (2·a2·ℓ)` and `β = ±acos D`.
   `φ2 = atan2(Y, X) − atan2(ℓ sin β, a2 + ℓ cos β)` and `φ3 = β − γ`.
4. **Wrist.** `M = R03ᵀ · R_F · Rx(α6)ᵀ = Rz(φ4) Rx(α4) Rz(φ5) Rx(α5) Rz(φ6)`.
   With `s4 = sign sin α4` and `s5 = sign sin α5`:
   `cos φ5 = −s4·s5·m33` and `φ5 = atan2(±√(m13² + m23²), −s4·s5·m33)`.
   Then `φ4 = atan2(σ·m23, σ·m13)` with `σ = sign(s5 sin φ5)`, and
   `φ6 = atan2(−τ·m32, τ·m31)` with `τ = sign(s4 sin φ5)`. At the wrist
   singularity (`sin φ5 ≈ 0`) only φ4 ± φ6 is determined. The solver sets
   φ4 = 0 and solves φ6 from the remainder.

That gives up to 2 × 2 × 2 = 8 candidates. **Every candidate** is checked by
FK and polished with at most 5 DLS iterations (no limit clamping). It is
discarded if the residual exceeds 1e−6 m or 1e−6 rad. Revolute angles are then
shifted by 2π to fall within the limits where possible, closest to home, and
`withinLimits` is reported. Duplicates are removed.

**Branch labels:**

- `shoulder`: `right` when the wrist centre is in front of axis 1
  (`cos(ψ − φ1) ≥ 0`), `left` when the arm reaches backwards over the
  shoulder.
- `elbow`: geometric, from FK. Let s be the shoulder (origin of J_2), e the
  elbow (origin of J_3) and w the wrist centre. With `n = z2`,
  `perp = n × (w − s)` is oriented so that `perp_z ≥ 0`; if the line s→w is
  vertical, it is oriented away from axis 1. The label is `up` when
  `(e − s)·perp ≥ 0`.
- `wrist`: `noflip` when `sin φ5 ≥ 0`, otherwise `flip`.

Solutions are sorted right/left, then up/down, then noflip/flip.

## 6. Trajectories (`trajectory/`)

Each point-to-point profile is a normalised time scaling `s(t)` with s(0) = 0,
s(T) = 1 and ṡ(0) = ṡ(T) = 0, applied as `q(t) = q0 + (q1 − q0)·s(t)`:

| Profile     | s(τ), τ = t/T                                    | peak ṡ·T | peak s̈·T² |
| ----------- | ------------------------------------------------ | -------- | --------- |
| cubic       | 3τ² − 2τ³                                        | 1.5      | 6         |
| quintic     | 10τ³ − 15τ⁴ + 6τ⁵ (s̈ = 0 at both ends)           | 1.875    | 10/√3     |
| trapezoidal | accelerate at a for t_a, cruise at V, decelerate | —        | —         |

**Trapezoid** for a unit displacement with bounds V and A:

- if `V²/A ≥ 1` the profile is **triangular**, with `t_a = √(1/A)` and `T = 2t_a`;
- otherwise `t_a = V/A` and `T = 1/V + V/A`;
- a longer duration T keeps A and solves `t_a(T − t_a) = 1/A`, so
  `t_a = (T − √(T² − 4/A))/2`.

**Synchronised joint moves.** All joints share one scaling, so they start and
stop together. With `Δ_i = q1_i − q0_i` and limits scaled by `move.speed`, the
normalised bounds are `V = min_i v_i/|Δ_i|` and `A = min_i a_i/|Δ_i|`. The
polynomial profiles then take `T = max(c_v/V, √(c_a/A))`, and the trapezoid
uses (V, A) directly. This is the fastest common profile that respects every
joint's limits. An explicit `move.duration` stretches T when it is longer.

**Cartesian moves.** A linear move interpolates position linearly. A circular
move follows the circle through start, via and target, with centre
`c = p0 + ((|u|²v − |v|²u) × w) / (2|w|²)`, where `u = pv − p0`,
`v = p1 − p0` and `w = u × v`; the arc is swept p0 → pv → p1. Collinear points
are rejected. Orientation is slerped from start to target with the same s, so
it arrives together with the position. s(t) is a trapezoid over the
equivalent length `max(L, θ·0.2 m)` with the move's speed and acceleration.
Each sample is solved by DLS seeded from the previous sample, with no
restarts. q̇ and q̈ are central differences, and the move starts and ends at
rest.

**Planner.** Every move's duration is rounded up to a whole number of samples
(dt = 0.01 s by default). A longer duration only lowers velocities. Segment
boundaries therefore fall on samples, and because every move starts and ends
at rest, position and velocity are continuous across moves. Sample 0 is the
program start. Segment k covers samples
`[end_{k−1} + 1, end_k]`. The planner reports these issues:

- `unreachable`: IK failed, with the time of the first failure.
- `joint-limit`: IK only succeeds without limits, or a joint target was
  clamped.
- `velocity-limit`: finite-difference q̇ exceeds maxVelocity.
- `configuration-jump`: a joint moves more than max(0.25 rad, 10·v·dt) in one
  sample, or a Cartesian move ends away from its taught q.
- `invalid-move`: a malformed move or a collinear arc. The trajectory is then
  null.

`sampleTrajectory` interpolates linearly between samples and clamps t to
`[0, duration]`.

## 7. Collision (`collision/`)

Each shape is a convex core swept by a radius. A sphere is a point plus a
radius, a capsule is a segment plus a radius, and a box or cylinder is its own
core with radius 0.

- Point and segment pairs (sphere/capsule) use the exact closed-form
  closest-point computation between segments (Ericson §5.1.9), minus the
  radii.
- Other pairs run **GJK** on the cores, with Johnson-style Voronoi-region
  sub-simplex selection. When the cores are separated this gives the exact
  distance, minus the radii.
- When the cores overlap, the **penetration depth** is `min_d h_{A−B}(d)`, the
  minimum of the Minkowski-difference support function. It is evaluated over
  candidate directions (26 lattice directions, box face normals, cylinder
  axes, cross products of all axis pairs, the centre direction and cylinder
  radial directions) and then refined by local search on the sphere. The
  result is exact for polytope pairs and converges for cylinders.

`checkCollisions` poses link 0's shapes in L_0 and link i's shapes in J_i. A
bounding-sphere test skips pairs that cannot be within the margin. Pairs
closer than `margin` are listed in `pairs`. Flags (`links`, `obstacles`,
`colliding`) mean actual contact, d < 0. Self-collision skips adjacent links
and `allowedCollisionPairs`. Seven links against ten obstacles take well under
a millisecond.

## 8. Built-in robots (`robot/library.ts`)

All four use standard DH. θ is the constant offset added to q, and angles are
in degrees. Velocities are in °/s and accelerations in °/s².

### Kestrel C6 — collaborative arm, offset wrist (DLS IK)

| i   | a (m)  | α (°) | d (m) | θ (°) | limits (°) | v   | a   |
| --- | ------ | ----- | ----- | ----- | ---------- | --- | --- |
| 1   | 0      | 90    | 0.160 | 0     | ±360       | 180 | 600 |
| 2   | −0.420 | 0     | 0     | 0     | ±360       | 180 | 600 |
| 3   | −0.390 | 0     | 0     | 0     | ±360       | 180 | 600 |
| 4   | 0      | 90    | 0.130 | 0     | ±360       | 225 | 900 |
| 5   | 0      | −90   | 0.102 | 0     | ±360       | 225 | 900 |
| 6   | 0      | 0     | 0.098 | 0     | ±360       | 225 | 900 |

Tool Tz(0.025). Home (elbow up, tool pointing down):
`[0, −80, −100, −90, 90, 0]°`. Payload 5 kg, reach ≈ 1.13 m from the base
origin.

### Corvid P6 — articulated arm, lateral shoulder offset, spherical wrist

| i   | a (m) | α (°) | d (m) | θ (°) | limits (°) | v   | a    |
| --- | ----- | ----- | ----- | ----- | ---------- | --- | ---- |
| 1   | 0     | 90    | 0.620 | 0     | ±165       | 130 | 400  |
| 2   | 0.430 | 0     | 0     | 90    | ±120       | 130 | 400  |
| 3   | 0.020 | 90    | 0.135 | 0     | −45 … 225  | 150 | 450  |
| 4   | 0     | −90   | 0.430 | 0     | ±170       | 280 | 800  |
| 5   | 0     | 90    | 0     | 0     | ±115       | 280 | 800  |
| 6   | 0     | 0     | 0.075 | 0     | ±266       | 380 | 1000 |

At q = 0 the upper arm is vertical and the forearm points forward along +x.
Tool Tz(0.03). Home `[0, −25, −20, 0, −45, 0]°` (tool pointing down). Payload
3 kg.

### Heron H6 — industrial arm, shoulder offset a1, spherical wrist

| i   | a (m) | α (°) | d (m) | θ (°) | limits (°) | v   | a    |
| --- | ----- | ----- | ----- | ----- | ---------- | --- | ---- |
| 1   | 0.160 | −90   | 0.475 | 0     | ±180       | 170 | 360  |
| 2   | 0.680 | 0     | 0     | −90   | −95 … 150  | 165 | 340  |
| 3   | 0.120 | −90   | 0     | 0     | −200 … 75  | 170 | 380  |
| 4   | 0     | 90    | 0.720 | 0     | ±300       | 320 | 900  |
| 5   | 0     | −90   | 0     | 0     | ±120       | 330 | 900  |
| 6   | 0     | 0     | 0.088 | 0     | ±360       | 450 | 1200 |

At q = 0 the upper arm is vertical and the forearm horizontal. Positive q2
tilts the arm forward. Tool Tz(0.04). Home `[0, 10, 20, 0, 60, 0]°`. Payload
12 kg, reach ≈ 2.0 m.

Every built-in home pose is within limits, non-singular and free of
self-collision, with the tool pointing straight down. Unit tests check all of
this.

### Finch F5 — tabletop 5-axis arm with a claw gripper

Joints: base yaw, shoulder pitch, elbow pitch, forearm roll, wrist pitch.

| i   | a (m) | α (°) | d (m) | θ (°) | limits (°) | v   | a   |
| --- | ----- | ----- | ----- | ----- | ---------- | --- | --- |
| 1   | 0     | −90   | 0.100 | 0     | ±170       | 120 | 360 |
| 2   | 0.220 | 0     | 0     | −90   | ±100       | 110 | 330 |
| 3   | 0     | −90   | 0     | 0     | −160 … 80  | 130 | 400 |
| 4   | 0     | 90    | 0.200 | 0     | ±180       | 180 | 540 |
| 5   | 0     | −90   | 0     | 0     | ±115       | 180 | 540 |

The flange L₅ sits at the wrist centre, where axes 4 and 5 intersect. Its z
axis is the approach direction. The tool is `Tz(0.1175)`, which puts the TCP
midway between the closed fingertips (§10). Home is `[0, 10, 30, 0, 50]°`:
the claw points straight down and the TCP is at about (0.19, 0, 0.07) m.
Payload 0.5 kg, reach ≈ 0.64 m. At q5 = 0 the approach axis is parallel to
the roll axis, which is the arm's wrist singularity.

## 9. Arms with fewer than six joints

### 9.1 IK target modes (`ik/dls.ts`)

`IKOptions.targetMode` selects the constraint rows:

| Mode            | Rows | Error                                                           |
| --------------- | ---- | --------------------------------------------------------------- |
| `pose`          | 6    | `[p* − p ; w·log(R* Rᵀ)]`                                       |
| `position-axis` | 5    | `[p* − p ; w·x̂ᵀa ; w·ŷᵀa]`, where a rotates TCP z onto target z |
| `position`      | 3    | `p* − p`                                                        |

`positionOnly: true` is the same as `'position'`. If the mode is omitted,
`defaultIKTargetMode` picks `'pose'` for 6 or more joints, `'position-axis'`
for 5 and `'position'` for fewer.

In `'position-axis'` mode the axis error is the rotation vector
`a = θ·(z × z*)/‖z × z*‖`, with `θ = atan2(‖z × z*‖, z·z*)`. When the axes
are exactly opposite, a rotation by π about the TCP x axis is used instead. a
is perpendicular to the TCP z axis, so its components on the TCP x̂ and ŷ
axes carry all of it. The matching Jacobian rows are `x̂ᵀJω` and `ŷᵀJω`, where
x̂ and ŷ are the TCP x and y axes. The twist about the approach axis is left
free. `IKResult.orientationError` reports the error the active mode
constrains: the axis angle θ for `'position-axis'` and the full rotation
angle otherwise. `jogCartesian` and Cartesian program moves use the same
default, so a 5-axis arm jogs and moves along lines while keeping its
approach axis.

### 9.2 Jacobian analysis for n < 6

For a 6×5 Jacobian, `√det(J·Jᵀ)` is identically zero, and the 6×5 geometric
Jacobian keeps full rank at the 5-axis elbow and wrist singularities. So for 5
joints, `singularValues`, `manipulability` (their product, which is
`|det J_task|`) and `conditionNumber` come from the 5×5 position +
approach-axis task Jacobian `J_task = [Jv ; x̂ᵀJω ; ŷᵀJω]`, where x̂ and ŷ are
the TCP x and y axes. It loses rank exactly when position-axis IK is singular.
For 6-joint arms nothing changes, and arms with fewer than 5 joints use the
product of the singular values of the full J. The singularity measures for 5
joints (the wrist point is the point on axis 4 closest to axis 5) are:

- wrist: `‖z4 × z_tcp‖`, which is zero when the approach axis is parallel to
  the roll axis, so joint 4 no longer moves it;
- elbow and shoulder: the same as §4.

The generic fallback uses the inverse condition number of `J_task` with its
angular rows scaled by the reach.

### 9.3 Analytic IK for the 5-axis layout (`ik/analytic.ts`)

The arm part uses the same rows 1–4 as §5.2: `α1 = ±π/2`, `α2 = 0`, `a2 ≠ 0`,
`a4 = 0` and `α4 = ±π/2`. Let `G = Tz(d5)·Tx(a5)·Rx(α5)·tool` be the
transform from frame 4 (after joint 5's rotation) to the TCP. The layout is
supported when the wrist centre lies on the TCP approach axis, which means
`G⁻¹·0 = (0, 0, −d)` with no x or y component.

1. **Wrist point.** `p_wc = T·G⁻¹·0`, which equals `p − d·a` (a is the TCP z
   axis). The target is expressed in frame P.
2. **Joints 1–3** come from §5.2 steps 2–3, giving shoulder right/left and
   elbow up/down.
3. **Joints 4 and 5.** Let `h = R_G·ẑ` be the hand's approach direction in
   frame 4 and `a₃ = R03ᵀ·a` the target axis in frame 3. They must satisfy
   `Rz(φ4)·Rx(α4)·Rz(φ5)·h = a₃`. Rz(φ4) preserves the z component, so with
   `s4 = sign sin α4`, `ρ = √(hx² + hy²)` and `δ = atan2(hy, hx)`:
   `s4·ρ·sin(φ5 + δ) = a₃z`. That gives
   `φ5 = asin(s4·a₃z/ρ) − δ` or `π − asin(s4·a₃z/ρ) − δ` (wrist noflip/flip).
   Then `u = Rx(α4)·Rz(φ5)·h`, with `u_x = cos φ5·hx − sin φ5·hy` and
   `u_y = −s4·hz`, and `φ4 = atan2(a₃y, a₃x) − atan2(u_y, u_x)`. At the wrist
   singularity (`u_x = u_y = 0`, approach parallel to axis 4), φ4 is free and
   the solver sets it to 0.

That gives up to 8 candidates. Each is checked by FK in `'position-axis'`
mode and polished with at most 5 DLS iterations in the same mode. Candidates
with a residual above 1e−6 m or 1e−6 rad are dropped. The rest are
normalised into the limits and labelled exactly as in §5.2.

## 10. Gripper and grasping

There are three gripper types: the parallel-linkage **claw** (§10.1), the
**parallel-jaw** gripper and the **vacuum cup** (§10.5). Any of them can be
mounted on any robot, swapped or removed (§10.6). The catalogue in
`robot/grippers.ts` has two sizes of each; the Finch F5 carries `claw-s`.

### 10.1 Claw geometry (`robot/gripper.ts`)

All gripper geometry is in flange coordinates. The palm is a cylinder along
+Z from 0 to `palmLength`. The claw uses a **parallel linkage** (a four-bar
parallelogram). Each finger is carried by two parallel bars of length ℓ that
pivot on the palm, so the finger body stays parallel to flange +Z at every
opening and only translates along an arc. The fingers close along ±X and are
symmetric about the flange YZ plane.

With bar angle γ, measured from +Z with outwards positive
(L = fingerLength, t = fingerThickness, o = opening):

```
gap(o)   = minGap + (maxGap − minGap)·o          (0 closed … 1 open)
finger x = p0 + ℓ·sin γ,      finger base z = zp + ℓ·cos γ
gap      = 2·(x − t/2)                           (inner pads, uniform along the finger)
p0       = minGap/2 + t/2,    ℓ = (maxGap − minGap)/(2·sin γmax),   γmax = 45°
sin γ    = (gap − minGap)/(2ℓ)
zp       = palmLength + ℓ·(1 − cos γmax) + 4 mm − ℓ
```

The pivot height `zp` keeps the finger base at least 4 mm beyond the palm at
every opening. As the claw opens, the fingertips move towards the palm by
`ℓ·(1 − cos γ)`, which is 13.5 mm for the Finch at fully open.

**Convention.** `gripperGap`, `minGap` and `maxGap` measure the distance
between the inner contact (pad) surfaces of the fingers, not between finger
centrelines. The centrelines are always exactly `gap + t` apart. Because the
fingers stay parallel, the pad gap is the same along the whole finger. A part
whose side faces lie within the finger length is therefore touched exactly
when the gap equals its width across the jaws, whatever its height. A curved
part, such as a sphere, can be touched slightly above its equator, because the
fingertips have moved towards the palm.

API:

- `gripperFingerFrames(spec, o)` returns pure translations `T(±x, 0, z)`. Each
  finger body runs from the frame origin along local +Z for `L`, with its
  inner pad at local `x = ∓t/2`.
- `gripperLinkFrames(spec, o)` returns the four bars
  `[left driver, left follower, right driver, right follower]`. Each frame's
  origin is the palm pivot, its local +Z runs along the bar, and the bar is
  `gripperLinkLength(spec)` long. Drivers pivot at `(±p0, +w, zp)`, where w is
  half the finger width plus the bar half-thickness. Followers pivot at
  `(±p0, −w, zp + 10 mm)`, which closes the parallelogram with the finger.
- `gripperShapes(spec, o)` returns
  `[palm cylinder, left finger box, right finger box, 4 bar boxes]`, all with
  role `'tool'`. Each finger box has half-extents `(t/2, width/2, L/2)`.

The TCP sits midway between the closed fingertips, at
`Tz(zp + ℓ + L) = gripperToolTransform(spec)`, which is `Tz(0.1175)` for the
Finch. Mounting a gripper removes the auto flange disc and tool stub (§10.6).

### 10.2 Grasp detection

`findGraspTarget(model, tcp, obstacles)` works in the TCP frame (z is the
approach axis, x points across the jaws). It considers only grabbable
obstacles, and accepts one whose centre c satisfies all of:

- `−fingerLength ≤ c_z ≤ fingerLength/4`, i.e. between the pivots and just
  beyond the tips;
- `|c_x| ≤ maxGap/2`;
- `|c_y| ≤ max(fingerWidth, width_y)/2`;
- its width across the jaws, `width_x`, is at most `maxGap`.

Widths are the exact extent of the shape along the axis. For a box that is
`2·Σ|R̂ᵢ·d|·heᵢ`. For a cylinder it is `2(r·sin∠ + h·|cos∠|)`, where ∠ is the
angle between the direction and the cylinder axis. The test doesn't depend on
the current opening, so a closing claw keeps its target. The nearest
candidate wins. The result is
`{ obstacleId, offset = TCP⁻¹·object, contactOpening }`. Scene files require
`grabbable` to be a boolean; any other value raises `SceneParseError`. The
contact opening is where the **finger collision boxes** (the same shapes
`checkCollisions` uses) first touch the part while closing. The clearance
between the fingers and the part shrinks monotonically as the claw closes, so
40 bisection steps on `fingerClearance(o) = 0` find it, and the returned
opening is the upper bracket, so the fingers never penetrate. It is 0 if the
part is narrower than the closed claw. A part that intersects the open fingers
is rejected. For a part whose side faces span the fingertips, this is exactly
`(width_x − minGap)/(maxGap − minGap)`. For curved parts the pads can touch
above the equator, so it can be slightly smaller.

### 10.3 Collision

The gripper shapes at `opts.gripperOpening` (default 1) are posed in J_n as
`post_n · shape` and appended to the last link. In `pairs` their shape
indices continue after the link's own collision shapes. Obstacles listed in
`opts.attachedObstacleIds` are skipped against the last link and the gripper.
They are checked against the other links and against every other obstacle,
and an obstacle–obstacle contact sets `obstacles[id]` for both and sets
`colliding`. Unattached obstacles are never checked against each other.
Allowed self-collision pairs are computed with the gripper at both ends of
its stroke.

### 10.4 Programs

The gripper channel starts at `program.gripperStart ?? 1`, and stays a
constant 1 for robots without a gripper.

A `GripperMove` holds the arm still while the opening follows a trapezoidal
ramp. The peak rate is `1/strokeTime`, so a full stroke takes `strokeTime`, and
the acceleration is `20/strokeTime²`, so the peak rate is reached after 5 % of
a stroke. The move lasts the longer of `duration` and the ramp, about
`strokeTime·|Δo| + 0.05·strokeTime`, rounded up to whole samples; after the
ramp the opening holds.

**Close.** When `opts.obstacles` is given and nothing is held, the planner
calls `findGraspTarget` at the current TCP. It uses each object's pose at
that time, so a part released by an earlier move is picked up from where it
was dropped.

- If a target is found, the claw closes only to `contactOpening`. The
  `GraspInterval` starts at the first sample where the opening reaches
  `contactOpening`, so the fingers never penetrate the part before it is
  attached.
- If nothing is found, or no obstacles were passed, the claw closes fully and
  nothing is grasped.

**Open.** The grasp interval ends at the sample just before the open move.
The object stays at `TCP · offset`, its pose at that moment. If the program
ends while an object is held, the interval runs to the last sample.

Each interval stores the object's world pose for every one of its samples in
`GraspInterval.poses` (7 numbers per sample: `[x, y, z, qx, qy, qz, qw]`).
`obstaclesAtSample(traj, obstacles, i)` uses those poses inside an interval
and the last one after it. If `poses` is missing, it falls back to the TCP
position plus the offset translation. A gripper move on a robot without a
gripper raises an `invalid-move` warning and acts as a wait.

### 10.5 Parallel jaw and vacuum cup

**Parallel jaw** (`kind: 'parallel'`). A box body of `bodyLength × bodyWidth ×
bodyDepth` sits on the flange along +Z, with a rail across its far end. The
fingers slide straight along ±X on that rail:

```
finger frame = T(±(gap(o)/2 + t/2), 0, bodyLength)
TCP          = Tz(bodyLength + fingerLength)        (same at every opening)
```

Unlike the claw, the fingertips stay at the same depth at every opening. The
gap convention, `gripperFingerShapes`, `contactOpeningFor` and the grasp
window of §10.2 are shared with the claw (`hasFingers(spec)` is true for
both). `gripperShapes` returns `[body box, left finger box, right finger box]`.

**Vacuum cup** (`kind: 'vacuum'`). A stem of `stemLength`, `stemRadius` ends in
a cup of `cupRadius`, `cupHeight`; the TCP is the centre of the cup lip,
`Tz(stemLength + cupHeight)`. "close" turns suction on (opening 1 → 0 over
`strokeTime`) and "open" releases. `gripperShapes` returns
`[stem cylinder, cup cylinder]`, with the cup cylinder stopping
`vacuumLipCompliance = min(3 mm, 0.4·cupHeight)` short of the lip, so a part
can press into the soft lip without colliding.

`findGraspTarget` for a vacuum cup works in the TCP frame. A grabbable
obstacle with centre c and extents `w_x, w_y, w_z` along the TCP axes is
accepted when:

- its near face `c_z − w_z/2` lies within `[−compliance, VACUUM_REACH = 4 mm]`
  of the lip;
- the cup centre lies over the part: `|c_x| ≤ w_x/2` and `|c_y| ≤ w_y/2`;
- it is at least one cup radius across, `min(w_x, w_y) ≥ cupRadius`, so the
  cup can seal.

The part whose face is closest to the lip wins, and `contactOpening` is 0
(suction fully on), so the grasp starts when suction is fully built.

### 10.6 Mounting, swapping and removing (`robot/mount.ts`)

`withGripper(model, spec)` returns a copy of the model with `spec` mounted on
the flange L_n; `withGripper(model, null)` removes the gripper. The input model
is not changed. Mounting:

- sets `tool = gripperToolTransform(spec)`, so the TCP moves to the grasp point;
- removes the bare flange's disc and tool stub (roles `'flange'` and `'tool'`)
  from the last link's visual and collision shapes;
- recomputes the allowed self-collision pairs (§10.3) and the reach.

The flange as it was before any gripper (tool and shapes) is kept in
`model.bare`. Removing a gripper restores it exactly, and swapping grippers is
the same as mounting the new one on the bare robot. `compileDH` and
`assembleModel` accept a `gripper` option; their `tool` is then the bare
flange's tool. The Finch is built bare with a 30 mm tool and then gets
`claw-s`.

Scene files store the gripper on the robot entry: `gripper: spec` for a
mounted gripper, or `gripper: null` for a built-in whose own gripper was
removed. A built-in with its default gripper (or none) has no `gripper` key
and is loaded by identity. For a custom robot, `tool` is the bare flange's
tool. `validateGripper` checks that every dimension is positive and that
`0 ≤ minGap < maxGap`.

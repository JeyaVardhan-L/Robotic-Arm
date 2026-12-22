# Derivations

Code: `armkit/`. Each section names the test that checks it.

## Frames

The base frame has z up and x forward. At the zero pose every link lies along
+x, and all joint frames are parallel to the base frame, so a joint is just an
offset and an axis: waist +z, shoulder -y, elbow -y, wrist roll +x, wrist
pitch -y. Positive pitch angles raise the tool. The tool's x axis is the
*approach direction*.

## Forward kinematics

Product of exponentials with the screw axes in the base frame:

    T(q) = exp([S1] q1) ... exp([S5] q5) M,    Si = (wi, -wi x pi)

where `pi` is a point on axis `i` at the zero pose and `M` is the zero pose of
the grasp point. Test: `tests/test_forward_kinematics.py` (against Pinocchio).

## Jacobian and singularities

For revolute joint `i`, with current axis `ai` through `oi` and grasp point `p`,
the columns are `ai x (p - oi)` (linear) and `ai` (angular). The controllable
task is 5-dimensional: position and the two rotations that tilt the approach
direction. Three singularities:

| Name | Condition | Effect |
| --- | --- | --- |
| Shoulder | wrist centre on the waist axis | waist angle is free |
| Elbow | arm straight or fully folded | cannot move along the arm |
| Wrist | hand in line with the roll axis (pitch = 0) | roll angle is free |

Test: `tests/test_jacobian.py`.

## Closed-form inverse kinematics

Five joints cannot produce an arbitrary 6D pose. Given a grasp point `p` and a
unit approach direction `a`:

1. **Wrist centre** `c = p - d a`, with `d` the distance from the wrist pitch
   axis to the grasp point. The roll axis passes through the pitch axis, so `c`
   depends only on waist, shoulder and elbow.
2. **Waist.** With sideways offset `e` of the arm plane, the signed distance in
   that plane is `r = ±sqrt(cx^2 + cy^2 - e^2)` and
   `q1 = atan2(cy, cx) - atan2(e, r)`.
3. **Shoulder and elbow** form a planar two-link arm. With the target at
   `(x, z)` from the shoulder, link lengths `L1`, `L2`:
   `cos g = (x^2 + z^2 - L1^2 - L2^2) / (2 L1 L2)`, `g = ±acos(...)`, and the
   upper arm elevation is `atan2(z, x) - atan2(L2 sin g, L1 + L2 cos g)`.
   Fixed angles from links that are not straight are then subtracted.
4. **Roll and pitch.** Express `a` in the forearm frame as `(ax, ay, az)`. The
   hand direction is `Rx(q4) Ry(-q5) x = (cos q5, -sin q4 sin q5, cos q4 sin q5)`,
   so with `s = ±sqrt(ay^2 + az^2)`: `q5 = atan2(s, ax)` and
   `q4 = atan2(-ay / s, az / s)`.

Two waist, two elbow and two wrist choices give up to eight solutions, which are
then filtered by joint limits.

**What cannot be chosen.** Once position and approach are fixed, the rotation of
the jaws about the approach axis follows from the branch. It is reported as
`jaw_angle`. Grasping tasks must use round objects or objects placed to suit it.

**Assumptions** checked against the geometry: the roll axis meets the pitch
axis, and the grasp point lies on the roll axis. A sideways offset, a forward
shoulder offset and bent links are handled; anything else raises
`UnsupportedGeometry`.

Tests: `tests/test_ik_analytic.py`, `tests/test_ik_gate.py`.

## Damped least squares

    dq = J' (J J' + l^2 I)^-1 err,    l^2 = l0^2 + k |err|^2

The damping is large far from the target and small near it. With constant
damping the solver converged less often and took more iterations; both are in
`results/ik_benchmark.json`. Joint limits are applied by clipping, with random
restarts. For position-only targets the two spare freedoms move joints towards
mid-range through the null space, `(I - J+ J)`.

Test: `tests/test_ik_dls.py`.

## Dynamics

Recursive Newton-Euler: velocities and accelerations outward, forces and moments
back, with gravity applied as an upward acceleration of the base. The mass
matrix is built column by column from it. The gripper is lumped into the hand
with the fingers closed. Gear and rotor inertia of the servos is not included,
because no datasheet gives it. Test: `tests/test_dynamics.py` (against
Pinocchio, plus energy conservation).

## Trajectories

A straight line in joint space with a shared time law `s(t)`: either the quintic
`10u^3 - 15u^4 + 6u^5` or a trapezoidal velocity profile. The duration is set by
whichever joint limit binds. Test: `tests/test_trajectory.py`.

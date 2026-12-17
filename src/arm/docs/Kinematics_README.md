# Cartesian kinematics

[`arm_kinematics.c`](../src/kinematics/arm_kinematics.c) converts between four logical joint angles and the XYZ position of the modeled tip. Its interface uses degrees and millimeters, and its trigonometry uses radians. The right-handed frame places the floor at Z = 0 and the shoulder at `(0, 0, 65)` mm. Positive yaw turns +X toward +Y about +Z. The three pitch axes are parallel to local +Y after yaw. See the [simulation reference](../../../sim/README.md#coordinate-frame-and-joint-signs) for the joint pivots, zero positions, and examples.

| Simulation joint | Real joint | Logical angle range |
| --- | --- | --- |
| J1, base yaw about +Z | J6 | ±120° |
| J2, shoulder pitch | J5 | ±90° |
| J3, first elbow pitch | J4 | ±120° |
| J4, second elbow pitch | J3 | ±120° |

Real J1 and J2 remain under wrist and gripper control. [`main.c`](../main.c) copies the four solver angles into the mapped logical targets without changing their signs. The servo output layer later reverses real J4 to account for its mounting. Sim J3 and real J4 therefore have the same positive **logical** angle.

## Forward kinematics

Let `q1…q4` be model joint angles in radians and `L1…L3 = 101, 95, 168 mm`. The angles `p1…p3` are each link’s elevation measured from the forward horizontal direction in the yaw plane.

```text
p1 = π/2 - q2
p2 = p1 - q3
p3 = p2 - q4
r  = L1 cos(p1) + L2 cos(p2) + L3 cos(p3)
z  = 65 + L1 sin(p1) + L2 sin(p2) + L3 sin(p3)
x  = r cos(q1)
y  = r sin(q1)
```

Positive pitch decreases each affected link’s elevation in the pitch plane. The signed radial distance `r` can be negative when the tip is behind the yaw heading. Home is `(0, 0, 429)` mm.

## Inverse kinematics

1. Raise a requested Z below zero to the floor, then project targets more than 364 mm from the shoulder onto that radius. This bounds the **tip target**. The solver has no full-chain collision check or tool-orientation constraint.
2. Compare `atan2(y, x)` with its opposite heading. Of the headings within ±120°, choose the one closest to the seed yaw. Use negative `r` for the opposite heading and keep the seed yaw when X and Y are zero.
3. Solve for three pitches in the yaw plane using damped least squares on the radial and vertical tip error. Each iteration caps the joint step and applies joint limits. A nearly straight seed can use a two-link approximation combining links 2 and 3 to start bending. The firmware normally accepts up to 3 mm of XYZ error. On the yaw axis it also accepts up to 25 mm of horizontal error if the vertical error is within 3 mm.

Entering Cartesian mode seeds from the current commanded joint targets. Later solves start from the last valid solution. A failed solve holds the four previous positioning targets and leaves the wrist and gripper responsive. The Mac app and remote use local pose estimates when switching modes. The firmware runs its own solve for motion commands.

[`arm_kinematics_test.c`](../tests/arm_kinematics_test.c) checks negative-X reach, yaw continuity through Y sweeps, and vertical moves.

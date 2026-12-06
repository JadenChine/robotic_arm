"""Local pose estimates using the arm firmware's four-joint model."""

from math import acos, atan2, cos, pi, sin, sqrt

BASE_Z = 65
LINKS = (101, 95, 168)
REACH = sum(LINKS)
HOME_TIP = (0, 0, BASE_Z + REACH)
HOME_POSE = (0.0, 0.0, 0.0, 0.0)
RADIANS_PER_DECI_DEGREE = pi / 1800
YAW_LIMIT = 2 * pi / 3
PITCH_LIMITS = (pi / 2, 2 * pi / 3, 2 * pi / 3)
POSITION_TOLERANCE = 3
AXIS_EPSILON = 0.000001
AXIS_TOLERANCE = 25
DAMPING_SQUARED = 18 * 18
MAX_STEP = 0.080
MAX_ITERATIONS = 36


def clamp(value, low, high):
    return max(low, min(high, value))


def _round_int(value):
    # Match lroundf in the firmware and round in the Mac app.
    return int(value + 0.5) if value >= 0 else int(value - 0.5)


def pose_from_joints(joints):
    """Convert real joints 6, 5, 4, 3 from deci-degrees to model radians."""
    return tuple(joints[index] * RADIANS_PER_DECI_DEGREE for index in (5, 4, 3, 2))


def joints_from_pose(pose, wrist):
    return tuple(wrist) + tuple(
        _round_int(angle / RADIANS_PER_DECI_DEGREE) for angle in reversed(pose)
    )


def _pitch_chain(shoulder, elbow, wrist):
    second = shoulder + elbow
    third = second + wrist
    radial_3 = LINKS[2] * sin(third)
    radial_2 = radial_3 + LINKS[1] * sin(second)
    radial_1 = radial_2 + LINKS[0] * sin(shoulder)
    z_3 = LINKS[2] * cos(third)
    z_2 = z_3 + LINKS[1] * cos(second)
    z_1 = z_2 + LINKS[0] * cos(shoulder)
    return (radial_1, radial_2, radial_3), (z_1, z_2, z_3)


def tip_position(pose):
    yaw, shoulder, elbow, wrist = pose
    radial, height = _pitch_chain(shoulder, elbow, wrist)
    return (
        _round_int(radial[0] * cos(yaw)),
        _round_int(radial[0] * sin(yaw)),
        _round_int(BASE_Z + height[0]),
    )


def _pitch_seed(radial, height):
    upper, lower = LINKS[0], LINKS[1] + LINKS[2]
    cosine = (radial * radial + height * height - upper * upper - lower * lower) / (
        2 * upper * lower
    )
    elbow = acos(clamp(cosine, -1, 1))
    offset = atan2(lower * sin(elbow), upper + lower * cos(elbow))
    return atan2(radial, height) - offset, elbow, 0.0


def solve_tip(target, seed):
    """Estimate the firmware's next IK pose, or keep its previous valid estimate."""
    x, y, z = target
    height = max(z, 0) - BASE_Z
    distance = sqrt(x * x + y * y + height * height)
    if distance > REACH:
        scale = REACH / distance
        x, y, height = x * scale, y * scale, height * scale

    radial_target = sqrt(x * x + y * y)
    on_axis = radial_target <= AXIS_EPSILON
    yaw = clamp(seed[0], -YAW_LIMIT, YAW_LIMIT)
    if not on_axis:
        forward = atan2(y, x)
        reverse = forward - pi if forward > 0 else forward + pi
        if abs(reverse) <= YAW_LIMIT and (
            abs(forward) > YAW_LIMIT or abs(reverse - yaw) < abs(forward - yaw)
        ):
            yaw, radial_target = reverse, -radial_target
        else:
            yaw = forward

    pitch = [clamp(angle, -limit, limit) for angle, limit in zip(seed[1:], PITCH_LIMITS)]
    if max(abs(angle) for angle in pitch) < 0.001 and height < REACH - POSITION_TOLERANCE:
        pitch = [
            clamp(angle, -limit, limit)
            for angle, limit in zip(_pitch_seed(radial_target, height), PITCH_LIMITS)
        ]

    # Given the cumulative pitch chain, d(radial)/dq is cumulative height
    # and d(height)/dq is negative cumulative radial distance.
    for _ in range(MAX_ITERATIONS):
        radial, vertical = _pitch_chain(*pitch)
        error_r = radial_target - radial[0]
        error_z = height - vertical[0]
        if error_r * error_r + error_z * error_z <= POSITION_TOLERANCE ** 2:
            break
        a00 = sum(value * value for value in vertical) + DAMPING_SQUARED
        a01 = -sum(r * v for r, v in zip(radial, vertical))
        a11 = sum(value * value for value in radial) + DAMPING_SQUARED
        determinant = a00 * a11 - a01 * a01
        resolved_r = (a11 * error_r - a01 * error_z) / determinant
        resolved_z = (a00 * error_z - a01 * error_r) / determinant
        for index, limit in enumerate(PITCH_LIMITS):
            step = vertical[index] * resolved_r - radial[index] * resolved_z
            pitch[index] = clamp(pitch[index] + clamp(step, -MAX_STEP, MAX_STEP), -limit, limit)

    radial, vertical = _pitch_chain(*pitch)
    error_x = x - radial[0] * cos(yaw)
    error_y = y - radial[0] * sin(yaw)
    error_z = height - vertical[0]
    xy_error_squared = error_x * error_x + error_y * error_y
    within_tolerance = xy_error_squared + error_z * error_z <= POSITION_TOLERANCE ** 2
    near_axis = on_axis and xy_error_squared <= AXIS_TOLERANCE ** 2 and abs(error_z) <= POSITION_TOLERANCE
    if within_tolerance or near_axis:
        return (yaw, pitch[0], pitch[1], pitch[2])
    return seed

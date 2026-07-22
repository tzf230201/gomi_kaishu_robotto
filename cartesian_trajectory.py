"""Cartesian trajectory helpers for myCobot teleoperation."""
import math


MIN_JERK_NORMALIZED_COEFFS = (0.0, 0.0, 0.0, 10.0, -15.0, 6.0)

DEFAULT_DT = 0.04
MIN_DURATION = 0.25
MAX_DURATION = 1.50
TRANSLATION_SPEED_MM_S = 120.0
ROTATION_SPEED_DEG_S = 90.0


def minimum_jerk_coefficients(q0, qf, duration):
    """Return q(t)=a0+a1*t+...+a5*t^5 coefficients with zero end vel/acc."""
    if duration <= 0:
        raise ValueError("duration must be positive")
    delta = qf - q0
    b0, b1, b2, b3, b4, b5 = MIN_JERK_NORMALIZED_COEFFS
    return (
        q0 + delta * b0,
        delta * b1 / duration,
        delta * b2 / (duration ** 2),
        delta * b3 / (duration ** 3),
        delta * b4 / (duration ** 4),
        delta * b5 / (duration ** 5),
    )


def sample_polynomial(coeffs, t):
    value = 0.0
    power = 1.0
    for coeff in coeffs:
        value += coeff * power
        power *= t
    return value


def _trajectory_duration(start, goal):
    xyz_distance = math.dist(start[:3], goal[:3])
    max_angle_delta = max(abs(goal[i] - start[i]) for i in range(3, 6))
    duration = max(
        xyz_distance / TRANSLATION_SPEED_MM_S,
        max_angle_delta / ROTATION_SPEED_DEG_S,
        MIN_DURATION,
    )
    return min(duration, MAX_DURATION)


def minimum_jerk_cartesian_path(start, goal, dt=DEFAULT_DT):
    """Yield Cartesian setpoints on a straight XYZ line with minimum-jerk timing."""
    start = [float(v) for v in start]
    goal = [float(v) for v in goal]
    if len(start) != 6 or len(goal) != 6:
        raise ValueError("start and goal must contain [x, y, z, rx, ry, rz]")

    if all(abs(a - b) < 1e-9 for a, b in zip(start, goal)):
        return

    duration = _trajectory_duration(start, goal)
    steps = max(1, math.ceil(duration / dt))
    coeffs = [
        minimum_jerk_coefficients(start[i], goal[i], duration)
        for i in range(6)
    ]

    for step in range(1, steps + 1):
        t = min(duration, step * duration / steps)
        yield [round(sample_polynomial(axis_coeffs, t), 2) for axis_coeffs in coeffs]

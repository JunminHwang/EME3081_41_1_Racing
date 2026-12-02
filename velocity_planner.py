"""Curvature-based velocity planning with closed-loop acceleration limits."""
import math
from config import TARGET_SPEED

VELOCITY_MAX = 100.0
VELOCITY_AY = 20.0
VELOCITY_ACCEL = 2.5
VELOCITY_DECEL = 3.5


def plan_velocity(path):
    """Return one finite, nonnegative target speed (m/s) per path vertex."""
    n = path.n
    vmax = min(TARGET_SPEED, VELOCITY_MAX)
    speeds = [
        min(vmax, math.sqrt(VELOCITY_AY / max(abs(k), 1e-6)))
        for k in path.kappa
    ]
    start = min(range(n), key=speeds.__getitem__)
    # Forward acceleration pass, including the closing segment.
    for step in range(n):
        i = (start + step) % n
        j = (i + 1) % n
        ds = path.s[i + 1] - path.s[i]
        speeds[j] = min(speeds[j], math.sqrt(speeds[i] ** 2 + 2 * VELOCITY_ACCEL * ds))
    # Backward braking pass for upcoming curves.
    for step in range(n):
        i = (start - step - 1) % n
        j = (i + 1) % n
        ds = path.s[i + 1] - path.s[i]
        speeds[i] = min(speeds[i], math.sqrt(speeds[j] ** 2 + 2 * VELOCITY_DECEL * ds))
    return speeds

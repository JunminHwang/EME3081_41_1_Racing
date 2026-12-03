"""Closed-loop velocity planning with curvature-dependent acceleration."""
import math
from config import TARGET_SPEED

# MATLAB experimental settings; not validated CARLA vehicle limits.
VELOCITY_MAX = 15.28
VELOCITY_AY = 40.0
VELOCITY_ACCEL = 10.0
VELOCITY_DECEL = 3.5
VELOCITY_ACCEL_MIN = 3.0
VELOCITY_ACCEL_C = 60.0
VELOCITY_ADAPTIVE = True
VELOCITY_RACING_MODE = True  # False restores the shared baseline speed cap.


def plan_velocity(path):
    """Return n finite nonnegative target speeds (m/s) on the shared path."""
    n = path.n
    vmax = VELOCITY_MAX if VELOCITY_RACING_MODE else min(TARGET_SPEED, VELOCITY_MAX)
    speeds = [min(vmax, math.sqrt(VELOCITY_AY / max(abs(k), 1e-6)))
              for k in path.kappa]
    accel = [max(VELOCITY_ACCEL_MIN, VELOCITY_ACCEL / (1.0 + VELOCITY_ACCEL_C * abs(k)))
             if VELOCITY_ADAPTIVE else VELOCITY_ACCEL for k in path.kappa]

    # MATLAB uses three cyclic forward/backward sweeps. Use actual segment
    # lengths rather than MATLAB's uniform ds, including the closing segment.
    for _ in range(3):
        for i in range(n):
            j = (i + 1) % n
            ds = path.s[i + 1] - path.s[i]
            a_local = min(accel[i], accel[j])
            speeds[j] = min(speeds[j], math.sqrt(speeds[i] ** 2 + 2 * a_local * ds))
        for i in range(n - 1, -1, -1):
            j = (i + 1) % n
            ds = path.s[i + 1] - path.s[i]
            speeds[i] = min(speeds[i], math.sqrt(speeds[j] ** 2 + 2 * VELOCITY_DECEL * ds))
    return speeds

"""Velocity planning interface: replace the constant-speed stub."""
from config import TARGET_SPEED


def plan_velocity(path):
    """Return n finite, nonnegative target speeds (m/s), one per path vertex.

    path.points, path.s[:-1], path.yaw and path.kappa share the same indices.
    path.s[-1] is the total closed-loop length, not another vertex.
    V1: constant speed; no curvature or braking profile yet.
    """
    return [TARGET_SPEED] * path.n

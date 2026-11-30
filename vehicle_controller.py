"""Front-axle Stanley lateral tracking + PI speed regulation.

Uses the shared ReferencePath and velocity profile; no simulator API access.
All gains and the normalized steering mapping are initial experimental values.
"""
import math
from config import STANLEY_K, SPEED_KP, WHEELBASE, MAX_STEER, SOFTENING
from reference_path import clip, wrap

# Conservative v0.1 settings (not calibrated on CARLA).
FRONT_OFFSET = 0.500  # m; assumed actor origin to front axle
CONTROL_DT = 1.0 / 60.0  # nominal simulation tick; frame number not exposed
STEER_RATE = math.radians(60.0)  # rad/s, requested command slew
BASELINE_K_E = 1.0
BASELINE_K_SOFT = 1.0  # m/s
BASELINE_KP = 0.35
BASELINE_KI = 0.08
MAX_TRACK_DISTANCE = 2.5  # m; stop and inspect


class StanleyBaseline:
    """Front-axle Stanley + PI with the existing team module interface."""

    def __init__(self, path, speeds, *, k_e=BASELINE_K_E,
                 k_soft=BASELINE_K_SOFT, kp=BASELINE_KP, ki=BASELINE_KI,
                 curvature_feedforward=False):
        self.path = path
        self.speeds = tuple(speeds)
        if len(self.speeds) != path.n or not all(
                math.isfinite(v) and v >= 0 for v in self.speeds):
            raise ValueError("Velocity profile must contain n finite nonnegative speeds")
        if not all(math.isfinite(v) and v >= 0 for v in (k_e, kp, ki)):
            raise ValueError("Controller gains must be finite and nonnegative")
        if not math.isfinite(k_soft) or k_soft <= 0:
            raise ValueError("Softening constant must be finite and positive")
        self.k_e, self.k_soft, self.kp, self.ki = k_e, k_soft, kp, ki
        self.curvature_feedforward = curvature_feedforward
        self.prev_s = None
        self.progress = 0.0
        self.integral = 0.0
        self.last_delta = 0.0
        self.last = None

    def step(self, x, y, yaw, speed):
        if not all(math.isfinite(v) for v in (x, y, yaw, speed)) or speed < 0:
            raise ValueError("Invalid vehicle state")

        # Project front axle, not actor origin, to the shared path.
        fx = x + FRONT_OFFSET * math.cos(yaw)
        fy = y + FRONT_OFFSET * math.sin(yaw)
        qx, qy, ref_yaw, kappa, s, distance = self.path.project(fx, fy, self.prev_s)
        heading = wrap(ref_yaw - yaw)
        if distance > MAX_TRACK_DISTANCE:
            raise RuntimeError(f"Front axle too far from path: {distance:.2f} m")
        if abs(heading) > math.pi / 2:
            raise RuntimeError("Vehicle heading opposes path; stop and inspect")
        if self.prev_s is not None:
            ds = (s - self.prev_s + self.path.length / 2) % self.path.length - self.path.length / 2
            if abs(ds) > 3.0:
                raise RuntimeError("Unexpected path progress jump; restart after respawn")
            self.progress += ds
        self.prev_s = s

        # CARLA +yaw and +steer both turn toward +y from +x.
        e_y = -math.sin(ref_yaw) * (qx - fx) + math.cos(ref_yaw) * (qy - fy)
        cte = math.atan2(self.k_e * e_y, speed + self.k_soft)
        ff = math.atan(WHEELBASE * kappa) if self.curvature_feedforward else 0.0
        requested = heading + cte + ff
        limited = clip(requested, -MAX_STEER, MAX_STEER)
        delta = clip(limited, self.last_delta - STEER_RATE * CONTROL_DT,
                     self.last_delta + STEER_RATE * CONTROL_DT)
        self.last_delta = delta

        # Keep the shared velocity-planning interface and interpolate in arc length.
        v_ref = self.path.interpolate(self.speeds, s)
        error = v_ref - speed
        trial = self.integral + error * CONTROL_DT
        u_trial = self.kp * error + self.ki * trial
        # Conditional integration: do not integrate further into saturation.
        if (-1.0 <= u_trial <= 1.0 or (u_trial > 1.0 and error < 0.0)
                or (u_trial < -1.0 and error > 0.0)):
            self.integral = trial
        effort = clip(self.kp * error + self.ki * self.integral, -1.0, 1.0)
        throttle, brake = max(0.0, effort), max(0.0, -effort)

        # Preserve the integration logger's existing ten-field contract.
        self.last = (v_ref, s, distance, e_y, heading, kappa, ff, cte, requested, delta)
        return throttle, delta / MAX_STEER, brake

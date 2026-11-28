"""Modified Stanley lateral tracking + proportional speed regulation."""
import math
from config import STANLEY_K, SPEED_KP, WHEELBASE, MAX_STEER, SOFTENING
from reference_path import clip, wrap


class StanleyBaseline:
    """Actor-origin variant; signed error and yaw use the simulator convention."""
    def __init__(self, path, speeds):
        self.path = path
        self.speeds = tuple(speeds)
        if len(self.speeds) != path.n or not all(math.isfinite(v) and v >= 0 for v in self.speeds):
            raise ValueError("Velocity profile must contain n finite nonnegative speeds")
        self.prev_s = None
        self.last = None

    def step(self, x, y, yaw, speed):
        if not all(math.isfinite(v) for v in (x,y,yaw,speed)) or speed < 0:
            raise ValueError("Invalid vehicle state")
        qx,qy,ref_yaw,kappa,s,distance = self.path.project(x,y,self.prev_s)
        heading = wrap(ref_yaw-yaw)
        if self.prev_s is None and abs(heading) > math.pi/2:
            raise ValueError("Initial heading opposes CSV order")
        self.prev_s = s
        # Positive mathematical angle in world XY is positive steering.
        e_y = -math.sin(ref_yaw)*(qx-x)+math.cos(ref_yaw)*(qy-y)
        ff = math.atan(WHEELBASE*kappa)
        cte = math.atan2(STANLEY_K*e_y,speed+SOFTENING)
        requested = ff+heading+cte
        delta = clip(requested,-MAX_STEER,MAX_STEER)
        v_ref = self.path.interpolate(self.speeds,s)
        effort = SPEED_KP*(v_ref-speed)
        throttle, brake = clip(effort,0.0,1.0), clip(-effort,0.0,1.0)
        self.last = (v_ref,s,distance,e_y,heading,kappa,ff,cte,requested,delta)
        return throttle,delta/MAX_STEER,brake

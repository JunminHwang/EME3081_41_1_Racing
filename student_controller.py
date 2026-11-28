"""Local integration entry point; deploy as one generated file if required."""
import argparse
import csv
import math
import time
from pathlib import Path
from config import STANLEY_K, TARGET_SPEED, SPEED_KP
from path_planner import plan_path
from reference_path import ReferencePath, load_xy
from velocity_planner import plan_velocity
from vehicle_controller import StanleyBaseline

DEFAULT_PATH = Path(__file__).resolve().with_name("reference_path.csv")
_controller = None


def make_controller(filename):
    path = ReferencePath(plan_path(load_xy(filename)))
    return StanleyBaseline(path, plan_velocity(path))


def compute_control(state):
    from gateway import ControlCommand
    global _controller
    if _controller is None:
        _controller = make_controller(DEFAULT_PATH)
    throttle,steer,brake = _controller.step(state.x_m,state.y_m,state.heading_rad,state.velocity_mps)
    return ControlCommand(throttle=throttle,steer=steer,brake=brake)


def main():
    from gateway import CarlaControlClient
    from gateway.carla_backend import CarlaConfig
    global _controller
    parser = argparse.ArgumentParser(description="Modified Stanley baseline")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--path", type=Path, default=DEFAULT_PATH)
    parser.add_argument("--log", type=Path, default=Path("stanley_v1_log.csv"))
    args = parser.parse_args()
    _controller = make_controller(args.path)
    print(f"Path: {args.path} | {_controller.path.n} points | {_controller.path.length:.1f} m")
    print(f"K={STANLEY_K}, baseline target={TARGET_SPEED}, Kp={SPEED_KP}")
    client = CarlaControlClient(CarlaConfig(host=args.host, port=args.port))
    try:
        client.connect()
        start = time.monotonic()
        with args.log.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["wall_time_s","x_m","y_m","yaw_rad","speed_mps",
                "measured_steering_rad","target_mps","s_m","distance_m","cte_m",
                "heading_error_rad","curvature_1pm","ff_rad","cte_term_rad",
                "requested_rad","limited_rad","throttle","steer","brake"])
            count = 0
            while True:
                state = client.step()
                cmd = compute_control(state)
                client.send_control(cmd)
                elapsed = time.monotonic()-start
                writer.writerow([elapsed,state.x_m,state.y_m,state.heading_rad,state.velocity_mps,
                    state.steering_angle_rad,*_controller.last,cmd.throttle,cmd.steer,cmd.brake])
                if count % 60 == 0:
                    f.flush()
                    print(f"t={elapsed:.1f}s v={state.velocity_mps:.2f} "
                          f"cte={_controller.last[3]:+.3f}m steer={cmd.steer:+.2f}")
                count += 1
    except KeyboardInterrupt:
        pass
    finally:
        client.close()


if __name__ == "__main__":
    main()

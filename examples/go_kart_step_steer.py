"""Step-steer vs. pure differential-braking response on a go-kart."""

import math
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src")))
from bicycle_model import BicycleModel, VehicleParams  # noqa: E402


def main() -> None:
    params = VehicleParams()
    sim = BicycleModel(params)
    vx = 15.0  # 54 km/h

    steer_trace = sim.simulate_step(vx_mps=vx, steer_rad=math.radians(5.0), duration_s=1.5)
    fiddle_trace = sim.simulate_step(vx_mps=vx, steer_rad=0.0, diff_brake_force_n=320.0, duration_s=1.5)

    print(f"Understeer gradient K_us: {params.understeer_gradient():.5f} rad/(m/s^2)")
    print(f"Pure 5 deg steer -> final yaw rate: {math.degrees(steer_trace[-1].yaw_rate_rps):.2f} deg/s")
    print(f"Pure 320 N differential brake -> final yaw rate: {math.degrees(fiddle_trace[-1].yaw_rate_rps):.2f} deg/s")


if __name__ == "__main__":
    main()

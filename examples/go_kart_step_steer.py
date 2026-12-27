"""Steering against braking one rear wheel, on a go-kart, with linear and with Pacejka tyres."""

import math
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src")))
from bicycle_model import BicycleModel, VehicleParams  # noqa: E402
from handling_analyzer import analyze_handling  # noqa: E402
from tire_model import NonlinearBicycleModel  # noqa: E402

SPEED = 15.0       # 54 km/h
SECONDS = 1.5


def show(name: str, state) -> None:
    slide = math.degrees(state.beta_rad)
    note = "   <- spinning" if abs(slide) > 20.0 else ""
    print(f"  {name:36s} {math.degrees(state.yaw_rate_rps):7.1f} deg/s {state.ay_mps2 / 9.80665:7.2f} g{note}")


def main() -> None:
    kart = VehicleParams()
    linear, pacejka = BicycleModel(kart), NonlinearBicycleModel(kart)
    handling = analyze_handling(kart)
    print(f"This kart: {handling.regime}, {handling.understeer_gradient_deg_per_g:.2f} deg/g", end="")
    if handling.critical_speed_mps:
        print(f", unstable above {handling.critical_speed_mps:.1f} m/s", end="")
    print(f"\nAfter {SECONDS} s at {SPEED * 3.6:.0f} km/h:                turning rate   side force")
    for degrees in (1.0, 5.0):
        steer = math.radians(degrees)
        show(f"{degrees:.0f} deg steer, linear tyres", linear.simulate_step(SPEED, steer, duration_s=SECONDS)[-1])
        show(f"{degrees:.0f} deg steer, Pacejka tyres", pacejka.simulate_step(SPEED, steer, duration_s=SECONDS)[-1])
    for newtons in (200.0, 320.0):
        show(f"{newtons:.0f} N on left rear, linear tyres",
             linear.simulate_step(SPEED, diff_brake_force_n=newtons, duration_s=SECONDS)[-1])
        show(f"{newtons:.0f} N on left rear, Pacejka tyres",
             pacejka.simulate_step(SPEED, left_rear_brake_n=newtons, duration_s=SECONDS)[-1])
    print(f"Speed is held constant. In reality 200 N for {SECONDS} s would take about "
          f"{200.0 * SECONDS / kart.mass_kg:.1f} m/s off it.")


if __name__ == "__main__":
    main()

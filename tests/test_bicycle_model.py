"""Unit tests for 2-DOF bicycle model & differential braking yaw dynamics."""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src")))
from bicycle_model import BicycleModel, VehicleParams  # noqa: E402


class TestBicycleModel(unittest.TestCase):
    def setUp(self) -> None:
        self.params = VehicleParams()
        self.model = BicycleModel(self.params)

    def test_zero_input_equilibrium(self) -> None:
        trace = self.model.simulate_step(vx_mps=15.0, steer_rad=0.0, diff_brake_force_n=0.0)
        last = trace[-1]
        self.assertAlmostEqual(last.beta_rad, 0.0, places=9)
        self.assertAlmostEqual(last.yaw_rate_rps, 0.0, places=9)
        self.assertAlmostEqual(last.ay_mps2, 0.0, places=9)

    def test_steady_state_steer_matches_analytical_gain(self) -> None:
        vx = 18.0
        delta = math.radians(4.0)
        trace = self.model.simulate_step(vx_mps=vx, steer_rad=delta, duration_s=3.5, dt_s=0.002)
        expected_r = self.params.steady_state_yaw_gain(vx) * delta
        self.assertAlmostEqual(trace[-1].yaw_rate_rps, expected_r, delta=0.03)

    def test_differential_braking_creates_yaw_moment_without_steer(self) -> None:
        trace = self.model.simulate_step(vx_mps=14.0, steer_rad=0.0, diff_brake_force_n=280.0, duration_s=1.5)
        self.assertGreater(trace[-1].yaw_rate_rps, 0.1)
        self.assertGreater(abs(trace[-1].ay_mps2), 0.5)


if __name__ == "__main__":
    unittest.main()

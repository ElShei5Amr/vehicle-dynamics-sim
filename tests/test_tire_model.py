"""Unit tests for nonlinear Pacejka tire model and friction-circle coupling."""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src")))
from bicycle_model import VehicleParams  # noqa: E402
from tire_model import NonlinearBicycleModel, PacejkaTireParams  # noqa: E402
from yaw_controller import PIDGains  # noqa: E402


class TestTireModel(unittest.TestCase):
    def setUp(self) -> None:
        self.tire = PacejkaTireParams(
            b_stiffness=10.5,
            c_shape=1.45,
            mu_peak=1.15,
            load_sensitivity=0.08,
            nominal_fz_n=400.0,
        )
        self.params = VehicleParams()
        self.nl_model = NonlinearBicycleModel(self.params, self.tire, self.tire)

    def test_small_slip_angle_matches_cornering_stiffness(self) -> None:
        fz = 400.0
        alpha = math.radians(0.25)
        fy = self.tire.pure_lateral_force_n(alpha, fz)
        fy_linear = self.tire.small_angle_stiffness(fz) * alpha
        self.assertAlmostEqual(fy, fy_linear, delta=0.5)

    def test_load_sensitivity_is_sublinear_with_vertical_load(self) -> None:
        alpha = math.radians(4.0)
        fy_400 = self.tire.pure_lateral_force_n(alpha, fz_n=400.0)
        fy_800 = self.tire.pure_lateral_force_n(alpha, fz_n=800.0)
        self.assertGreater(fy_800, fy_400)
        self.assertLess(fy_800, 2.0 * fy_400)

    def test_friction_ellipse_reduces_lateral_force_under_braking(self) -> None:
        fz = 400.0
        alpha = math.radians(5.0)
        fy_pure = self.tire.pure_lateral_force_n(alpha, fz)
        fy_braking = self.tire.combined_lateral_force_n(alpha, fx_n=-250.0, fz_n=fz)
        fy_locked = self.tire.combined_lateral_force_n(alpha, fx_n=-1000.0, fz_n=fz)

        self.assertGreater(fy_pure, fy_braking)
        self.assertGreater(fy_braking, 0.0)
        self.assertAlmostEqual(fy_locked, 0.0, places=9)

    def test_nonlinear_bicycle_zero_input_equilibrium(self) -> None:
        trace = self.nl_model.simulate_step(vx_mps=15.0, steer_rad=0.0, duration_s=1.0)
        last = trace[-1]
        self.assertAlmostEqual(last.beta_rad, 0.0, places=9)
        self.assertAlmostEqual(last.yaw_rate_rps, 0.0, places=9)
        self.assertAlmostEqual(last.ay_mps2, 0.0, places=9)

    def test_nonlinear_differential_braking_creates_yaw_and_saturates_lateral_g(self) -> None:
        trace = self.nl_model.simulate_step(
            vx_mps=15.0, steer_rad=0.0, left_rear_brake_n=300.0, duration_s=1.5
        )
        self.assertGreater(trace[-1].yaw_rate_rps, 0.15)

        # Braking uses up grip the rear tires need to hold the kart straight: too much and it spins.
        gentle = self.nl_model.simulate_step(vx_mps=15.0, left_rear_brake_n=200.0, duration_s=3.0)
        hard = self.nl_model.simulate_step(vx_mps=15.0, left_rear_brake_n=300.0, duration_s=3.0)
        self.assertLess(abs(gentle[-1].beta_rad), math.radians(3.0))
        self.assertGreater(abs(hard[-1].beta_rad), math.radians(45.0))

        high_steer = self.nl_model.simulate_step(
            vx_mps=15.0, steer_rad=math.radians(25.0), duration_s=1.5
        )
        max_ay_theoretical = 1.25 * self.tire.mu_peak * 9.80665
        self.assertLess(abs(high_steer[-1].ay_mps2), max_ay_theoretical)

    def test_full_controller_braking_in_a_straight_line_does_not_spin_the_kart(self) -> None:
        kart = NonlinearBicycleModel(VehicleParams())
        limit = PIDGains().max_brake_force_n
        end = kart.simulate_step(15.0, left_rear_brake_n=limit, duration_s=4.0)[-1]
        self.assertLess(abs(math.degrees(end.yaw_rate_rps)), 30.0)
        self.assertLess(abs(math.degrees(end.beta_rad)), 10.0)

    def test_invalid_parameters_raise_value_error(self) -> None:
        with self.assertRaises(ValueError):
            PacejkaTireParams(mu_peak=0.0)
        with self.assertRaises(ValueError):
            self.nl_model.simulate_step(vx_mps=0.05)


if __name__ == "__main__":
    unittest.main()

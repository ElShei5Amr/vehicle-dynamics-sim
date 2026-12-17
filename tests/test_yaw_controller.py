"""Unit tests for discrete PID yaw-rate controller and torque allocation."""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src")))
from bicycle_model import BicycleModel, VehicleParams  # noqa: E402
from yaw_controller import (  # noqa: E402
    DiscreteYawPIDController,
    PIDGains,
    allocate_differential_braking,
    reference_yaw_rate,
    simulate_closed_loop_step_steer,
)


class TestYawController(unittest.TestCase):
    def setUp(self) -> None:
        self.params = VehicleParams()
        self.gains = PIDGains(kp=350.0, ki=1800.0, kd=15.0, max_brake_force_n=600.0)

    def test_reference_yaw_rate_clamps_to_friction_limit(self) -> None:
        vx = 18.0
        mu = 0.45
        r_ref = reference_yaw_rate(self.params, vx_mps=vx, steer_rad=math.radians(20.0), mu_tire=mu)
        r_limit = (mu * 9.80665) / vx
        self.assertAlmostEqual(r_ref, r_limit, places=6)

        r_neg = reference_yaw_rate(self.params, vx_mps=vx, steer_rad=math.radians(-20.0), mu_tire=mu)
        self.assertAlmostEqual(r_neg, -r_limit, places=6)

    def test_differential_braking_allocator_splits_left_right_and_saturates(self) -> None:
        f_l, f_r, mz = allocate_differential_braking(270.0, track_width_m=1.08, max_brake_force_n=600.0)
        self.assertAlmostEqual(f_l, 500.0, places=6)
        self.assertEqual(f_r, 0.0)
        self.assertAlmostEqual(mz, 270.0, places=6)

        f_l2, f_r2, mz2 = allocate_differential_braking(-500.0, track_width_m=1.08, max_brake_force_n=600.0)
        self.assertEqual(f_l2, 0.0)
        self.assertAlmostEqual(f_r2, 600.0, places=6)
        self.assertAlmostEqual(mz2, -324.0, places=6)

    def test_anti_windup_recovers_promptly_after_saturation(self) -> None:
        ctrl = DiscreteYawPIDController(self.gains, self.params.track_width_m)
        # Drive controller into positive saturation for 0.5 s
        for _ in range(100):
            ctrl.step(ref_yaw_rate_rps=2.0, meas_yaw_rate_rps=0.0, dt_s=0.005)
        # Flip error negative; anti-windup should allow reversal promptly
        f_l = 1.0
        f_r = 0.0
        for _ in range(40):
            f_l, f_r, _ = ctrl.step(ref_yaw_rate_rps=0.0, meas_yaw_rate_rps=0.5, dt_s=0.005)
        self.assertEqual(f_l, 0.0)
        self.assertGreater(f_r, 0.0)

    def test_closed_loop_rejects_yaw_disturbance_better_than_open_loop(self) -> None:
        vx = 15.0
        steer = math.radians(4.0)
        disturbance = -90.0  # Unmodeled crosswind/asymmetric drag yaw torque [N*m]

        r_target = reference_yaw_rate(self.params, vx, steer, mu_tire=1.0)
        open_loop = BicycleModel(self.params).simulate_step(
            vx_mps=vx,
            steer_rad=steer,
            diff_brake_force_n=disturbance / (0.5 * self.params.track_width_m),
            duration_s=2.0,
        )
        closed_loop = simulate_closed_loop_step_steer(
            self.params, self.gains, vx_mps=vx, steer_rad=steer, duration_s=2.0, mz_disturbance_nm=disturbance
        )

        open_err = abs(r_target - open_loop[-1].yaw_rate_rps)
        closed_err = abs(r_target - closed_loop[-1].yaw_rate_rps)
        self.assertLess(closed_err, 0.01)
        self.assertLess(closed_err, 0.1 * open_err)

    def test_zero_input_remains_at_equilibrium(self) -> None:
        trace = simulate_closed_loop_step_steer(
            self.params, self.gains, vx_mps=15.0, steer_rad=0.0, duration_s=1.0
        )
        last = trace[-1]
        self.assertAlmostEqual(last.yaw_rate_rps, 0.0, places=9)
        self.assertAlmostEqual(last.left_brake_force_n, 0.0, places=9)
        self.assertAlmostEqual(last.right_brake_force_n, 0.0, places=9)

    def test_invalid_inputs_raise_value_error(self) -> None:
        with self.assertRaises(ValueError):
            PIDGains(kp=-1.0)
        with self.assertRaises(ValueError):
            reference_yaw_rate(self.params, vx_mps=0.05, steer_rad=0.1)


if __name__ == "__main__":
    unittest.main()

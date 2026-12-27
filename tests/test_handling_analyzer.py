"""Unit tests for handling regime analysis, constant-radius sweep, and step metrics."""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src")))
from bicycle_model import VehicleParams  # noqa: E402
from tire_model import NonlinearBicycleModel  # noqa: E402
from handling_analyzer import (  # noqa: E402
    analyze_handling,
    compute_step_response_metrics,
    constant_radius_steer_sweep,
    estimate_understeer_gradient_from_sweep,
)
from yaw_controller import PIDGains, reference_yaw_rate, simulate_closed_loop_step_steer  # noqa: E402


class TestHandlingAnalyzer(unittest.TestCase):
    def test_understeer_characteristic_speed_halves_kinematic_yaw_gain(self) -> None:
        understeer_params = VehicleParams(lf_m=0.52, lr_m=0.58, cf_n_rad=12000.0, cr_n_rad=17500.0)
        summary = analyze_handling(understeer_params)
        self.assertEqual(summary.regime, "understeer")
        self.assertGreater(summary.static_margin, 0.0)
        self.assertIsNotNone(summary.characteristic_speed_mps)
        self.assertIsNone(summary.critical_speed_mps)

        v_ch = summary.characteristic_speed_mps
        assert v_ch is not None
        actual_gain = understeer_params.steady_state_yaw_gain(v_ch)
        kinematic_gain = v_ch / understeer_params.wheelbase_m
        self.assertAlmostEqual(actual_gain, 0.5 * kinematic_gain, places=6)

    def test_oversteer_and_neutral_regimes(self) -> None:
        oversteer_params = VehicleParams(lf_m=0.50, lr_m=0.60, cf_n_rad=18000.0, cr_n_rad=11000.0)
        summary = analyze_handling(oversteer_params)
        self.assertEqual(summary.regime, "oversteer")
        self.assertLess(summary.static_margin, 0.0)
        self.assertIsNone(summary.characteristic_speed_mps)
        self.assertIsNotNone(summary.critical_speed_mps)

        neutral_params = VehicleParams(lf_m=0.55, lr_m=0.55, cf_n_rad=15000.0, cr_n_rad=15000.0)
        neutral = analyze_handling(neutral_params)
        self.assertEqual(neutral.regime, "neutral")
        self.assertAlmostEqual(neutral.static_margin, 0.0, places=9)
        self.assertIsNone(neutral.characteristic_speed_mps)
        self.assertIsNone(neutral.critical_speed_mps)

    def test_constant_radius_sweep_recovers_analytical_understeer_gradient(self) -> None:
        params = VehicleParams(lf_m=0.52, lr_m=0.58, cf_n_rad=12000.0, cr_n_rad=17500.0)
        speeds = [8.0, 10.0, 12.0, 14.0, 16.0, 18.0]
        points = constant_radius_steer_sweep(params, radius_m=25.0, vx_samples_mps=speeds)
        kus_est = estimate_understeer_gradient_from_sweep(points)
        self.assertAlmostEqual(kus_est, params.understeer_gradient(), places=7)

    def test_sweep_with_nonlinear_tires_agrees_only_at_low_lateral_acceleration(self) -> None:
        params = VehicleParams()
        model = NonlinearBicycleModel(params)
        fzf, fzr = model.axle_static_loads()
        equal = VehicleParams(
            cf_n_rad=2.0 * model.front_tire.small_angle_stiffness(0.5 * fzf),
            cr_n_rad=2.0 * model.rear_tire.small_angle_stiffness(0.5 * fzr),
        )
        gentle = constant_radius_steer_sweep(equal, 60.0, [2.0, 4.0, 6.0], model=NonlinearBicycleModel(equal))
        self.assertAlmostEqual(
            estimate_understeer_gradient_from_sweep(gentle), equal.understeer_gradient(), delta=2e-4
        )
        with self.assertRaises(ValueError):    # 2 g is more than these tires can give
            constant_radius_steer_sweep(equal, 11.0, [15.0], model=NonlinearBicycleModel(equal))

    def test_first_order_step_response_metrics_match_theory(self) -> None:
        tau = 0.25
        times = [k * 0.005 for k in range(601)]
        vals = [1.0 - math.exp(-t / tau) for t in times]
        metrics = compute_step_response_metrics(times, vals, target_value=1.0)
        expected_rise = tau * math.log(9.0)
        expected_settling = -tau * math.log(0.02)
        self.assertAlmostEqual(metrics.overshoot_pct, 0.0, places=6)
        assert metrics.rise_time_10_90_s is not None
        assert metrics.settling_time_2pct_s is not None
        self.assertAlmostEqual(metrics.rise_time_10_90_s, expected_rise, delta=0.01)
        self.assertAlmostEqual(metrics.settling_time_2pct_s, expected_settling, delta=0.01)

    def test_closed_loop_step_response_metrics_are_well_behaved(self) -> None:
        params = VehicleParams()
        gains = PIDGains(kp=300.0, ki=1800.0, kd=50.0)
        vx = 15.0
        steer = math.radians(1.5)  # about 0.66 g: more than that is beyond what these tires can give
        r_ref = reference_yaw_rate(params, vx, steer)
        trace = simulate_closed_loop_step_steer(params, gains, vx_mps=vx, steer_rad=steer, duration_s=2.5)

        times = [s.t_s for s in trace]
        yaw_rates = [s.yaw_rate_rps for s in trace]
        metrics = compute_step_response_metrics(times, yaw_rates, target_value=r_ref)

        self.assertLess(abs(metrics.steady_state_error), 0.005)
        self.assertIsNotNone(metrics.rise_time_10_90_s)
        self.assertIsNotNone(metrics.settling_time_2pct_s)
        assert metrics.rise_time_10_90_s is not None
        assert metrics.settling_time_2pct_s is not None
        self.assertLess(metrics.rise_time_10_90_s, 0.2)
        self.assertLess(metrics.settling_time_2pct_s, 1.8)
        self.assertLess(metrics.overshoot_pct, 45.0)


if __name__ == "__main__":
    unittest.main()

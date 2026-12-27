"""End-to-end benchmark: PID torque vectoring, nonlinear friction-circle braking, and handling sweep."""

from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src")))
from bicycle_model import BicycleModel, VehicleParams  # noqa: E402
from handling_analyzer import (  # noqa: E402
    analyze_handling,
    compute_step_response_metrics,
    constant_radius_steer_sweep,
    estimate_understeer_gradient_from_sweep,
)
from tire_model import NonlinearBicycleModel, PacejkaTireParams  # noqa: E402
from yaw_controller import PIDGains, reference_yaw_rate, simulate_closed_loop_step_steer  # noqa: E402


def run_benchmark() -> None:
    kart = VehicleParams()
    understeer_car = VehicleParams(
        mass_kg=1280.0,
        iz_kg_m2=1950.0,
        lf_m=1.12,
        lr_m=1.58,
        cf_n_rad=62000.0,
        cr_n_rad=88000.0,
        track_width_m=1.56,
    )

    print("=== 1. Analytical Handling Regimes ===")
    for label, p in [("Go-Kart (default)", kart), ("Balanced Sedan", understeer_car)]:
        summary = analyze_handling(p)
        v_limit = (
            f"V_ch={summary.characteristic_speed_mps:.2f} m/s"
            if summary.characteristic_speed_mps is not None
            else f"V_crit={summary.critical_speed_mps:.2f} m/s"
            if summary.critical_speed_mps is not None
            else "N/A"
        )
        print(
            f"  {label:18s}: regime={summary.regime:10s} | "
            f"K_us={summary.understeer_gradient_deg_per_g:+.3f} deg/g | "
            f"SM={summary.static_margin:+.4f} | {v_limit}"
        )

    print("\n=== 2. Constant-Radius (R=35 m) Understeer Sweep (Sedan) ===")
    speeds = [8.0, 10.0, 12.0, 14.0, 16.0]  # up to 0.75 g: linear tyres mean nothing near the grip limit
    sweep = constant_radius_steer_sweep(understeer_car, radius_m=35.0, vx_samples_mps=speeds)
    for pt in sweep:
        print(
            f"  vx={pt.vx_mps:4.1f} m/s | ay={pt.ay_mps2:5.2f} m/s^2 | "
            f"steer={pt.steer_deg:5.2f} deg | beta={pt.beta_deg:+5.2f} deg"
        )
    kus_est = estimate_understeer_gradient_from_sweep(sweep)
    print(
        f"  Estimated K_us={math.degrees(kus_est * 9.80665):+.3f} deg/g "
        f"(analytical={math.degrees(understeer_car.understeer_gradient() * 9.80665):+.3f} deg/g)"
    )

    print("\n=== 3. Closed-Loop PID Yaw Control vs. Open-Loop Under -40 N*m Disturbance ===")
    vx = 15.0
    steer = math.radians(1.0)  # about 0.44 g, inside what the tyres can give
    disturbance = -40.0  # small enough to cancel without braking past a tyre's grip
    gains = PIDGains(kp=300.0, ki=1800.0, kd=50.0)
    r_ref = reference_yaw_rate(kart, vx, steer)

    ol = BicycleModel(kart).simulate_step(
        vx_mps=vx,
        steer_rad=steer,
        diff_brake_force_n=disturbance / (0.5 * kart.track_width_m),
        duration_s=2.5,
    )
    cl = simulate_closed_loop_step_steer(
        kart, gains, vx_mps=vx, steer_rad=steer, duration_s=2.5, mz_disturbance_nm=disturbance
    )
    metrics = compute_step_response_metrics([s.t_s for s in cl], [s.yaw_rate_rps for s in cl], r_ref)
    print(f"  Target yaw rate:     {math.degrees(r_ref):.2f} deg/s")
    print(
        f"  Open-loop final r:   {math.degrees(ol[-1].yaw_rate_rps):.2f} deg/s "
        f"(err={math.degrees(r_ref - ol[-1].yaw_rate_rps):+.2f} deg/s)"
    )
    print(
        f"  Closed-loop final r: {math.degrees(cl[-1].yaw_rate_rps):.2f} deg/s "
        f"(err={math.degrees(metrics.steady_state_error):+.3f} deg/s, "
        f"Ts={metrics.settling_time_2pct_s:.3f} s, OS={metrics.overshoot_pct:.1f}%)"
    )

    print("\n=== 4. Nonlinear Pacejka Friction-Circle Differential Braking ===")
    tire = PacejkaTireParams()
    nl = NonlinearBicycleModel(kart, tire, tire)
    pure_steer = nl.simulate_step(vx_mps=15.0, steer_rad=math.radians(1.0), duration_s=1.5)
    with_brake = nl.simulate_step(
        vx_mps=15.0, steer_rad=math.radians(1.0), left_rear_brake_n=120.0, duration_s=1.5
    )
    print(
        f"  1.0 deg steer only:           r={math.degrees(pure_steer[-1].yaw_rate_rps):.2f} deg/s | "
        f"ay={pure_steer[-1].ay_mps2:.2f} m/s^2"
    )
    print(
        f"  1.0 deg steer + 120 N L-rear: r={math.degrees(with_brake[-1].yaw_rate_rps):.2f} deg/s | "
        f"ay={with_brake[-1].ay_mps2:.2f} m/s^2"
    )


if __name__ == "__main__":
    run_benchmark()

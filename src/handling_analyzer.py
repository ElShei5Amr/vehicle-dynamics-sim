"""Steady-state understeer gradient, handling regime, and step-response analyzer."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Union

from bicycle_model import BicycleModel, VehicleParams
from tire_model import NonlinearBicycleModel

GRAVITY_MPS2 = 9.80665


@dataclass(frozen=True)
class HandlingSummary:
    """Analytical steady-state handling metrics for a 2-DOF vehicle."""

    understeer_gradient_rad_per_mps2: float
    understeer_gradient_deg_per_g: float
    static_margin: float
    regime: str
    characteristic_speed_mps: Optional[float]
    critical_speed_mps: Optional[float]


@dataclass(frozen=True)
class SweepPoint:
    """Single speed point in a constant-radius steady-state cornering sweep."""

    vx_mps: float
    ay_mps2: float
    steer_deg: float
    beta_deg: float


@dataclass(frozen=True)
class StepResponseMetrics:
    """Time-domain step-response quality metrics."""

    steady_state_value: float
    steady_state_error: float
    rise_time_10_90_s: Optional[float]
    settling_time_2pct_s: Optional[float]
    overshoot_pct: float
    peak_value: float
    peak_time_s: float


def analyze_handling(params: VehicleParams, neutral_tol: float = 1e-6) -> HandlingSummary:
    """Compute SAE understeer gradient, static margin, and characteristic/critical speed."""
    l = params.wheelbase_m
    kus = params.understeer_gradient()
    kus_deg_per_g = math.degrees(kus * GRAVITY_MPS2)

    static_margin = (params.lr_m * params.cr_n_rad - params.lf_m * params.cf_n_rad) / (
        l * (params.cf_n_rad + params.cr_n_rad)
    )

    if kus > neutral_tol:
        regime = "understeer"
        v_char: Optional[float] = math.sqrt(l / kus)
        v_crit: Optional[float] = None
    elif kus < -neutral_tol:
        regime = "oversteer"
        v_char = None
        v_crit = math.sqrt(-l / kus)
    else:
        regime = "neutral"
        v_char = None
        v_crit = None

    return HandlingSummary(
        understeer_gradient_rad_per_mps2=kus,
        understeer_gradient_deg_per_g=kus_deg_per_g,
        static_margin=static_margin,
        regime=regime,
        characteristic_speed_mps=v_char,
        critical_speed_mps=v_crit,
    )


def constant_radius_steer_sweep(
    params: VehicleParams,
    radius_m: float,
    vx_samples_mps: Sequence[float],
    duration_s: float = 3.0,
    dt_s: float = 0.005,
    model: Optional[Union[BicycleModel, NonlinearBicycleModel]] = None,
) -> List[SweepPoint]:
    """Find, by simulation, the steer angle that holds the radius at each speed.

    The steer angle comes only from repeated simulations, never from the analytical yaw gain, so
    comparing the result with the analytical understeer gradient is a real test of both.
    """
    if radius_m <= 1.0:
        raise ValueError("Corner radius_m must be greater than 1.0 m.")
    if not vx_samples_mps:
        raise ValueError("vx_samples_mps must not be empty.")

    model = model or BicycleModel(params)
    points: List[SweepPoint] = []

    for vx in vx_samples_mps:
        if vx <= 0.5:
            raise ValueError("All speeds in vx_samples_mps must be > 0.5 m/s.")
        r_target = vx / radius_m
        delta_cmd = params.wheelbase_m / radius_m      # first guess: a car with no tyre slip
        for _ in range(60):
            last = model.simulate_step(vx_mps=vx, steer_rad=delta_cmd, duration_s=duration_s, dt_s=dt_s)[-1]
            if abs(last.yaw_rate_rps - r_target) < 1e-9 * r_target:
                break
            if last.yaw_rate_rps <= 0.0 or abs(delta_cmd) > 1.0:
                break
            delta_cmd *= r_target / last.yaw_rate_rps
        if abs(last.yaw_rate_rps - r_target) > 1e-3 * r_target:
            raise ValueError(f"No steer angle holds a {radius_m:g} m radius at vx={vx:.2f} m/s.")

        points.append(
            SweepPoint(
                vx_mps=vx,
                ay_mps2=last.ay_mps2,
                steer_deg=math.degrees(delta_cmd),
                beta_deg=math.degrees(last.beta_rad),
            )
        )

    return points


def estimate_understeer_gradient_from_sweep(points: Sequence[SweepPoint]) -> float:
    """Estimate understeer gradient K_us [rad / (m/s^2)] via least-squares fit of delta vs ay."""
    if len(points) < 2:
        raise ValueError("At least 2 sweep points are required to fit understeer gradient.")

    xs = [p.ay_mps2 for p in points]
    ys = [math.radians(p.steer_deg) for p in points]
    x_mean = sum(xs) / len(xs)
    y_mean = sum(ys) / len(ys)

    denom = sum((x - x_mean) ** 2 for x in xs)
    if denom <= 1e-12:
        raise ValueError("Sweep lateral accelerations must vary to estimate slope.")
    num = sum((x - x_mean) * (y - y_mean) for x, y in zip(xs, ys))
    return num / denom


def compute_step_response_metrics(
    times_s: Sequence[float],
    values: Sequence[float],
    target_value: float,
    settling_band_frac: float = 0.02,
) -> StepResponseMetrics:
    """Compute rise time (10%-90%), peak overshoot, and 2% settling time for a step trace."""
    if len(times_s) != len(values) or len(times_s) < 2:
        raise ValueError("times_s and values must have identical lengths >= 2.")
    if target_value == 0.0:
        raise ValueError("target_value must be non-zero for step-response metrics.")

    sign = 1.0 if target_value > 0.0 else -1.0
    signed_vals = [sign * v for v in values]
    signed_target = abs(target_value)
    ss_signed = signed_vals[-1]

    # Peak & overshoot relative to target
    peak_idx = max(range(len(signed_vals)), key=lambda i: signed_vals[i])
    peak_signed = signed_vals[peak_idx]
    peak_time = times_s[peak_idx]
    overshoot_pct = max(0.0, ((peak_signed - signed_target) / signed_target) * 100.0)

    # 10%-90% rise time
    t_10: Optional[float] = None
    t_90: Optional[float] = None
    for t, v in zip(times_s, signed_vals):
        if t_10 is None and v >= 0.1 * signed_target:
            t_10 = t
        if t_90 is None and v >= 0.9 * signed_target:
            t_90 = t
            break
    rise_time = (t_90 - t_10) if (t_10 is not None and t_90 is not None) else None

    # Settling time: earliest time after which signal stays within +-2% of target
    tol = settling_band_frac * signed_target
    settling_time: Optional[float] = None
    for i in range(len(signed_vals) - 1, -1, -1):
        if abs(signed_vals[i] - signed_target) > tol:
            settling_time = times_s[i + 1] if i + 1 < len(times_s) else None
            break
    else:
        settling_time = times_s[0]

    return StepResponseMetrics(
        steady_state_value=sign * ss_signed,
        steady_state_error=target_value - (sign * ss_signed),
        rise_time_10_90_s=rise_time,
        settling_time_2pct_s=settling_time,
        overshoot_pct=overshoot_pct,
        peak_value=sign * peak_signed,
        peak_time_s=peak_time,
    )

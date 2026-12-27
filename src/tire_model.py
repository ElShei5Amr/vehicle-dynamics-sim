"""Nonlinear Pacejka Magic-Formula tire model with load sensitivity and friction circle.

Assumes no left-right or front-rear load transfer, and holds forward speed constant.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Tuple

from bicycle_model import BicycleState, VehicleParams

GRAVITY_MPS2 = 9.80665


@dataclass(frozen=True)
class PacejkaTireParams:
    """Simplified Magic-Formula lateral tire parameters."""

    b_stiffness: float = 10.5       # Stiffness factor B [1/rad]
    c_shape: float = 1.45           # Shape factor C [-]
    mu_peak: float = 1.15           # Nominal peak friction coefficient [-]
    load_sensitivity: float = 0.08  # Mu drop per unit normalized Fz overload [-]
    nominal_fz_n: float = 400.0     # Reference vertical load per wheel [N]

    def __post_init__(self) -> None:
        if self.b_stiffness <= 0.0 or self.c_shape <= 0.0:
            raise ValueError("Magic-Formula B and C factors must be positive.")
        if self.mu_peak <= 0.0:
            raise ValueError("mu_peak must be positive.")
        if self.load_sensitivity < 0.0:
            raise ValueError("load_sensitivity must be non-negative.")
        if self.nominal_fz_n <= 0.0:
            raise ValueError("nominal_fz_n must be positive.")

    def effective_mu(self, fz_n: float) -> float:
        """Compute load-sensitive peak friction coefficient at vertical load fz_n."""
        if fz_n <= 0.0:
            return 0.0
        norm_delta = (fz_n - self.nominal_fz_n) / self.nominal_fz_n
        mu_eff = self.mu_peak * (1.0 - self.load_sensitivity * norm_delta)
        return max(0.2 * self.mu_peak, mu_eff)

    def small_angle_stiffness(self, fz_n: float) -> float:
        """Effective linear cornering stiffness C_alpha = B * C * D [N/rad]."""
        if fz_n <= 0.0:
            return 0.0
        d_peak = self.effective_mu(fz_n) * fz_n
        return self.b_stiffness * self.c_shape * d_peak

    def pure_lateral_force_n(self, alpha_rad: float, fz_n: float) -> float:
        """Pure-slip lateral tire force [N] for slip angle alpha_rad."""
        if fz_n <= 0.0:
            return 0.0
        d_peak = self.effective_mu(fz_n) * fz_n
        return d_peak * math.sin(self.c_shape * math.atan(self.b_stiffness * alpha_rad))

    def combined_lateral_force_n(
        self, alpha_rad: float, fx_n: float, fz_n: float
    ) -> float:
        """Friction-ellipse coupled lateral force [N] under longitudinal force fx_n."""
        if fz_n <= 0.0:
            return 0.0
        f_max = self.effective_mu(fz_n) * fz_n
        if f_max <= 0.0:
            return 0.0
        fx_ratio = min(1.0, abs(fx_n) / f_max)
        lat_scale = math.sqrt(max(0.0, 1.0 - fx_ratio * fx_ratio))
        return self.pure_lateral_force_n(alpha_rad, fz_n) * lat_scale


class NonlinearBicycleModel:
    """2-DOF RK4 bicycle simulator with Magic-Formula tires & friction-circle braking."""

    def __init__(
        self,
        params: VehicleParams,
        front_tire: PacejkaTireParams | None = None,
        rear_tire: PacejkaTireParams | None = None,
    ) -> None:
        self.p = params
        self.front_tire = front_tire or PacejkaTireParams()
        self.rear_tire = rear_tire or PacejkaTireParams()

    def axle_static_loads(self) -> Tuple[float, float]:
        """Return static (front_axle_fz_n, rear_axle_fz_n)."""
        l = self.p.wheelbase_m
        total_weight = self.p.mass_kg * GRAVITY_MPS2
        fzf = total_weight * (self.p.lr_m / l)
        fzr = total_weight * (self.p.lf_m / l)
        return fzf, fzr

    def derivatives(
        self,
        beta: float,
        r: float,
        vx: float,
        steer_rad: float,
        left_rear_brake_n: float = 0.0,
        right_rear_brake_n: float = 0.0,
    ) -> Tuple[float, float, float]:
        """Return (d_beta/dt, d_r/dt, ay_mps2) with nonlinear combined-slip rear tires."""
        vx_safe = max(1.0, vx)
        alpha_f = steer_rad - beta - (self.p.lf_m * r) / vx_safe
        alpha_r = -beta + (self.p.lr_m * r) / vx_safe

        fzf_axle, fzr_axle = self.axle_static_loads()
        fz_fl = 0.5 * fzf_axle
        fz_rl = 0.5 * fzr_axle

        fyf = 2.0 * self.front_tire.pure_lateral_force_n(alpha_f, fz_fl)
        fyr_left = self.rear_tire.combined_lateral_force_n(
            alpha_r, -max(0.0, left_rear_brake_n), fz_rl
        )
        fyr_right = self.rear_tire.combined_lateral_force_n(
            alpha_r, -max(0.0, right_rear_brake_n), fz_rl
        )
        fyr = fyr_left + fyr_right

        mz_brake = (max(0.0, left_rear_brake_n) - max(0.0, right_rear_brake_n)) * (
            0.5 * self.p.track_width_m
        )
        dbeta_dt = ((fyf + fyr) / (self.p.mass_kg * vx_safe)) - r
        dr_dt = (self.p.lf_m * fyf - self.p.lr_m * fyr + mz_brake) / self.p.iz_kg_m2
        ay_mps2 = (fyf + fyr) / self.p.mass_kg
        return dbeta_dt, dr_dt, ay_mps2

    def simulate_step(
        self,
        vx_mps: float,
        steer_rad: float = 0.0,
        left_rear_brake_n: float = 0.0,
        right_rear_brake_n: float = 0.0,
        duration_s: float = 2.0,
        dt_s: float = 0.005,
    ) -> List[BicycleState]:
        """Simulate constant-speed nonlinear vehicle response via RK4."""
        if vx_mps <= 0.1:
            raise ValueError("Forward speed vx_mps must be greater than 0.1 m/s.")
        if duration_s <= 0.0 or dt_s <= 0.0:
            raise ValueError("duration_s and dt_s must be positive.")

        steps = max(1, int(round(duration_s / dt_s)))
        beta = 0.0
        r = 0.0
        out: List[BicycleState] = []

        for k in range(steps + 1):
            t = k * dt_s
            _, _, ay = self.derivatives(
                beta, r, vx_mps, steer_rad, left_rear_brake_n, right_rear_brake_n
            )
            out.append(BicycleState(t_s=t, beta_rad=beta, yaw_rate_rps=r, ay_mps2=ay))
            if k == steps:
                break

            k1_b, k1_r, _ = self.derivatives(
                beta, r, vx_mps, steer_rad, left_rear_brake_n, right_rear_brake_n
            )
            k2_b, k2_r, _ = self.derivatives(
                beta + 0.5 * dt_s * k1_b,
                r + 0.5 * dt_s * k1_r,
                vx_mps,
                steer_rad,
                left_rear_brake_n,
                right_rear_brake_n,
            )
            k3_b, k3_r, _ = self.derivatives(
                beta + 0.5 * dt_s * k2_b,
                r + 0.5 * dt_s * k2_r,
                vx_mps,
                steer_rad,
                left_rear_brake_n,
                right_rear_brake_n,
            )
            k4_b, k4_r, _ = self.derivatives(
                beta + dt_s * k3_b,
                r + dt_s * k3_r,
                vx_mps,
                steer_rad,
                left_rear_brake_n,
                right_rear_brake_n,
            )
            beta += (dt_s / 6.0) * (k1_b + 2.0 * k2_b + 2.0 * k3_b + k4_b)
            r += (dt_s / 6.0) * (k1_r + 2.0 * k2_r + 2.0 * k3_r + k4_r)

        return out

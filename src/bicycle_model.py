"""2-DOF linear bicycle vehicle dynamics model with external yaw moment.

Tyre force grows in proportion to slip angle without limit, so results are only meaningful at low
lateral acceleration (roughly below 0.4 g). Use NonlinearBicycleModel in tire_model.py above that.
Forward speed is held constant: braking turns the kart but does not slow it down.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Tuple
import math


@dataclass(frozen=True)
class VehicleParams:
    """Physical parameters for a 2-DOF bicycle model."""

    mass_kg: float = 165.0        # Kart + driver mass [kg]
    iz_kg_m2: float = 28.0        # Yaw moment of inertia [kg*m^2]
    lf_m: float = 0.62            # CG to front axle [m]
    lr_m: float = 0.48            # CG to rear axle [m]
    cf_n_rad: float = 14000.0     # Front axle cornering stiffness [N/rad]
    cr_n_rad: float = 15500.0     # Rear axle cornering stiffness [N/rad]
    track_width_m: float = 1.08   # Rear track width [m]

    @property
    def wheelbase_m(self) -> float:
        return self.lf_m + self.lr_m

    def understeer_gradient(self) -> float:
        """Compute SAE-style understeer gradient K_us [rad / (m/s^2)]."""
        l = self.wheelbase_m
        wf = self.mass_kg * (self.lr_m / l)
        wr = self.mass_kg * (self.lf_m / l)
        return (wf / self.cf_n_rad) - (wr / self.cr_n_rad)

    def steady_state_yaw_gain(self, vx_mps: float) -> float:
        """Analytical steady-state yaw rate gain r / delta [1/s] at forward speed vx."""
        if vx_mps <= 0.1:
            raise ValueError("Forward speed vx_mps must be positive.")
        l = self.wheelbase_m
        kus = self.understeer_gradient()
        return vx_mps / (l + kus * vx_mps ** 2)


@dataclass(frozen=True)
class BicycleState:
    """Lateral-yaw state vector at a single instant."""

    t_s: float
    beta_rad: float
    yaw_rate_rps: float
    ay_mps2: float


class BicycleModel:
    """RK4 state-space simulator for 2-DOF lateral/yaw dynamics with differential braking."""

    def __init__(self, params: VehicleParams) -> None:
        self.p = params

    def derivatives(
        self, beta: float, r: float, vx: float, steer_rad: float, mz_ext_nm: float = 0.0
    ) -> Tuple[float, float, float]:
        """Return (d_beta/dt, d_r/dt, ay_mps2) for current state and inputs."""
        vx_safe = max(1.0, vx)
        alpha_f = steer_rad - beta - (self.p.lf_m * r) / vx_safe
        alpha_r = -beta + (self.p.lr_m * r) / vx_safe

        fyf = self.p.cf_n_rad * alpha_f
        fyr = self.p.cr_n_rad * alpha_r

        dbeta_dt = ((fyf + fyr) / (self.p.mass_kg * vx_safe)) - r
        dr_dt = (self.p.lf_m * fyf - self.p.lr_m * fyr + mz_ext_nm) / self.p.iz_kg_m2
        ay_mps2 = (fyf + fyr) / self.p.mass_kg
        return dbeta_dt, dr_dt, ay_mps2

    def simulate_step(
        self,
        vx_mps: float,
        steer_rad: float = 0.0,
        diff_brake_force_n: float = 0.0,
        duration_s: float = 2.0,
        dt_s: float = 0.005,
    ) -> List[BicycleState]:
        """Simulate constant-speed response using 4th-order Runge-Kutta."""
        mz_ext = diff_brake_force_n * (self.p.track_width_m * 0.5)
        steps = max(1, int(round(duration_s / dt_s)))
        beta = 0.0
        r = 0.0
        out: List[BicycleState] = []

        for k in range(steps + 1):
            t = k * dt_s
            _, _, ay = self.derivatives(beta, r, vx_mps, steer_rad, mz_ext)
            out.append(BicycleState(t_s=t, beta_rad=beta, yaw_rate_rps=r, ay_mps2=ay))
            if k == steps:
                break

            k1_b, k1_r, _ = self.derivatives(beta, r, vx_mps, steer_rad, mz_ext)
            k2_b, k2_r, _ = self.derivatives(
                beta + 0.5 * dt_s * k1_b, r + 0.5 * dt_s * k1_r, vx_mps, steer_rad, mz_ext
            )
            k3_b, k3_r, _ = self.derivatives(
                beta + 0.5 * dt_s * k2_b, r + 0.5 * dt_s * k2_r, vx_mps, steer_rad, mz_ext
            )
            k4_b, k4_r, _ = self.derivatives(
                beta + dt_s * k3_b, r + dt_s * k3_r, vx_mps, steer_rad, mz_ext
            )
            beta += (dt_s / 6.0) * (k1_b + 2.0 * k2_b + 2.0 * k3_b + k4_b)
            r += (dt_s / 6.0) * (k1_r + 2.0 * k2_r + 2.0 * k3_r + k4_r)

        return out

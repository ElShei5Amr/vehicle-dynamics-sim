"""Discrete PID yaw-rate controller and differential-braking torque allocator."""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Tuple

from bicycle_model import BicycleModel, VehicleParams

GRAVITY_MPS2 = 9.80665


@dataclass(frozen=True)
class PIDGains:
    """Discrete PID controller gains and limits for yaw-moment control [N*m]."""

    kp: float = 350.0
    ki: float = 1800.0
    kd: float = 15.0
    d_filter_tau_s: float = 0.02
    max_brake_force_n: float = 200.0  # straight line only: Pacejka kart spins above ~250 N there, and at far less in a turn
    anti_windup_gain: float = 6.0

    def __post_init__(self) -> None:
        if self.kp < 0.0 or self.ki < 0.0 or self.kd < 0.0:
            raise ValueError("PID gains kp, ki, kd must be non-negative.")
        if self.d_filter_tau_s < 0.0:
            raise ValueError("Derivative filter time constant must be non-negative.")
        if self.max_brake_force_n <= 0.0:
            raise ValueError("max_brake_force_n must be positive.")
        if self.anti_windup_gain < 0.0:
            raise ValueError("anti_windup_gain must be non-negative.")


@dataclass(frozen=True)
class ClosedLoopState:
    """Closed-loop vehicle + yaw-controller telemetry sample."""

    t_s: float
    beta_rad: float
    yaw_rate_rps: float
    ref_yaw_rate_rps: float
    ay_mps2: float
    left_brake_force_n: float
    right_brake_force_n: float
    mz_cmd_nm: float


def reference_yaw_rate(
    params: VehicleParams,
    vx_mps: float,
    steer_rad: float,
    mu_tire: float = 1.0,
) -> float:
    """Compute friction-bounded steady-state target yaw rate [rad/s]."""
    if vx_mps <= 0.1:
        raise ValueError("Forward speed vx_mps must be greater than 0.1 m/s.")
    if mu_tire <= 0.0:
        raise ValueError("Tire-road friction mu_tire must be positive.")

    r_kinematic = params.steady_state_yaw_gain(vx_mps) * steer_rad
    r_max = (mu_tire * GRAVITY_MPS2) / vx_mps
    return max(-r_max, min(r_max, r_kinematic))


def allocate_differential_braking(
    mz_cmd_nm: float,
    track_width_m: float,
    max_brake_force_n: float,
) -> Tuple[float, float, float]:
    """Map yaw moment command Mz [N*m] to (F_left, F_right, Mz_actual).

    Positive Mz produces a left/CCW turn moment by braking the inner-left rear wheel
    (assuming standard ISO Z-up, X-forward, Y-left coordinates).
    """
    if track_width_m <= 0.0:
        raise ValueError("track_width_m must be positive.")
    half_track = 0.5 * track_width_m
    force_req = mz_cmd_nm / half_track

    if force_req >= 0.0:
        f_left = min(force_req, max_brake_force_n)
        f_right = 0.0
    else:
        f_left = 0.0
        f_right = min(-force_req, max_brake_force_n)

    mz_actual = (f_left - f_right) * half_track
    return f_left, f_right, mz_actual


class DiscreteYawPIDController:
    """Discrete-time PID yaw controller with filtered derivative and anti-windup."""

    def __init__(self, gains: PIDGains, track_width_m: float) -> None:
        if track_width_m <= 0.0:
            raise ValueError("track_width_m must be positive.")
        self.gains = gains
        self.track_width_m = track_width_m
        self._integral = 0.0
        self._prev_meas = 0.0
        self._d_filtered = 0.0
        self._initialized = False

    def reset(self) -> None:
        """Reset controller internal integrator and derivative filter states."""
        self._integral = 0.0
        self._prev_meas = 0.0
        self._d_filtered = 0.0
        self._initialized = False

    @property
    def max_yaw_moment_nm(self) -> float:
        return self.gains.max_brake_force_n * (0.5 * self.track_width_m)

    def step(
        self, ref_yaw_rate_rps: float, meas_yaw_rate_rps: float, dt_s: float
    ) -> Tuple[float, float, float]:
        """Advance PID by one timestep and return (f_left_n, f_right_n, mz_actual_nm)."""
        if dt_s <= 0.0:
            raise ValueError("dt_s must be positive.")

        error = ref_yaw_rate_rps - meas_yaw_rate_rps

        if not self._initialized:
            self._prev_meas = meas_yaw_rate_rps
            self._initialized = True
            d_meas = 0.0
        else:
            d_meas = (meas_yaw_rate_rps - self._prev_meas) / dt_s
            self._prev_meas = meas_yaw_rate_rps

        tau = self.gains.d_filter_tau_s
        if tau > 0.0:
            alpha = dt_s / (tau + dt_s)
            self._d_filtered += alpha * (d_meas - self._d_filtered)
        else:
            self._d_filtered = d_meas

        p_term = self.gains.kp * error
        d_term = -self.gains.kd * self._d_filtered

        # Candidate integral update; clamp + back-calculate to prevent windup
        i_candidate = self._integral + self.gains.ki * error * dt_s
        mz_unsat = p_term + i_candidate + d_term

        f_left, f_right, mz_sat = allocate_differential_braking(
            mz_unsat, self.track_width_m, self.gains.max_brake_force_n
        )

        # Conditional integration + back-calculation tracking
        saturated_high = mz_unsat > mz_sat and error > 0.0
        saturated_low = mz_unsat < mz_sat and error < 0.0
        if saturated_high or saturated_low:
            i_base = self._integral
        else:
            i_base = i_candidate

        aw_correction = self.gains.anti_windup_gain * (mz_sat - mz_unsat)
        max_mz = self.max_yaw_moment_nm
        self._integral = max(-max_mz, min(max_mz, i_base + aw_correction * dt_s))
        return f_left, f_right, mz_sat


def simulate_closed_loop_step_steer(
    params: VehicleParams,
    gains: PIDGains,
    vx_mps: float,
    steer_rad: float,
    mu_tire: float = 1.0,
    duration_s: float = 2.0,
    dt_s: float = 0.005,
    mz_disturbance_nm: float = 0.0,
) -> List[ClosedLoopState]:
    """Run closed-loop RK4 vehicle simulation with discrete yaw-rate PID control."""
    if duration_s <= 0.0 or dt_s <= 0.0:
        raise ValueError("duration_s and dt_s must be positive.")

    plant = BicycleModel(params)
    ctrl = DiscreteYawPIDController(gains, params.track_width_m)
    r_ref = reference_yaw_rate(params, vx_mps, steer_rad, mu_tire=mu_tire)

    steps = max(1, int(round(duration_s / dt_s)))
    beta = 0.0
    r = 0.0
    trace: List[ClosedLoopState] = []

    for k in range(steps + 1):
        t = k * dt_s
        f_left, f_right, mz_ctrl = ctrl.step(r_ref, r, dt_s)
        mz_total = mz_ctrl + mz_disturbance_nm
        _, _, ay = plant.derivatives(beta, r, vx_mps, steer_rad, mz_total)

        trace.append(
            ClosedLoopState(
                t_s=t,
                beta_rad=beta,
                yaw_rate_rps=r,
                ref_yaw_rate_rps=r_ref,
                ay_mps2=ay,
                left_brake_force_n=f_left,
                right_brake_force_n=f_right,
                mz_cmd_nm=mz_ctrl,
            )
        )
        if k == steps:
            break

        k1_b, k1_r, _ = plant.derivatives(beta, r, vx_mps, steer_rad, mz_total)
        k2_b, k2_r, _ = plant.derivatives(
            beta + 0.5 * dt_s * k1_b, r + 0.5 * dt_s * k1_r, vx_mps, steer_rad, mz_total
        )
        k3_b, k3_r, _ = plant.derivatives(
            beta + 0.5 * dt_s * k2_b, r + 0.5 * dt_s * k2_r, vx_mps, steer_rad, mz_total
        )
        k4_b, k4_r, _ = plant.derivatives(
            beta + dt_s * k3_b, r + dt_s * k3_r, vx_mps, steer_rad, mz_total
        )
        beta += (dt_s / 6.0) * (k1_b + 2.0 * k2_b + 2.0 * k3_b + k4_b)
        r += (dt_s / 6.0) * (k1_r + 2.0 * k2_r + 2.0 * k3_r + k4_r)

    return trace

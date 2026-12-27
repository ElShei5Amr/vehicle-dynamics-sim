# Vehicle Dynamics & Steering-by-Braking Simulator

A pure-Python 2-DOF lateral/yaw vehicle dynamics, Pacejka tire saturation, differential-braking torque-vectoring, and handling-analysis simulator inspired by go-kart steering-by-braking and Formula/motorsport vehicle dynamics engineering.

## Architecture

```mermaid
flowchart LR
    Steer["Steer Angle δ & Speed vx"] --> Ref["reference_yaw_rate (μg/vx Clamped)"]
    Ref --> PID["DiscreteYawPIDController (Filtered D + Anti-Windup)"]
    PID --> Alloc["allocate_differential_braking (F_left, F_right)"]
    Alloc --> Plant["BicycleModel / NonlinearBicycleModel (RK4)"]
    Steer --> Plant
    Plant -->|"Yaw Rate r, Sideslip β, ay"| PID
    Plant --> Analyzer["handling_analyzer (K_us, V_ch/V_crit, Step Metrics)"]
```

## Implemented Modules

- **`src/bicycle_model.py`**: 2-DOF linear lateral/yaw state-space simulator (`BicycleModel`) with RK4 integration, external differential-braking yaw moment ($M_z$), analytical SAE understeer gradient ($K_{us}$), and steady-state yaw-rate gain ($r / \delta$).
- **`src/tire_model.py`**: Simplified Pacejka Magic-Formula lateral tire model (`PacejkaTireParams`) with vertical load sensitivity $\mu(F_z)$, combined-slip friction-ellipse braking coupling, and `NonlinearBicycleModel` simulating per-wheel rear lateral grip loss during differential braking.
- **`src/yaw_controller.py`**: Friction-bounded target yaw-rate generator (`reference_yaw_rate`), differential rear brake allocator (`allocate_differential_braking`), discrete PID yaw-rate controller (`DiscreteYawPIDController`) with derivative-on-measurement filtering and conditional + back-calculation anti-windup, and closed-loop RK4 runner (`simulate_closed_loop_step_steer`).
- **`src/handling_analyzer.py`**: Steady-state handling regime classifier (`analyze_handling` — understeer/neutral/oversteer, static margin, $V_{ch}$ / $V_{crit}$), constant-radius steer sweep (`constant_radius_steer_sweep` + least-squares $K_{us}$ fit), and time-domain step-response analyzer (`compute_step_response_metrics` — 10%–90% rise time, overshoot %, 2% settling time, steady-state error).

## Repository Layout

```text
vehicle-dynamics-sim/
├── src/
│   ├── bicycle_model.py
│   ├── tire_model.py
│   ├── yaw_controller.py
│   └── handling_analyzer.py
├── tests/
│   ├── test_bicycle_model.py
│   ├── test_tire_model.py
│   ├── test_yaw_controller.py
│   └── test_handling_analyzer.py
├── examples/
│   ├── go_kart_step_steer.py
│   └── torque_vectoring_and_handling_benchmark.py
└── README.md
```

## Quick Run & Verification

Zero external dependencies — runs with the Python 3 standard library:

```bash
python -m unittest discover -s tests -v
python examples/go_kart_step_steer.py
python examples/torque_vectoring_and_handling_benchmark.py
```

### Sample Benchmark Results (`torque_vectoring_and_handling_benchmark.py`)

- **Handling Regimes:** Default Go-Kart (`K_us = -0.482 deg/g`, `SM = -0.0382`, `V_crit = 35.82 m/s`) vs. Balanced Sedan (`K_us = +3.398 deg/g`, `SM = +0.1719`, `V_ch = 21.13 m/s`).
- **Constant-Radius ($R = 35\text{ m}$) Sweep:** Least-squares fit recovers `K_us = +3.398 deg/g`, matching analytical `K_us`.
- **PID Disturbance Rejection ($M_{z,\text{dist}} = -90\text{ N}\cdot\text{m}$):** Open-loop yaw error `-18.15 deg/s` reduced to `-0.007 deg/s` (`Ts = 1.390 s`).
- **Unit Test Suite:** `20/20` tests passing across `test_bicycle_model.py`, `test_tire_model.py`, `test_yaw_controller.py`, and `test_handling_analyzer.py`.

---
Author: **Amr Yasser**  
Email: amrosalem.2005@gmail.com | GitHub: https://github.com/ElShei5Amr | Portfolio: https://elshei5amr.github.io/amr-yasser-portfolio/ | LinkedIn: https://www.linkedin.com/in/amr-yasser-mechatronics/

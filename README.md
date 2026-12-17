# Vehicle Dynamics & Steering-by-Braking Simulator

A pure-Python 2-DOF lateral/yaw bicycle model and differential-braking torque-vectoring simulator inspired by go-kart steering-by-braking and Formula/motorsport vehicle dynamics modeling.

## Features (In Progress)
- **2-DOF Linear Bicycle Model (`src/bicycle_model.py`):** Sideslip angle ($\beta$) and yaw rate ($r$) state-space integration via 4th-order Runge-Kutta (RK4), plus external differential-braking yaw moment ($M_z$).
- **Steady-State Metrics:** Analytical understeer gradient ($K_{us}$), characteristic speed ($V_{ch}$), and steady-state yaw-rate gain ($r / \delta$).
- **Go-Kart Torque-Vectoring Example (`examples/go_kart_step_steer.py`):** Evaluates differential rear-wheel braking yaw response.

## Quick Run
```bash
python -m unittest discover -s tests -v
python examples/go_kart_step_steer.py
```

---
Author: **Amr Yasser** | Email: amrosalem.2005@gmail.com | Portfolio: https://elshei5amr.github.io/amr-yasser-portfolio/ | GitHub: https://github.com/ElShei5Amr

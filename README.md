# Vehicle dynamics and steering-by-braking simulator

A small Python model of how a go-kart turns, either by steering or by braking one rear wheel.
It needs Python 3.10 or newer and no other packages.

```bash
python examples/go_kart_step_steer.py
python examples/torque_vectoring_and_handling_benchmark.py
python -m unittest discover -s tests
```

## What it shows

After 1.5 s at a constant 54 km/h:

| Input | Straight-line ("linear") tyres | Pacejka tyres |
|---|---|---|
| 1° of steering | 16.5 °/s, 0.44 g | 14.0 °/s, 0.37 g |
| 5° of steering | 82.7 °/s, 2.21 g | **spins** |
| 200 N of braking on the left rear wheel | 12.6 °/s, 0.34 g | 13.5 °/s, 0.36 g |
| 320 N of braking on the left rear wheel | 20.2 °/s, 0.54 g | **spins** |

- **Linear tyres are only good for gentle driving.** Their force grows with slip angle for ever, so they
  happily report 2.21 g from tyres that can give about 1.15 g. Even in gentle driving the two models differ by
  about 15% in steering response, because their front stiffness is not the same.
- **Braking one rear wheel turns the kart, up to a point.** The braked tyre also has to hold the kart
  sideways. With the steering straight it runs out of grip from about 250 N and the kart spins. **In a turn it
  happens much sooner:** at 1.5° of steering (0.56 g), 111 N is already enough.
- The default kart oversteers slightly (−0.48 °/g) and is unstable above 35.8 m/s.

In the benchmark, at 54 km/h and 1° of steering, a 40 N·m disturbance takes 4.7 °/s off the turning rate. With
linear tyres the controller puts it back within 1.05 s by braking one wheel with 74 N.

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
- **`src/yaw_controller.py`**: Grip-limited target yaw-rate generator (`reference_yaw_rate`), differential rear brake allocator (`allocate_differential_braking`), discrete PID yaw-rate controller (`DiscreteYawPIDController`) with derivative-on-measurement filtering and conditional + back-calculation anti-windup, and closed-loop RK4 runner (`simulate_closed_loop_step_steer`).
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

## What it leaves out

- **Nothing here is measured.** Mass, inertia, tyre stiffness and grip are typical-looking assumptions.
- Speed is held constant. 200 N for 1.5 s would really take about 1.8 m/s off.
- No load moves from side to side or front to back.
- Most karts have one solid rear axle. Braking a single rear wheel needs a split axle, which this assumes.
- The yaw controller is only tested with linear tyres and gentle steering. Its 200 N limit is safe only with the
  steering straight. It does not know how much grip is left, so in a turn it can ask for enough to spin the kart.
  A limit that shrinks as cornering load rises is the next thing to build.

## Corrected in December 2026

- The example used 5° of steering with linear tyres and reported 2.21 g as if it were real.
- The constant-radius test worked out the steering angle from the formula it was meant to test. It now
  finds the angle by simulation only.
- The controller was allowed 600 N on one rear tyre that can give about 520 N. The limit is now 200 N, which holds in a straight line (not in a turn, see above).
- The benchmark swept a car to 2.0 g on linear tyres, and tested the controller at a turn the tyres cannot
  hold: most of the reported 18 °/s error was the grip-limited target, not the disturbance, and removing it
  needed more braking than a tyre can give. Both now stay within grip.
- Its last test added braking to a turn already at the grip limit, which spins the kart. It now uses a gentle turn.

---
Author: **Amr Yasser**  
Email: amrosalem.2005@gmail.com | GitHub: https://github.com/ElShei5Amr | Portfolio: https://elshei5amr.github.io/amr-yasser-portfolio/ | LinkedIn: https://www.linkedin.com/in/amr-yasser-mechatronics/

# B747 longitudinal C* control study

[![CI](https://github.com/hunkarsuci/b747-longitudinal-cstar-control/actions/workflows/tests.yml/badge.svg)](https://github.com/hunkarsuci/b747-longitudinal-cstar-control/actions/workflows/tests.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

A Python closed-loop simulation of a linearized Boeing 747-400 longitudinal model with a C* response variable, elevator actuator lag, saturation, pitch-rate washout, and integral load-factor tracking. It is an educational single-trim-point control-design exercise, not a full flight-control system.

The default case applies a +0.2 g **incremental** normal-load-factor command at `t = 1 s` and simulates 30 seconds. The aim is to inspect the transient, steady error, and commanded versus actual elevator motion under the stated model assumptions.

## Model and controller

The perturbation state is `x = [u, w, q, theta]`: forward and vertical velocity perturbations, pitch rate, and pitch angle. The linear plant uses `x_dot = A x + B delta_e`. A second-order actuator maps the saturated elevator command to actual deflection. The model coefficients, trim speed, gravity, and gains are explicit in [`B747Params`](src/cstar_b747.py).

```text
C* = delta_nz + (Vco / g) q
e_nz = delta_nz_cmd - delta_nz
e_c = C*_cmd - C*
delta_e_raw = Kc e_c + Ki xi - kq (q - qf) - knz delta_nz
delta_e_cmd = clip(delta_e_raw, -delta_e_limit, +delta_e_limit)
xi_dot = e_nz + Kaw (delta_e_cmd - delta_e_raw)
qf_dot = (q - qf) / Tw
```

Here `delta_nz` is an incremental load factor in g and `q` is in rad/s. `Vco` and `g` use ft/s and ft/s² in this model. The integrator acts on load-factor error; C* feedback shapes the transient, while back-calculation limits integrator growth when the elevator command clips. The load-factor measurement is calculated from the plant's vertical-acceleration equation. See the [system diagram](figures/system_architecture.svg) and [source](src/cstar_b747.py).

## Run and inspect

From the repository root:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python src/cstar-b747.py
pytest -q
```

On Windows PowerShell, activate with `.venv\Scripts\Activate.ps1`. The command prints final incremental load factor, final error, peak, overshoot, 2% settling time (or `nan` if it never settles), and maximum commanded/actual elevator deflection. It displays response plots. To regenerate the committed figures, use `python src/cstar-b747.py --save-figures`.

| Response | Figure |
| --- | --- |
| Incremental load-factor tracking | [Load factor](figures/nz_response.png) |
| Pitch response | [Pitch rate](figures/q_response.png) and [C*](figures/cstar_response.png) |
| Actuator demand and integral action | [Elevator](figures/elevator_response.png) and [Integrator](figures/xi_response.png) |

The optional [3D animation](figures/b747_3d.gif) is a view of simulated pitch and vertical motion, not a nonlinear trajectory model. Generate it with `python src/cstar-b747.py --save-animation figures/b747_3d.gif`.

## Evidence and scope

The [tests](tests/test_cstar_b747.py) check state-space dimensions and the heave correction, actuator acceleration toward a command, elevator command limits, and a 12-second closed-loop case. In that test case, the final incremental-load-factor error must be below 0.035 g in magnitude, overshoot below 35%, and commanded elevator within the configured limit. These are test acceptance thresholds, not measured results for every flight condition. CI runs tests on Python 3.10–3.12; check the badge for current status.

The plant is a linear perturbation model around a fixed condition. There is no automatic re-trim, gain schedule, turbulence, sensor noise, aeroelasticity, or independent aircraft data comparison. The elevator is a simplified second-order actuator. The plots and single step case support inspection of this implementation; they do not establish robustness or certification suitability. A stronger follow-up would sweep trim speed, mass/inertia, actuator bandwidth, and command amplitude with explicit pass/fail metrics.

MIT licensed; see [LICENSE](LICENSE). This model is for study and must not be used for real aircraft control.

## Parameter sweep

Run `python src/sweep_metrics.py > sweep.csv` for signed command and actuator natural-frequency comparisons over a 12 s simulation. A NaN settling time indicates that the final 2% band was never maintained. These are simulated response metrics, not validated aircraft limits.

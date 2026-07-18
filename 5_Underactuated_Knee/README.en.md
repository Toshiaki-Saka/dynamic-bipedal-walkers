**English** | [日本語](README.md)

# 5_Underactuated_Knee — Dynamic walking of an underactuated biped with a knee joint

A C++ implementation of an underactuated biped robot that has a knee joint in each leg and performs dynamic walking including a double-support phase (DLS). A three-phase switching control — free joint → constant torque → output PD control — generates a gait on level ground.

- **Reference paper**: Masataka Oshima (2013), Master's thesis, JAIST
- **Detailed documentation**: [../docs/en/05_underactuated_knee.md](../docs/en/05_underactuated_knee.md)

## Quick start

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # build -> run -> visualize with analyze.py
```

Linux / macOS and others:

```bash
cmake -S . -B build
cmake --build build
./build/walking_robot
python3 analyze.py
```

## Key files

- `parameter.hpp` — physical parameters, control gains (K_P, K_D, T₁, T₂, β)
- `get_M.hpp` — 5x5 inertia matrix $M(q)$
- `get_h.hpp` — nonlinear term $h(q, \dot{q})$
- `jacobians.hpp` — various Jacobians (J_DLS, J_SLS)
- `get_v.hpp` / `get_v2.hpp` — velocity update for the single-support / double-support phase
- `dynamics.hpp` — stance-phase ODE right-hand side, three-phase control switching
- `change_DLS.hpp` — impact equation and state-transition decision (DLS/SLS)
- `main.cpp` — main loop
- `analyze.py` — visualization (plots and animation)
- `build_and_run.ps1` — PowerShell script bundling build + run + visualization

## Output files

- `result.csv` — state time series
- `input.csv` — control-torque time series
- `lambda.csv` — Lagrange multipliers at impact (basis for the state-transition decision)

## Points of interest

- The generalized coordinates are 5-dimensional: $[x, z, \theta_1, \theta_2, \theta_3]$
- Switching between the double-support phase (DLS) and the single-support phase (SLS) realizes dynamic walking that includes double support
- The next phase is decided from the sign of the Lagrange multiplier at impact (the core contribution of [3])
- The output (both knee angles) is controlled in two stages, input–output linearization → PD control

See [../docs/en/05_underactuated_knee.md](../docs/en/05_underactuated_knee.md) for details.

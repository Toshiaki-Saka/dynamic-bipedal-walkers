**English** | [日本語](README.md)

# 2_PassiveWalking_Non_Semicircular — Passive walking of a point-foot compass biped

A C++ implementation of the passive walking of a point-foot compass-like biped robot that walks down a slope under gravity alone.

- **Reference paper**: Toshiaki Saka (2015), Master's thesis, JAIST (Chapter 2)
- **Detailed documentation**: [../docs/en/02_passive_pointfoot.md](../docs/en/02_passive_pointfoot.md)

## Quick start

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # build -> run -> visualize with analyze.py
```

Linux / macOS and others:

```bash
cmake -S . -B build
cmake --build build
./build/passive_walker
python3 analyze.py
```

## Key files

- `parameter.hpp` — physical parameters, state definitions
- `get_M.hpp` — 4x4 inertia matrix M(q)
- `get_h.hpp` — nonlinear term h(q, q̇)
- `get_N.hpp` — Jacobian of the velocity constraints
- `dynamics.hpp` — stance-phase ODE right-hand side, collision detection
- `change.hpp` — impact equation and leg swap
- `main.cpp` — main loop
- `analyze.py` — visualization (plots and animation)
- `build_and_run.ps1` — PowerShell script bundling build + run + visualization

## Output files

- `result.csv` — state time series
- `energy.csv` — mechanical energy
- `period.csv` — period and step length of each step

See [../docs/en/02_passive_pointfoot.md](../docs/en/02_passive_pointfoot.md) for details.

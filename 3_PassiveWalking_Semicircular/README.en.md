**English** | [日本語](README.md)

# 3_PassiveWalking_Semicircular — Passive walking with slip of a semicircular-foot compass biped

A C++ implementation of the three-degree-of-freedom passive walking of a compass-like biped robot with semicircular feet that walks down a slope while undergoing slipping contact.

- **Reference paper**: Toshiaki Saka (2015), Master's thesis, JAIST (Chapters 3-4)
- **Detailed documentation**: [../docs/en/03_passive_semicircular.md](../docs/en/03_passive_semicircular.md)

## Quick start

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # build -> run -> visualize with analyze.py
```

Linux / macOS and others:

```bash
cmake -S . -B build
cmake --build build
./build/sc_walker
python3 analyze.py
```

## Key files

- `parameter.hpp` — physical parameters, state definitions (including friction coefficient μ₀ and semicircular-foot radius R)
- `get_M.hpp` — 4x4 inertia matrix $M(q)$ (semicircular-foot version)
- `get_h.hpp` — nonlinear term $h(q, \dot{q})$
- `get_N.hpp` — constraint Jacobian and friction term
- `dynamics.hpp` — stance-phase ODE right-hand side, collision detection
- `change.hpp` — impact equation (with slip)
- `main.cpp` — main loop
- `analyze.py` — visualization (plots and animation)
- `build_and_run.ps1` — PowerShell script bundling build + run + visualization

## Output files

- `result.csv` — state time series
- `energy.csv` — mechanical energy
- `lambda.csv` / `lambda_theory.csv` — Lagrange multipliers at impact (numerical and theoretical values)
- `period.csv` — period and step length of each step

## Notes

Because the data volume is large, please check your available disk space before the first run. `data.zip` is a compressed archive of past reference results.

See [../docs/en/03_passive_semicircular.md](../docs/en/03_passive_semicircular.md) for details.

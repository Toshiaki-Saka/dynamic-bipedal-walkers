**English** | [日本語](README.md)

# 4_Underactuated_DVA — Dynamic walking of an underactuated biped with a dynamic vibration absorber

A C++ implementation of the dynamic walking of an underactuated biped robot that carries a dynamic vibration absorber (mass–spring–damper) in each leg. Input–output linearization control suppresses bifurcation, combining the speed of a rigid leg with the rough-terrain adaptability of a visco-elastic leg.

- **Reference paper**: Yukihiro Akutsu (2014), Master's thesis, JAIST
- **Detailed documentation**: [../docs/en/04_underactuated_dva.md](../docs/en/04_underactuated_dva.md)

## Quick start

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # build -> run -> visualize with analyze.py
```

Linux / macOS and others:

```bash
cmake -S . -B build
cmake --build build
cd build && ./dva_semicircular && cd ..   # run from build/ because the executable writes data/ relative to the cwd
python3 analyze.py                         # visualize data/output_cpp.csv
```

> This model writes its results to `data/output_cpp.csv`. `analyze.py` produces the walking animation, and the auxiliary `compare.py` produces time-series / phase-plane plots of the state variables and basic statistics (saved as PNG).

## Directory layout

The sources are organized under `src/`.

- `src/parameters.hpp` — physical parameters, control gains
- `src/dynamics.cpp` / `dynamics.hpp` — dynamics (inertia matrix, bias term, spring-damper term, impact handling)
- `src/ode45.cpp` / `ode45.hpp` — Dormand–Prince RK45 adaptive-step integrator
- `src/main.cpp` — main loop
- `analyze.py` — visualization (walking animation)
- `compare.py` — auxiliary analysis (time-series / phase-plane plots, basic statistics saved as PNG)
- `build_and_run.ps1` — PowerShell script bundling build + run + visualization

## Points of interest

- The generalized coordinates are 6-dimensional: $[x, z, \theta_1, \theta_2, l_{w1}, l_{w2}]$
- The dynamic vibration absorber can be locked/unlocked via a parameter
- The absorber is controlled in two stages, input–output linearization → PD control, suppressing bifurcation
- Setting a step-height profile also allows analysis of walking over rough terrain

See [../docs/en/04_underactuated_dva.md](../docs/en/04_underactuated_dva.md) for details.

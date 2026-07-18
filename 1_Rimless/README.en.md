**English** | [日本語](README.md)

# 1_Rimless — Passive walking of a rimless wheel

A C++ implementation of the passive walking of an 8-spoke rimless wheel that rolls down a slope under gravity alone.

- **Reference paper**: Fumihiko Asano (2013), Journal of the Robotics Society of Japan 31(4): 435-445
- **Detailed documentation**: [../docs/en/01_rimless.md](../docs/en/01_rimless.md)

## Quick start

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # build -> run -> visualize with analyze.py
```

Linux / macOS and others:

```bash
cmake -S . -B build
cmake --build build
./build/rimless_wheel
python3 analyze.py
```

## Key files

- `parameter.hpp` — physical parameters, state definitions
- `dynamics.hpp` — inertia matrix, bias term, stance-phase ODE right-hand side, collision detection
- `change_leg.hpp` — impact equation and leg swap
- `main.cpp` — main loop (numerical integration + impact handling)
- `analyze.py` — visualization (plots and animation)
- `build_and_run.ps1` — PowerShell script bundling build + run + visualization

See [../docs/en/01_rimless.md](../docs/en/01_rimless.md) for details.

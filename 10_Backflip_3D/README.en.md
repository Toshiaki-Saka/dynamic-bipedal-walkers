**English** | [日本語](README.md)

# 10_Backflip_3D — Backflip on the Spot

The robot of model 9 ([`9_Running_3D`](../9_Running_3D/)) starts from standing, performs one backward somersault on the spot, lands on both feet and stands still again.

- **Paper**: none (an extension made in this repository; inspired by the backflips of the Atlas robot of Boston Dynamics, but neither a reproduction of that robot or its controller nor affiliated with the company)
- **Changes from model 9**: flat soles with actuated ankles instead of spherical feet. Leg lengths, masses, torso and arms are the same
- **Details**: [../docs/en/10_backflip.md](../docs/en/10_backflip.md)

![Backflip](../docs/figures/backflip_snapshots.png)

## Quick start

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # build, run, then plot with analyze.py
```

Linux / macOS and others:

```bash
cmake -S . -B build
cmake --build build
./build/biped_backflip
python3 analyze.py
```

## Options

| Option | Meaning | Default |
|---|---|---|
| `--push-x J` | Fore-aft push at takeoff [N·s]. Positive: forward | 0 |
| `--push-y J` | Sideways push at takeoff [N·s]. Positive: to the left | 0 |
| `--twist W` | Yaw rate added to the whole body at takeoff [rad/s] | 0 |
| `--floor H` | Height of the floor at the landing [m] | 0 |
| `--time T` | Simulated time [s] | 3.5 |
| `--quiet` | Do not print the summary | — |

The exit code is 1 when the robot falls or otherwise fails.

## Main files

- `parameter.hpp` — robot parameters, state, type of the motion parameters
- `motion.hpp` — values of the motion parameters
- `body.hpp` — 3D kinematics, inertia matrix, contact constraints, CoM, angular momentum, energy
- `control.hpp` — phases of the motion, equations of motion, control on the floor and in flight
- `simulation.hpp` — integration, takeoff and touchdown detection, impact, failure checks
- `main.cpp` — command line and CSV output
- `analyze.py` — plots (`--save DIR` writes images, `--gif` also a GIF)

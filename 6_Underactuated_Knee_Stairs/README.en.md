**English** | [日本語](README.md)

# 6_Underactuated_Knee_Stairs — Stair climbing of the kneed underactuated biped

The robot of model 5 ([`5_Underactuated_Knee`](../5_Underactuated_Knee/)) climbs a staircase: a few steps on the floor, the stairs, and a few steps on the level top.

- **Paper**: none (an extension made in this repository; the robot, the impact model and the three control phases follow Oshima (2013))
- **Detailed documentation**: [../docs/en/06_stair_climbing.md](../docs/en/06_stair_climbing.md)

![Stair climbing](../docs/figures/stairs_strobe.png)

## Quick start

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # build -> run -> visualize with analyze.py
```

Linux / macOS and others:

```bash
cmake -S . -B build
cmake --build build
./build/stair_walker
python3 analyze.py
```

## Options

| Option | Meaning | Default |
|---|---|---|
| `--rise H` | Riser height [m] | 0.10 |
| `--tread D` | Tread depth [m] | 0.50 |
| `--steps N` | Number of steps | 6 |
| `--approach N` | Steps on the floor before the stairs (2 or more) | 2 |
| `--exit N` | Steps after reaching the top | 3 |
| `--quiet` | Do not print the table of steps | — |

With the default gait, risers of 0.07 to 0.11 m can be climbed at a tread of 0.50 m. If the robot trips or falls, the exit code is 1.

## Main files

- `parameter.hpp` — robot parameters (same as model 5), foot length, knee range
- `gait_table.hpp` — default stairs and gait parameters
- `terrain.hpp` — staircase geometry
- `gait.hpp` — kinematics, foothold planner, reference trajectories
- `dynamics.hpp` — equations of motion and control law
- `change_stairs.hpp` — impact equations and exchange of the legs
- `simulation.hpp` — phase switching, touchdown detection, trip / fall checks
- `get_M.hpp` / `get_h.hpp` / `jacobians.hpp` — same as model 5
- `main.cpp` — command line and CSV output
- `analyze.py` — visualization (`--save DIR` writes images, `--gif` also a GIF)

## Output files

`result.csv` (state), `input.csv` (torques), `lambda.csv` (ground reactions), `phase.csv` (control phase, clearance, energy), `steps.csv` (summary of each step), `terrain.csv` (staircase geometry)

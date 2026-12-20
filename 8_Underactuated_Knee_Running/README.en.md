**English** | [日本語](README.md)

# 8_Underactuated_Knee_Running — Running of the Biped Robot

Running, a gait with a flight phase in which both feet are off the ground, with the robot of model 7 ([`7_Underactuated_Knee_ArmSwing`](../7_Underactuated_Knee_ArmSwing/)). The default speed is 3.0 m/s (10.8 km/h).

- **Paper**: none (an extension made in this repository; the leg spring follows Blickhan (1989) and the speed regulation by foot placement follows Raibert (1986))
- **Change to the robot**: the radius of the foot arc is 0.15 m instead of 0.5 m (with the original foot the leg cannot shorten, so the robot cannot run)
- **Details**: [../docs/en/08_running.md](../docs/en/08_running.md)

![Running](../docs/figures/running_strobe.png)

## Quick start

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # build, run, then plot with analyze.py
```

Linux / macOS and others:

```bash
cmake -S . -B build
cmake --build build
./build/biped_runner
python3 analyze.py
```

## Options

| Option | Meaning | Default |
|---|---|---|
| `--speed V` | Target speed [m/s] (2.5 to 3.5) | 3.0 |
| `--v0 V` | Starting speed [m/s] | the target speed |
| `--steps N` | Number of steps | 20 |
| `--arm A` | Arm amplitude [rad]. Positive: opposite to the leg of the same side, negative: together with it, 0: fixed | depends on the speed (about 0.27) |
| `--quiet` | Do not print the table of steps | — |

With a target of 3.0 m/s the robot keeps running for starting speeds from 2.0 to 4.0 m/s. The exit code is 1 when it trips or falls.

## Main files

- `parameter.hpp` — robot parameters, state, type of the gait parameters
- `gait_table.hpp` — gait parameter values
- `body.hpp` / `jacobians.hpp` — inertia matrix, CoM, energy, constraints
- `gait.hpp` — kinematics and references
- `dynamics.hpp` — equations of motion and control law
- `change.hpp` — touchdown impact and relabelling of the legs
- `simulation.hpp` — phase switching, touchdown and takeoff detection, failure checks
- `main.cpp` — command line and CSV output
- `analyze.py` — plots (`--save DIR` writes images, `--gif` also a GIF)

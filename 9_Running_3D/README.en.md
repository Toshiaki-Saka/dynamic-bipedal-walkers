**English** | [日本語](README.md)

# 9_Running_3D — Running in Three Dimensions

Model 8 ([`8_Underactuated_Knee_Running`](../8_Underactuated_Knee_Running/)) extended to three dimensions, including lateral balance and the yaw and roll of the body. The default speed is 3.0 m/s.

- **Paper**: none (an extension made in this repository; the regulation of the velocity by foot placement follows Raibert (1986))
- **Changes from model 8**: three actuated axes at each hip and a spherical sole. Leg lengths, masses and foot radius are the same
- **Details**: [../docs/en/09_running_3d.md](../docs/en/09_running_3d.md)

![Running in 3D](../docs/figures/running3d_views.png)

## Quick start

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # build, run, then plot with analyze.py
```

Linux / macOS and others:

```bash
cmake -S . -B build
cmake --build build
./build/biped_runner_3d
python3 analyze.py
```

## Options

| Option | Meaning | Default |
|---|---|---|
| `--speed V` | Target speed [m/s] (2.5 to 3.1) | 3.0 |
| `--v0 V` | Starting speed [m/s] | the target speed |
| `--steps N` | Number of steps | 20 |
| `--arm A` | Arm amplitude [rad]. Positive: opposite to the leg of the same side, negative: together with it, 0: fixed | about 0.38 |
| `--push J` | Sideways push [N·s]. Positive: to the left, negative: to the right | 0 |
| `--push-step N` | The push acts at the takeoff of this step | 8 |
| `--quiet` | Do not print the table of steps | — |

With a target of 3.0 m/s the robot keeps running after a push of 9 N·s to either side. The exit code is 1 when it trips or falls.

## Main files

- `parameter.hpp` — robot parameters, state, type of the gait parameters
- `gait_table.hpp` — gait parameter values
- `body.hpp` — 3D kinematics, inertia matrix, constraints, CoM, angular momentum, energy
- `gait.hpp` — controlled quantities and references
- `dynamics.hpp` — equations of motion and control law
- `change.hpp` — touchdown impact and relabelling of the legs
- `simulation.hpp` — phase switching, touchdown and takeoff detection, failure checks
- `main.cpp` — command line and CSV output
- `analyze.py` — plots (`--save DIR` writes images, `--gif` also a GIF)

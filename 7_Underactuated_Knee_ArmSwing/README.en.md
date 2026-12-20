**English** | [日本語](README.md)

# 7_Underactuated_Knee_ArmSwing — Underactuated Biped with a Torso and Arm Swing

A torso and two arms are added to the legs of model 5 ([`5_Underactuated_Knee`](../5_Underactuated_Knee/)) to examine what arm swing does for walking.

- **Paper**: none (an extension made in this repository; legs and control phases follow Oshima (2013), and the view of the arm-swing effect follows Collins et al. (2009))
- **Details**: [../docs/en/07_arm_swing.md](../docs/en/07_arm_swing.md)

![Walking with arm swing](../docs/figures/arm_strobe.png)

Compared with fixed arms and the same gait parameters, swinging the arms by 0.30 rad in the human direction lowers the peak twisting moment needed at the stance foot by about 31 %. Walking speed does not change, and the cost of transport rises by 1.7 %.

## Quick start

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # build, run, then plot with analyze.py
```

Linux / macOS and others:

```bash
cmake -S . -B build
cmake --build build
./build/arm_swing_walker
python3 analyze.py
```

## Options

| Option | Meaning | Default |
|---|---|---|
| `--arm A` | Arm amplitude [rad]. Positive: opposite to the leg of the same side, negative: together with it, 0: fixed | 0.30 |
| `--mu MU` | Friction coefficient of the floor (used only for twisting slip) | 0.6 |
| `--steps N` | Number of steps | 12 |
| `--fixed-gait` | Use the gait found with the arms fixed | — |
| `--quiet` | Do not print the table of steps | — |
| `--sweep` | Vary the amplitude from −1 to 1 rad and write `arm_sweep.csv` | — |

The exit code is 1 when the robot trips or falls.

## Main files

- `parameter.hpp` — robot parameters, state, type of the gait parameters
- `gait_table.hpp` — gait parameter values
- `body.hpp` — inertia matrix, CoM, energy, vertical-axis moment
- `jacobians.hpp` / `gait.hpp` — constraints, kinematics, references
- `dynamics.hpp` — equations of motion and control law
- `change.hpp` — impact equations and exchange of sides
- `simulation.hpp` — phase switching, touchdown detection, twisting slip, failure checks
- `main.cpp` — command line and CSV output
- `analyze.py` — plots (`--save DIR` writes images, `--gif` also a GIF)

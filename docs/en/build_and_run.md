# Build and Run Instructions

The ten models in this repository are each configured as an independent CMake project. This document summarizes the common build procedure along with the specific caveats for each model.

---

## 1. Requirements

### 1.1 Required

- **C++20-capable compiler**
  - GCC 11 or later (recommended: 12 or later)
  - Clang 14 or later
  - MSVC 2022 (17.0 or later)
- **CMake 3.16 or later**
- **Eigen 3.4 or later** — a header-only C++ linear algebra library

### 1.2 Optional (for visualization)

- **Python 3.8 or later** + `numpy`, `matplotlib`, `pandas`

---

## 2. Installing Eigen

### Ubuntu / Debian

```bash
sudo apt install libeigen3-dev
```

### macOS (Homebrew)

```bash
brew install eigen
```

### Windows (using vcpkg)

```powershell
vcpkg install eigen3
```

Specify the toolchain file when running CMake:

```powershell
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=C:/path/to/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release
```

Each project ships with a PowerShell helper called `build_and_run.ps1`, which carries out everything from build → simulation run → (optionally) visualization in one go. The vcpkg toolchain is auto-detected from environment variables such as `VCPKG_ROOT` (you can also specify it explicitly with `-Toolchain`).

```powershell
.\build_and_run.ps1            # Build and run the simulation
.\build_and_run.ps1 -Analyze   # Additionally visualize with analyze.py
.\build_and_run.ps1 -Config Debug -Clean   # Clean Debug build
.\build_and_run.ps1 -NoBuild -Analyze       # Skip build, run + visualize
```

| Option | Description |
|---|---|
| `-Analyze` | After running, launch `analyze.py` to visualize the results |
| `-Config` | Build configuration (`Release` (default) / `Debug`) |
| `-Clean` | Delete `build/` before building |
| `-NoBuild` | Skip the build and run the existing executable as-is |
| `-Toolchain` | Explicitly specify the path to the vcpkg toolchain file |

### Manual installation

Since Eigen is header-only, you can also download it from the official site <https://eigen.tuxfamily.org/>, extract it to any location, and point CMake at it with `-DEIGEN3_INCLUDE_DIR=<path>`.

---

## 3. Common Build Procedure

In each model directory (`1_Rimless/`, `2_PassiveWalking_Non_Semicircular/`, etc.), run the following:

```bash
cd <model directory>
cmake -S . -B build
cmake --build build
```

`-S .` means "the source is the current directory," and `-B build` means "the build directory is `./build`." The `build/` directory is created automatically.

### Parallel build

```bash
cmake --build build -j$(nproc)        # Linux/macOS
cmake --build build -j%NUMBER_OF_PROCESSORS%   # Windows
```

### Release build (with optimization)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

If you want to shorten the simulation time, a Release build is recommended. It is roughly 5–10 times faster than a Debug build.

---

## 4. Running

After building, the executable is generated inside the `build/` directory.

```bash
./build/<executable name>
```

The executable name is defined in each model's `CMakeLists.txt`.

| Directory | Executable name |
|---|---|
| `1_Rimless` | `rimless_wheel` |
| `2_PassiveWalking_Non_Semicircular` | `passive_walker` |
| `3_PassiveWalking_Semicircular` | `sc_walker` |
| `4_Underactuated_DVA` | `dva_semicircular` |
| `5_Underactuated_Knee` | `walking_robot` |
| `6_Underactuated_Knee_Stairs` | `stair_walker` |
| `7_Underactuated_Knee_ArmSwing` | `arm_swing_walker` |
| `8_Underactuated_Knee_Running` | `biped_runner` |
| `9_Running_3D` | `biped_runner_3d` |
| `10_Backflip_3D` | `biped_backflip` |

### Output files

When run, the simulation results are output in CSV format. The main output files are as follows.

| File | Contents |
|---|---|
| `result.csv` | Time-series state data (time, generalized coordinates and velocities) |
| `energy.csv` | Time series of mechanical energy (models 2 and 3) |
| `lambda.csv` | Time series of constraint forces (Lagrange multipliers) (models 3 and 5) |
| `period.csv` | Period and step length of each step |

For the column layout of the output files, refer to the CSV-writing section in each model's `main.cpp`.

---

## 5. Visualization

Each model directory contains a visualization script `analyze.py` (a name common to all models).

```bash
python3 analyze.py
```

This reads `result.csv` (for model 4, `data/output_cpp.csv`) and generates walking trajectories, phase-plane plots, and a walking animation. On Windows, using `build_and_run.ps1 -Analyze` launches it automatically right after the simulation run.

> Model 4 additionally includes an auxiliary `compare.py` (which saves time-series and phase-plane plots of the state variables, along with basic statistics, as PNG).

---

## 6. Model-Specific Caveats

### Model 1 (`1_Rimless`)

- A single executable is generated
- With the default parameters, it runs a 15-second simulation
- Changing `phi` (slope inclination) in `parameter.hpp` greatly changes the gait

### Model 2 (`2_PassiveWalking_Non_Semicircular`)

- The `null` file is a remnant of an old version (please ignore it)

### Model 3 (`3_PassiveWalking_Semicircular`)

- Because the output data is large, extract `data.zip` before the first run
- `lambda_theory.csv` records the theoretical values, and `lambda.csv` records the numerically computed values

### Model 4 (`4_Underactuated_DVA`)

- The source is located under the `src/` directory
- Locking/unlocking of the dynamic vibration absorber can be toggled in `parameters.hpp`
- The output is written to `../data/output_cpp.csv`, so **run it from within the `build/` directory** (`cd build && ./dva_semicircular` rather than `./build/dva_semicircular`)

### Model 5 (`5_Underactuated_Knee`)

- The control parameters (KP, KD, T1, T2) can be adjusted in `parameter.hpp`
- Switching between the double-leg support (DLS) and single-leg support (SLS) phases determines the gait
- `input.csv` records the time series of the control torque

### Model 6 (`6_Underactuated_Knee_Stairs`)

- The stairs can be set on the command line: `stair_walker --rise 0.09 --tread 0.5 --steps 8`
- When the robot trips or falls, the CSV files up to that moment are written and the exit code is 1
- The gait parameters are in `gait_table.hpp`

### Model 7 (`7_Underactuated_Knee_ArmSwing`)

- The arm swing amplitude can be set on the command line: `arm_swing_walker --arm 0` (0 holds the arms still, a negative value swings them with the leg of the same side)
- `arm_swing_walker --sweep` varies the amplitude and writes `arm_sweep.csv`

### Model 8 (`8_Underactuated_Knee_Running`)

- The target speed can be set on the command line: `biped_runner --speed 3.5` (2.5 to 3.5 m/s)
- `--v0` sets the starting speed. The robot cannot start from rest

### Model 9 (`9_Running_3D`)

- `--speed` sets the target speed (2.5 to 3.1 m/s) and `--push` a sideways push (N·s, positive to the left)
- The 3D positions of the joints are written to `links.csv`

### Model 10 (`10_Backflip_3D`)

- `--push-x` and `--push-y` (N·s) and `--twist` (rad/s) disturb the robot at takeoff; `--floor` (m) sets the height of the floor at the landing
- A summary of the result is written to `summary.csv`

---

## 7. Troubleshooting

### Eigen is not found

```
CMake Error: Could not find Eigen3
```

→ Eigen is either not installed or not found by CMake. Refer to §2 to install it, or specify it explicitly with `-DEIGEN3_INCLUDE_DIR=<path>`.

### C++20 compile error

```
error: 'numbers' is not a namespace name
```

→ Your compiler may be too old. GCC 11 or later, or Clang 14 or later, is required.

### The simulation never finishes

→ The numerical integration may be diverging because it fails to detect a collision. The `phi` (inclination angle) in `parameter.hpp` may be too large, or the initial conditions may be extreme. Restore the default values and run again.

### Results differ from the paper

→ Check that the parameters match those in the paper. The comment in each `parameter.hpp` notes the corresponding symbol used in the paper.

---

## 8. Script to Build All Models at Once

If you want to build all the models at once, you can run a shell script like the following from the repository root.

```bash
#!/bin/bash
set -e
for d in 1_Rimless 2_PassiveWalking_Non_Semicircular 3_PassiveWalking_Semicircular 4_Underactuated_DVA 5_Underactuated_Knee 6_Underactuated_Knee_Stairs 7_Underactuated_Knee_ArmSwing 8_Underactuated_Knee_Running 9_Running_3D 10_Backflip_3D; do
    echo "==> Building $d"
    cmake -S "$d" -B "$d/build" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$d/build" -j$(nproc)
done
echo "All builds completed."
```

After saving it and running `chmod +x build_all.sh`, you can execute it with `./build_all.sh`.

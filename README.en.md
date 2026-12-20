**English** | [日本語](README.md)

# dynamic-bipedal-walkers

**Dynamics simulations of bipedal walking robots — from passive walking to underactuated control**

A collection of C++ simulation code for the bipedal-walking-robot dynamics models
studied in the Asano Laboratory at JAIST. It contains ten models, ranging from the
passive walking of a rimless wheel, through passive walking with slipping contact,
to underactuated bipedal robots with a knee joint or a dynamic vibration absorber.

---

## Scope of this repository

**The theory, models, and results belong to the original authors.** Building on the
research of Fumihiko Asano, Toshiaki Saka, Masataka Oshima, and Yukihiro Akutsu (see
[Original papers](#original-papers)), the contribution of this repository is limited to
**re-implementing those models in C++ as fast simulations using Eigen and an adaptive
Dormand–Prince RK45 integrator.**

This repository is published as an implementation base for anyone who wishes to build
further research on these models.

![Research lineage](docs/figures/research_lineage.png)

---

## Included models

Ordered along the research lineage, from passive walking to underactuated control.

| # | Directory | Model | Actuation | Executable | Paper |
|---|---|---|---|---|---|
| 1 | [`1_Rimless`](1_Rimless/) | Passive walking of a rimless wheel | Passive | `rimless_wheel` | Asano (2013) |
| 2 | [`2_PassiveWalking_Non_Semicircular`](2_PassiveWalking_Non_Semicircular/) | Passive walking of a point-foot compass biped | Passive | `passive_walker` | Saka (2015), Ch. 2 |
| 3 | [`3_PassiveWalking_Semicircular`](3_PassiveWalking_Semicircular/) | Passive walking with slip of a semicircular-foot compass biped | Passive | `sc_walker` | Saka (2015), Ch. 3–4 |
| 4 | [`4_Underactuated_DVA`](4_Underactuated_DVA/) | Dynamic walking of an underactuated biped with a dynamic vibration absorber | Underactuated | `dva_semicircular` | Akutsu (2014) |
| 5 | [`5_Underactuated_Knee`](5_Underactuated_Knee/) | Dynamic walking of an underactuated biped with a knee joint | Underactuated | `walking_robot` | Oshima (2013) |
| 6 | [`6_Underactuated_Knee_Stairs`](6_Underactuated_Knee_Stairs/) | Stair climbing with the robot of model 5 | Underactuated | `stair_walker` | None (extension of model 5) |
| 7 | [`7_Underactuated_Knee_ArmSwing`](7_Underactuated_Knee_ArmSwing/) | Walking with a torso and arm swing (model 5 plus upper body) | Underactuated | `arm_swing_walker` | None (extension of model 5) |
| 8 | [`8_Underactuated_Knee_Running`](8_Underactuated_Knee_Running/) | Running (with a flight phase) with the robot of model 7 | Underactuated | `biped_runner` | None (extension of model 7) |
| 9 | [`9_Running_3D`](9_Running_3D/) | Model 8 extended to three dimensions (lateral balance, body twist) | Underactuated | `biped_runner_3d` | None (extension of model 8) |
| 10 | [`10_Backflip_3D`](10_Backflip_3D/) | Backflip on the spot with the robot of model 9 | Underactuated | `biped_backflip` | None (extension of model 9) |

"Passive walking" models walk on gravity alone; "underactuated control" models generate
gaits with fewer actuators than degrees of freedom. "Dynamic walking" is the neutral
umbrella term covering both passive and actuated cases.

The theoretical background, derivations, and code correspondence of each model are
documented under [`docs/en/`](docs/en/).

> **Verification**: All ten models are built on both **Ubuntu and Windows** in GitHub
> Actions, and each is run to check that its limit-cycle gait invariants match recorded
> reference values via a regression test ([`tests/`](tests/)). Gait convergence is also
> confirmed qualitatively with phase-plane and time-series plots (see the "Example
> results" sections under [`docs/en/`](docs/en/)).

---

## Quick start

Each model is an independent CMake project.

### Requirements

- A C++20 compiler (GCC 11+ / Clang 14+ / MSVC 2022+)
- CMake 3.16 or later
- [Eigen 3.4+](https://eigen.tuxfamily.org/) (linear algebra)
- Python 3.8+ with matplotlib (visualization, optional); numpy + pandas for the tests

### Build and run

**Windows (PowerShell)** — each model directory has a `build_and_run.ps1` that performs
build → simulation → (optionally) visualization in one shot.

```powershell
cd 1_Rimless                 # any model directory
.\build_and_run.ps1          # build and run the simulation
.\build_and_run.ps1 -Analyze # then visualize with analyze.py
```

**Linux / macOS (bash)** — `build_and_run.sh` does the same (options match the
PowerShell version: `--config Debug` / `--clean` / `--no-build` / `--analyze`).

```bash
cd 1_Rimless                  # any model directory
./build_and_run.sh            # build and run the simulation
./build_and_run.sh --analyze  # then visualize with analyze.py
```

**Using CMake directly**

```bash
cd 1_Rimless                            # any model directory
cmake -S . -B build
cmake --build build
./build/<executable>                    # e.g. ./build/rimless_wheel
python3 analyze.py                      # visualize the results (optional)
```

Running a model writes the simulation results as CSV files (`result.csv`, etc.).
Visualization is done with `analyze.py` (common to all models) in each model directory.

See [`docs/en/build_and_run.md`](docs/en/build_and_run.md) for details.

### Tests

```bash
python tests/regression.py    # run every model and check its limit-cycle invariants
```

See [`tests/README.md`](tests/README.md).

---

## Documentation

The full English documentation is under [`docs/en/`](docs/en/) (Japanese: [`docs/ja/`](docs/ja/)).

| File | Contents |
|---|---|
| [`docs/en/00_overview.md`](docs/en/00_overview.md) | Research lineage and where each model fits |
| [`docs/en/fundamentals.md`](docs/en/fundamentals.md) | Multibody-dynamics fundamentals (Lagrange equations, impact theory, …) |
| [`docs/en/01_rimless.md`](docs/en/01_rimless.md) | Theory and implementation of model 1 |
| [`docs/en/02_passive_pointfoot.md`](docs/en/02_passive_pointfoot.md) | Theory and implementation of model 2 |
| [`docs/en/03_passive_semicircular.md`](docs/en/03_passive_semicircular.md) | Theory and implementation of model 3 |
| [`docs/en/04_underactuated_dva.md`](docs/en/04_underactuated_dva.md) | Theory and implementation of model 4 |
| [`docs/en/05_underactuated_knee.md`](docs/en/05_underactuated_knee.md) | Theory and implementation of model 5 |
| [`docs/en/06_stair_climbing.md`](docs/en/06_stair_climbing.md) | Theory and implementation of model 6 (stair climbing) |
| [`docs/en/07_arm_swing.md`](docs/en/07_arm_swing.md) | Theory and implementation of model 7 (torso and arm swing) |
| [`docs/en/08_running.md`](docs/en/08_running.md) | Theory and implementation of model 8 (running) |
| [`docs/en/09_running_3d.md`](docs/en/09_running_3d.md) | Theory and implementation of model 9 (running in 3D) |
| [`docs/en/10_backflip.md`](docs/en/10_backflip.md) | Theory and implementation of model 10 (backflip on the spot) |
| [`docs/en/build_and_run.md`](docs/en/build_and_run.md) | Build and run details |
| [`docs/en/extending.md`](docs/en/extending.md) | Guide to extending this code for new research |
| [`docs/en/references.md`](docs/en/references.md) | Bibliography |

---

## Original papers

The models here are implemented from the following original papers. **All theory,
models, and analysis results belong to their original authors.**

1. **Fumihiko Asano** (2013): "Stability principle underlying passive and active dynamic
   gaits of the rimless wheel and its application to finite-time gait generation" (in
   Japanese), *Journal of the Robotics Society of Japan*, **31**(4), 435–445.
   <https://hdl.handle.net/10119/12193>

2. **Toshiaki Saka** (2015): "Three-degree-of-freedom passive walking of a compass-like
   biped robot considering slipping contact at the support-leg contact point" (in
   Japanese), Master's thesis, JAIST.
   <https://hdl.handle.net/10119/12924>

3. **Masataka Oshima** (2013): "Dynamic-walking analysis of an underactuated biped robot
   generating a double-support phase, and a study on falling" (in Japanese), Master's
   thesis, JAIST.
   <https://hdl.handle.net/10119/11305>

4. **Yukihiro Akutsu** (2014): "Fast and robust gait generation of a biped robot with a
   dynamic vibration absorber in its legs" (in Japanese), Master's thesis, JAIST.
   <https://hdl.handle.net/10119/12016>

---

## Citation

If you use this code in your research, please cite **the relevant original paper(s)**
and, additionally, this repository. Citation metadata is in [`CITATION.cff`](CITATION.cff);
you can also use "Cite this repository" at the top right of the GitHub repository page.

---

## License

The source code in this repository is released under the [Apache License 2.0](LICENSE). Note
that the contents of the original papers (equations, figures, text) belong to the
respective copyright holders.

---

## Acknowledgements

This implementation is based on research conducted in the Asano Laboratory at JAIST.
We are deeply grateful to Prof. Fumihiko Asano, Mr. Masataka Oshima, and Mr. Yukihiro
Akutsu for their original research.

---

## Contributing

The C++ implementation and simulation speed-up were carried out by **Toshiaki Saka**.
Bug reports and improvement proposals are welcome via Issues / Pull Requests; see
[`CONTRIBUTING.md`](CONTRIBUTING.md) for details.

---

## Development note

Development of this repository was assisted by [Claude Code](https://claude.com/claude-code). Design, implementation, and verification decisions are the author's own.

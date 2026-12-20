# Extension Guide — Building Your Research on This Code

This document is a guide for those who wish to build new research on top of the code in this repository. It organizes what each model provides as a "foundation" and where it leaves "room for extension."

---

## 0. Positioning of This Repository (Recap)

The contribution of this repository is limited to the **C++ implementation of the models and fast simulation via the Dormand-Prince RK45 method**. The theory, models, and analytical results belong to the original papers. Accordingly, this code is positioned purely as a "simulation foundation that serves as a starting point for research," and it is left to users to decide what new insights they will draw out using it.

---

## 0.1. Prerequisite Knowledge

Before extending this code, review the fundamentals of multibody dynamics, the Lagrange equations, collision theory, and so on in [`fundamentals.md`](fundamentals.md). Details of the equations and implementation specific to each model are described in `01_rimless.md` through `10_backflip.md`.

---

## 1. Directions for Extension

Here are several directions for extension that naturally derive from the research lineage (see [`00_overview.md`](00_overview.md)).

### 1.1 Extensions from Model 1 (Rimless Wheel)

Reference [1] also discusses the active rimless wheel (with ankle torque) and finite-settling gait generation, but Model 1 in this repository implements **passive walking only**. Room for extension includes:

- **Adding ankle torque** — add an actuation term to the equations of motion of the stance phase to implement an active rimless wheel
- **Finite-settling gait generation** — implement the acceleration-to-deceleration switching control shown in §4-5 of Reference [1]
- **Adding a torso link** — the extension to the underactuated rimless wheel discussed in §6 of Reference [1]
- **Handling uneven terrain** — analysis of behavior on slopes containing steps and irregular bumps

### 1.2 Extensions from Models 2 and 3 (Passive Walking)

- **Refining the kinetic friction model** — Reference [2] uses Coulomb friction plus tanh-based smoothing; replacing it with the LuGre model or similar
- **Extension to three-dimensional walking** — only models 9 (running) and 10 (backflip) are three-dimensional; all walking models are restricted to the sagittal plane
- **Uneven-terrain and step walking** — walking on bumpy road surfaces that leverages the characteristics of the semicircular foot

### 1.3 Extensions from Models 4 and 5 (Underactuated Control)

- **Stair-climbing control** — climbing uniform stairs is implemented in [model 6](06_stair_climbing.md); descending, irregular steps, and the use of the dynamic vibration absorber (DVA) are open
- **Adaptation to more complex terrain** — irregular bumps, changing inclines, compliant surfaces
- **Introducing robust control** — improving the stability margin against disturbances
- **Improving control laws through learning** — automatic tuning of control gains using reinforcement learning and the like
- **Model integration** — building a composite model that has both the dynamic vibration absorber and the knee joint

### 1.4 Cross-Cutting Extensions

- **Cross-model comparison benchmarks** — comparing the walking performance of the ten models under the same evaluation metrics
- **Parameter sensitivity analysis** — identifying stable regions through large-scale parameter sweeps
- **GPU parallelization** — simulating many initial conditions in parallel to draw stability maps

> **A prototype for initial-value / stability analysis is available**: For Model 1 (rimless wheel), we provide the prototype script [`1_Rimless/stability_analysis.py`](../../1_Rimless/stability_analysis.py), which numerically constructs the **Poincaré map** from the stance-phase dynamics and the collision map, and obtains the fixed point (the angular velocity of the steady-state gait), the stability eigenvalue (asymptotically stable when $`|P'(w^{\ast})|<1`$), and the **basin of attraction** with respect to the initial velocity. It can be used as a starting point for extending the above initial-value / stability analysis (basin-of-attraction maps, identification of stable regions) to other models.
>
> The figure below is an example output of that script. On the left is the convergence to the steady-state gait $`w^{\ast}`$ from each initial angular velocity, and on the right is the number of steps to convergence with respect to the initial velocity (blank = stopped / walking not established); it can be seen that $`w_0 \gtrsim 0.65`$ rad/s falls within the basin of attraction (with the default parameters, the fixed point is $`w^{\ast}\approx1.418`$ rad/s and the stability eigenvalue is $`P'(w^{\ast})\approx0.73<1`$).
>
> ![Convergence and basin of attraction from the Poincaré map of the rimless wheel](../figures/rimless_stability_basin.png)

---

## 2. Practical Guide for Extending the Code

### 2.1 Adding Features to an Existing Model

For example, when adding ankle torque to Model 1, the files that need to be changed are as follows.

| File | Required change |
|---|---|
| `parameter.hpp` | Add torque-related parameters (gains, etc.) |
| `dynamics.hpp` | Add an actuation term to `makeH` or the right-hand side of the ODE |
| `main.cpp` | Call the control law and output it, if necessary |

To make the correspondence with the theory clear, we recommend explicitly noting the source of the added equations (the chapter/section of the paper) in comments.

### 2.2 Adding a New Model

When adding a new model, it is a good idea to follow the structure below, using an existing directory such as `1_Rimless/` as a template.

```
N_<ModelName>/
├── CMakeLists.txt
├── parameter.hpp           # Physical parameters, state definition
├── dynamics.hpp            # Inertia matrix, bias term, ODE right-hand side
├── change.hpp              # Collision equations, swapping of legs
├── main.cpp                # Main loop, CSV output
├── analyze.py              # Visualization
└── README.md               # Brief description of the model
```

In addition, create `docs/en/0N_<ModelName>.md` (and `docs/ja/0N_<ModelName>.md` for the Japanese version) and add an explanation following the naming conventions of this repository.

### 2.3 Tuning the Numerical Integration

The numerical integration in this repository is Dormand-Prince RK45 (adaptive step). If you want higher accuracy / higher speed, adjust the following in `parameter.hpp`.

```cpp
constexpr double ode_rtol = 1.0e-3;   // relative tolerance
constexpr double ode_atol = 1.0e-6;   // absolute tolerance
```

Tightening the tolerances increases accuracy, but the number of steps grows and it becomes slower. Adjust it according to the purpose of your research.

### 2.4 Improving Collision Detection

Collision detection is performed by zero-crossing determination, but if you want to pinpoint the **instant** of collision with high precision, combining bisection or Hermite interpolation improves accuracy. This repository keeps to a simple implementation, but refine it as appropriate for your research purposes.

---

## 3. When Reporting Results in Papers, etc.

When presenting research results that use the code of this repository, please keep the following points in mind.

### 3.1 Citing the Original Papers

**Be sure to cite the original papers** that form the theoretical basis. The corresponding papers for each model are compiled in [`references.md`](references.md). If you do not cite them, the research lineage will not be conveyed to readers.

### 3.2 Citing This Repository

When describing parts that rely on the implementation rather than the theory (in particular, the reproducibility of numerical results), we would appreciate it if you would also cite this repository. For citation information, see [`CITATION.cff`](../../CITATION.cff).

### 3.3 Stating Modifications

If you conduct research by modifying this code, please state the points of modification. From the standpoint of ensuring reproducibility, publishing the code on GitHub or similar would benefit the community as a whole.

---

## 4. Questions and Discussion

For questions about implementation or ideas for extension, please feel free to consult us via GitHub Issues / Discussions. We intend to operate this repository as a shared asset for the research community.

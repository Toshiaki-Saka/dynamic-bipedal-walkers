**English** | [日本語](README.md)

# tests — Regression tests

A lightweight regression test that checks whether the simulation results of all ten models
have drifted from recorded reference values (`golden.json`).

## What is checked

Each model's executable is run, and from the **last 20%** of the trajectory the following
**limit-cycle invariants** are extracted and compared against `golden.json` with tolerances
(3% relative / 2e-3 absolute).

- Each state coordinate is linearly detrended over time, yielding:
  - `slope` … the mean drift rate d⟨coord⟩/dt (walking speed for the horizontal position x, ≈0 for angles)
  - `amp`  … the amplitude of the oscillation after detrending (peak-to-peak)
  - The run of model 5 is short and its tail covers only about half a step, so the tail is resampled
    at equal time intervals first
- For models that emit `period.csv` (2 and 3), the one-step period after convergence
- For model 6, from `steps.csv`: the total height gained and the period, speed and double-support
  time of the last step on the stairs (a trip or fall makes the executable return exit code 1,
  which is already a failure)
- For model 7, from `steps.csv`: period, speed, cost of transport and the friction coefficient needed
  against twisting, all for the last step
- For model 8, from `steps.csv`: period, speed, flight time, peak force and cost of transport of the
  last step
- For model 9, the items of model 8 plus the yaw range and the largest roll of the torso in the last step
- For model 10, from `summary.csv`: flight time, rise of the CoM, angular momentum, torso angle at the
  landing, peak force and largest torque (values of one motion, not of a periodic gait)

Because these are attractor-like properties of the gait (a periodic orbit), they are
**independent of phase and of the number of output points**, so they reproduce across
compilers and operating systems and capture only true regressions (numerical breakdown,
divergence, or a change of gait). The number of output rows, which varies with the adaptive
step, is not compared exactly; only a minimum-row smoke check is performed.

## Usage

Build each model first (`cmake -S <model> -B <model>/build && cmake --build <model>/build --config Release`).

```bash
python tests/regression.py            # compare against golden.json (same as CI)
python tests/regression.py --update   # re-record the current results into golden.json
```

If any model's executable is not found or the comparison fails, the exit code is non-zero.

Dependencies: `numpy`, `pandas`.

## When to update the reference values

When you **intentionally** change a model's physics or numerical integration, update
`golden.json` with `--update` and commit the diff (an unintended change means a regression = a bug).

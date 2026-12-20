#!/usr/bin/env python3
"""
regression.py — build-agnostic regression check for all ten models.

For each model it runs the (already-built) simulation executable and compares
robust *limit-cycle invariants* against recorded golden values:

  * for every oscillatory state coordinate, the mean and the amplitude
    (max - min) over the last 20 % of the trajectory. These are attractor
    properties of the periodic gait — phase-independent and therefore stable
    across compilers/platforms (unlike a raw final-state snapshot or the exact
    output-row count, which adaptive stepping makes non-reproducible).
    Position coordinates that drift (x, z on a slope) are auto-detected and
    excluded.
  * the converged step period (models that emit period.csv).
  * for the stair model (steps.csv): total height gained, and period / speed /
    double-support time of the last step on the stairs.
  * for the arm-swing model (steps.csv): period, speed, cost of transport and
    twisting friction of the last step.
  * for the running models (steps.csv): period, speed, flight time, peak force and
    cost of transport of the last step; in 3D also torso yaw range and roll.

Usage:
  python tests/regression.py            # run + compare against tests/golden.json
  python tests/regression.py --update   # run + (re)write tests/golden.json

Exit code is non-zero if any model is missing its executable or fails a check.
Requires: numpy, pandas. Models must be built first (cmake --build).
"""

import argparse
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
GOLDEN = Path(__file__).resolve().parent / "golden.json"

# Per-model config. cwd == "build" means run from build/ (model 4 writes ../data/).
MODELS = [
    dict(key="1_rimless",      dir="1_Rimless",                         exe="rimless_wheel",   cwd="dir",   csv="result.csv",             period=None),
    dict(key="2_pointfoot",    dir="2_PassiveWalking_Non_Semicircular", exe="passive_walker",  cwd="dir",   csv="result.csv",             period="period.csv"),
    dict(key="3_semicircular", dir="3_PassiveWalking_Semicircular",     exe="sc_walker",       cwd="dir",   csv="result.csv",             period="period.csv"),
    dict(key="4_dva",          dir="4_Underactuated_DVA",               exe="dva_semicircular",cwd="build", csv="../data/output_cpp.csv", period=None),
    dict(key="5_knee",         dir="5_Underactuated_Knee",              exe="walking_robot",   cwd="dir",   csv="result.csv",             period=None, uniform=True),
    dict(key="6_stairs",       dir="6_Underactuated_Knee_Stairs",       exe="stair_walker",    cwd="dir",   csv="result.csv",             period=None, steps="steps.csv"),
    dict(key="7_arm_swing",    dir="7_Underactuated_Knee_ArmSwing",     exe="arm_swing_walker",cwd="dir",   csv="result.csv",             period=None, steps="steps.csv"),
    dict(key="8_running",      dir="8_Underactuated_Knee_Running",      exe="biped_runner",    cwd="dir",   csv="result.csv",             period=None, steps="steps.csv"),
    dict(key="9_running_3d",   dir="9_Running_3D",                     exe="biped_runner_3d", cwd="dir",   csv="result.csv",             period=None, steps="steps.csv"),
    dict(key="10_backflip",   dir="10_Backflip_3D",                   exe="biped_backflip", cwd="dir",    csv="result.csv",             period=None, steps="summary.csv"),
]

TAIL_FRAC = 0.20     # fraction of the trajectory (from the end) used for invariants
RTOL      = 0.03     # relative tolerance (generous enough for cross-platform FP)
ATOL      = 2e-3     # absolute tolerance (dominates for near-zero means)
MIN_ROWS  = 100      # smoke threshold: the run must produce a real trajectory


def find_exe(model):
    base = ROOT / model["dir"] / "build"
    for sub in ("Release", "Debug", ""):
        for name in (model["exe"] + ".exe", model["exe"]):
            p = (base / sub / name) if sub else (base / name)
            if p.exists():
                return p
    return None


def run_model(model):
    exe = find_exe(model)
    if exe is None:
        raise FileNotFoundError(
            f"{model['key']}: executable not found under {model['dir']}/build "
            f"— build it first (cmake -S {model['dir']} -B {model['dir']}/build && "
            f"cmake --build {model['dir']}/build --config Release)")
    cwd = ROOT / model["dir"] / ("build" if model["cwd"] == "build" else "")
    out = (cwd / model["csv"]).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)   # model 4 needs ../data/
    subprocess.run([str(exe)], cwd=str(cwd), check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return out


def invariants(csv_path, uniform=False):
    """Limit-cycle invariants over the last TAIL_FRAC of the trajectory.

    Each coordinate is linearly detrended against time, giving two attractor
    properties that are phase-independent and drift-tolerant (so they work for
    both oscillating angles and steadily-advancing positions like x):
      * slope  — the mean drift rate d<coord>/dt (walking speed for x, ~0 for angles)
      * amp    — the peak-to-peak amplitude of the detrended oscillation

    uniform=True takes the tail by time and resamples it at equal intervals.  The
    run of model 5 is so short that its tail covers only about half a step; there
    the fit would otherwise depend on where the adaptive integrator put its
    points, which differs between compilers.
    """
    df = pd.read_csv(csv_path)
    state_cols = [c for c in df.columns if c != "time"]
    n = len(df)
    tail = df.iloc[int(n * (1.0 - TAIL_FRAC)):]
    if uniform:
        tt = df["time"].to_numpy(dtype=float)
        grid = np.linspace(tt[-1] - TAIL_FRAC * (tt[-1] - tt[0]), tt[-1], 2000)
        tail = pd.DataFrame({c: np.interp(grid, tt, df[c]) for c in df.columns})
    t = tail["time"].to_numpy(dtype=float)
    cols = {}
    for c in state_cols:
        y = tail[c].to_numpy(dtype=float)
        slope, intercept = np.polyfit(t, y, 1)
        resid = y - (slope * t + intercept)
        amp = float(np.max(resid) - np.min(resid))
        span = abs(float(slope) * (t[-1] - t[0]))
        if amp < 1e-6 and span < 1e-6:
            continue                       # constant coordinate → uninformative
        cols[c] = {"slope": float(slope), "amp": amp}
    return {"rows": n, "cols": cols}


def period_invariant(model):
    if not model["period"]:
        return None
    df = pd.read_csv(ROOT / model["dir"] / model["period"])
    per = df["period"].to_numpy(dtype=float)
    return float(np.mean(per[-3:]))


def step_invariants(model):
    if not model.get("steps"):
        return None
    df = pd.read_csv(ROOT / model["dir"] / model["steps"])
    if "H_takeoff" in df.columns:          # backflip: one row for the whole motion
        keys = ["t_flight", "rise", "H_takeoff", "torso_land", "peak_takeoff", "peak_land", "max_torque"]
        return {k: float(df.iloc[-1][k]) for k in keys}
    if "t_flight" in df.columns:           # running: the converged last step
        keys = ["period", "speed", "t_flight", "peak_force", "cot"]
        keys += [k for k in ("yaw_range", "roll_max") if k in df.columns]    # three-dimensional
        return {k: float(df.iloc[-1][k]) for k in keys}
    if "rise" not in df.columns:           # level walking: the converged last step
        return {k: float(df.iloc[-1][k]) for k in ("period", "speed", "cot", "mu_twist")}
    up = df[df["rise"] > 1e-9]
    last = up.iloc[-1]
    return {"height": float(up["rise"].sum()),
            **{k: float(last[k]) for k in ("period", "speed", "t_double")}}


def measure(model):
    out = run_model(model)
    # Models with steps.csv are judged by its per-step quantities only.
    inv = invariants(out, model.get("uniform", False)) if not model.get("steps") else {"rows": len(pd.read_csv(out)), "cols": {}}
    p = period_invariant(model)
    if p is not None:
        inv["period"] = p
    s = step_invariants(model)
    if s is not None:
        inv["steps"] = s
    return inv


def close(a, b):
    return bool(np.isclose(a, b, rtol=RTOL, atol=ATOL))


def compare(key, cur, gold):
    fails = []
    if cur["rows"] < MIN_ROWS:
        fails.append(f"produced only {cur['rows']} rows (< {MIN_ROWS}); run looks broken")
    if "period" in gold:
        if "period" not in cur:
            fails.append("period missing")
        elif not close(cur["period"], gold["period"]):
            fails.append(f"period {cur['period']:.6f} vs golden {gold['period']:.6f}")
    for k, g in gold.get("steps", {}).items():
        if k not in cur.get("steps", {}):
            fails.append(f"steps {k} missing")
        elif not close(cur["steps"][k], g):
            fails.append(f"steps {k}: {cur['steps'][k]:.6g} vs golden {g:.6g}")
    for c, g in gold["cols"].items():
        if c not in cur["cols"]:
            fails.append(f"col {c}: no longer present/informative")
            continue
        for stat in ("slope", "amp"):
            if not close(cur["cols"][c][stat], g[stat]):
                fails.append(f"col {c} {stat}: {cur['cols'][c][stat]:.6g} vs golden {g[stat]:.6g}")
    return fails


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--update", action="store_true", help="record current results as golden")
    args = ap.parse_args()

    if args.update:
        golden = {}
        for m in MODELS:
            print(f"[{m['key']}] running ...", flush=True)
            golden[m["key"]] = measure(m)
        GOLDEN.write_text(json.dumps(golden, indent=2))
        print(f"\nWrote {GOLDEN} ({len(golden)} models).")
        return 0

    if not GOLDEN.exists():
        print(f"golden file {GOLDEN} not found — run with --update first", file=sys.stderr)
        return 2

    golden = json.loads(GOLDEN.read_text())
    all_ok = True
    for m in MODELS:
        key = m["key"]
        try:
            cur = measure(m)
        except Exception as e:                       # missing exe, run error, etc.
            print(f"FAIL {key}: {e}")
            all_ok = False
            continue
        if key not in golden:
            print(f"WARN {key}: no golden entry (run --update)")
            continue
        fails = compare(key, cur, golden[key])
        if fails:
            all_ok = False
            print(f"FAIL {key}:")
            for f in fails:
                print(f"      - {f}")
        else:
            nc = len(golden[key]["cols"])
            extra = f", period={cur['period']:.5f}" if "period" in cur else ""
            if "steps" in cur:
                extra += "".join(f", {k}={v:.4f}" for k, v in cur["steps"].items())
            print(f"PASS {key}  ({nc} coords, {cur['rows']} rows{extra})")

    print()
    print("RESULT:", "all models passed" if all_ok else "FAILURES above")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())

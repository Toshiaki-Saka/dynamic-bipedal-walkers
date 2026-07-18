#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Analysis / plotting script for the C++ simulation results

[How to run (from the project root)]
    python .\compare.py

[Input]
    data/output.csv       — C++ simulation results

[Output]
    data/compare.png      — time-series plots of each state variable
    data/phase_plane.png  — phase plane (Th1, dTh1)
    Basic statistics printed to the console
"""

from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ── Column name definitions ──────────────────────────────────────────────────
COL = {
    "Th1":  "result_03",
    "Th2":  "result_04",
    "dTh1": "result_09",
    "dTh2": "result_10",
    "X":    "result_01",
    "Z":    "result_02",
}

def load(path: Path) -> pd.DataFrame:
    df = pd.read_csv(path)
    df.columns = ["time"] + [f"result_{i+1:02d}" for i in range(12)]
    return df

def main():
    script_dir = Path(__file__).resolve().parent
    csv_path = script_dir / "data" / "output.csv"

    if not csv_path.exists():
        raise FileNotFoundError(csv_path)

    df = load(csv_path)
    print(f"C++ rows : {len(df):,}   t=[{df.time.min():.4f}, {df.time.max():.4f}]")

    print("\n=== Basic statistics ===")
    print(f"{'var':>8}  {'min':>12}  {'max':>12}  {'final':>12}")
    print("-" * 54)
    for label, col in COL.items():
        v = df[col].values
        print(f"{label:>8}  {v.min():12.4f}  {v.max():12.4f}  {v[-1]:12.4f}")

    # ── Plots ─────────────────────────────────────────────────────────────────
    fig, axes = plt.subplots(3, 2, figsize=(14, 12))
    fig.suptitle("C++ Simulation — Passive Compass Walker (Semicircular Feet)")

    pairs = [
        ("Th1 [rad]",    "Th1"),
        ("Th2 [rad]",    "Th2"),
        ("dTh1 [rad/s]", "dTh1"),
        ("dTh2 [rad/s]", "dTh2"),
        ("X [m]",        "X"),
        ("Z [m]",        "Z"),
    ]
    for ax, (ylabel, key) in zip(axes.flat, pairs):
        col = COL[key]
        ax.plot(df["time"], df[col], "r-", lw=1.0)
        ax.set_xlabel("Time [s]")
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)

    plt.tight_layout()
    out_path = script_dir / "data" / "compare.png"
    fig.savefig(out_path, dpi=120)
    print(f"\nPlot saved: {out_path}")

    # ── Phase plane (Th1, dTh1) ────────────────────────────────────────────────
    fig2, ax2 = plt.subplots(figsize=(7, 6))
    ax2.plot(df[COL["Th1"]], df[COL["dTh1"]], "r-", lw=0.8)
    ax2.set_xlabel("Th1 [rad]")
    ax2.set_ylabel("dTh1 [rad/s]")
    ax2.set_title("Phase Plane (Th1, dTh1)")
    ax2.grid(True, alpha=0.3)
    out_phase = script_dir / "data" / "phase_plane.png"
    fig2.savefig(out_phase, dpi=120)
    print(f"Phase plane saved: {out_phase}")

if __name__ == "__main__":
    main()

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
DVA semicircular-foot walking robot animation
=============================================

Usage (from the project root):
    python analyze.py                          # display using output.csv
    python analyze.py --fps 60 --save walk.gif # save as GIF
    python analyze.py --save walk.mp4          # save as MP4 (requires ffmpeg)

CSV column mapping (corresponds to the MATLAB state vector):
    time
    result_01 = X   : x of the stance-foot semicircle center
    result_02 = Z   : z of the stance-foot semicircle center  (≈ 0)
    result_03 = Th1 : stance-leg angle [rad]
    result_04 = Th2 : swing-leg angle [rad]
    result_05 = Lw1 : stance-leg DVA displacement [m]
    result_06 = Lw2 : swing-leg DVA displacement [m]
    result_07..12   : velocities (unused in the animation)

Geometry:
    stance foot sole   = (X - R·sin(Th1),   Z - R·cos(Th1))
    hip                = (X + (L-R)·sin(Th1), Z + (L-R)·cos(Th1))
    swing ankle center = hip - (L-R)·(sin(Th2), cos(Th2))
    DVA mass 1         = stance ankle + (a-R+Lw1)·(sin(Th1), cos(Th1))
    DVA mass 2         = hip - (b-Lw2)·(sin(Th2), cos(Th2))
"""

import argparse
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.animation as animation

# ── Physical parameters (identical to parameter.hpp) ───────────────
L = 1.0
R = 0.178
a = 0.5
b = L - a   # 0.5

N_ARC = 80  # number of points approximating the semicircle


# ─────────────────────────────────────────────────────────────────
# Geometry computation
# ─────────────────────────────────────────────────────────────────

def foot_arc_xy(cx: float, cy: float, theta_leg: float):
    """Lower semicircular arc of the rolling foot (returns X, Y arrays)."""
    t = np.linspace(np.pi - theta_leg, 2.0 * np.pi - theta_leg, N_ARC)
    return cx + R * np.cos(t), cy + R * np.sin(t)


def compute_frame(row: pd.Series) -> dict:
    X   = float(row["result_01"])
    Z   = float(row["result_02"])
    Th1 = float(row["result_03"])
    Th2 = float(row["result_04"])
    Lw1 = float(row["result_05"])
    Lw2 = float(row["result_06"])

    # Hip
    xh = X + (L - R) * np.sin(Th1)
    zh = Z + (L - R) * np.cos(Th1)

    # Stance foot sole (leg drawing endpoint)
    xf1 = X - R * np.sin(Th1)
    zf1 = Z - R * np.cos(Th1)

    # Swing ankle center
    xc2 = xh - (L - R) * np.sin(Th2)
    zc2 = zh - (L - R) * np.cos(Th2)

    # Swing foot sole
    xf2 = xc2 - R * np.sin(Th2)
    zf2 = zc2 - R * np.cos(Th2)

    # DVA mass positions
    xw1 = X  + (a - R + Lw1) * np.sin(Th1)
    zw1 = Z  + (a - R + Lw1) * np.cos(Th1)
    xw2 = xh - (b - Lw2)     * np.sin(Th2)
    zw2 = zh - (b - Lw2)     * np.cos(Th2)

    # Foot arcs
    ax1, az1 = foot_arc_xy(X,   Z,   Th1)
    ax2, az2 = foot_arc_xy(xc2, zc2, Th2)

    return dict(
        xh=xh, zh=zh,
        xf1=xf1, zf1=zf1,
        xf2=xf2, zf2=zf2,
        xw1=xw1, zw1=zw1,
        xw2=xw2, zw2=zw2,
        ax1=ax1, az1=az1,
        ax2=ax2, az2=az2,
    )


# ─────────────────────────────────────────────────────────────────
# Animation construction
# ─────────────────────────────────────────────────────────────────

def build_animation(df: pd.DataFrame, fps: int = 30):
    # Ground height (stance foot sole in the first frame)
    row0      = df.iloc[0]
    ground_z  = float(row0["result_02"]) - R * np.cos(float(row0["result_03"]))

    # Sub-sample at real-time fps
    frame_dt    = 1.0 / fps
    frame_times = np.arange(df["time"].iloc[0], df["time"].iloc[-1], frame_dt)
    indices     = np.searchsorted(df["time"].values, frame_times)
    indices     = np.clip(indices, 0, len(df) - 1)
    frames_df   = df.iloc[indices].reset_index(drop=True)

    g0 = compute_frame(frames_df.iloc[0])

    # ── Figure / Axes ─────────────────────────────────────────────
    fig, ax = plt.subplots(figsize=(11, 5))
    fig.patch.set_facecolor("#0d1117")
    ax.set_facecolor("#0d1117")
    for spine in ax.spines.values():
        spine.set_color("#30363d")
    ax.tick_params(colors="#8b949e")
    ax.set_aspect("equal")

    y_lo = ground_z - 0.18
    y_hi = ground_z + 1.35
    ax.set_ylim(y_lo, y_hi)
    ax.set_xlim(g0["xh"] - 0.9, g0["xh"] + 0.7)
    ax.set_xlabel("x [m]", color="#8b949e")
    ax.set_ylabel("z [m]", color="#8b949e")
    ax.set_title("DVA Semicircular-Feet Walker", color="#e6edf3", fontsize=13)

    # Ground
    ground_line, = ax.plot([], [], color="#58a6ff", lw=2, zorder=1)

    # Legs (red = stance, blue = swing)
    leg1, = ax.plot([], [], color="#ff7b72", lw=3.5, solid_capstyle="round", zorder=4)
    leg2, = ax.plot([], [], color="#79c0ff", lw=2.5, solid_capstyle="round", zorder=4)

    # Semicircular foot arcs
    foot1, = ax.plot([], [], color="#ff7b72", lw=2.5, zorder=3)
    foot2, = ax.plot([], [], color="#79c0ff", lw=2.0, zorder=3)

    # Hip (large yellow dot)
    hip_dot, = ax.plot([], [], "o", color="#ffa657", ms=14, zorder=6, label="hip")

    # DVA masses (stance / swing)
    dva1, = ax.plot([], [], "o", color="#ff7b72", ms=9, zorder=5,
                    markeredgecolor="#e6edf3", markeredgewidth=0.8, label="DVA-stance")
    dva2, = ax.plot([], [], "o", color="#79c0ff", ms=9, zorder=5,
                    markeredgecolor="#e6edf3", markeredgewidth=0.8, label="DVA-swing")

    ax.legend(loc="upper right", framealpha=0.3, fontsize=9,
              labelcolor="#e6edf3", facecolor="#161b22")

    time_text = ax.text(0.02, 0.96, "", transform=ax.transAxes,
                        color="#e6edf3", fontsize=11, va="top",
                        fontfamily="monospace")

    # ── Update function ───────────────────────────────────────────
    def update(i: int):
        row = frames_df.iloc[i]
        g   = compute_frame(row)

        # Keep the camera following the hip
        cx = g["xh"]
        ax.set_xlim(cx - 0.9, cx + 0.7)

        ground_line.set_data([cx - 1.8, cx + 1.8], [ground_z, ground_z])

        # Stance leg: sole → hip
        leg1.set_data([g["xf1"], g["xh"]], [g["zf1"], g["zh"]])
        # Swing leg: sole → hip
        leg2.set_data([g["xf2"], g["xh"]], [g["zf2"], g["zh"]])

        foot1.set_data(g["ax1"], g["az1"])
        foot2.set_data(g["ax2"], g["az2"])

        hip_dot.set_data([g["xh"]], [g["zh"]])

        dva1.set_data([g["xw1"]], [g["zw1"]])
        dva2.set_data([g["xw2"]], [g["zw2"]])

        time_text.set_text(f"t = {float(row['time']):.3f} s")

        return (ground_line, leg1, leg2, foot1, foot2,
                hip_dot, dva1, dva2, time_text)

    ani = animation.FuncAnimation(
        fig, update,
        frames=len(frames_df),
        interval=int(1000 / fps),
        blit=True,
        repeat=False,
    )
    return fig, ani


# ─────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="DVA semicircular-foot walking animation")
    parser.add_argument("--csv",  default="output_cpp.csv",
                        help="CSV file name under data/ (default: output.csv)")
    parser.add_argument("--fps",  type=int, default=30,
                        help="animation FPS (default: 30)")
    parser.add_argument("--save", default=None,
                        help="save to a file (e.g. walk.gif, walk.mp4)")
    args = parser.parse_args()

    script_dir = Path(__file__).resolve().parent
    csv_path   = script_dir / "data" / args.csv

    if not csv_path.exists():
        raise FileNotFoundError(f"CSV not found: {csv_path}")

    print(f"Loading: {csv_path}")
    df = pd.read_csv(csv_path)
    print(f"  rows={len(df)},  time={df['time'].iloc[0]:.3f}..{df['time'].iloc[-1]:.3f} s")

    fig, ani = build_animation(df, fps=args.fps)

    if args.save:
        save_path = script_dir / "data" / args.save
        suffix    = save_path.suffix.lower()
        print(f"Saving: {save_path}")
        if suffix == ".mp4":
            writer = animation.FFMpegWriter(fps=args.fps, bitrate=2000)
        elif suffix == ".gif":
            writer = animation.PillowWriter(fps=args.fps)
        else:
            raise ValueError(f"Unsupported extension: {suffix}  (specify .mp4 or .gif)")
        ani.save(str(save_path), writer=writer)
        print("Saved.")
    else:
        plt.tight_layout()
        plt.show()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
visualize.py  –  Rimless-wheel visualization & animation
Generates the static figure and animation from the simulation results.

State columns in result.csv:
  0=x, 1=z, 2=th, 3=dx, 4=dz, 5=dth
  (x, z) : contact-foot position
  th      : stance-spoke angle [rad]
"""

import os
import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.animation as animation

# ── Physical parameters (match parameter.hpp) ─────────────────────────────────
L    = 1.0               # spoke length [m]
ALPH = np.pi / 4.0       # half inter-spoke angle  (8 spokes, spacing = 2π/8 = π/4)
PHI  = 0.1               # slope angle [rad]

# ── Paths ──────────────────────────────────────────────────────────────────────
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
CSV_PATH   = os.path.join(SCRIPT_DIR, "result.csv")

# ── Load simulation data ───────────────────────────────────────────────────────
print(f"Loading {CSV_PATH} ...")
df = pd.read_csv(CSV_PATH)
t  = df["time"].to_numpy()
q  = df[["0", "1", "2", "3", "4", "5"]].to_numpy()   # shape (N, 6)
print(f"  {len(t)} time steps  ({t[0]:.3f} – {t[-1]:.3f} s)")


# ── Geometry helpers ───────────────────────────────────────────────────────────
def hub_pos(qi):
    """Hub centre (x0, z0) from state row qi."""
    x0 = qi[0] + L * np.sin(qi[2])
    z0 = qi[1] + L * np.cos(qi[2])
    return x0, z0


def spoke_tips(qi):
    """
    8 spoke-tip coordinates, MATLAB-order:
      index 0 : th + 0*alph
      index 1 : th + 1*alph
      index 2 : th + 2*alph
      index 3 : th + 3*alph
      index 4 : th - 1*alph
      index 5 : th - 2*alph
      index 6 : th - 3*alph
      index 7 : th - 4*alph  ← contact/stance foot
    """
    x0, z0 = hub_pos(qi)
    th = qi[2]
    k_list = [0, 1, 2, 3, -1, -2, -3, -4]
    XRW = [x0 + L * np.sin(th + k * ALPH) for k in k_list]
    ZRW = [z0 + L * np.cos(th + k * ALPH) for k in k_list]
    return XRW, ZRW


# ── Static figures ─────────────────────────────────────────────────────────────
def plot_static_figures():
    os.makedirs(os.path.join(SCRIPT_DIR, "fig"), exist_ok=True)

    cmap = plt.rcParams["axes.prop_cycle"].by_key()["color"]
    c0   = cmap[0]

    # Angular position ─────────────────────────────────────────────────────────
    fig1, ax1 = plt.subplots(figsize=(8, 3.5))
    fig1.patch.set_facecolor("white")
    ax1.axhline(0, color=[0.7, 0.7, 0.7], lw=1.0)
    ax1.plot(t, q[:, 2], color=c0, lw=1.5)
    ax1.set_xlabel("Time [s]",                fontsize=14)
    ax1.set_ylabel("Angular position [rad]",  fontsize=14)
    ax1.set_xlim(0, 15)
    ax1.set_ylim(-0.4, 0.6)
    ax1.tick_params(labelsize=12)
    fig1.tight_layout()
    fig1.savefig(os.path.join(SCRIPT_DIR, "fig", "AngularPosition.png"), dpi=300)
    plt.close(fig1)

    # Angular velocity ─────────────────────────────────────────────────────────
    fig2, ax2 = plt.subplots(figsize=(8, 4))
    fig2.patch.set_facecolor("white")
    ax2.axhline(0, color=[0.7, 0.7, 0.7], lw=1.0)
    ax2.plot(t, q[:, 5], color=c0, lw=1.5)
    ax2.set_xlabel("Time [s]",                fontsize=14)
    ax2.set_ylabel("Angular velocity [rad/s]", fontsize=14)
    ax2.set_xlim(0, 15)
    ax2.set_ylim(0.4, 1.8)
    ax2.tick_params(labelsize=12)
    fig2.tight_layout()
    fig2.savefig(os.path.join(SCRIPT_DIR, "fig", "AngularVelocity.png"), dpi=300)
    plt.close(fig2)

    # Phase diagram ────────────────────────────────────────────────────────────
    fig3, ax3 = plt.subplots(figsize=(6, 6))
    fig3.patch.set_facecolor("white")
    ax3.axvline(0, color=[0.7, 0.7, 0.7], lw=1.0)
    ax3.plot(q[:, 2], q[:, 5], color=c0, lw=1.5)
    ax3.set_xlabel("θ₁ [rad]",      fontsize=14)
    ax3.set_ylabel("θ̇₁ [rad/s]",   fontsize=14)
    ax3.set_xlim(-0.4, 0.6)
    ax3.set_ylim(0.4, 1.8)
    ax3.set_aspect("equal")
    ax3.tick_params(labelsize=12)
    fig3.tight_layout()
    fig3.savefig(os.path.join(SCRIPT_DIR, "fig", "PhaseDiagram.png"), dpi=300)
    plt.close(fig3)

    print("Static figures saved to fig/")


# ── Animation ──────────────────────────────────────────────────────────────────
def create_animation(fps: int = 30, speed: float = 1.0):
    """
    Display rimless-wheel rolling-down-slope animation.

    Parameters
    ----------
    fps   : frames per second
    speed : playback speed multiplier (1.0 = real time)
    """
    tdiv  = t[1] - t[0]
    tskip = max(1, round(speed / (fps * tdiv)))
    indices = np.arange(0, len(t), tskip)
    print(f"Animation: {len(indices)} frames  (tskip={tskip}, fps={fps})")

    fig_an, ax = plt.subplots(figsize=(6.4, 5.4))
    fig_an.patch.set_facecolor("black")
    ax.set_facecolor("black")
    ax.set_aspect("equal")
    ax.set_xlabel("X [m]", fontsize=14, color="white")
    ax.set_ylabel("Z [m]", fontsize=14, color="white")
    ax.tick_params(labelsize=12, colors="white")
    for sp in ax.spines.values():
        sp.set_edgecolor("#555555")

    # ── Pre-create line artists ────────────────────────────────────────────────
    # Ground slope (white)
    ground_ln, = ax.plot([], [], color="white", lw=1.5)
    # Stance / contact spoke (red): hub → foot tip  (k = -4, index 7)
    stance_ln, = ax.plot([], [], color="red",   lw=2.0)
    # Blue half-spoke opposite stance (k = 0, index 0): hub → upper tip
    arm0_ln,   = ax.plot([], [], color="blue",  lw=2.0)
    # Blue full diameters (pairs that are π apart)
    arm1_ln,   = ax.plot([], [], color="blue",  lw=2.0)   # k=+1 ↔ k=-3
    arm2_ln,   = ax.plot([], [], color="blue",  lw=2.0)   # k=+2 ↔ k=-2
    arm3_ln,   = ax.plot([], [], color="blue",  lw=2.0)   # k=+3 ↔ k=-1

    artists = (ground_ln, stance_ln, arm0_ln, arm1_ln, arm2_ln, arm3_ln)

    def update(frame_i):
        qi       = q[frame_i]
        x0, z0   = hub_pos(qi)
        XRW, ZRW = spoke_tips(qi)

        # Ground line: passes through origin along slope, long enough for view
        half = abs(x0) + 4.0
        gx = np.array([-half * np.cos(PHI),  half * np.cos(PHI)])
        gz = np.array([ half * np.sin(PHI), -half * np.sin(PHI)])
        ground_ln.set_data(gx, gz)

        # Stance leg (red)
        stance_ln.set_data([x0, XRW[7]], [z0, ZRW[7]])

        # Opposite half-arm (blue, completes stance diameter)
        arm0_ln.set_data([x0, XRW[0]], [z0, ZRW[0]])

        # Three blue full diameters
        arm1_ln.set_data([XRW[1], XRW[6]], [ZRW[1], ZRW[6]])
        arm2_ln.set_data([XRW[2], XRW[5]], [ZRW[2], ZRW[5]])
        arm3_ln.set_data([XRW[3], XRW[4]], [ZRW[3], ZRW[4]])

        # Camera tracks wheel horizontally and follows slope vertically
        ax.set_xlim(x0 - 2.0, x0 + 2.0)
        ax.set_ylim(-x0 * np.tan(PHI) - 0.6, -x0 * np.tan(PHI) + 2.4)
        ax.set_title(f"Time = {t[frame_i]:.5f} [s]", fontsize=14, color="white")

        return artists

    ani = animation.FuncAnimation(
        fig_an,
        update,
        frames=indices,
        interval=1000 / fps,
        blit=False,
    )

    plt.show()


# ── Entry point ────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    # Optional CLI args: fps speed
    fps   = int(sys.argv[1])   if len(sys.argv) > 1 else 30
    speed = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0

    plot_static_figures()
    create_animation(fps=fps, speed=speed)

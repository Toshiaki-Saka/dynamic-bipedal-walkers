"""
visualize.py  —  Passive Walking Visualizer (Python version of gui.m)

Reads result.csv (and optionally energy.csv) and:
  1. Plots time-series of all 8 state variables + debug traces
  2. Shows an animated walking figure on the slope

Physical parameters must match parameter.hpp:
  m=5, mh=10, L=1, a=0.5, b=0.5, phi=0.05, g=9.81
"""

import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.lines import Line2D
from pathlib import Path

# ── Physical parameters (sync with parameter.hpp) ──────────────────────────
m   = 5.0
mh  = 10.0
L   = 1.0
a   = 0.5
b   = 0.5
phi = 0.05
g   = 9.81

# ── Load data ───────────────────────────────────────────────────────────────
base = Path(__file__).parent
df = pd.read_csv(base / "result.csv")
time    = df["time"].to_numpy()
result  = df[["result_1","result_2","result_3","result_4",
              "result_5","result_6","result_7","result_8"]].to_numpy()

try:
    edf    = pd.read_csv(base / "energy.csv")
    E_temp = edf["energy"].to_numpy()
    has_energy = True
except FileNotFoundError:
    has_energy = False

# ── Columns ─────────────────────────────────────────────────────────────────
x      = result[:, 0]   # stance-foot x
z      = result[:, 1]   # stance-foot z
theta1 = result[:, 2]   # stance-leg angle
theta2 = result[:, 3]   # swing-leg  angle
dx     = result[:, 4]
dz     = result[:, 5]
dth1   = result[:, 6]
dth2   = result[:, 7]

# ── Figure 1–8: time-series plots ───────────────────────────────────────────
series = [
    (x,      "x [m]"),
    (z,      "z [m]"),
    (theta1, "Angular position 1 θ₁ [rad]"),
    (theta2, "Angular position 2 θ₂ [rad]"),
    (dx,     "dx [m/s]"),
    (dz,     "dz [m/s]"),
    (dth1,   "dθ₁ [rad/s]"),
    (dth2,   "dθ₂ [rad/s]"),
]

fig_ts, axes_ts = plt.subplots(4, 2, figsize=(12, 10), sharex=True)
fig_ts.suptitle("State Variables vs Time", fontsize=13)
for ax, (data, label) in zip(axes_ts.flat, series):
    ax.plot(time, data, lw=0.8)
    ax.set_ylabel(label, fontsize=8)
    ax.grid(True, lw=0.4)
axes_ts.flat[-1].set_xlabel("Time [s]")
axes_ts.flat[-2].set_xlabel("Time [s]")
plt.tight_layout()

# ── Figure 9: debug (theta1 + theta2 - 2*phi) ───────────────────────────────
fig9, ax9 = plt.subplots(figsize=(8, 3))
ax9.plot(time, theta1 + theta2 - 2*phi, lw=0.8)
ax9.set_xlabel("Time [s]")
ax9.set_ylabel("θ₁ + θ₂ − 2φ [rad]  (heel-strike condition)")
ax9.set_title("Debug: heel-strike condition")
ax9.grid(True)
plt.tight_layout()

# ── Figure 11: phase portrait theta1 ────────────────────────────────────────
fig11, ax11 = plt.subplots(figsize=(5, 5))
ax11.plot(theta1, dth1, lw=0.6)
ax11.set_xlabel("θ₁ [rad]")
ax11.set_ylabel("dθ₁ [rad/s]")
ax11.set_title("Phase Portrait (θ₁)")
ax11.grid(True)
plt.tight_layout()

# ── Figure 12: energy ────────────────────────────────────────────────────────
if has_energy:
    fig12, ax12 = plt.subplots(figsize=(8, 3))
    ax12.plot(edf["time"], E_temp, lw=0.8, color="tab:orange")
    ax12.set_xlabel("Time [s]")
    ax12.set_ylabel("Total Energy [J]")
    ax12.set_title("Mechanical Energy")
    ax12.grid(True)
    plt.tight_layout()

# ── Animation speed (1.0 = realtime, 2.0 = 2× faster, etc.) ────────────────
SPEED = 3.0

# ── Downsample for animation (≈1 kHz → every 10th ≈ 0.001 s) ───────────────
step = max(1, round(10 * SPEED))
idx  = np.arange(0, len(time), step)
T    = time[idx]
R    = result[idx]

# ── Compute joint / CoM positions (world frame) ──────────────────────────────
xs = R[:, 0];  zs = R[:, 1]
t1 = R[:, 2];  t2 = R[:, 3]

hip_x = xs + L * np.sin(t1)          # hip
hip_z = zs + L * np.cos(t1)

st_com_x = xs + a * np.sin(t1)       # stance-leg CoM
st_com_z = zs + a * np.cos(t1)

sw_com_x = hip_x - b * np.sin(t2)   # swing-leg CoM
sw_com_z = hip_z - b * np.cos(t2)

sw_foot_x = hip_x - 2*b * np.sin(t2)  # swing foot
sw_foot_z = hip_z - 2*b * np.cos(t2)

# ── Figure 13: walking animation (world frame, slope shown as-is) ─────────────
fig_anim, ax_anim = plt.subplots(figsize=(10, 6))
fig_anim.patch.set_facecolor("black")
ax_anim.set_facecolor("black")
ax_anim.set_aspect("equal")
ax_anim.tick_params(colors="white")
ax_anim.xaxis.label.set_color("white")
ax_anim.yaxis.label.set_color("white")
for sp in ax_anim.spines.values():
    sp.set_edgecolor("#555555")

# Slope reference line passing through the initial stance foot position
# slope equation: z_slope(x) = zs[0] - tan(phi) * (x - xs[0])
slope_offset = zs[0] + np.tan(phi) * xs[0]
slope_x_range = np.array([xs.min() - 1.0, xs.max() + 1.0])
slope_z_range = slope_offset - np.tan(phi) * slope_x_range
slope_line, = ax_anim.plot(slope_x_range, slope_z_range, color="white", lw=3, zorder=1)

# Body segments (initialised empty)
ln_stance_lower, = ax_anim.plot([], [], "r-", lw=3.0, zorder=3)   # stance foot → CoM
ln_stance_upper, = ax_anim.plot([], [], "r-", lw=3.0, zorder=3)   # stance CoM → hip
ln_swing_upper,  = ax_anim.plot([], [], "b-", lw=2.5, zorder=3)   # hip → swing CoM
ln_swing_lower,  = ax_anim.plot([], [], "b-", lw=2.5, zorder=3)   # swing CoM → foot
dot_hip, = ax_anim.plot([], [], "o", color="white", ms=6, zorder=4)
title_txt = ax_anim.set_title("", fontsize=11, color="white")
ax_anim.set_xlabel("x [m]", color="white")
ax_anim.set_ylabel("z [m]", color="white")

def init():
    for ln in (ln_stance_upper, ln_stance_lower, ln_swing_upper, ln_swing_lower, dot_hip):
        ln.set_data([], [])
    return ln_stance_upper, ln_stance_lower, ln_swing_upper, ln_swing_lower, dot_hip, title_txt

def update(frame):
    i = frame
    # stance leg: foot → CoM → hip  (world x,z)
    ln_stance_lower.set_data([xs[i], st_com_x[i]], [zs[i], st_com_z[i]])
    ln_stance_upper.set_data([st_com_x[i], hip_x[i]], [st_com_z[i], hip_z[i]])
    # swing leg: hip → CoM → foot
    ln_swing_upper.set_data([hip_x[i], sw_com_x[i]], [hip_z[i], sw_com_z[i]])
    ln_swing_lower.set_data([sw_com_x[i], sw_foot_x[i]], [sw_com_z[i], sw_foot_z[i]])
    dot_hip.set_data([hip_x[i]], [hip_z[i]])

    # Camera follows the walker horizontally
    cx = hip_x[i]
    cz = slope_offset - np.tan(phi) * cx   # z on slope at current x
    ax_anim.set_xlim(cx - 1.5, cx + 1.5)
    ax_anim.set_ylim(cz - 0.6, cz + 1.8)

    # Update slope line to fill the current view
    sx = np.array([cx - 1.5, cx + 1.5])
    sz = slope_offset - np.tan(phi) * sx
    slope_line.set_data(sx, sz)

    title_txt.set_text(f"Passive Walking on slope φ={phi}  —  t = {T[i]:.3f} s")
    return ln_stance_upper, ln_stance_lower, ln_swing_upper, ln_swing_lower, dot_hip, title_txt, slope_line

n_frames = len(T)
ani = animation.FuncAnimation(
    fig_anim, update, frames=n_frames,
    init_func=init, interval=20, blit=False
)

plt.show()

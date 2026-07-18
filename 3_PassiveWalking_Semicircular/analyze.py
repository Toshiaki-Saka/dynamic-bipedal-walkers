"""
analyze.py — Passive Walking: plots & down-slope animation

Reads result.csv and produces:
  1. Time-series plots of the 8 state variables
  2. Plot of the debug quantity (theta1 + theta2 - 2*phi)
  3. Energy plot if energy.csv is present
  4. Walking animation down the slope (black background, semicircular feet)

Parameters are kept in sync with parameter.hpp:
  m=5, mh=10, L=1, a=0.5, b=0.5, phi=0.05, g=9.81
"""

import numpy as np
import pandas as pd
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from pathlib import Path

matplotlib.rcParams["font.family"] = ["DejaVu Sans", "sans-serif"]

# ── Physical parameters ──────────────────────────────────────────────────────
L   = 1.0
a   = 0.5
b   = 0.5
phi = 0.05      # slope angle [rad]
R   = 0.2       # semicircular foot radius [m]

# ── Load CSV ─────────────────────────────────────────────────────────────────
base = Path(__file__).parent
df = pd.read_csv(base / "result.csv")

time   = df["time"].to_numpy()
result = df[["col1","col2","col3","col4",
             "col5","col6","col7","col8"]].to_numpy()

try:
    edf = pd.read_csv(base / "energy.csv")
    E_arr = edf["energy"].to_numpy()
    has_energy = True
except FileNotFoundError:
    has_energy = False

x      = result[:, 0]   # stance foot x
z      = result[:, 1]   # stance foot z
theta1 = result[:, 2]   # stance-leg angle [rad]
theta2 = result[:, 3]   # swing-leg  angle [rad]
dx     = result[:, 4]
dz     = result[:, 5]
dth1   = result[:, 6]
dth2   = result[:, 7]

# ════════════════════════════════════════════════════════════════════════════
# 1. Time-series plots (8 state variables)
# ════════════════════════════════════════════════════════════════════════════
series_labels = [
    ("x [m]",           x),
    ("z [m]",           z),
    ("theta1 [rad]",    theta1),
    ("theta2 [rad]",    theta2),
    ("dx [m/s]",        dx),
    ("dz [m/s]",        dz),
    ("dtheta1 [rad/s]", dth1),
    ("dtheta2 [rad/s]", dth2),
]

fig_ts, axes_ts = plt.subplots(4, 2, figsize=(12, 10), sharex=True)
fig_ts.suptitle("State Variables vs Time", fontsize=13)
for ax, (lbl, dat) in zip(axes_ts.flat, series_labels):
    ax.plot(time, dat, lw=0.8)
    ax.set_ylabel(lbl, fontsize=9)
    ax.grid(True, lw=0.4)
for ax in axes_ts[-1]:
    ax.set_xlabel("Time [s]")
plt.tight_layout()

# ════════════════════════════════════════════════════════════════════════════
# 2. Debug: theta1 + theta2 - 2*phi (heel-strike condition)
# ════════════════════════════════════════════════════════════════════════════
fig_dbg, ax_dbg = plt.subplots(figsize=(8, 3))
ax_dbg.plot(time, theta1 + theta2 - 2*phi, lw=0.8, color="tab:purple")
ax_dbg.set_xlabel("Time [s]")
ax_dbg.set_ylabel("theta1 + theta2 - 2*phi [rad]")
ax_dbg.set_title("Debug: heel-strike condition")
ax_dbg.grid(True)
plt.tight_layout()

# ════════════════════════════════════════════════════════════════════════════
# 3. Energy (if available)
# ════════════════════════════════════════════════════════════════════════════
if has_energy:
    fig_e, ax_e = plt.subplots(figsize=(8, 3))
    ax_e.plot(edf["time"], E_arr, lw=0.8, color="tab:orange")
    ax_e.set_xlabel("Time [s]")
    ax_e.set_ylabel("Total Energy [J]")
    ax_e.set_title("Mechanical Energy")
    ax_e.grid(True)
    plt.tight_layout()

# ════════════════════════════════════════════════════════════════════════════
# 4. Animation
# ════════════════════════════════════════════════════════════════════════════

# ── Downsample (from ~300 kHz raw data to about 1 kHz) ──────────────────────
step = max(1, len(time) // 2000)
idx  = np.arange(0, len(time), step)
T    = time[idx]
xs   = x[idx];      zs = z[idx]
t1   = theta1[idx]; t2 = theta2[idx]

# ── Joint / center-of-mass coordinates ──────────────────────────────────────
#   state: (xs, zs) = stance-foot tip (stance foot)
#   theta1: stance-leg angle, theta2: swing-leg angle
hip_x    = xs + L * np.sin(t1)
hip_z    = zs + L * np.cos(t1)

st_com_x = xs  + a * np.sin(t1)
st_com_z = zs  + a * np.cos(t1)

sw_com_x = hip_x - b * np.sin(t2)
sw_com_z = hip_z - b * np.cos(t2)

sw_ft_x  = hip_x - L * np.sin(t2)   # = hip - 2b*sin(t2)
sw_ft_z  = hip_z - L * np.cos(t2)

# Slope reference: z_slope = z_offset - tan(phi)*x  (xs, zs are always on the slope)
slope_z_offset = zs[0] + np.tan(phi) * xs[0]   # ≈ 0

# ── Semicircular-foot arc ───────────────────────────────────────────────────
#   Arc angle range: 3.64 to 5.78 rad (≈ pi+0.5 to 2pi-0.5) → lower semicircle
ARC_BASE = np.linspace(3.64, 5.78, 80)

def stance_arc(i):
    """Semicircular foot of the stance leg (x, z)"""
    cx = xs[i] + R * np.sin(t1[i])
    cz = zs[i] + R * np.cos(t1[i])
    ang = ARC_BASE - t1[i]
    return cx + R * np.cos(ang), cz + R * np.sin(ang)

def swing_arc(i):
    """Semicircular foot of the swing leg (x, z)"""
    cx = hip_x[i] - (L - R) * np.sin(t2[i])
    cz = hip_z[i] - (L - R) * np.cos(t2[i])
    ang = ARC_BASE - t2[i]
    return cx + R * np.cos(ang), cz + R * np.sin(ang)

# ── Figure setup ─────────────────────────────────────────────────────────────
fig_anim = plt.figure(figsize=(10, 6))
fig_anim.patch.set_facecolor("black")
ax = fig_anim.add_subplot(111)
ax.set_facecolor("black")
ax.set_aspect("equal")
ax.tick_params(colors="white")
ax.xaxis.label.set_color("white")
ax.yaxis.label.set_color("white")
for sp in ax.spines.values():
    sp.set_edgecolor("#555555")

# ── Slope line ───────────────────────────────────────────────────────────────
ln_slope, = ax.plot([], [], color="white", lw=2.5, zorder=1)

# ── Stance leg (red) ─────────────────────────────────────────────────────────
ln_st_lo,  = ax.plot([], [], "r-", lw=3.0, zorder=3)   # foot tip → CoM
ln_st_hi,  = ax.plot([], [], "r-", lw=3.0, zorder=3)   # CoM → hip
ln_st_arc, = ax.plot([], [], "r-", lw=2.5, zorder=4)   # semicircular foot

# ── Swing leg (blue) ─────────────────────────────────────────────────────────
ln_sw_hi,  = ax.plot([], [], "b-", lw=2.5, zorder=3)   # hip → CoM
ln_sw_lo,  = ax.plot([], [], "b-", lw=2.5, zorder=3)   # CoM → foot tip
ln_sw_arc, = ax.plot([], [], "b-", lw=2.5, zorder=4)   # semicircular foot

# ── Hip marker ───────────────────────────────────────────────────────────────
dot_hip, = ax.plot([], [], "o", color="white", ms=7, zorder=5)

title_txt = ax.set_title("", fontsize=12, color="white")
ax.set_xlabel("x [m]", color="white")
ax.set_ylabel("z [m]", color="white")

ALL_ARTISTS = (ln_st_lo, ln_st_hi, ln_st_arc,
               ln_sw_hi, ln_sw_lo, ln_sw_arc,
               dot_hip, ln_slope, title_txt)

def init():
    for art in ALL_ARTISTS[:-1]:
        art.set_data([], [])
    return ALL_ARTISTS

def update(frame):
    i = frame

    # Stance leg
    ln_st_lo.set_data([xs[i],      st_com_x[i]], [zs[i],      st_com_z[i]])
    ln_st_hi.set_data([st_com_x[i], hip_x[i]],  [st_com_z[i], hip_z[i]])
    # Swing leg
    ln_sw_hi.set_data([hip_x[i],  sw_com_x[i]], [hip_z[i],   sw_com_z[i]])
    ln_sw_lo.set_data([sw_com_x[i], sw_ft_x[i]], [sw_com_z[i], sw_ft_z[i]])
    # Semicircular feet
    sax, saz = stance_arc(i)
    ln_st_arc.set_data(sax, saz)
    wax, waz = swing_arc(i)
    ln_sw_arc.set_data(wax, waz)
    # Hip
    dot_hip.set_data([hip_x[i]], [hip_z[i]])

    # Keep the camera following the hip
    cx = hip_x[i]
    cz = slope_z_offset - np.tan(phi) * cx   # z on the slope
    ax.set_xlim(cx - 1.0, cx + 1.0)
    ax.set_ylim(cz - 0.3, cz + 1.5)

    # Update the slope line to match the camera width
    sx = np.array([cx - 1.0, cx + 1.0])
    sz = slope_z_offset - np.tan(phi) * sx
    ln_slope.set_data(sx, sz)

    title_txt.set_text(f"Passive Walking (slope phi={phi} rad)   t = {T[i]:.3f} s")
    return ALL_ARTISTS

n_frames = len(T)
ani = animation.FuncAnimation(
    fig_anim, update, frames=n_frames,
    init_func=init, interval=20, blit=False
)

plt.show()

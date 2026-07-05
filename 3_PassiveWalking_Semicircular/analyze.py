"""
analyze.py — Passive Walking: グラフ表示 & 斜面アニメーション

result.csv を読み込み:
  1. 状態変数 8 本の時系列グラフ
  2. デバッグ量 (theta1 + theta2 - 2*phi) のグラフ
  3. energy.csv があればエネルギーグラフ
  4. 斜面を下る歩行アニメーション (黒背景・半円足付き)

パラメータは parameter.hpp と同期:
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
# 1. 時系列グラフ (8 状態変数)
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
# 2. デバッグ: theta1 + theta2 - 2*phi (踵接地条件)
# ════════════════════════════════════════════════════════════════════════════
fig_dbg, ax_dbg = plt.subplots(figsize=(8, 3))
ax_dbg.plot(time, theta1 + theta2 - 2*phi, lw=0.8, color="tab:purple")
ax_dbg.set_xlabel("Time [s]")
ax_dbg.set_ylabel("theta1 + theta2 - 2*phi [rad]")
ax_dbg.set_title("Debug: heel-strike condition")
ax_dbg.grid(True)
plt.tight_layout()

# ════════════════════════════════════════════════════════════════════════════
# 3. エネルギー (あれば)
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
# 4. アニメーション
# ════════════════════════════════════════════════════════════════════════════

# ── ダウンサンプル (元データ ~300 kHz → 1 kHz 相当に) ──────────────────────
step = max(1, len(time) // 2000)
idx  = np.arange(0, len(time), step)
T    = time[idx]
xs   = x[idx];      zs = z[idx]
t1   = theta1[idx]; t2 = theta2[idx]

# ── 関節・重心の座標 ─────────────────────────────────────────────────────────
#   state: (xs, zs) = 支持脚先端 (stance foot)
#   theta1: 支持脚傾き, theta2: 遊脚傾き
hip_x    = xs + L * np.sin(t1)
hip_z    = zs + L * np.cos(t1)

st_com_x = xs  + a * np.sin(t1)
st_com_z = zs  + a * np.cos(t1)

sw_com_x = hip_x - b * np.sin(t2)
sw_com_z = hip_z - b * np.cos(t2)

sw_ft_x  = hip_x - L * np.sin(t2)   # = hip - 2b*sin(t2)
sw_ft_z  = hip_z - L * np.cos(t2)

# 斜面の基準: z_slope = z_offset - tan(phi)*x  (xs, zs は常に斜面上)
slope_z_offset = zs[0] + np.tan(phi) * xs[0]   # ≈ 0

# ── 半円足アーク ────────────────────────────────────────────────────────────
#   円弧角度範囲: 3.64 〜 5.78 rad (≒ pi+0.5 〜 2pi-0.5) → 下半円
ARC_BASE = np.linspace(3.64, 5.78, 80)

def stance_arc(i):
    """支持脚の半円足 (x, z)"""
    cx = xs[i] + R * np.sin(t1[i])
    cz = zs[i] + R * np.cos(t1[i])
    ang = ARC_BASE - t1[i]
    return cx + R * np.cos(ang), cz + R * np.sin(ang)

def swing_arc(i):
    """遊脚の半円足 (x, z)"""
    cx = hip_x[i] - (L - R) * np.sin(t2[i])
    cz = hip_z[i] - (L - R) * np.cos(t2[i])
    ang = ARC_BASE - t2[i]
    return cx + R * np.cos(ang), cz + R * np.sin(ang)

# ── Figure 設定 ──────────────────────────────────────────────────────────────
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

# ── 斜面ライン ───────────────────────────────────────────────────────────────
ln_slope, = ax.plot([], [], color="white", lw=2.5, zorder=1)

# ── 支持脚 (赤) ──────────────────────────────────────────────────────────────
ln_st_lo,  = ax.plot([], [], "r-", lw=3.0, zorder=3)   # 脚先 → 重心
ln_st_hi,  = ax.plot([], [], "r-", lw=3.0, zorder=3)   # 重心 → 腰
ln_st_arc, = ax.plot([], [], "r-", lw=2.5, zorder=4)   # 半円足

# ── 遊脚 (青) ────────────────────────────────────────────────────────────────
ln_sw_hi,  = ax.plot([], [], "b-", lw=2.5, zorder=3)   # 腰 → 重心
ln_sw_lo,  = ax.plot([], [], "b-", lw=2.5, zorder=3)   # 重心 → 脚先
ln_sw_arc, = ax.plot([], [], "b-", lw=2.5, zorder=4)   # 半円足

# ── 腰マーカー ───────────────────────────────────────────────────────────────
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

    # 支持脚
    ln_st_lo.set_data([xs[i],      st_com_x[i]], [zs[i],      st_com_z[i]])
    ln_st_hi.set_data([st_com_x[i], hip_x[i]],  [st_com_z[i], hip_z[i]])
    # 遊脚
    ln_sw_hi.set_data([hip_x[i],  sw_com_x[i]], [hip_z[i],   sw_com_z[i]])
    ln_sw_lo.set_data([sw_com_x[i], sw_ft_x[i]], [sw_com_z[i], sw_ft_z[i]])
    # 半円足
    sax, saz = stance_arc(i)
    ln_st_arc.set_data(sax, saz)
    wax, waz = swing_arc(i)
    ln_sw_arc.set_data(wax, waz)
    # 腰
    dot_hip.set_data([hip_x[i]], [hip_z[i]])

    # カメラを腰に追従
    cx = hip_x[i]
    cz = slope_z_offset - np.tan(phi) * cx   # 斜面上の z
    ax.set_xlim(cx - 1.0, cx + 1.0)
    ax.set_ylim(cz - 0.3, cz + 1.5)

    # 斜面ラインをカメラ幅に合わせて更新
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

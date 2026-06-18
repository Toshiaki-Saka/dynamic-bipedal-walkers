"""
animate_robot.py
Reads result.csv / lambda.csv / input.csv produced by the C++ simulation and
displays:
  - 8 static graph figures
  - a walking animation
"""

import os
import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.animation as animation

# ── Robot parameters (must match parameter.hpp) ───────────────────────────────
L1 = 0.5   # shank length [m]
L2 = 0.5   # thigh length [m]
R  = 0.5   # foot radius [m]

# ── Load CSV data ──────────────────────────────────────────────────────────────
BASE = os.path.dirname(os.path.abspath(__file__))
result = pd.read_csv(os.path.join(BASE, 'result.csv'))
lam    = pd.read_csv(os.path.join(BASE, 'lambda.csv'))
inp    = pd.read_csv(os.path.join(BASE, 'input.csv'))

time = result['time'].values

# State variables  (result_0..11 = MATLAB result(:,1)..result(:,12))
x   = result['result_0'].values   # stance-foot contact x
y   = result['result_1'].values   # stance-foot contact y
q1  = result['result_2'].values   # theta1  (stance shank angle)
q2  = result['result_3'].values   # theta2  (stance thigh angle)
q3  = result['result_4'].values   # theta3  (swing  thigh angle)
q4  = result['result_5'].values   # theta4  (swing  shank angle)
dx  = result['result_6'].values
dy  = result['result_7'].values
dq1 = result['result_8'].values
dq2 = result['result_9'].values
dq3 = result['result_10'].values
dq4 = result['result_11'].values

l2 = lam['l2'].values
l4 = lam['l4'].values

u1 = inp['u1'].values
u2 = inp['u2'].values
u3 = inp['u3'].values

# ── Forward kinematics ────────────────────────────────────────────────────────
xk1 = x  + L1 * np.sin(q1)                         # knee1 x
yk1 = y  + L1 * np.cos(q1)                         # knee1 y
xh  = xk1 + L2 * np.sin(q2)                        # hip x
yh  = yk1 + L2 * np.cos(q2)                        # hip y
xk2 = xh  - L2 * np.sin(q3)                        # knee2 x
yk2 = yh  - L2 * np.cos(q3)                        # knee2 y
xf2 = xk2 - L1 * np.sin(q4)                        # foot2 x
yf2 = yk2 - L1 * np.cos(q4)                        # foot2 y

# Lowest point of leg-2 foot arc (matches MATLAB figure 9)
lowest_leg2 = yh - L2*np.cos(q3) - (L1 - R)*np.cos(q4) - R

# ── Foot arc helper ───────────────────────────────────────────────────────────
def foot_arc(xc, yc, angle, n=60):
    """Arc of radius R centred at (xc,yc); arc parameter from 4.45-angle to 5.0-angle."""
    t = np.linspace(4.45 - angle, 5.0 - angle, n)
    return xc + R * np.cos(t), yc + R * np.sin(t)

# ── Static plots ──────────────────────────────────────────────────────────────
def new_fig(num, title=''):
    fig = plt.figure(num, figsize=(7, 4))
    fig.clf()
    ax = fig.add_subplot(111)
    ax.set_title(title)
    ax.grid(True)
    return fig, ax

# Fig 1 – joint angles
_, ax = new_fig(1, 'Joint angles')
ax.plot(time, q1, label='q1 (stance shank)')
ax.plot(time, q2, label='q2 (stance thigh)')
ax.plot(time, q3, label='q3 (swing thigh)')
ax.plot(time, q4, label='q4 (swing shank)')
ax.set_xlabel('Time [s]');  ax.set_ylabel('Angle [rad]');  ax.legend()

# Fig 2 – angular velocities
_, ax = new_fig(2, 'Angular velocities')
ax.plot(time, dq1, label='dq1')
ax.plot(time, dq2, label='dq2')
ax.plot(time, dq3, label='dq3')
ax.plot(time, dq4, label='dq4')
ax.set_xlabel('Time [s]');  ax.set_ylabel('Angular velocity [rad/s]');  ax.legend()

# Fig 3 – reaction forces
_, ax = new_fig(3, 'Reaction forces')
ax.plot(time, l2, label='lambda2')
ax.plot(time, l4, label='lambda4')
ax.set_xlabel('Time [s]');  ax.set_ylabel('Reaction force [N]');  ax.legend()

# Fig 4 – phase portrait q1 / dq1
_, ax = new_fig(4, 'Phase portrait  q1 vs dq1')
ax.plot(q1, dq1)
ax.set_xlabel('q1 [rad]');  ax.set_ylabel('dq1 [rad/s]')

# Fig 5 – stance foot position
_, ax = new_fig(5, 'Stance-foot contact position')
ax.plot(time, x, label='x')
ax.plot(time, y, label='y')
ax.set_xlabel('Time [s]');  ax.set_ylabel('Position [m]');  ax.legend()

# Fig 6 – inter-segment angle differences
_, ax = new_fig(6, 'Inter-segment angle differences')
ax.plot(time, q1 - q2, label='q1-q2')
ax.plot(time, q2 - q3, label='q2-q3')
ax.plot(time, q3 - q4, label='q3-q4')
ax.set_xlabel('Time [s]');  ax.set_ylabel('[rad]');  ax.legend()

# Fig 7 – input torques
_, ax = new_fig(7, 'Input torques')
ax.plot(time, u1, label='u1')
ax.plot(time, u2, label='u2')
ax.plot(time, u3, label='u3')
ax.set_xlabel('Time [s]');  ax.set_ylabel('Torque [N·m]');  ax.legend()

# Fig 8 – lowest point of leg-2 foot
_, ax = new_fig(8, 'Lowest point of Leg-2 foot')
ax.plot(time, lowest_leg2)
ax.set_xlabel('Time [s]');  ax.set_ylabel('[m]')

plt.tight_layout()

# ── Animation ─────────────────────────────────────────────────────────────────
# Down-sample: aim for ~25 fps with a 40 ms per-frame interval
dt      = time[1] - time[0] if len(time) > 1 else 0.01
SKIP    = max(1, round(0.04 / dt))          # keep every SKIP-th row
idx     = np.arange(0, len(time), SKIP)

fig_a = plt.figure(10, figsize=(9, 6), facecolor='black')
ax_a  = fig_a.add_subplot(111, facecolor='black')

# Static ground
ax_a.plot([-5, 20], [0, 0], color='white', linewidth=2)

# Animated line objects
ln_sh1,  = ax_a.plot([], [], 'r',  linewidth=2.5)   # stance shank
ln_th1,  = ax_a.plot([], [], 'r',  linewidth=2.5)   # stance thigh
ln_th2,  = ax_a.plot([], [], 'b',  linewidth=2.0)   # swing thigh
ln_sh2,  = ax_a.plot([], [], 'b',  linewidth=2.0)   # swing shank
ln_ft1,  = ax_a.plot([], [], 'r',  linewidth=2.0)   # stance foot arc
ln_ft2,  = ax_a.plot([], [], 'b',  linewidth=2.0)   # swing  foot arc
mk_kn1,  = ax_a.plot([], [], 'or', markersize=6)    # stance knee
mk_hip,  = ax_a.plot([], [], 'ob', markersize=8)    # hip
mk_kn2,  = ax_a.plot([], [], 'ob', markersize=6)    # swing knee

for spine in ax_a.spines.values():
    spine.set_edgecolor('white')
ax_a.tick_params(colors='white')
ax_a.xaxis.label.set_color('white')
ax_a.yaxis.label.set_color('white')

time_txt = ax_a.set_title('', color='white', fontsize=10)
ax_a.set_aspect('equal')

_artists = (ln_sh1, ln_th1, ln_th2, ln_sh2,
            ln_ft1, ln_ft2, mk_kn1, mk_hip, mk_kn2, time_txt)

def _init():
    for a in _artists[:-1]:
        a.set_data([], [])
    time_txt.set_text('')
    return _artists

def _update(frame):
    i = idx[frame]

    # Link segments
    ln_sh1.set_data([x[i],   xk1[i]], [y[i],   yk1[i]])
    ln_th1.set_data([xk1[i], xh[i]],  [yk1[i], yh[i]])
    ln_th2.set_data([xh[i],  xk2[i]], [yh[i],  yk2[i]])
    ln_sh2.set_data([xk2[i], xf2[i]], [yk2[i], yf2[i]])

    # Foot arc centres (formula matches animation.m exactly)
    xc1 = xh[i] - L2*np.sin(q2[i]) - (L1 - R)*np.sin(q1[i])
    yc1 = yh[i] - L2*np.cos(q2[i]) - (L1 - R)*np.cos(q1[i])
    xa1, ya1 = foot_arc(xc1, yc1, q1[i])
    ln_ft1.set_data(xa1, ya1)

    xc2 = xh[i] - L2*np.sin(q3[i]) - (L1 - R)*np.sin(q4[i])
    yc2 = yh[i] - L2*np.cos(q3[i]) - (L1 - R)*np.cos(q4[i])
    xa2, ya2 = foot_arc(xc2, yc2, q4[i])
    ln_ft2.set_data(xa2, ya2)

    # Joint markers
    mk_kn1.set_data([xk1[i]], [yk1[i]])
    mk_hip.set_data([xh[i]],  [yh[i]])
    mk_kn2.set_data([xk2[i]], [yk2[i]])

    # Follow hip
    ax_a.set_xlim(xh[i] - 0.7, xh[i] + 0.7)
    ax_a.set_ylim(-0.1, 1.25)
    time_txt.set_text(f'Time = {time[i]:.3f} [s]')

    return _artists

anim_obj = animation.FuncAnimation(
    fig_a, _update, frames=len(idx),
    init_func=_init, blit=False, interval=20
)

plt.show()

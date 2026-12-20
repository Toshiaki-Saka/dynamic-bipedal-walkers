"""
analyze.py
Reads the CSV files written by biped_runner and displays
  - a stroboscopic view of the robot
  - joint angles, torques, ground reaction force, CoM height, energy
  - a running animation

  python analyze.py                  # show on screen
  python analyze.py --save DIR       # write PNG files to DIR, no window
  python analyze.py --save DIR --gif # additionally write running.gif

All dynamics quantities come from the C++ program; only the link positions are
recomputed here for drawing.
"""

import argparse
import os

import numpy as np
import pandas as pd

ap = argparse.ArgumentParser()
ap.add_argument('--save', metavar='DIR', help='write figures to DIR instead of showing them')
ap.add_argument('--gif', action='store_true', help='with --save: also write running.gif')
args = ap.parse_args()

import matplotlib
if args.save:
    matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.animation as animation

# ── Robot parameters (must match parameter.hpp) ───────────────────────────────
L1, L2, R = 0.5, 0.5, 0.15    # shank, thigh, foot radius [m]
LT, LA = 0.50, 0.55           # hip to shoulder, arm length [m]
FOOT_HALF_ANGLE = 0.90        # half opening angle of the foot arc [rad]
WEIGHT = 14.0 * 9.81          # [N]

CA, CB, CT = '#c0392b', '#2471a3', '0.25'   # the two body sides, torso

BASE = os.path.dirname(os.path.abspath(__file__))
def load(name):
    return pd.read_csv(os.path.join(BASE, name))

result, lam, inp = load('result.csv'), load('lambda.csv'), load('input.csv')
phase, steps = load('phase.csv'), load('steps.csv')
t = result['time'].to_numpy()
q = result[[f'result_{i}' for i in range(18)]].to_numpy()
side_a = phase['side'].to_numpy() == 1        # leg 1 is on side A
flight = phase['phase'].to_numpy() == 3

d = lambda a: np.array([np.sin(a), np.cos(a)])

def draw_robot(ax, i, **kw):
    s = q[i]
    tip1 = s[:2]
    knee1 = tip1 + L1 * d(s[2])
    hip = knee1 + L2 * d(s[3])
    knee2 = hip - L2 * d(s[4])
    tip2 = knee2 - L1 * d(s[5])
    sh = hip + LT * d(s[6])
    c1, c2 = (CA, CB) if side_a[i] else (CB, CA)
    for c, pts, tip, th, arm in ((c2, (tip2, knee2, hip), tip2, s[5], s[8]),
                                 (c1, (tip1, knee1, hip), tip1, s[2], s[7])):
        a = np.array(pts)
        ax.plot(a[:, 0], a[:, 1], '-', color=c, lw=1.8, **kw)
        ctr = tip + R * d(th)
        b = np.linspace(-FOOT_HALF_ANGLE, FOOT_HALF_ANGLE, 30) - th
        ax.plot(ctr[0] + R * np.sin(b), ctr[1] - R * np.cos(b), '-', color=c, lw=1.8, **kw)
        hand = sh - LA * d(arm)
        ax.plot([sh[0], hand[0]], [sh[1], hand[1]], '-', color=c, lw=1.8, **kw)
    ax.plot([hip[0], sh[0]], [hip[1], sh[1]], '-', color=CT, lw=3, **kw)
    ax.plot(*(sh + 0.14 * d(s[6])), 'o', color=CT, ms=9, **kw)
    return hip

figs = {}

# ── Figure 1: stroboscopic view of the last steps ─────────────────────────────
fig, ax = plt.subplots(figsize=(14, 5))
t0 = steps['t_touchdown'].iloc[-3] if len(steps) > 3 else 0.0
t1 = t0 + 2 * steps['period'].iloc[-1]
for tk in np.arange(t0, t1, steps['period'].iloc[-1] / 4):
    draw_robot(ax, int(np.searchsorted(t, tk)), alpha=0.8)
w = (t >= t0) & (t <= t1)
ax.plot(phase['com_x'][w], phase['com_y'][w], '--', color='0.45', lw=1.2, label='centre of mass')
ax.axhline(0, color='0.35', lw=1.2)
ax.set_ylim(-0.1, 1.75)
ax.set_aspect('equal'); ax.legend(loc='upper right', fontsize=8)
ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
ax.set_title('two steps, four instants per step (red: one body side, blue: the other)')
figs['strobe'] = fig

# ── Figure 2: time series ─────────────────────────────────────────────────────
fig, axs = plt.subplots(5, 1, figsize=(11, 12), sharex=True)
knee1, knee2 = q[:, 2] - q[:, 3], q[:, 5] - q[:, 4]
axs[0].plot(t, np.where(side_a, knee1, knee2), color=CA, label='knee flexion (red side)')
axs[0].plot(t, -np.where(side_a, q[:, 3], q[:, 4]), color=CA, ls=':', label='thigh, forward (red side)')
axs[0].plot(t, -np.where(side_a, q[:, 7] - q[:, 6], q[:, 8] - q[:, 6]), color='0.4', lw=1,
            label='arm, forward (red side)')
axs[0].set_ylabel('angle [rad]')
for k, n in (('u1', 'stance / landing knee'), ('u2', 'stance / landing hip'),
             ('u3', 'swing hip'), ('u4', 'swing knee')):
    axs[1].plot(t, inp[k], lw=1, label=n)
axs[1].set_ylabel('leg torque [N·m]')
axs[2].plot(t, lam['l2'] / WEIGHT, color='0.15', label='vertical')
axs[2].plot(t, lam['l1'] / WEIGHT, color='#b8860b', label='horizontal')
axs[2].set_ylabel('ground force / weight')
axs[3].plot(t, phase['com_y'], color='0.15', label='CoM height')
axs[3].set_ylabel('[m]')
axs[4].plot(t, phase['com_vx'], color='0.15', label='forward speed of the CoM')
axs[4].set_ylabel('[m/s]'); axs[4].set_xlabel('time [s]')
for a in axs:
    lo, hi = a.get_ylim()
    a.fill_between(t, lo, hi, where=flight, color='0.5', alpha=0.15, lw=0, label='flight')
    a.set_ylim(lo, hi)
    a.grid(alpha=0.3); a.legend(loc='upper right', fontsize=8)
fig.tight_layout()
figs['timeseries'] = fig

# ── Animation ─────────────────────────────────────────────────────────────────
FPS = 30
anim = None
if not args.save or args.gif:
    fig_a, ax_a = plt.subplots(figsize=(6, 5.5))

    def update(i):
        ax_a.clear()
        ax_a.axhline(0, color='0.35', lw=1.2)
        hip = draw_robot(ax_a, i)
        ax_a.set_xlim(hip[0] - 1.1, hip[0] + 1.1)
        ax_a.set_ylim(-0.15, 1.85)
        ax_a.set_aspect('equal')
        ax_a.set_title(f't = {t[i]:.2f} s' + ('  flight' if flight[i] else ''))

    anim = animation.FuncAnimation(
        fig_a, update, frames=np.searchsorted(t, np.arange(0.0, t[-1], 1.0 / FPS)), interval=1000 / FPS)

if args.save:
    os.makedirs(args.save, exist_ok=True)
    for name, f in figs.items():
        f.savefig(os.path.join(args.save, f'running_{name}.png'), dpi=120, bbox_inches='tight')
    if args.gif:
        anim.save(os.path.join(args.save, 'running.gif'), writer=animation.PillowWriter(fps=FPS))
else:
    plt.show()

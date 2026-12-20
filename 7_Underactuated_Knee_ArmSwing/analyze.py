"""
analyze.py
Reads the CSV files written by arm_swing_walker and displays
  - a stroboscopic view of the robot
  - joint angles, torques, vertical-axis moment, twisting slip, energy
  - the effect of the arm amplitude (if arm_sweep.csv exists, see --sweep)
  - a walking animation

  python analyze.py                  # show on screen
  python analyze.py --save DIR       # write PNG files to DIR, no window
  python analyze.py --save DIR --gif # additionally write arm_swing.gif

All dynamics quantities come from the C++ program; only the link positions are
recomputed here for drawing.
"""

import argparse
import os

import numpy as np
import pandas as pd

ap = argparse.ArgumentParser()
ap.add_argument('--save', metavar='DIR', help='write figures to DIR instead of showing them')
ap.add_argument('--mu', type=float, default=0.6, help='floor friction used in the run (friction limit curve)')
ap.add_argument('--gif', action='store_true', help='with --save: also write arm_swing.gif')
args = ap.parse_args()

import matplotlib
if args.save:
    matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.animation as animation

# ── Robot parameters (must match parameter.hpp) ───────────────────────────────
L1, L2, R = 0.5, 0.5, 0.5     # shank, thigh, foot radius [m]
LT, LA = 0.50, 0.55           # hip to shoulder, arm length [m]
FOOT_HALF_ANGLE = 0.45        # half opening angle of the foot arc [rad]
TWIST_ARM = 0.10 / 4           # w_foot / 4 [m]

CA, CB, CT = '#c0392b', '#2471a3', '0.25'   # right side, left side, torso

BASE = os.path.dirname(os.path.abspath(__file__))
def load(name):
    return pd.read_csv(os.path.join(BASE, name))

result, lam, inp = load('result.csv'), load('lambda.csv'), load('input.csv')
phase, steps = load('phase.csv'), load('steps.csv')
t = result['time'].to_numpy()
q = result[[f'result_{i}' for i in range(18)]].to_numpy()
step = phase['step'].to_numpy()
single = phase['phase'].to_numpy() == 3

d = lambda a: np.array([np.sin(a), np.cos(a)])

def draw_robot(ax, i, **kw):
    s = q[i]
    tip1 = s[:2]
    knee1 = tip1 + L1 * d(s[2])
    hip = knee1 + L2 * d(s[3])
    knee2 = hip - L2 * d(s[4])
    tip2 = knee2 - L1 * d(s[5])
    sh = hip + LT * d(s[6])
    # A physical side is stance and swing side in turn: colour by side.
    c1, c2 = (CA, CB) if step[i] % 2 else (CB, CA)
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
fig, ax = plt.subplots(figsize=(13, 4.8))
t0 = steps['t_touchdown'].iloc[-5] if len(steps) > 5 else 0.0
hips = [draw_robot(ax, int(np.searchsorted(t, tk)), alpha=0.8) for tk in np.arange(t0, t[-1], 0.15)]
ax.axhline(0, color='0.35', lw=1.2)
ax.set_aspect('equal')
ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
ax.set_title('every 0.15 s (red: one body side, blue: the other)')
figs['strobe'] = fig

# ── Figure 2: time series ─────────────────────────────────────────────────────
fig, axs = plt.subplots(5, 1, figsize=(11, 12), sharex=True)
side_a = step % 2 == 1
arm_a = np.where(side_a, q[:, 7], q[:, 8]) - q[:, 6]
arm_b = np.where(side_a, q[:, 8], q[:, 7]) - q[:, 6]
leg_a = np.where(side_a, q[:, 3], q[:, 4])
axs[0].plot(t, -arm_a, color=CA, label='arm (red side)')
axs[0].plot(t, -arm_b, color=CB, label='arm (blue side)')
axs[0].plot(t, -leg_a, color=CA, ls=':', label='thigh (red side)')
axs[0].set_ylabel('forward angle [rad]')
for k, n in (('u1', 'stance knee'), ('u2', 'stance hip'), ('u3', 'swing hip'), ('u4', 'swing knee')):
    axs[1].plot(t, inp[k], lw=1, label=n)
axs[1].set_ylabel('leg torque [N·m]')
axs[2].plot(t, inp['u5'], label='stance-side shoulder')
axs[2].plot(t, inp['u6'], label='swing-side shoulder')
axs[2].set_ylabel('arm torque [N·m]')
axs[3].plot(t, np.where(single, phase['yaw_moment'], np.nan), color='0.2', label='required moment')
limit = np.where(single, args.mu * lam['l2'] * TWIST_ARM, np.nan)
axs[3].plot(t, limit, color='#b8860b', lw=0.9, label='friction limit')
axs[3].plot(t, -limit, color='#b8860b', lw=0.9)
axs[3].set_ylabel('vertical axis [N·m]')
axs[4].plot(t, np.degrees(phase['twist']), color='0.2', label='twisting slip within the step')
axs[4].set_ylabel('[deg]'); axs[4].set_xlabel('time [s]')
for a in axs:
    a.grid(alpha=0.3); a.legend(loc='upper right', fontsize=8)
fig.tight_layout()
figs['timeseries'] = fig

# ── Figure 3: effect of the arm amplitude ─────────────────────────────────────
path = os.path.join(BASE, 'arm_sweep.csv')
if os.path.exists(path):
    sw = pd.read_csv(path)
    fig, axs = plt.subplots(2, 2, figsize=(11, 7.5), sharex=True)
    for name, c, lab in (('swing', CA, 'gait optimised with arm swing'),
                         ('fixed', CB, 'gait optimised with fixed arms')):
        s = sw[(sw['gait'] == name) & (sw['ok'] == 1)]
        axs[0, 0].plot(s['arm'], s['yaw_rms'], '.-', color=c, label=lab)
        axs[0, 1].plot(s['arm'], np.degrees(s['twist'].abs()), '.-', color=c)
        axs[1, 0].plot(s['arm'], s['cot'], '.-', color=c)
        axs[1, 1].plot(s['arm'], s['speed'], '.-', color=c)
    for a, n in zip(axs.flat, ('vertical-axis moment, RMS [N·m]', 'twisting slip per step [deg]',
                               'cost of transport', 'walking speed [m/s]')):
        a.set_title(n, fontsize=10); a.grid(alpha=0.3); a.axvline(0, color='0.5', lw=0.8)
    for a in axs[1]:
        a.set_xlabel('arm amplitude [rad]   (< 0: with the leg,  > 0: opposite)')
    axs[0, 0].legend(fontsize=8)
    fig.tight_layout()
    figs['sweep'] = fig

# ── Animation ─────────────────────────────────────────────────────────────────
FPS = 25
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
        ax_a.set_title(f't = {t[i]:.2f} s')

    anim = animation.FuncAnimation(
        fig_a, update, frames=np.searchsorted(t, np.arange(0.0, t[-1], 1.0 / FPS)), interval=1000 / FPS)

if args.save:
    os.makedirs(args.save, exist_ok=True)
    for name, f in figs.items():
        f.savefig(os.path.join(args.save, f'arm_{name}.png'), dpi=120, bbox_inches='tight')
    if args.gif:
        anim.save(os.path.join(args.save, 'arm_swing.gif'), writer=animation.PillowWriter(fps=FPS))
else:
    plt.show()

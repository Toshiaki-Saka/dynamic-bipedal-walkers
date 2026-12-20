"""
analyze.py
Reads the CSV files written by stair_walker and displays
  - a stroboscopic view of the robot on the stairs
  - joint angles, torques, ground reactions, swing-leg clearance, energy
  - a walking animation

  python analyze.py                  # show on screen
  python analyze.py --save DIR       # write PNG files to DIR, no window
  python analyze.py --save DIR --gif # additionally write stairs.gif

All dynamics quantities come from the C++ program; only the link positions are
recomputed here for drawing.
"""

import argparse
import os

import numpy as np
import pandas as pd

ap = argparse.ArgumentParser()
ap.add_argument('--save', metavar='DIR', help='write figures to DIR instead of showing them')
ap.add_argument('--gif', action='store_true', help='with --save: also write stairs.gif')
args = ap.parse_args()

import matplotlib
if args.save:
    matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.animation as animation

# ── Robot parameters (must match parameter.hpp) ───────────────────────────────
L1 = 0.5                 # shank length [m]
L2 = 0.5                 # thigh length [m]
R = 0.5                  # foot radius [m]
FOOT_HALF_ANGLE = 0.45   # half opening angle of the foot arc [rad]

C1, C2 = '#c0392b', '#2471a3'   # stance leg, swing leg

BASE = os.path.dirname(os.path.abspath(__file__))
def load(name):
    return pd.read_csv(os.path.join(BASE, name))

result, lam, inp = load('result.csv'), load('lambda.csv'), load('input.csv')
phase, steps = load('phase.csv'), load('steps.csv')
terrain = load('terrain.csv').iloc[0]

t = result['time'].to_numpy()
q = result[[f'result_{i}' for i in range(12)]].to_numpy()
step = phase['step'].to_numpy()

# ── Terrain outline ───────────────────────────────────────────────────────────
def terrain_outline(xmin, xmax):
    xs, ys, h = [xmin], [0.0], 0.0
    for k in range(int(terrain['n'])):
        x = terrain['x0'] + k * terrain['tread']
        xs += [x, x]
        ys += [h, h + terrain['rise']]
        h += terrain['rise']
    return np.array(xs + [xmax]), np.array(ys + [h])

# ── Forward kinematics ────────────────────────────────────────────────────────
def joints(s):
    """tip1, knee1, hip, knee2, tip2"""
    d = lambda a: np.array([np.sin(a), np.cos(a)])
    p = [np.array([s[0], s[1]])]
    p.append(p[-1] + L1 * d(s[2]))
    p.append(p[-1] + L2 * d(s[3]))
    p.append(p[-1] - L2 * d(s[4]))
    p.append(p[-1] - L1 * d(s[5]))
    return p

def foot(tip, th):
    c = tip + R * np.array([np.sin(th), np.cos(th)])
    a = np.linspace(-FOOT_HALF_ANGLE, FOOT_HALF_ANGLE, 30) - th
    return c[0] + R * np.sin(a), c[1] - R * np.cos(a)

hip = np.array([joints(s)[2] for s in q])

# A physical leg is stance and swing leg in turn: colour by leg, not by role.
def leg_colors(i):
    return (C1, C2) if step[i] % 2 else (C2, C1)

def draw_robot(ax, i, **kw):
    p = joints(q[i])
    c1, c2 = leg_colors(i)
    for pts, ang, c in (((p[0], p[1], p[2]), q[i, 2], c1), ((p[4], p[3], p[2]), q[i, 5], c2)):
        a = np.array(pts)
        ax.plot(a[:, 0], a[:, 1], '-', color=c, lw=1.6, **kw)
        ax.plot(*foot(a[0], ang), '-', color=c, lw=1.6, **kw)
    ax.plot(*p[2], 'o', color='0.2', ms=5, **kw)

figs = {}

# ── Figure 1: stroboscopic view ───────────────────────────────────────────────
fig, ax = plt.subplots(figsize=(13, 5))
xs, ys = terrain_outline(-0.6, hip[-1, 0] + 0.7)
ax.fill_between(xs, ys, -0.12, color='0.85', lw=0)
ax.plot(xs, ys, color='0.35', lw=1.2)
ax.plot(hip[:, 0], hip[:, 1], color='0.6', lw=0.8, ls='--', label='hip path')
for tk in np.arange(0.0, t[-1], 0.25):
    draw_robot(ax, int(np.searchsorted(t, tk)), alpha=0.75)
ax.set_aspect('equal')
ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
ax.set_title(f"{int(terrain['n'])} steps, rise {terrain['rise']:.3g} m, tread {terrain['tread']:.3g} m"
             ' (every 0.25 s)')
ax.legend(loc='upper left', frameon=False)
figs['strobe'] = fig

# ── Figure 2: time series ─────────────────────────────────────────────────────
fig, axs = plt.subplots(5, 1, figsize=(11, 12), sharex=True)
axs[0].plot(t, q[:, 2] - q[:, 3], label='stance knee')
axs[0].plot(t, q[:, 3] - q[:, 4], label='hip')
axs[0].plot(t, q[:, 4] - q[:, 5], label='swing knee')
axs[0].set_ylabel('relative angle [rad]')
for k, n in (('u1', 'stance knee'), ('u2', 'hip'), ('u3', 'swing knee')):
    axs[1].plot(t, inp[k], label=n)
axs[1].set_ylabel('torque [N·m]')
axs[2].plot(t, lam['l2'], label='front / stance foot')
axs[2].plot(t, lam['l4'], label='rear foot (double support)')
axs[2].set_ylabel('normal force [N]')
single = phase['phase'].to_numpy() == 3
axs[3].plot(t, np.where(single, phase['clearance'], np.nan), label='swing leg to terrain')
axs[3].axhline(0, color='0.4', lw=0.8)
axs[3].set_ylabel('clearance [m]')
axs[4].plot(t, phase['energy'], label='mechanical energy')
axs[4].set_ylabel('energy [J]'); axs[4].set_xlabel('time [s]')
on_stairs = steps[steps['rise'] > 1e-9]
for a in axs:
    if len(on_stairs):
        first, last = on_stairs.iloc[0], on_stairs.iloc[-1]
        a.axvspan(first['t_touchdown'] - first['period'], last['t_touchdown'], color='0.93', zorder=0)
    a.grid(alpha=0.3); a.legend(loc='upper right', fontsize=8)
axs[0].set_title('shaded: steps that gain height')
fig.tight_layout()
figs['timeseries'] = fig

# ── Figure 3: phase portrait of the stance shank ──────────────────────────────
fig, ax = plt.subplots(figsize=(6, 5))
for k in np.unique(step):
    m = step == k
    up = k <= len(steps) and steps.loc[k - 1, 'rise'] > 1e-9
    ax.plot(q[m, 2], q[m, 8], color=C1 if up else '0.65', lw=1.2)
ax.plot([], [], color=C1, label='steps that gain height')
ax.plot([], [], color='0.65', label='level steps')
ax.set_xlabel('stance shank angle [rad]'); ax.set_ylabel('angular velocity [rad/s]')
ax.grid(alpha=0.3); ax.legend(frameon=False)
figs['phase_portrait'] = fig

# ── Animation ─────────────────────────────────────────────────────────────────
FPS = 25
frames = np.searchsorted(t, np.arange(0.0, t[-1], 1.0 / FPS))
anim = None
if not args.save or args.gif:
    fig_a, ax_a = plt.subplots(figsize=(7, 5))

    def update(i):
        ax_a.clear()
        ax_a.fill_between(xs, ys, -2, color='0.85', lw=0)
        ax_a.plot(xs, ys, color='0.35', lw=1.2)
        draw_robot(ax_a, i)
        ax_a.set_xlim(hip[i, 0] - 1.1, hip[i, 0] + 1.1)
        ax_a.set_ylim(hip[i, 1] - 1.15, hip[i, 1] + 0.4)
        ax_a.set_aspect('equal')
        ax_a.set_title(f't = {t[i]:.2f} s')

    anim = animation.FuncAnimation(fig_a, update, frames=frames, interval=1000 / FPS)

if args.save:
    os.makedirs(args.save, exist_ok=True)
    for name, f in figs.items():
        f.savefig(os.path.join(args.save, f'stairs_{name}.png'), dpi=130, bbox_inches='tight')
    if args.gif:
        anim.save(os.path.join(args.save, 'stairs.gif'), writer=animation.PillowWriter(fps=FPS))
else:
    plt.show()

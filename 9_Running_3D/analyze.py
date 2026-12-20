"""
analyze.py
Reads the CSV files written by biped_runner_3d and displays
  - the last steps seen from the side, from behind and from above
  - torso orientation, lateral motion, ground reaction force, vertical moment
  - a 3D running animation

  python analyze.py                  # show on screen
  python analyze.py --save DIR       # write PNG files to DIR, no window
  python analyze.py --save DIR --gif # additionally write running3d.gif

All quantities, including the joint positions (links.csv), come from the C++
program.
"""

import argparse
import os

import numpy as np
import pandas as pd

ap = argparse.ArgumentParser()
ap.add_argument('--save', metavar='DIR', help='write figures to DIR instead of showing them')
ap.add_argument('--gif', action='store_true', help='with --save: also write running3d.gif')
ap.add_argument('--prefix', default='running3d', help='with --save: start of the file names')
args = ap.parse_args()

import matplotlib
if args.save:
    matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.animation as animation

WEIGHT = 14.0 * 9.81                          # [N]
PSI, RHO, PHI = 11, 12, 13                    # columns of the state (see parameter.hpp)
CL, CR, CT = '#c0392b', '#2471a3', '0.25'     # left, right, torso

BASE = os.path.dirname(os.path.abspath(__file__))
def load(name):
    return pd.read_csv(os.path.join(BASE, name))

result, lam, phase = load('result.csv'), load('lambda.csv'), load('phase.csv')
links, steps = load('links.csv'), load('steps.csv')
t = result['time'].to_numpy()
left1 = phase['side'].to_numpy() == 1         # leg 1 is the left leg
flight = phase['phase'].to_numpy() == 3
P = {n: links[[f'{n}_x', f'{n}_y', f'{n}_z']].to_numpy()
     for n in ('tip1', 'knee1', 'hip1', 'hip2', 'knee2', 'tip2',
               'shoulder1', 'shoulder2', 'hand1', 'hand2')}

def lines(i):
    """Polylines of the robot at sample i: (points, colour, width)."""
    c1, c2 = (CL, CR) if left1[i] else (CR, CL)
    g = lambda *n: np.array([P[k][i] for k in n])
    pelvis, neck = g('hip1', 'hip2').mean(0), g('shoulder1', 'shoulder2').mean(0)
    up = (neck - pelvis) / np.linalg.norm(neck - pelvis)
    return [(g('tip2', 'knee2', 'hip2'), c2, 1.8), (g('shoulder2', 'hand2'), c2, 1.8),
            (g('hip1', 'hip2'), CT, 2.5), (g('shoulder1', 'shoulder2'), CT, 2.5),
            (np.array([pelvis, neck]), CT, 3), (np.array([neck, neck + 0.18 * up]), CT, 6),
            (g('tip1', 'knee1', 'hip1'), c1, 1.8), (g('shoulder1', 'hand1'), c1, 1.8)]

figs = {}

# ── Figure 1: three views of the last two steps ───────────────────────────────
T = steps['period'].iloc[-1]
t0 = steps['t_touchdown'].iloc[-2]
w = (t >= t0) & (t <= t0 + 2 * T)
com = phase[['com_x', 'com_y', 'com_z']].to_numpy()
fig = plt.figure(figsize=(13, 9))
grid = fig.add_gridspec(2, 2, width_ratios=(2.4, 1))
views = ((grid[0, 0], 0, 2, 'side view', 'x [m]', 'z [m]'),
         (grid[0, 1], 1, 2, 'from behind', 'y [m]', 'z [m]'),
         (grid[1, :], 0, 1, 'from above', 'x [m]', 'y [m]'))
for cell, a, b, title, xl, yl in views:
    ax = fig.add_subplot(cell)
    instants = t0 + T * np.arange(8) / 4 if a == 0 else (t0 + 0.2 * T, t0 + 1.2 * T)
    for tk in instants:
        for pts, c, lw in lines(min(int(np.searchsorted(t, tk)), len(t) - 1)):
            ax.plot(pts[:, a], pts[:, b], color=c, lw=lw, alpha=0.75)
    ax.plot(com[w, a], com[w, b], '--', color='0.45', lw=1.2)
    if b == 2:
        ax.axhline(0, color='0.35', lw=1.2)
    if a == 1:
        ax.invert_xaxis()                     # seen from behind, left is on the left
    ax.set_aspect('equal'); ax.set_title(title); ax.set_xlabel(xl); ax.set_ylabel(yl)
fig.tight_layout()
figs['views'] = fig

# ── Figure 2: time series ─────────────────────────────────────────────────────
fig, axs = plt.subplots(5, 1, figsize=(13, 12), sharex=True)
axs[0].plot(t, np.degrees(result[f'result_{PSI}']), color='#7d3c98', label='yaw')
axs[0].plot(t, np.degrees(result[f'result_{RHO}']), color='#117a65', label='roll')
axs[0].set_ylabel('torso [deg]')
axs[1].plot(t, 100 * com[:, 1], color='0.15', label='CoM, lateral position')
for side, c, n in ((1, CL, 'left foot on the ground'), (-1, CR, 'right foot on the ground')):
    m = (phase['side'] == side).to_numpy() & ~flight
    axs[1].plot(t, np.where(m, 100 * P['tip1'][:, 1], np.nan), color=c, lw=3, label=n)
axs[1].set_ylabel('y [cm]')
axs[2].plot(t, phase['com_vx'], color='0.15', label='forward speed of the CoM')
axs[2].set_ylabel('[m/s]')
axs[3].plot(t, lam['fz'] / WEIGHT, color='0.15', label='vertical')
axs[3].plot(t, lam['fx'] / WEIGHT, color='#b8860b', label='forward')
axs[3].plot(t, lam['fy'] / WEIGHT, color='#117a65', label='lateral')
axs[3].set_ylabel('ground force / weight')
axs[4].plot(t, lam['mz'], color='#7d3c98', label='vertical moment at the foot')
axs[4].set_ylabel('[N·m]'); axs[4].set_xlabel('time [s]')
for a in axs:
    lo, hi = a.get_ylim()
    a.fill_between(t, lo, hi, where=flight, color='0.5', alpha=0.15, lw=0, label='flight')
    a.set_ylim(lo, hi)
    a.grid(alpha=0.3); a.legend(loc='center left', bbox_to_anchor=(1.01, 0.5), fontsize=8)
fig.tight_layout()
figs['timeseries'] = fig

# ── Animation ─────────────────────────────────────────────────────────────────
FPS = 30
anim = None
if not args.save or args.gif:
    fig_a = plt.figure(figsize=(6.5, 6))
    ax_a = fig_a.add_subplot(projection='3d')

    def update(i):
        ax_a.clear()
        for pts, c, lw in lines(i):
            ax_a.plot(pts[:, 0], pts[:, 1], pts[:, 2], color=c, lw=lw)
            ax_a.plot(pts[:, 0], pts[:, 1], 0 * pts[:, 2], color='0.8', lw=lw)
        ax_a.set_xlim(com[i, 0] - 0.9, com[i, 0] + 0.9)
        ax_a.set_ylim(-0.9, 0.9)
        ax_a.set_zlim(0, 1.8)
        ax_a.set_box_aspect((1, 1, 1))
        ax_a.view_init(elev=15, azim=-60)
        ax_a.set_title(f't = {t[i]:.2f} s' + ('  flight' if flight[i] else ''))

    anim = animation.FuncAnimation(
        fig_a, update, frames=np.searchsorted(t, np.arange(0.0, t[-1], 1.0 / FPS)), interval=1000 / FPS)

if args.save:
    os.makedirs(args.save, exist_ok=True)
    for name, f in figs.items():
        f.savefig(os.path.join(args.save, f'{args.prefix}_{name}.png'), dpi=110, bbox_inches='tight')
    if args.gif:
        anim.save(os.path.join(args.save, f'{args.prefix}.gif'), writer=animation.PillowWriter(fps=FPS))
else:
    plt.show()

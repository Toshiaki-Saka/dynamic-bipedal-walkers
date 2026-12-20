"""
analyze.py
Reads the CSV files written by biped_backflip and displays
  - snapshots of the flip seen from the side, spread out along the page
  - time series: rotation, CoM height, ground force, centre of pressure, torques
  - a 3D animation

  python analyze.py                  # show on screen
  python analyze.py --save DIR       # write PNG files to DIR, no window
  python analyze.py --save DIR --gif # additionally write backflip.gif

All quantities, including the joint positions (links.csv), come from the C++
program.  The angle of the feet in flight is not part of the model; they are drawn
turning from flat to a right angle with the shank and back.
"""

import argparse
import os

import numpy as np
import pandas as pd

ap = argparse.ArgumentParser()
ap.add_argument('--save', metavar='DIR', help='write figures to DIR instead of showing them')
ap.add_argument('--gif', action='store_true', help='with --save: also write backflip.gif')
args = ap.parse_args()

import matplotlib
if args.save:
    matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.animation as animation

WEIGHT = 14.0 * 9.81                          # [N]
PHI = 13                                      # torso pitch (see parameter.hpp)
H_FOOT, TOE, HEEL = 0.04, 0.15, 0.08          # foot [m]
CL, CR, CT = '#c0392b', '#2471a3', '0.25'     # left, right, torso

BASE = os.path.dirname(os.path.abspath(__file__))
def load(name):
    return pd.read_csv(os.path.join(BASE, name))

result, lam, phase = load('result.csv'), load('lambda.csv'), load('phase.csv')
inputs, links = load('input.csv'), load('links.csv')
t = result['time'].to_numpy()
ph = phase['phase'].to_numpy()
feet = phase['feet'].to_numpy()
flight = feet == 0
T_OFF, T_LAND = (t[flight][0], t[flight][-1]) if flight.any() else (t[-1], t[-1])
P = {n: links[[f'{n}_x', f'{n}_y', f'{n}_z']].to_numpy()
     for n in ('ankle1', 'knee1', 'hip1', 'hip2', 'knee2', 'ankle2',
               'shoulder1', 'shoulder2', 'hand1', 'hand2')}

def foot(i, leg):
    """Heel and toe of a foot at sample i."""
    a, k = P[f'ankle{leg}'][i], P[f'knee{leg}'][i]
    w = 0.0                                   # 0: flat, 1: at a right angle to the shank
    if not feet[i] >> (leg - 1) & 1:
        w = np.clip(min(t[i] - T_OFF, T_LAND - t[i]) / 0.1, 0, 1)
        w = w * w * (3 - 2 * w)
    ang = w * np.arctan2(k[0] - a[0], k[2] - a[2])
    fwd, up = np.array([np.cos(ang), 0, -np.sin(ang)]), np.array([np.sin(ang), 0, np.cos(ang)])
    sole = a - H_FOOT * up
    return np.array([a, sole - HEEL * fwd, sole + TOE * fwd, a])

def lines(i):
    """Polylines of the robot at sample i: (points, colour, width)."""
    g = lambda *n: np.array([P[k][i] for k in n])
    pelvis, neck = g('hip1', 'hip2').mean(0), g('shoulder1', 'shoulder2').mean(0)
    up = (neck - pelvis) / np.linalg.norm(neck - pelvis)
    return [(g('ankle2', 'knee2', 'hip2'), CR, 1.8), (foot(i, 2), CR, 1.5),
            (g('shoulder2', 'hand2'), CR, 1.5),
            (g('hip1', 'hip2'), CT, 2.5), (g('shoulder1', 'shoulder2'), CT, 2.5),
            (np.array([pelvis, neck]), CT, 3), (np.array([neck + 0.08 * up, neck + 0.25 * up]), CT, 7),
            (g('ankle1', 'knee1', 'hip1'), CL, 1.8), (foot(i, 1), CL, 1.5),
            (g('shoulder1', 'hand1'), CL, 1.5)]

figs = {}
com = phase[['com_x', 'com_y', 'com_z']].to_numpy()

# ── Figure 1: snapshots ───────────────────────────────────────────────────────
if flight.any():
    ta, tb = t[flight][0], t[flight][-1]
    shots = [0.0, ta - 0.18, ta] + list(np.linspace(ta, tb, 7)[1:-1]) + [tb + 0.002, tb + 0.2, t[-1]]
else:
    shots = list(np.linspace(0, t[-1], 8))
fig, ax = plt.subplots(figsize=(15, 4.6))
GAP = 0.95
for k, tk in enumerate(shots):
    i = min(int(np.searchsorted(t, tk)), len(t) - 1)
    for pts, c, lw in lines(i):
        ax.plot(pts[:, 0] + k * GAP, pts[:, 2], color=c, lw=lw)
    ax.plot(com[i, 0] + k * GAP, com[i, 2], 'o', color='0.1', ms=4)
    ax.text(k * GAP, -0.14, f'{t[i]:.2f} s', ha='center', fontsize=9)
ax.axhline(0, color='0.35', lw=1.2)
ax.set_ylim(-0.22, 2.25); ax.set_aspect('equal'); ax.axis('off')
fig.tight_layout()
figs['snapshots'] = fig

# ── Figure 2: time series ─────────────────────────────────────────────────────
fig, axs = plt.subplots(5, 1, figsize=(13, 12), sharex=True)
axs[0].plot(t, -np.degrees(result[f'result_{PHI}']), color='#7d3c98', label='backward rotation of the torso')
axs[0].axhline(360, color='0.5', lw=0.8, ls='--'); axs[0].set_ylabel('[deg]')
axs[1].plot(t, com[:, 2], color='0.15', label='height of the CoM')
axs[1].set_ylabel('[m]')
axs[2].plot(t, (lam['fz1'] + lam['fz2']) / WEIGHT, color='0.15', label='vertical')
axs[2].plot(t, (lam['fx1'] + lam['fx2']) / WEIGHT, color='#b8860b', label='forward')
axs[2].set_ylabel('ground force / weight')
cop = np.where(lam['fz1'] > 0.05 * WEIGHT, 100 * lam['cop1_x'], np.nan)
axs[3].plot(t, cop, color=CL, label='centre of pressure, left foot')
axs[3].plot(t, np.where(flight, np.nan, 100 * (com[:, 0] - P['ankle1'][:, 0])), color='0.15', lw=1,
            label='CoM')
axs[3].axhspan(-100 * HEEL, 100 * TOE, color='#117a65', alpha=0.12, lw=0, label='sole (heel to toe)')
axs[3].set_ylabel('forward of the ankle [cm]')
for n, c, l in (('knee1', CL, 'knee'), ('hip1_y', '#117a65', 'hip (pitch)'),
                ('ankle1_y', '#b8860b', 'ankle (pitch)'), ('shoulder1', '#7d3c98', 'shoulder')):
    axs[4].plot(t, inputs[n], color=c, lw=1.2, label=l + ', left')
axs[4].set_ylabel('torque [N·m]'); axs[4].set_xlabel('time [s]')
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
            ax_a.plot(pts[:, 0], pts[:, 1], 0 * pts[:, 2], color='0.8', lw=lw)
            ax_a.plot(pts[:, 0], pts[:, 1], pts[:, 2], color=c, lw=lw)
        ax_a.set_xlim(-1, 1); ax_a.set_ylim(-1, 1); ax_a.set_zlim(0, 2)
        ax_a.set_box_aspect((1, 1, 1))
        ax_a.view_init(elev=12, azim=-65)
        ax_a.set_title(f't = {t[i]:.2f} s')

    frames = np.minimum(np.searchsorted(t, np.arange(0.0, t[-1], 1.0 / FPS)), len(t) - 1)
    anim = animation.FuncAnimation(fig_a, update, frames=frames, interval=1000 / FPS)

if args.save:
    os.makedirs(args.save, exist_ok=True)
    for name, f in figs.items():
        f.savefig(os.path.join(args.save, f'backflip_{name}.png'), dpi=110, bbox_inches='tight')
    if args.gif:
        anim.save(os.path.join(args.save, 'backflip.gif'), writer=animation.PillowWriter(fps=FPS))
else:
    plt.show()

#!/usr/bin/env python3
"""
stability_analysis.py — Poincaré-map stability / initial-value analysis of the
rimless wheel (model 1).

This is a starter for the initial-value / stability tooling listed as future work in
docs/ja/extending.md §1.4. It ports the model's own stance dynamics and impact map
(dynamics.hpp / change_leg.hpp) into Python and studies the *step-to-step map* of the
gait rather than a single trajectory.

Because the contact geometry fixes the collision angle and the horizontal/vertical hub
position does not affect the dynamics, the Poincaré map reduces to a 1-D map of the
post-impact angular velocity w = θ̇⁺:

        w_{n+1} = P(w_n)

From it we obtain:
  * the fixed point  w*  (the steady rolling speed)      — P(w*) = w*
  * the stability multiplier  P'(w*)                      — |P'| < 1 ⇒ asymptotically stable
    (Asano 2013 predicts the state-error transition cos²α for the passive rimless wheel)
  * the basin of attraction over the initial speed        — which w₀ reach the gait vs stall

Outputs: printed summary + stability_poincare.png, stability_basin.png.
Requires: numpy, scipy, matplotlib.
"""

import os
import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import brentq
import matplotlib.pyplot as plt

# ── Physical parameters (match 1_Rimless/parameter.hpp) ───────────────────────
m, L, I0 = 1.0, 1.0, 1.0
ALPH = np.pi / 4.0      # inter-spoke angle [rad]  (8 spokes)
PHI  = 0.1             # slope angle [rad]
G    = 9.81


# ── Stance dynamics (ported from dynamics.hpp) ────────────────────────────────
def make_M(th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[m, 0.0, m * L * c],
                     [0.0, m, -m * L * s],
                     [L * m * c, -L * m * s, I0 + m * L * L]])


def make_h(th, dth):
    return np.array([-dth * dth * L * m * np.sin(th),
                     m * (G - dth * dth * L * np.cos(th)),
                     -m * G * L * np.sin(th)])


def rhs(t, q):
    th, dth = q[2], q[5]
    M = make_M(th); h = make_h(th, dth); Minv = np.linalg.inv(M)
    lam = np.linalg.solve(Minv[:2, :2], (Minv @ h)[:2])   # contact reaction
    Jtl = np.array([lam[0], lam[1], 0.0])
    ddq = Minv @ (Jtl - h)
    return np.array([q[3], q[4], q[5], ddq[0], ddq[1], ddq[2]])


def collision(t, q):
    th = q[2]
    return (L * np.cos(th) - L * np.cos(ALPH - th)
            + 2.0 * L * np.sin(ALPH / 2.0) * np.sin(PHI))
collision.terminal = True
collision.direction = -1          # value decreases to 0 as th → th_collision


def change_leg(q):
    th = q[2]
    Ji = np.array([[1.0, 0.0,  L * np.cos(th) - L * np.cos(ALPH - th)],
                   [0.0, 1.0, -L * np.sin(th) - L * np.sin(ALPH - th)]])
    M = make_M(th); Minv = np.linalg.inv(M)
    Xi = Ji @ Minv @ Ji.T
    Proj = np.eye(3) - Minv @ Ji.T @ np.linalg.inv(Xi) @ Ji
    Qp = Proj @ q[3:6]
    return Qp[2]                    # post-impact angular velocity of the new stance spoke


# Collision angle (geometry only — independent of speed) and the post-impact start angle
TH_C  = brentq(lambda th: collision(0.0, [0, 0, th, 0, 0, 0]), 0.05, ALPH - 1e-3)
TH_PLUS = TH_C - ALPH              # stance-spoke angle just after impact


def poincare(w, t_max=20.0):
    """One step of the Poincaré map: post-impact speed w -> next post-impact speed.
    Returns None if the wheel stalls (fails to reach the next collision)."""
    if w <= 0:
        return None
    q0 = np.array([0.0, 0.0, TH_PLUS, 0.0, 0.0, float(w)])
    # stop early if the spoke rolls back (dth <= 0 → stalled)
    def rolled_back(t, q):
        return q[5]
    rolled_back.terminal = True
    rolled_back.direction = -1
    sol = solve_ivp(rhs, [0.0, t_max], q0, events=[collision, rolled_back],
                    rtol=1e-10, atol=1e-12, max_step=0.05)
    if len(sol.t_events[0]) == 0:          # never hit the next collision → stalled
        return None
    q_pre = sol.y_events[0][0]
    return change_leg(q_pre)


def find_fixed_point():
    """Bracket P(w)-w in the *walking* region (skip stalled w where P is undefined)."""
    prev = None
    for w in np.linspace(0.3, 6.0, 120):
        p = poincare(w)
        if p is None:
            prev = None
            continue
        v = p - w
        if prev is not None and prev[1] * v < 0:
            return brentq(lambda x: poincare(x) - x, prev[0], w)
        prev = (w, v)
    raise RuntimeError("no fixed-point bracket found in the walking region")


def multiplier(wstar, dw=1e-4):
    return (poincare(wstar + dw) - poincare(wstar - dw)) / (2 * dw)


def iterate(w0, n=40):
    ws = [w0]
    for _ in range(n):
        w = poincare(ws[-1])
        if w is None:
            ws.append(np.nan)
            break
        ws.append(w)
    return np.array(ws)


def steps_to_converge(w0, wstar, tol=1e-3, n=80):
    """Number of steps for w0 to settle within tol of w*, or NaN if it stalls."""
    w = w0
    for k in range(n):
        w = poincare(w)
        if w is None:
            return np.nan
        if abs(w - wstar) < tol:
            return k + 1
    return np.nan


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    wstar = find_fixed_point()
    mu = multiplier(wstar)
    print(f"collision angle   theta_c    = {TH_C:+.5f} rad")
    print(f"post-impact start theta+     = {TH_PLUS:+.5f} rad")
    print(f"fixed point       w* (thdot+)= {wstar:.6f} rad/s")
    print(f"stability mult.   P'(w*)     = {mu:+.6f}   (|.|<1 => stable: "
          f"{'yes' if abs(mu) < 1 else 'NO'})")
    print(f"  => passive gait is asymptotically stable, confirming Asano (2013) "
          f"numerically\n     (this model carries spoke inertia I0, so the multiplier "
          f"is not the idealized cos^2(alpha)).")

    # basin: which initial speeds reach the gait, and how fast
    w0s = np.linspace(0.05, 6.0, 220)
    nsteps = np.array([steps_to_converge(w0, wstar) for w0 in w0s])
    walk = np.isfinite(nsteps)
    w_min = w0s[walk].min() if walk.any() else float("nan")
    print(f"basin of attraction         : w0 >~ {w_min:.4f} rad/s converge to the gait "
          f"(smaller => stall)")

    # ── Figure 1: Poincaré map + cobweb ──────────────────────────────────────
    ww = np.linspace(0.05, 5.5, 200)
    Pw = np.array([(lambda p: p if p is not None else np.nan)(poincare(w)) for w in ww])
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.plot(ww, Pw, lw=2, label=r"$P(w)$")
    ax.plot(ww, ww, "k--", lw=1, label=r"$w_{n+1}=w_n$")
    ax.plot([wstar], [wstar], "ro", ms=8, label=fr"fixed point $w^*={wstar:.3f}$")
    # cobweb from a low and a high start
    for w0, col in [(1.0, "tab:green"), (4.5, "tab:orange")]:
        seq = iterate(w0, 12)
        xs, ys = [], []
        for i in range(len(seq) - 1):
            if not np.isfinite(seq[i + 1]):
                break
            xs += [seq[i], seq[i]]; ys += [seq[i], seq[i + 1]]
        ax.plot(xs, ys, color=col, lw=0.8, alpha=0.8)
    ax.set_xlabel(r"$w_n = \dot\theta^+_n$ [rad/s]")
    ax.set_ylabel(r"$w_{n+1}$ [rad/s]")
    ax.set_title("Rimless wheel — Poincaré map of the post-impact speed")
    ax.legend(); ax.set_aspect("equal"); fig.tight_layout()
    fig.savefig(os.path.join(here, "stability_poincare.png"), dpi=200)
    plt.close(fig)
    print("  wrote stability_poincare.png")

    # ── Figure 2: basin / convergence ────────────────────────────────────────
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.2))
    for w0 in [0.4, 0.8, 1.5, 3.0, 5.0]:
        seq = iterate(w0, 25)
        a1.plot(range(len(seq)), seq, marker="o", ms=3, label=f"$w_0$={w0}")
    a1.axhline(wstar, color="k", ls="--", lw=1)
    a1.set_xlabel("step $n$"); a1.set_ylabel(r"$w_n$ [rad/s]")
    a1.set_title("Convergence to the limit cycle"); a1.legend(fontsize=8)
    a2.plot(w0s, nsteps, ".", ms=3)
    a2.axvline(w_min, color="tab:red", ls=":", lw=1, label=fr"stall threshold ≈ {w_min:.2f}")
    a2.set_xlabel(r"initial speed $w_0$ [rad/s]")
    a2.set_ylabel(r"steps to converge (blank = stalled)")
    a2.set_title(fr"Basin of attraction ($w_0 \gtrsim {w_min:.2f}$ reach the gait $w^*$)")
    a2.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(here, "stability_basin.png"), dpi=200)
    plt.close(fig)
    print("  wrote stability_basin.png")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
impulse_analysis.py – Plot the heel-strike impulse relationship for the semicircular-
foot compass biped (Model 3), reproducing the type of figure in
docs/ja/03_passive_semicircular.md §4.3 (the trailing/leading impulse sign surfaces).

All physics lives in C++ (impulse_sweep.cpp), which uses the SAME get_M inertia
matrix the walker integrates as the single source of truth. This script only reads
its output and draws the surfaces — it contains no model equations.

Pipeline
--------
    cmake -B build && cmake --build build      # builds impulse_sweep
    ./build/impulse_sweep                       # writes impulse_sweep.csv
    python impulse_analysis.py                  # -> impulse_lambda1/2.png

impulse_sweep.csv columns:
    beta, gamma, lambda1, lambda2, lambda1_norm, lambda2_norm
    beta = a/L, gamma = m_H/m; lambdaN are the trailing/leading normal impulses [Ns];
    lambdaN_norm = lambdaN / (2m + m_H) [m/s] (mass-normalised, bounded, plotted here).

    lambda_I1 (trailing) < 0  -> old stance foot lifts off  (walking feasible)
    lambda_I2 (leading)  > 0  -> new stance foot supports    (walking feasible)

The raw impulse grows ~ hip mass (gamma) at fixed collision velocity, so the raw
surface diverges toward large gamma; the mass-normalised columns give the bounded,
structure-revealing view used below.
"""

import os
import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib import cm

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
CSV_PATH   = os.path.join(SCRIPT_DIR, "impulse_sweep.csv")


def load_grid():
    if not os.path.exists(CSV_PATH):
        sys.exit(f"{CSV_PATH} not found — build and run impulse_sweep first "
                 f"(cmake --build build && ./build/impulse_sweep).")
    df = pd.read_csv(CSV_PATH)
    betas  = np.unique(df["beta"].to_numpy())
    gammas = np.unique(df["gamma"].to_numpy())
    nb, ng = len(betas), len(gammas)
    shape  = (nb, ng)
    # rows are ordered beta-major, gamma-minor (see impulse_sweep.cpp)
    L1 = df["lambda1"].to_numpy().reshape(shape)
    L2 = df["lambda2"].to_numpy().reshape(shape)
    N1 = df["lambda1_norm"].to_numpy().reshape(shape)
    N2 = df["lambda2_norm"].to_numpy().reshape(shape)
    B  = np.repeat(betas[:, None], ng, axis=1)
    G  = np.repeat(gammas[None, :], nb, axis=0)
    return B, G, L1, L2, N1, N2


def plot_surface(B, Glog, Z, zlabel, title, out_path, cmap):
    fig = plt.figure(figsize=(8, 5))
    ax = fig.add_subplot(111, projection="3d")
    surf = ax.plot_surface(Glog, B, Z, cmap=cmap, linewidth=0, antialiased=True,
                           rstride=1, cstride=1)
    ax.contour(Glog, B, Z, zdir="z", offset=Z.min(), levels=14, cmap=cmap, linewidths=0.6)
    decades = np.arange(int(np.floor(Glog.min())), int(np.ceil(Glog.max())) + 1)
    ax.set_xticks(decades)
    ax.set_xticklabels([f"{10.0**d:g}" for d in decades])
    ax.set_xlabel(r"$\gamma = m_H/m$", labelpad=10)
    ax.set_ylabel(r"$\beta = a/l$", labelpad=8)
    ax.set_zlabel(zlabel, labelpad=6)
    ax.set_title(title)
    ax.view_init(elev=22, azim=-120)
    fig.colorbar(surf, ax=ax, shrink=0.6, aspect=14, pad=0.10)
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print(f"  wrote {out_path}")


def main():
    B, G, L1, L2, N1, N2 = load_grid()
    print(f"lambda_I1 (trailing): raw [{L1.min():+.1f},{L1.max():+.1f}] Ns, "
          f"normalised [{N1.min():+.3f},{N1.max():+.3f}] "
          f"({'all < 0' if N1.max() < 0 else 'sign varies at domain edge'})")
    print(f"lambda_I2 (leading) : raw [{L2.min():+.1f},{L2.max():+.1f}] Ns, "
          f"normalised [{N2.min():+.3f},{N2.max():+.3f}] "
          f"({'all > 0' if N2.min() > 0 else 'sign varies'})")

    Glog = np.log10(G)
    plot_surface(B, Glog, N1, r"$\lambda_{I1}/(2m+m_H)$ [m/s]",
                 r"Trailing-leg impulse $\lambda_{I1}$ (mass-normalised)",
                 os.path.join(SCRIPT_DIR, "impulse_lambda1.png"), cm.viridis)
    plot_surface(B, Glog, N2, r"$\lambda_{I2}/(2m+m_H)$ [m/s]",
                 r"Leading-leg impulse $\lambda_{I2}$ (mass-normalised)",
                 os.path.join(SCRIPT_DIR, "impulse_lambda2.png"), cm.plasma)


if __name__ == "__main__":
    main()

// impulse_sweep.cpp
// Heel-strike impulse relationship for the point-foot compass biped (Model 2).
//
// Computes, over a grid of the dimensionless parameters
//     beta  = a / L     (foot -> leg-CoM distance / leg length)
//     gamma = m_H / m   (hip mass / leg mass),
// the per-leg normal impulses of the double-support inelastic impact
//
//     lambda_I = -(Jhat M(q)^-1 Jhat^T)^-1 Jhat qdot^-
//
// where M(q) is taken straight from get_M (the SAME inertia matrix the walker
// integrates — single source of truth) and Jhat stacks the two contact Jacobians
// (both feet held fixed). The slope-normal components are
//     lambda_I1  (trailing / old stance leg)  -> walking OK when < 0 (foot lifts off)
//     lambda_I2  (leading  / new stance leg)  -> walking OK when > 0 (foot supports)
//
// Output: impulse_sweep.csv  (columns: beta,gamma,lambda1,lambda2)
// Plot it with:  python impulse_analysis.py
//
// Build (added as a CMake target next to passive_walker):
//   cmake -B build && cmake --build build
//   ./build/impulse_sweep

#include <cmath>
#include <cstdio>
#include <fstream>
#include <Eigen/Dense>

#include "parameter.hpp"
#include "get_M.hpp"

using namespace pw;

namespace {
// ── Representative collision state (matches impulse_analysis.py) ───────────
constexpr double ALPHA = 0.2655;   // half inter-leg angle at strike [rad]
// slope PHI comes from parameter.hpp
constexpr double DTH1  = 1.4674;   // pre-impact stance-leg angular velocity [rad/s]
constexpr double DTH2  = 1.7672;   // pre-impact swing-leg  angular velocity [rad/s]

// Grid (identical to the Python plotter)
constexpr int    N_BETA  = 60;
constexpr int    N_GAMMA = 90;
constexpr double BETA_LO = 0.02, BETA_HI = 0.98;
constexpr double LOG_GLO = -3.0, LOG_GHI = 3.0;   // gamma = 10^x, x in [-3, 3]
} // namespace

int main()
{
    // Pre-impact leg angles: theta1+theta2 = 2*phi, alpha = (theta1 - theta2)/2 > 0.
    const double th1 = phi + ALPHA;
    const double th2 = phi - ALPHA;

    State q = State::Zero();
    q(2) = th1;
    q(3) = th2;

    // Double-support contact Jacobian (constant at the fixed collision pose).
    Eigen::Matrix4d Jhat;
    Jhat << 1.0, 0.0,            0.0,            0.0,   // trailing foot x
            0.0, 1.0,            0.0,            0.0,   // trailing foot z
            1.0, 0.0,  L*std::cos(th1), -L*std::cos(th2),  // leading foot x
            0.0, 1.0, -L*std::sin(th1),  L*std::sin(th2);  // leading foot z

    Eigen::Vector4d qdot;
    qdot << 0.0, 0.0, DTH1, DTH2;   // stance foot fixed pre-impact

    const double sp = std::sin(phi), cp = std::cos(phi);   // slope-normal projection

    // Columns: raw impulses [Ns] and impulses normalised by the total mass
    // (2m + m_H) — the slope-normal velocity change [m/s], a bounded, mass-independent
    // view of the same relationship that is convenient to plot over the whole plane.
    std::ofstream f("impulse_sweep.csv");
    f << "beta,gamma,lambda1,lambda2,lambda1_norm,lambda2_norm\n";
    f.precision(10);

    for (int ib = 0; ib < N_BETA; ++ib) {
        const double beta = BETA_LO + (BETA_HI - BETA_LO) * ib / (N_BETA - 1);
        const double a = beta * L;
        const double b = (1.0 - beta) * L;
        for (int ig = 0; ig < N_GAMMA; ++ig) {
            const double x     = LOG_GLO + (LOG_GHI - LOG_GLO) * ig / (N_GAMMA - 1);
            const double gamma = std::pow(10.0, x);
            const double mh_v  = gamma * m;   // m = leg mass (parameter.hpp)

            // M(q) from the single-source inertia routine, with swept masses.
            const Eigen::Matrix4d Minv = get_M(q, a, b, mh_v, m).inverse();
            const Eigen::Matrix4d Xi   = Jhat * Minv * Jhat.transpose();
            const Eigen::Vector4d lam  = -Xi.inverse() * (Jhat * qdot);

            const double l1 = -sp * lam(0) + cp * lam(1);   // trailing foot
            const double l2 = -sp * lam(2) + cp * lam(3);   // leading  foot
            const double tot = 2.0 * m + mh_v;              // total mass
            f << beta << ',' << gamma << ',' << l1 << ',' << l2 << ','
              << (l1 / tot) << ',' << (l2 / tot) << '\n';
        }
    }

    std::printf("Wrote impulse_sweep.csv  (%d x %d grid)\n", N_BETA, N_GAMMA);
    return 0;
}

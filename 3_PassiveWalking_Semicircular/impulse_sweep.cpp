// impulse_sweep.cpp
// Heel-strike impulse relationship for the SEMICIRCULAR-foot compass biped (Model 3).
//
// Same idea as the point-foot version (2_PassiveWalking_Non_Semicircular): over a grid
// of beta = a/L and gamma = m_H/m, compute the per-leg normal impulses of the
// double-support inelastic impact
//
//     lambda_I = -(Jhat M(q)^-1 Jhat^T)^-1 Jhat qdot^-
//
// using M(q) straight from get_M (single source of truth — R does not enter M). The
// only semicircular-foot difference is the contact Jacobian: the leading (swing) leg's
// heel touches the circular arc, so its theta2 terms use (L - R) instead of L, matching
// the impact Jacobian in change.hpp.
//
//     lambda_I1  (trailing / old stance leg)  -> walking OK when < 0 (foot lifts off)
//     lambda_I2  (leading  / new stance leg)  -> walking OK when > 0 (foot supports)
//
// Output: impulse_sweep.csv  (beta,gamma,lambda1,lambda2,lambda1_norm,lambda2_norm)
// Plot with:  python impulse_analysis.py

#include <cmath>
#include <cstdio>
#include <fstream>
#include <Eigen/Dense>

#include "parameter.hpp"
#include "get_M.hpp"

using namespace sc;

namespace {
// ── Representative collision state (from the Model-3 limit cycle) ──────────
constexpr double ALPHA = 0.24395;  // half inter-leg angle at strike [rad] (from makeQ0)
// slope PHI and foot radius R come from parameter.hpp
constexpr double DTH1  = 1.44;     // pre-impact stance-leg angular velocity [rad/s]
constexpr double DTH2  = 1.20;     // pre-impact swing-leg  angular velocity [rad/s]

constexpr int    N_BETA  = 60;
constexpr int    N_GAMMA = 90;
constexpr double BETA_LO = 0.02, BETA_HI = 0.98;
constexpr double LOG_GLO = -3.0, LOG_GHI = 3.0;   // gamma = 10^x, x in [-3, 3]
} // namespace

int main()
{
    const double th1 = phi + ALPHA;   // stance leg (forward) at strike
    const double th2 = phi - ALPHA;   // swing leg (about to land ahead)

    State q = State::Zero();
    q(2) = th1;
    q(3) = th2;

    // Double-support contact Jacobian. Trailing foot fixed at the origin; leading
    // (swing) foot lands on the semicircular arc, so its theta2 moment arm is (L-R).
    const double Lr = L - R;
    Eigen::Matrix4d Jhat;
    Jhat << 1.0, 0.0,            0.0,             0.0,   // trailing foot x
            0.0, 1.0,            0.0,             0.0,   // trailing foot z
            1.0, 0.0,  L*std::cos(th1), -Lr*std::cos(th2),  // leading foot x
            0.0, 1.0, -L*std::sin(th1),  Lr*std::sin(th2);  // leading foot z

    Eigen::Vector4d qdot;
    qdot << 0.0, 0.0, DTH1, DTH2;

    const double sp = std::sin(phi), cp = std::cos(phi);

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
            const double mh_v  = gamma * m;

            const Eigen::Matrix4d Minv = get_M(q, a, b, mh_v, m).inverse();
            const Eigen::Matrix4d Xi   = Jhat * Minv * Jhat.transpose();
            const Eigen::Vector4d lam  = -Xi.inverse() * (Jhat * qdot);

            const double l1  = -sp * lam(0) + cp * lam(1);   // trailing foot
            const double l2  = -sp * lam(2) + cp * lam(3);   // leading  foot
            const double tot = 2.0 * m + mh_v;
            f << beta << ',' << gamma << ',' << l1 << ',' << l2 << ','
              << (l1 / tot) << ',' << (l2 / tot) << '\n';
        }
    }

    std::printf("Wrote impulse_sweep.csv  (%d x %d grid)\n", N_BETA, N_GAMMA);
    return 0;
}

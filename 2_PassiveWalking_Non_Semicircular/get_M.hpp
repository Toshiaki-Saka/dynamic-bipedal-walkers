#pragma once
// get_M.hpp
// 4×4 configuration-dependent inertia matrix M(q).
// Supports flg==0 (simple) and flg==1 (slope, with optional debug w-terms).

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"

namespace pw {

// ── Parameterised inertia matrix (single source of the standard formula) ──
// Runtime masses/CoM offsets so analysis tools (e.g. impulse_sweep.cpp) can sweep
// beta = a/L and gamma = mh/m without recompiling. Leg length L stays the global
// constant. Mirrors the standard (non-debug) M(q) used by both flg==0 and flg==1.
inline Eigen::Matrix4d get_M(const State& q, double a, double b, double mh, double m)
{
    using std::cos, std::sin;
    const double th1 = q(2), th2 = q(3);
    const double dth = th1 - th2;

    Eigen::Matrix4d M = Eigen::Matrix4d::Zero();
    M(0,0) = 2.0*m + mh;
    M(0,2) =  (a*m + L*(m + mh)) * cos(th1);
    M(0,3) = -b*m * cos(th2);
    M(1,1) = 2.0*m + mh;
    M(1,2) = -(a*m + L*(m + mh)) * sin(th1);
    M(1,3) =  b*m * sin(th2);
    M(2,2) = a*a*m + L*L*(m + mh);
    M(2,3) = -b*L*m * cos(dth);
    M(3,3) = b*b*m;

    // Symmetrise upper → lower triangle
    for (int i = 1; i < 4; ++i)
        for (int j = 0; j < i; ++j)
            M(i,j) = M(j,i);

    return M;
}

inline Eigen::Matrix4d get_M(const State& q)
{
    if constexpr (flg == 1 && debug_flg == 1) {
        // ── Slope model with lateral offset w (debug only) ────────────
        using std::cos, std::sin;
        const double th1 = q(2), th2 = q(3);
        const double dth = th1 - th2;
        Eigen::Matrix4d M = Eigen::Matrix4d::Zero();
        M(0,0) = 2.0*m + mh;
        M(0,2) = (a*m + L*(m + mh))*cos(th1) - m*w*sin(th1);
        M(0,3) = -m*(b*cos(th2) + w*sin(th2));
        M(1,1) = 2.0*m + mh;
        M(1,2) = -m*w*cos(th1) - (a*m + L*(m + mh))*sin(th1);
        M(1,3) = -m*w*cos(th2) + b*m*sin(th2);
        M(2,2) = a*a*m + L*L*(m + mh) + m*w*w;
        M(2,3) = L*m*(-b*cos(dth) + w*sin(dth));
        M(3,3) = m*(b*b + w*w);
        for (int i = 1; i < 4; ++i)
            for (int j = 0; j < i; ++j) M(i,j) = M(j,i);
        return M;
    } else {
        // Flat ground (flg==0) and standard slope (flg==1) share one formula.
        return get_M(q, a, b, mh, m);
    }
}

} // namespace pw

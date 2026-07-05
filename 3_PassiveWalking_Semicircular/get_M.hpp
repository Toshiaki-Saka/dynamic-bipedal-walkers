#pragma once
// get_M.hpp
// 4×4 inertia matrix M(q).
// Both flg==0 and flg==1 use the same matrix for this model
// (the semicircular foot radius R only affects the Jacobian, not M).

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"

namespace sc {

// ── Parameterised inertia matrix (single source of the formula) ───────────
// Runtime masses/CoM offsets so analysis tools (e.g. impulse_sweep.cpp) can sweep
// beta = a/L and gamma = mh/m without recompiling. Leg length L stays the global
// constant. (R does not enter M — it only affects the contact Jacobian.)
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

    // Symmetrise
    for (int i = 1; i < 4; ++i)
        for (int j = 0; j < i; ++j)
            M(i,j) = M(j,i);

    return M;
}

inline Eigen::Matrix4d get_M(const State& q)
{
    return get_M(q, a, b, mh, m);
}

} // namespace sc

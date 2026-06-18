#pragma once
// get_v2.hpp
// Hip-only reference trajectory generator (used in Phase 2).

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"

namespace robot {

/// Compute the scalar virtual hip input  v2.
/// @param tb      Time relative to phase start.
/// @param q       Full 12-element state.
/// @param flag2   Current contact flag.
/// @param qq      Saved state at the beginning of the current step.
/// @return        Scalar virtual hip input.
inline double get_v2(double tb, const State& q, int flag2, const State& qq)
{
    if (flag2 == 2) tb -= T1;

    const double dq4 = q(9), dq5 = q(10);
    const double y  = q(3) - q(4);
    const double dy = dq4  - dq5;

    // Hip reference: alpha2 -> 2*alpha1  (5th-order polynomial)
    const double alpha2 = qq(3) - qq(4);
    const double span   = 2.0*alpha1 - alpha2;
    const double B1 =  6.0*span / std::pow(Tset2, 5);
    const double B2 =-15.0*span / std::pow(Tset2, 4);
    const double B3 = 10.0*span / std::pow(Tset2, 3);
    const double B6 = alpha2;

    double HD, dHD, ddHD;
    if (tb < 0.0) {
        HD = alpha2; dHD=0.0; ddHD=0.0;
    } else if (tb < Tset2) {
        HD  = B1*std::pow(tb,5)+B2*std::pow(tb,4)+B3*std::pow(tb,3)+B6;
        dHD = 5*B1*std::pow(tb,4)+4*B2*std::pow(tb,3)+3*B3*tb*tb;
        ddHD=20*B1*std::pow(tb,3)+12*B2*tb*tb+6*B3*tb;
    } else {
        HD=2.0*alpha1; dHD=0.0; ddHD=0.0;
    }

    constexpr double KP = 200.0;
    constexpr double KD = 10000.0;
    return ddHD + KD*(dHD - dy) + KP*(HD - y);
}

} // namespace robot

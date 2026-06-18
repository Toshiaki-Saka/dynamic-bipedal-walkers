#pragma once
// get_v.hpp
// Reference trajectory generator for the full 3-DOF control law (Phase 3).

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"

namespace robot {

/// Compute the virtual input  v = [v1; v2; v3]  for Phase 3.
/// @param tb     Time relative to the start of the current gait cycle.
/// @param q      Full 12-element state vector.
/// @param flag2  Current contact flag (2 = both feet, 3 = single stance).
/// @return       3-element virtual input vector.
inline Eigen::Vector3d get_v(double tb, const State& q, int flag2)
{
    // Adjust time base
    if (flag2 == 2) tb -= T2;

    const double dq3=q(8), dq4=q(9), dq5=q(10), dq6=q(11);
    const Eigen::Vector3d y   { q(2)-q(3), q(3)-q(4), q(4)-q(5) };
    const Eigen::Vector3d dy  { dq3-dq4,   dq4-dq5,   dq5-dq6   };

    // ----- Stance-leg reference (5th-order poly: gamma1 -> 0) -----
    const double A1 = -6.0*gamma1 / std::pow(Tset1, 5);
    const double A2 = 15.0*gamma1 / std::pow(Tset1, 4);
    const double A3 =-10.0*gamma1 / std::pow(Tset1, 3);
    const double A6 = gamma1;

    double SPD, dSPD, ddSPD;
    if (tb < 0.0) {
        SPD=gamma1; dSPD=0.0; ddSPD=0.0;
    } else if (tb < Tset3) {
        SPD  = A1*std::pow(tb,5)+A2*std::pow(tb,4)+A3*std::pow(tb,3)+A6;
        dSPD = 5*A1*std::pow(tb,4)+4*A2*std::pow(tb,3)+3*A3*tb*tb;
        ddSPD=20*A1*std::pow(tb,3)+12*A2*tb*tb+6*A3*tb;
    } else {
        SPD=0.0; dSPD=0.0; ddSPD=0.0;
    }

    // ----- Hip reference (5th-order poly: -2*alpha1 -> 2*alpha1) -----
    const double B1 = 24.0*alpha1 / std::pow(Tset2, 5);
    const double B2 =-60.0*alpha1 / std::pow(Tset2, 4);
    const double B3 = 40.0*alpha1 / std::pow(Tset2, 3);
    const double B6 =-2.0*alpha1;

    double HD, dHD, ddHD;
    if (tb < 0.0) {
        HD=-2.0*alpha1; dHD=0.0; ddHD=0.0;
    } else if (tb < Tset2) {
        HD  = B1*std::pow(tb,5)+B2*std::pow(tb,4)+B3*std::pow(tb,3)+B6;
        dHD = 5*B1*std::pow(tb,4)+4*B2*std::pow(tb,3)+3*B3*tb*tb;
        ddHD=20*B1*std::pow(tb,3)+12*B2*tb*tb+6*B3*tb;
    } else {
        HD=2.0*alpha1; dHD=0.0; ddHD=0.0;
    }

    // ----- Swing-leg reference (5th-order poly: 0 -> -gamma1) -----
    const double C1 = -6.0*gamma1 / std::pow(Tset3, 5);
    const double C2 = 15.0*gamma1 / std::pow(Tset3, 4);
    const double C3 =-10.0*gamma1 / std::pow(Tset3, 3);

    double SWD, dSWD, ddSWD;
    if (tb < 0.0) {
        SWD=0.0; dSWD=0.0; ddSWD=0.0;
    } else if (tb < Tset3) {
        SWD  = C1*std::pow(tb,5)+C2*std::pow(tb,4)+C3*std::pow(tb,3);
        dSWD = 5*C1*std::pow(tb,4)+4*C2*std::pow(tb,3)+3*C3*tb*tb;
        ddSWD=20*C1*std::pow(tb,3)+12*C2*tb*tb+6*C3*tb;
    } else {
        SWD=-gamma1; dSWD=0.0; ddSWD=0.0;
    }

    constexpr double KP = 200.0;
    constexpr double KD = 10000.0;
    const Eigen::Vector3d ddyd { ddSPD, ddHD, ddSWD };
    const Eigen::Vector3d dyd  {  dSPD,  dHD,  dSWD };
    const Eigen::Vector3d yd   {   SPD,   HD,   SWD  };

    return ddyd + KD*(dyd - dy) + KP*(yd - y);
}

} // namespace robot

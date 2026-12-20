#pragma once
// gait.hpp
// Outputs and reference trajectories.

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include "parameter.hpp"

namespace robot {

/// Output candidates  y = C * coordinates.  Flight tracks the first 10, stance
/// the last 9 (leg 2, arms, torso).
enum Output { YAW1, ROLL1, THIGH1, KNEE1, YAW2, ROLL2, THIGH2, KNEE2, ARM1, ARM2,
              TORSO_YAW, TORSO_ROLL, TORSO_PITCH, NY };
using VecY = Eigen::Matrix<double, NY, 1>;

inline const Eigen::Matrix<double, NY, NQ>& outputMatrix()
{
    static const Eigen::Matrix<double, NY, NQ> C = [] {
        Eigen::Matrix<double, NY, NQ> c = Eigen::Matrix<double, NY, NQ>::Zero();
        c(YAW1,A1) = 1;  c(ROLL1,B1) = 1;  c(THIGH1,TH2) = 1;
        c(KNEE1,TH1) = 1;  c(KNEE1,TH2) = -1;     // flexion > 0
        c(YAW2,A2) = 1;  c(ROLL2,B2) = 1;  c(THIGH2,TH3) = 1;
        c(KNEE2,TH4) = 1;  c(KNEE2,TH3) = -1;     // flexion > 0
        c(ARM1,AS) = 1;  c(ARM1,PHI) = -1;
        c(ARM2,AW) = 1;  c(ARM2,PHI) = -1;
        c(TORSO_YAW,PSI) = 1;  c(TORSO_ROLL,RHO) = 1;  c(TORSO_PITCH,PHI) = 1;
        return c;
    }();
    return C;
}

struct Ref { double y = 0, dy = 0, ddy = 0; };

/// 5th-order polynomial (y0, dy0, 0) -> (yf, 0, 0) in time T, then constant.
inline Ref quintic(double t, double T, double y0, double dy0, double yf)
{
    if (t >= T) return { yf, 0.0, 0.0 };
    const double s = std::max(0.0, t/T), d = yf - y0, v = dy0*T;
    const double c3 = 10*d - 6*v, c4 = -15*d + 8*v, c5 = 6*d - 3*v;
    Ref r;
    r.y   = y0 + s*(v + s*s*(c3 + s*(c4 + s*c5)));
    r.dy  = (v + s*s*(3*c3 + s*(4*c4 + s*5*c5))) / T;
    r.ddy = s*(6*c3 + s*(12*c4 + s*20*c5)) / (T*T);
    return r;
}

} // namespace robot

#pragma once
// gait.hpp
// Kinematics, outputs and reference trajectories.

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include "parameter.hpp"

namespace robot {

inline Eigen::Vector2d dir(double th) { return Eigen::Vector2d(std::sin(th), std::cos(th)); }

struct Pose { Eigen::Vector2d tip1, c1, hip, tip2, c2; };   // c = centre of a foot arc

inline Pose pose(const State& q)
{
    Pose p;
    p.tip1 = q.head<2>();
    p.c1   = p.tip1 + R*dir(q(2));
    p.hip  = p.tip1 + L1*dir(q(2)) + L2*dir(q(3));
    p.tip2 = p.hip - L2*dir(q(4)) - L1*dir(q(5));
    p.c2   = p.tip2 + R*dir(q(5));
    return p;
}

/// Lowest point of the finite swing-foot arc above the floor (y = 0).
inline double footClearance(const Eigen::Vector2d& c, double th)
{
    // The lowest point of the full circle is at arc angle s = th.
    const double s = std::clamp(th, -foot_half_angle, foot_half_angle);
    return c.y() - R*std::cos(s - th);
}

/// Outputs: stance knee, inter-thigh angle, swing knee, torso (absolute),
/// stance-side shoulder, swing-side shoulder.  y = C * angles.
inline const Eigen::Matrix<double, NU, NQ>& outputMatrix()
{
    static const Eigen::Matrix<double, NU, NQ> C = [] {
        Eigen::Matrix<double, NU, NQ> c = Eigen::Matrix<double, NU, NQ>::Zero();
        c(0,2) = 1; c(0,3) = -1;
        c(1,3) = 1; c(1,4) = -1;
        c(2,4) = 1; c(2,5) = -1;
        c(3,6) = 1;
        c(4,7) = 1; c(4,6) = -1;
        c(5,8) = 1; c(5,6) = -1;
        return c;
    }();
    return C;
}

struct Ref { double y = 0, dy = 0, ddy = 0; };

/// 5th-order polynomial (y0, dy0, 0) -> (yf, 0, 0) in time T, then constant.
/// Model 5 uses the same polynomial with dy0 = 0.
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

/// Bump  A*64*s^3*(1-s)^3 : zero position/velocity/acceleration at both ends.
inline Ref bump(double t, double T, double A)
{
    if (t <= 0.0 || t >= T) return {};
    const double s = t/T, p = s*(1-s), dp = 1 - 2*s;
    return { 64*A*p*p*p, 64*A*3*p*p*dp/T, 64*A*(6*p*dp*dp - 6*p*p)/(T*T) };
}

} // namespace robot

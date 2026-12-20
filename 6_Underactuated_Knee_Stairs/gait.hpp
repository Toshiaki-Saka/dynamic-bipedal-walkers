#pragma once
// gait.hpp
// Kinematics, foothold planner and reference trajectories.

#include <Eigen/Dense>
#include <cmath>
#include <limits>
#include "parameter.hpp"
#include "terrain.hpp"

namespace robot {

// ----------------------------------------------------------------------
// Kinematics
// ----------------------------------------------------------------------
struct Pose {
    Eigen::Vector2d knee1, hip, knee2, tip2;
    Eigen::Vector2d c1, c2;      // centres of the stance / swing foot arcs
};

inline Pose pose(const State& q)
{
    auto dir = [](double th) { return Eigen::Vector2d(std::sin(th), std::cos(th)); };
    Pose p;
    const Eigen::Vector2d tip1(q(0), q(1));
    p.c1    = tip1    + R  * dir(q(2));
    p.knee1 = tip1    + L1 * dir(q(2));
    p.hip   = p.knee1 + L2 * dir(q(3));
    p.knee2 = p.hip   - L2 * dir(q(4));
    p.tip2  = p.knee2 - L1 * dir(q(5));
    p.c2    = p.tip2  + R  * dir(q(5));
    return p;
}

/// Outputs: stance knee, hip, swing knee (relative angles).
inline Eigen::Vector3d output(const State& q)
{ return { q(2)-q(3), q(3)-q(4), q(4)-q(5) }; }

inline Eigen::Vector3d outputRate(const State& q)
{ return { q(8)-q(9), q(9)-q(10), q(10)-q(11) }; }

/// Smallest vertical distance between a leg (finite foot arc and shank) and
/// the terrain.  Negative = the leg cuts into a tread or a riser.
inline double legClearance(const Eigen::Vector2d& c, const Eigen::Vector2d& tip,
                           double th, const Stairs& st)
{
    double d = std::numeric_limits<double>::infinity();
    constexpr int N = 60;
    for (int i = 0; i <= N; ++i) {
        // body-fixed arc angle: -half = heel, +half = toe
        const double s = foot_half_angle * (2.0*i/N - 1.0);
        const double x = c.x() + R*std::sin(s - th);
        const double y = c.y() - R*std::cos(s - th);
        d = std::min(d, y - st.height(x));
    }
    constexpr int K = 10;
    const Eigen::Vector2d axis(std::sin(th), std::cos(th));
    for (int i = 0; i <= K; ++i) {
        const Eigen::Vector2d p = tip + axis*(L1*i/K);
        d = std::min(d, p.y() - st.height(p.x()));
    }
    return d;
}

// ----------------------------------------------------------------------
// Foothold planner
//
// The outputs are settled before touchdown, so the robot lands in a fixed
// posture.  Rolling without slip keeps  x_contact - R*th1  constant, hence
// that posture also fixes where the swing foot lands.  Solve for it:
//   unknowns : stance-thigh angle th2 at touchdown, hip angle yh = th2 - th3
//   equations: contact point of the swing foot = (x_land, h_land)
// ----------------------------------------------------------------------
struct StepPlan {
    double x_land = 0.0, h_land = 0.0;
    Eigen::Vector3d yd = Eigen::Vector3d::Zero();   // outputs at touchdown
    bool ok = false;
};

inline StepPlan planStep(const State& q, double h_stance,
                         double x_land, double h_land, const GaitParam& gp)
{
    const double x_inv = q(0) + R*std::sin(q(2)) - R*q(2);
    auto residual = [&](const Eigen::Vector2d& z) {
        const double th2 = z(0), th3 = z(0) - z(1);
        const double th1 = th2 + gp.knee_stance;
        const double th4 = th3 + gp.knee_land;
        const double cx = x_inv + R*th1 + (L1-R)*std::sin(th1) + L2*std::sin(th2)
                        - L2*std::sin(th3) - (L1-R)*std::sin(th4);
        const double cy = h_stance + R + (L1-R)*std::cos(th1) + L2*std::cos(th2)
                        - L2*std::cos(th3) - (L1-R)*std::cos(th4);
        return Eigen::Vector2d(cx - x_land, cy - (h_land + R));
    };

    StepPlan plan;
    plan.x_land = x_land;
    plan.h_land = h_land;
    Eigen::Vector2d z(0.2, 0.8);
    for (int it = 0; it < 50; ++it) {
        const Eigen::Vector2d r = residual(z);
        if (r.norm() < 1e-12) { plan.ok = true; break; }
        constexpr double e = 1e-7;
        Eigen::Matrix2d J;
        for (int j = 0; j < 2; ++j) {
            Eigen::Vector2d zp = z, zm = z;
            zp(j) += e; zm(j) -= e;
            J.col(j) = (residual(zp) - residual(zm)) / (2.0*e);
        }
        Eigen::Vector2d dz = J.fullPivLu().solve(-r);
        const double nrm = dz.norm();
        if (!(nrm < 1e6)) break;
        if (nrm > 0.3) dz *= 0.3/nrm;
        z += dz;
    }
    plan.ok = plan.ok && z(0) > -0.2 && z(0) < 1.0 && z(1) > 0.0 && z(1) < 2.0;
    plan.yd = Eigen::Vector3d(gp.knee_stance, z(1), -gp.knee_land);
    return plan;
}

// ----------------------------------------------------------------------
// Reference trajectories
// ----------------------------------------------------------------------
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

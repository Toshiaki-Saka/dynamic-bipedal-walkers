#pragma once
#include <array>
#include <Eigen/Dense>
#include "parameters.hpp"

using State  = std::array<double, 12>;
using Vec4   = Eigen::Matrix<double, 4, 1>;
using Vec6   = Eigen::Matrix<double, 6, 1>;
using Mat6   = Eigen::Matrix<double, 6, 6>;
using Mat46  = Eigen::Matrix<double, 4, 6>;

// Simulation flags shared between RHS, event, and main loop
struct WalkerFlags {
    bool RUN    = true;   // false → walker left ground
    bool OUT    = true;   // false → walker out of range (unused but kept)
    bool IMPACT = true;   // false → legs separated >= 0.01 rad; collision can trigger
    bool LOCK   = true;   // DVA locked (always true in this model)
    double TH_H0 = 0.0;  // hip angle at last impact (for trajectory reference)
    double Timp  = 0.0;   // time of last impact
};

Mat6  get_M(const State& q);
Vec6  get_h(const State& q);
Vec6  get_f(const State& q);
Vec6  get_N(const State& q, const Vec6& U);
Vec6  get_u(const State& q, double t, const WalkerFlags& flags);

// ODE right-hand side; may modify flags.RUN and flags.IMPACT
State rimless_rhs(double t, const State& q, WalkerFlags& flags);

// Post-impact state update (leg swap + impact equations)
State change(const State& Q);

// Collision event value: zero-crossing triggers end of ODE segment
// Returns q[sZ] + (L-R)*cos(Th1) - (L-R)*cos(Th2)
double collision_value(const State& q);

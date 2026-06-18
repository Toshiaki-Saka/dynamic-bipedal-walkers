#pragma once
// parameter.hpp
// Physical constants and state-vector layout for the rimless wheel model
// of Asano (2013, JRSJ 31(4): 435-445).

#include <Eigen/Dense>
#include <numbers>

namespace rw {

// ── Physical parameters ───────────────────────────────────────────────
constexpr double m    = 1.0;                          // spoke mass [kg]
constexpr double L    = 1.0;                          // spoke length [m]
constexpr double I0   = 1.0;                          // moment of inertia [kg·m²]
constexpr double alph = std::numbers::pi / 4.0;       // half inter-spoke angle [rad]
constexpr double phi  = 0.1;                          // slope angle [rad]
constexpr double g    = 9.81;                         // gravity [m/s²]

// ── Simulation settings ────────────────────────────────────────────────
constexpr int    maxstep = 100;
constexpr double tstt    = 0.0;
constexpr double tend    = 15.0;
constexpr double tdiv    = 1.0e-5;   // output interval [s] for time-series CSV

// ── ode45 (DOPRI5) tolerances (commonly used defaults) ────────────────────────
constexpr double ode_rtol = 1.0e-3;
constexpr double ode_atol = 1.0e-6;

// ── State vector layout (0-based) ─────────────────────────────────────
//  q(0) = x   – horizontal position of hub contact point
//  q(1) = z   – vertical   position of hub contact point
//  q(2) = th  – stance-spoke angle [rad]
//  q(3) = dx
//  q(4) = dz
//  q(5) = dth
constexpr int STATE_DIM = 6;
using State = Eigen::Matrix<double, STATE_DIM, 1>;

// ── Initial state ──────────────────────────────────────────────────────
inline State makeQ0()
{
    State q = State::Zero();
    q(5) = 0.5;   // initial angular velocity [rad/s]
    return q;
}

} // namespace rw

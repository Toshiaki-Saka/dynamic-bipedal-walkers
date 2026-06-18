#pragma once
// parameter.hpp
// Physical constants and state layout for the passive dynamic walking
// biped with SEMICIRCULAR FEET on a sloped ground.
//
// Three reference parameter sets are provided as
// named structs so you can switch between them at compile time or runtime.

#include <Eigen/Dense>
#include <cmath>

namespace sc {

// ── Mode flags ─────────────────────────────────────────────────────────
//  flg == 0 : point feet, flat ground (simplified)
//  flg == 1 : semicircular feet, sloped ground with tanh friction
constexpr int flg       = 1;
constexpr int debug_flg = 0;

// ── Physical parameters (default: phi=0.04, mu=0.44, R=0.178) ─────────
constexpr double m   =  5.0;     // leg mass [kg]
constexpr double mh  = 10.0;     // hip mass [kg]
constexpr double L   =  1.0;     // leg length [m]
constexpr double a   =  0.5;     // CoM dist. from hip [m]
constexpr double b   =  0.5;     // CoM dist. from foot [m]
constexpr double R   =  0.178;   // foot (semicircle) radius [m]
constexpr double phi =  0.04;    // slope angle [rad]
constexpr double g   =  9.81;    // gravity [m/s²]

// ── Friction model parameters ──────────────────────────────────────────
constexpr double c_val  = 100.0;
constexpr double m_ini  =   0.48;  // μ (friction coefficient scale)

// ── Simulation settings ────────────────────────────────────────────────
constexpr double simulation_time = 15.0;
constexpr int    max_steps       = 100;

// ── State vector layout (0-based) ─────────────────────────────────────
//  q(0) = x       horizontal position of stance foot contact
//  q(1) = z       vertical   position of stance foot contact
//  q(2) = theta1  stance-leg angle [rad]
//  q(3) = theta2  swing-leg  angle [rad]
//  q(4) = dx
//  q(5) = dz
//  q(6) = dtheta1
//  q(7) = dtheta2
constexpr int STATE_DIM = 8;
using State = Eigen::Matrix<double, STATE_DIM, 1>;

// ── Initial conditions (from PassiveWalking_secmicircular_cpp_full.csv / data_動作しなくなった際の初期化用.mat) ──
inline State makeQ0()
{
    State q;
    q(0) =  0.043170194187328;    // x
    q(1) =  0.0035468430370665;   // z
    q(2) = -0.20395083;           // th1
    q(3) =  0.28395083;           // th2
    q(4) =  0.8394727;            // result_5
    q(5) = -0.0368970218746604;   // result_6
    q(6) =  0.07669831;           // result_7
    q(7) =  0.83806011;           // result_8
    return q;
}

// ── Alternative parameter sets (runtime-selectable) ───────────────────
struct Params {
    double phi;
    double m_ini;
    double R;
    double simulation_time;
};

// phi=0.03, mu=0.40, R=0.10
constexpr Params PARAMS_PHI003 { 0.03, 0.40, 0.10, 10.0 };
// phi=0.04, mu=0.44, R=0.10
constexpr Params PARAMS_PHI004 { 0.04, 0.44, 0.10, 10.0 };
// phi=0.05, mu=0.48, R=0.10
constexpr Params PARAMS_PHI005 { 0.05, 0.48, 0.10, 10.0 };

} // namespace sc

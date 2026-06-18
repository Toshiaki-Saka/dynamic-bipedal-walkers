#pragma once
// parameter.hpp
// Physical constants, flags, and state layout for the passive dynamic
// walking biped (non-semicircular / point feet, sloped ground).

#include <Eigen/Dense>

namespace pw {

// ── Mode flags ─────────────────────────────────────────────────────────
//  flg == 0 : flat ground, simplified (no friction model)
//  flg == 1 : sloped ground with Coulomb friction (tanh model)
constexpr int  flg       = 1;
constexpr int  debug_flg = 0;   // 1 = use full w-term inertia matrix

// ── Physical parameters ────────────────────────────────────────────────
constexpr double m   =  5.0;    // leg mass [kg]
constexpr double mh  = 10.0;    // hip mass [kg]
constexpr double w   =  0.001;  // lateral offset (debug mode) [m]
constexpr double L   =  1.0;    // leg length [m]
constexpr double a   =  0.5;    // CoM distance from hip [m]
constexpr double b   =  0.5;    // CoM distance from foot [m]  (= L - a)
constexpr double phi =  0.05;   // slope angle [rad]
constexpr double g   =  9.81;   // gravity [m/s²]

// ── Friction model parameters (flg==1) ────────────────────────────────
constexpr double c_val  = 100.0;    // tanh sharpness coefficient
constexpr double m_ini  =   0.532;  // friction force magnitude scale

// ── Simulation settings ────────────────────────────────────────────────
constexpr double simulation_time = 5.0;
constexpr int    max_steps       = 100;

// ── State vector layout (0-based) ─────────────────────────────────────
//  q(0) = x       horizontal position of stance foot
//  q(1) = z       vertical   position of stance foot
//  q(2) = theta1  stance-leg angle [rad]
//  q(3) = theta2  swing-leg  angle [rad]
//  q(4) = dx
//  q(5) = dz
//  q(6) = dtheta1
//  q(7) = dtheta2
constexpr int STATE_DIM = 8;
using State = Eigen::Matrix<double, STATE_DIM, 1>;

// ── Initial state ──────────────────────────────────────────────────────
// Limit-cycle initial conditions from the reference simulation
// (PassiveWalking_non_secmicircular_cpp_full.csv, first data row).
// The simulation starts at a heel-strike event (theta1 + theta2 == 2*phi).
inline State makeQ0()
{
    State q;
    q(0) =  206.4540894477322;      // x        [m]
    q(1) =  -10.331315337092216;    // z        [m]
    q(2) =  -0.21551458955442412;   // theta1   [rad]
    q(3) =   0.3155145895544246;    // theta2   [rad]
    q(4) =   1.2976280068968957;    // dx       [m/s]
    q(5) =  -0.06493552230106593;   // dz       [m/s]
    q(6) =  -0.23913366365889932;   // dtheta1  [rad/s]
    q(7) =   0.6381671418977302;    // dtheta2  [rad/s]
    return q;
}

} // namespace pw

#pragma once
// parameter.hpp
// Robot parameters for the semicircular-foot walking robot

#include <Eigen/Dense>

namespace robot {

// --- Link / mass parameters ---
constexpr double m1     = 1.0;   // shank mass [kg]
constexpr double m2     = 1.0;   // thigh mass [kg]
constexpr double mh     = 10.0;  // hip mass [kg]
constexpr double R      = 0.5;   // foot radius [m]
constexpr double L1     = 0.5;   // shank length [m]
constexpr double L2     = 0.5;   // thigh length [m]
constexpr double a1     = 0.3;   // CoM distance of shank from hip-end [m]
constexpr double a2     = 0.3;   // CoM distance of thigh from hip-end [m]
constexpr double b1     = 0.2;   // CoM distance of shank from foot-end [m]
constexpr double b2     = 0.2;   // CoM distance of thigh from foot-end [m]
constexpr double alpha1 = 0.4;   // half inter-leg angle [rad]
constexpr double gamma1 = 0.0;   // foot angle offset [rad]
constexpr double g      = 9.81;  // gravitational acceleration [m/s^2]

// --- Control gains ---
constexpr double Kd = 40.0;
constexpr double Kp = 400.0;

// --- Phase timing ---
constexpr double T1    = 0.08;
constexpr double T2    = 0.13;
constexpr double Tset1 = 0.4;
constexpr double Tset2 = 0.4;
constexpr double Tset3 = 0.4;

// --- State dimension ---
//  q(0..1)  = (x, y) of stance foot contact point
//  q(2..5)  = joint angles (theta1..theta4)
//  q(6..7)  = (dx, dy) velocities of contact point
//  q(8..11) = angular velocities (dtheta1..dtheta4)
constexpr int STATE_DIM = 12;
using State = Eigen::Matrix<double, STATE_DIM, 1>;

// --- Input / torque selection matrices (6×3 and 6×2) ---
// S  maps [u1;u2;u3] -> generalized forces for all 3 actuators
inline Eigen::Matrix<double,6,3> makeS() {
    Eigen::Matrix<double,6,3> S = Eigen::Matrix<double,6,3>::Zero();
    S(2,0)= 1; S(3,0)=-1;
    S(3,1)= 1; S(4,1)=-1;
    S(4,2)= 1; S(5,2)=-1;
    return S;
}
// S13 maps [u1;u3] -> generalized forces (hip torque excluded)
inline Eigen::Matrix<double,6,2> makeS13() {
    Eigen::Matrix<double,6,2> S13 = Eigen::Matrix<double,6,2>::Zero();
    S13(2,0)= 1; S13(3,0)=-1;
    S13(4,1)= 1; S13(5,1)=-1;
    return S13;
}
// S2 maps [u2] -> generalized forces (hip only)
inline Eigen::Matrix<double,6,1> makeS2() {
    Eigen::Matrix<double,6,1> S2 = Eigen::Matrix<double,6,1>::Zero();
    S2(3)= 1; S2(4)=-1;
    return S2;
}

// --- Initial state ---
inline State makeQ0() {
    State q = State::Zero();
    q(4) = -2.0 * alpha1;
    q(5) = -2.0 * alpha1;
    return q;
}

} // namespace robot

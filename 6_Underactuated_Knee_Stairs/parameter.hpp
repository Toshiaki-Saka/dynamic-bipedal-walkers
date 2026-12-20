#pragma once
// parameter.hpp
// Physical parameters, gait parameters and state definition for model 6
// (stair climbing of the kneed biped with semicircular feet).
//
// The robot itself is identical to model 5 (5_Underactuated_Knee).

#include <Eigen/Dense>

namespace robot {

// --- Link / mass parameters (identical to model 5) ---
constexpr double m1 = 1.0;   // shank mass [kg]
constexpr double m2 = 1.0;   // thigh mass [kg]
constexpr double mh = 10.0;  // hip mass [kg]
constexpr double R  = 0.5;   // foot radius [m]
constexpr double L1 = 0.5;   // shank length [m]
constexpr double L2 = 0.5;   // thigh length [m]
constexpr double a1 = 0.3;   // shank CoM distance from the foot end  [m]
constexpr double a2 = 0.3;   // thigh CoM distance from the knee end  [m]
constexpr double b1 = 0.2;   // shank CoM distance from the knee end  [m]
constexpr double b2 = 0.2;   // thigh CoM distance from the hip end   [m]
constexpr double g  = 9.81;  // gravitational acceleration [m/s^2]

// Half opening angle of the foot arc, measured from the shank axis [rad].
// Model 5 treats the arc as unlimited; on stairs its finite length matters
// (toe against the next riser), so it is part of the model here.
constexpr double foot_half_angle = 0.45;

// Range of motion of the knees [rad], flexion positive.  Leaving it ends the
// simulation as a failure; the joint stop itself is not modelled.
constexpr double knee_flex_max = 2.4;
constexpr double knee_flex_min = -0.05;

// --- Output-tracking PD gains (identical to model 5) ---
constexpr double Kd = 40.0;
constexpr double Kp = 400.0;

// --- State:  q = [x, y, th1, th2, th3, th4, d/dt(...)] ---
//  (x, y)  tip of the stance shank (centre of the foot arc)
//  th1/th2 stance shank / thigh,  th3/th4 swing thigh / shank
//  All angles are absolute, measured from the vertical.
constexpr int STATE_DIM = 12;
using State = Eigen::Matrix<double, STATE_DIM, 1>;
using Vec6  = Eigen::Matrix<double, 6, 1>;

// Input matrix: u = [stance knee, hip, swing knee]
inline Eigen::Matrix<double,6,3> makeS() {
    Eigen::Matrix<double,6,3> S = Eigen::Matrix<double,6,3>::Zero();
    S(2,0) = 1; S(3,0) = -1;
    S(3,1) = 1; S(4,1) = -1;
    S(4,2) = 1; S(5,2) = -1;
    return S;
}

// Initial state (identical to model 5): stance leg upright, swing leg
// 0.8 rad ahead, everything at rest.
inline State makeQ0() {
    State q = State::Zero();
    q(4) = -0.8;
    q(5) = -0.8;
    return q;
}

// --- Gait parameters of one step ---
struct GaitParam {
    double knee_stance;   // stance-knee flexion at touchdown [rad]
    double knee_land;     // swing-knee flexion at touchdown  [rad]
    double knee_lift;     // additional mid-swing knee flexion [rad]
    double T_stance;      // settling time of the stance knee [s]
    double T_hip;         // settling time of the hip [s]
    double T_swing;       // settling time of the swing knee [s]
    double T1;            // double support: end of the free phase (I) [s]
    double T2;            // double support: end of the constant-torque phase (II) [s]
    double u1, u2, u3;    // constant front-knee / hip / rear-knee torque in phase II [N m]
};

} // namespace robot

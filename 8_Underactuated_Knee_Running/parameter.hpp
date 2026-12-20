#pragma once
// parameter.hpp
// Physical parameters, gait parameters and state definition for model 8
// (running biped).  The robot is the one of model 7
// (7_Underactuated_Knee_ArmSwing) with a smaller foot arc.

#include <Eigen/Dense>

namespace robot {

// --- Legs (model 5, except for the foot radius) ---
// With R = L1 = 0.5 m the centre of the foot arc is the knee joint, so the knee
// stays 0.5 m above the floor whatever the knee does: the leg cannot shorten
// like a spring, which running needs.  A smaller foot removes this.
constexpr double m1 = 1.0;   // shank mass [kg]
constexpr double m2 = 1.0;   // thigh mass [kg]
constexpr double R  = 0.15;  // foot radius [m] (models 5-7: 0.5, see below)
constexpr double L1 = 0.5;   // shank length [m]
constexpr double L2 = 0.5;   // thigh length [m]
constexpr double a1 = 0.3;   // shank CoM distance from the foot end  [m]
constexpr double a2 = 0.3;   // thigh CoM distance from the knee end  [m]
constexpr double b1 = 0.2;   // shank CoM distance from the knee end  [m]
constexpr double b2 = 0.2;   // thigh CoM distance from the hip end   [m]
constexpr double g  = 9.81;  // gravitational acceleration [m/s^2]

// --- Upper body ---
constexpr double mh = 2.0;                   // hip mass [kg]
constexpr double mt = 6.6;                   // torso mass [kg]
constexpr double ma = 0.7;                   // mass of one arm [kg] (5 % of the total)
constexpr double Lt = 0.50;                  // hip to shoulder [m]
constexpr double ct = 0.25;                  // torso CoM distance from the hip [m]
constexpr double La = 0.55;                  // arm length [m]
constexpr double ca = 0.25;                  // arm CoM distance from the shoulder [m]
constexpr double It = mt*Lt*Lt/12.0;         // torso inertia about its CoM [kg m^2]
constexpr double Ia = ma*La*La/12.0;         // arm inertia about its CoM [kg m^2]
constexpr double m_total = 2*(m1 + m2) + mh + mt + 2*ma;

// Quantities of the vertical (yaw) axis.  They do not enter the planar motion.
constexpr double w_hip      = 0.08;          // body centre to hip joint [m]
constexpr double w_step     = 0.05;          // body centre to foot (half the step width) [m]
constexpr double w_shoulder = 0.18;          // body centre to arm [m]
constexpr double w_foot     = 0.10;          // width of the foot [m]
// A foot rolling on its arc touches the floor along a line of length w_foot.
// With uniform pressure it resists twisting up to  mu * N * w_foot/4.
constexpr double twist_arm  = w_foot/4.0;    // [m]

// Half opening angle of the foot arc [rad] and range of motion of the knee [rad].
constexpr double foot_half_angle = 0.90;
constexpr double knee_flex_max   = 2.4;
constexpr double knee_flex_min   = -0.05;

// --- Output-tracking PD gains (identical to model 5) ---
constexpr double Kd = 40.0;
constexpr double Kp = 400.0;

// --- State:  q = [x, y, th1, th2, th3, th4, phi, as, aw,  d/dt(...)] ---
//  (x, y)   tip of the shank of leg 1 (centre of the foot arc)
//  th1/th2  leg 1, shank / thigh,  th3/th4  leg 2, thigh / shank
//  Leg 1 is the stance leg on the ground and the landing leg in flight; the
//  legs are relabelled at takeoff.
//  phi      torso
//  as / aw  arm on the side of leg 1 / of leg 2
//  All angles are absolute, measured from the vertical.  For the hanging links
//  (th3, th4, as, aw) a negative angle points forward.
constexpr int NQ = 9;                        // generalized coordinates
constexpr int NU = 6;                        // actuators
constexpr int STATE_DIM = 2*NQ;
using State = Eigen::Matrix<double, STATE_DIM, 1>;
using VecQ  = Eigen::Matrix<double, NQ, 1>;
using MatQ  = Eigen::Matrix<double, NQ, NQ>;
using VecU  = Eigen::Matrix<double, NU, 1>;

// Joint order for torques: knee 1, hip 1, hip 2, knee 2, shoulder 1, shoulder 2.
// Column j acts with +u on the first link and -u on the second one, so the
// joint power is u_j * d/dt(first - second).
inline Eigen::Matrix<double, NQ, NU> makeS()
{
    constexpr int link[NU][2] = { {2,3}, {3,6}, {6,4}, {4,5}, {6,7}, {6,8} };
    Eigen::Matrix<double, NQ, NU> S = Eigen::Matrix<double, NQ, NU>::Zero();
    for (int j = 0; j < NU; ++j) { S(link[j][0], j) = 1; S(link[j][1], j) = -1; }
    return S;
}

// --- Gait parameters ---
struct RunParam {
    double speed;          // target running speed [m/s]
    // landing leg
    double knee_land;      // knee flexion at touchdown, also rest angle of the knee spring [rad]
    double thigh_land;     // thigh angle at touchdown [rad] (< 0: foot ahead of the hip)
    double T_land;         // time to bring the leg there, from takeoff [s]
    // stance knee: virtual spring, stiffer while the leg extends
    double K1, K2, D;      // stiffness in flexion / extension [N m/rad], damping [N m s/rad]
    // speed feedback, applied once per step with the takeoff speed
    double k_thigh;        // [rad s/m]
    double k_spring;       // [N s/rad]
    // trailing leg in flight
    double thigh_trail, knee_trail, T_trail;
    // swing leg during stance
    double thigh_swing, knee_swing, T_swing;
    double torso, T_torso; // torso lean [rad], settling time in stance [s]
    double arm, T_arm;     // arm amplitude [rad] (> 0: opposite to the leg), duration [s]
};

} // namespace robot

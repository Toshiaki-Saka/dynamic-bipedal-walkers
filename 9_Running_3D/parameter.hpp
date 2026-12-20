#pragma once
// parameter.hpp
// Physical parameters, gait parameters and state definition for model 9
// (three-dimensional running).  Lengths, masses and the foot radius are those
// of model 8 (8_Underactuated_Knee_Running); lateral dimensions and the moments
// of inertia for roll and yaw are added.
//
// World frame: x forward, y to the left, z up.

#include <Eigen/Dense>

namespace robot {

// --- Legs (identical to model 8) ---
constexpr double m1 = 1.0;    // shank mass [kg]
constexpr double m2 = 1.0;    // thigh mass [kg]
constexpr double R  = 0.15;   // foot radius [m]
constexpr double L1 = 0.5;    // shank length [m]
constexpr double L2 = 0.5;    // thigh length [m]
constexpr double a1 = 0.3;    // shank CoM distance from the foot end  [m]
constexpr double a2 = 0.3;    // thigh CoM distance from the knee end  [m]
constexpr double b1 = 0.2;    // shank CoM distance from the knee end  [m]
constexpr double b2 = 0.2;    // thigh CoM distance from the hip end   [m]
constexpr double g  = 9.81;   // gravitational acceleration [m/s^2]

// --- Upper body (identical to model 8) ---
constexpr double mh = 2.0;                   // pelvis mass [kg]
constexpr double mt = 6.6;                   // torso mass [kg]
constexpr double ma = 0.7;                   // mass of one arm [kg]
constexpr double Lt = 0.50;                  // hip to shoulder height [m]
constexpr double ct = 0.25;                  // torso CoM distance from the hip [m]
constexpr double La = 0.55;                  // arm length [m]
constexpr double ca = 0.25;                  // arm CoM distance from the shoulder [m]
constexpr double m_total = 2*(m1 + m2) + mh + mt + 2*ma;

// --- Lateral dimensions ---
constexpr double w_hip      = 0.08;          // body centre to hip joint [m]
constexpr double w_shoulder = 0.18;          // body centre to shoulder joint [m]
constexpr double w_torso    = 0.30;          // width of the torso [m]
constexpr double w_foot     = 0.10;          // width of the foot [m]
constexpr double r_leg      = 0.03;          // radius of a leg link [m]
constexpr double r_arm      = 0.03;          // radius of an arm [m]

// --- Moments of inertia about the link's own CoM [kg m^2] ---
// Axes of a link: x forward, y lateral, z along the link.  The y components are
// those of model 8 (legs: point masses), so the sagittal motion is the same.
// Torso: plate of height Lt and width w_torso.  Pelvis: rod between the hips.
constexpr double I_torso_y = mt*Lt*Lt/12.0;
constexpr double I_torso_z = mt*w_torso*w_torso/12.0;
constexpr double I_torso_x = I_torso_y + I_torso_z;
constexpr double I_pelvis  = mh*w_hip*w_hip/3.0;      // x and z
constexpr double I_arm     = ma*La*La/12.0;           // x and y
constexpr double I_arm_z   = 0.5*ma*r_arm*r_arm;
constexpr double I_leg_z   = 0.5*m1*r_leg*r_leg;      // thigh and shank

// --- Limits ---
constexpr double foot_half_angle = 0.90;     // arc of the foot, fore-aft [rad]
constexpr double foot_half_tilt  = 0.33;     // arc of the foot, sideways: w_foot/(2R) [rad]
constexpr double knee_flex_max   = 2.4;      // [rad]
constexpr double knee_flex_min   = -0.05;    // [rad]
// With uniform pressure along a line of length w_foot the foot resists twisting
// up to  mu * N * w_foot/4.
constexpr double twist_arm = w_foot/4.0;     // [m]

// --- Output-tracking PD gains (identical to model 5) ---
constexpr double Kd = 40.0;
constexpr double Kp = 400.0;

// --- State:  q = [coordinates, d/dt(coordinates)] ---
// Leg 1 is the stance leg on the ground and the landing leg in flight; the legs
// are relabelled at takeoff.  Arm 1 / 2 is on the side of leg 1 / 2.
//
// The orientation of every link is  Rz(yaw) Rx(roll) Ry(pitch)  with absolute
// angles.  Thigh and shank share yaw and roll (the knee is a hinge), and so do
// torso and arms (the shoulder is a hinge).  The pitch angles are the angles of
// model 8:  TH1 = th1, TH2 = th2, TH3 = th3, TH4 = th4, PHI = phi, AS, AW.
enum Coord {
    X, Y, Z,                // tip of the shank of leg 1
    A1, B1, TH1, TH2,       // leg 1: yaw, roll, shank pitch, thigh pitch
    A2, B2, TH3, TH4,       // leg 2: yaw, roll, thigh pitch, shank pitch
    PSI, RHO, PHI,          // torso with pelvis: yaw, roll, pitch
    AS, AW,                 // pitch of arm 1 / arm 2
    NQ
};
constexpr int STATE_DIM = 2*NQ;

// Joint torques: each hip has three axes, fixed in the torso (x, y, z).
enum Actuator { KNEE_1, HIP1_X, HIP1_Y, HIP1_Z, HIP2_X, HIP2_Y, HIP2_Z, KNEE_2,
                SHOULDER_1, SHOULDER_2, NU };
constexpr int NC = 4;       // stance: no slip (2), height (1), no spin (1)

using State = Eigen::Matrix<double, STATE_DIM, 1>;
using VecQ  = Eigen::Matrix<double, NQ, 1>;
using MatQ  = Eigen::Matrix<double, NQ, NQ>;
using VecU  = Eigen::Matrix<double, NU, 1>;
using MatS  = Eigen::Matrix<double, NQ, NU>;
using VecC  = Eigen::Matrix<double, NC, 1>;
using Jac3  = Eigen::Matrix<double, 3, NQ>;
using JacC  = Eigen::Matrix<double, NC, NQ>;
using Vec3  = Eigen::Vector3d;

// --- Gait parameters ---
struct RunParam {
    double speed;          // target running speed [m/s]
    // ---- sagittal plane, as in model 8 ----
    // landing leg
    double knee_land;      // knee flexion at touchdown, also rest angle of the knee spring [rad]
    double thigh_land;     // thigh pitch at touchdown [rad] (< 0: foot ahead of the hip)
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
    double torso, T_torso; // torso lean [rad], settling time of the torso in stance [s]
    double arm, T_arm;     // arm amplitude [rad] (> 0: opposite to the leg), duration [s]
    // ---- lateral ----
    double roll_land;      // outward roll of the landing leg [rad] (< 0: foot towards the midline)
    double roll_swing;     // outward roll of the swing leg [rad]
    double k_vy;           // foot placement by the lateral speed at takeoff [rad s/m]
    double k_y;            // foot placement by the lateral position at takeoff [rad/m]
};

} // namespace robot

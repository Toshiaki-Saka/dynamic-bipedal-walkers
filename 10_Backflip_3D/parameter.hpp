#pragma once
// parameter.hpp
// Physical parameters, motion parameters and state definition for model 10
// (backflip on the spot).  Lengths, masses and moments of inertia are those of
// model 9 (9_Running_3D).  The spherical soles are replaced by flat feet with
// actuated ankles, because the robot has to stand still before and after the flip.
//
// World frame: x forward, y to the left, z up.

#include <Eigen/Dense>

namespace robot {

// --- Legs (identical to model 9) ---
constexpr double m1 = 1.0;    // shank mass [kg]
constexpr double m2 = 1.0;    // thigh mass [kg]
constexpr double L1 = 0.5;    // shank length [m]
constexpr double L2 = 0.5;    // thigh length [m]
constexpr double a1 = 0.3;    // shank CoM distance from the ankle [m]
constexpr double a2 = 0.3;    // thigh CoM distance from the knee end  [m]
constexpr double b1 = 0.2;    // shank CoM distance from the knee end  [m]
constexpr double b2 = 0.2;    // thigh CoM distance from the hip end   [m]
constexpr double g  = 9.81;   // gravitational acceleration [m/s^2]

// --- Upper body (identical to model 9) ---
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

// --- Feet ---
// The mass of a foot is included in the shank.  On the floor a foot lies flat and
// does not move; the ankle torque is limited so that the centre of pressure
// (CoP) stays inside the sole.
constexpr double h_foot    = 0.04;           // height of the ankle above the sole [m]
constexpr double foot_toe  = 0.15;           // ankle to toe [m]
constexpr double foot_heel = 0.08;           // ankle to heel [m]
constexpr double foot_half = 0.04;           // half width [m]
constexpr double mu_floor  = 0.7;            // friction coefficient used by the controller

// --- Limits ---
constexpr double u_max         = 120.0;      // largest joint torque [N m]
constexpr double knee_flex_max = 2.5;        // [rad]
constexpr double knee_flex_min = 0.0;        // [rad]
constexpr double hip_flex_max  = 2.4;        // thigh against torso [rad]
constexpr double head_top      = 0.30;       // shoulder line to the top of the head [m]

// --- State:  q = [coordinates, d/dt(coordinates)] ---
// Leg 1 and arm 1 are the left ones, leg 2 and arm 2 the right ones.
//
// The orientation of every link is  Rz(yaw) Rx(roll) Ry(pitch)  with absolute
// angles.  Thigh and shank share yaw and roll (the knee is a hinge), and so do
// torso and arms (the shoulder is a hinge).  The pitch angles are not wrapped:
// after a backflip every one of them is lower by 2 pi.
enum Coord {
    X, Y, Z,                // ankle of leg 1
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
constexpr int NC1 = 4;      // constraints of one foot: position (3), no spin (1)
constexpr int NU2 = NU + 4; // joint torques and the moments of the two ankles (x, y)

using State = Eigen::Matrix<double, STATE_DIM, 1>;
using VecQ  = Eigen::Matrix<double, NQ, 1>;
using MatQ  = Eigen::Matrix<double, NQ, NQ>;
using VecU  = Eigen::Matrix<double, NU, 1>;
using MatS  = Eigen::Matrix<double, NQ, NU>;
using VecA  = Eigen::Matrix<double, NU2, 1>;
using MatA  = Eigen::Matrix<double, NQ, NU2>;
using VecC  = Eigen::Matrix<double, Eigen::Dynamic, 1, 0, 2*NC1, 1>;
using JacC  = Eigen::Matrix<double, Eigen::Dynamic, NQ, Eigen::RowMajor, 2*NC1, NQ>;
using Jac3  = Eigen::Matrix<double, 3, NQ>;
using Vec3  = Eigen::Vector3d;

// --- Motion parameters ---
// In stance the CoM (relative to the ankles), the torso and the arms move along
// 5th-order polynomials.  Arm angles are relative to the torso; < 0: in front of
// the body, -pi: overhead.
struct FlipParam {
    // crouch: CoM position [m], torso pitch, arm angle [rad], duration [s]
    double x_crouch, z_crouch, torso_crouch, arm_crouch, T_crouch;
    // thrust: same, with a separate duration for the arms
    double x_thrust, z_thrust, torso_thrust, arm_thrust, T_thrust, T_arm;
    // tuck: hip and arm relative to the torso, knee flexion [rad], duration [s]
    double hip_tuck, knee_tuck, arm_tuck, T_tuck;
    // opening: begins when the torso has turned back by `open` [rad];
    // thigh_land is the absolute pitch of the thigh, not counting the full turn
    double open, thigh_land, knee_land, arm_land, T_open;
    // landing: natural frequency of the vertical motion [rad/s], CoM target at
    // touchdown relative to the ankles [m]
    double w_land, x_land;
};

} // namespace robot

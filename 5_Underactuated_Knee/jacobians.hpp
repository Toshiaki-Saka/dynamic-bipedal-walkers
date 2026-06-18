#pragma once
// jacobians.hpp
// Constraint Jacobians J1 (both feet on ground) and J2 (stance foot only),
// and their time derivatives dJ1, dJ2.

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"

namespace robot {

/// Full-contact Jacobian  J1  (4×6)
/// Constraints: stance-foot rolling + swing-foot contact.
inline Eigen::Matrix<double,4,6> J1(const State& q)
{
    using std::cos, std::sin;
    const double q3=q(2), q4=q(3), q5=q(4), q6=q(5);

    Eigen::Matrix<double,4,6> J = Eigen::Matrix<double,4,6>::Zero();
    // Row 0  (x-velocity of stance foot contact point)
    J(0,0)=1; J(0,2) = R*cos(q3)-R;
    // Row 1  (y-velocity of stance foot contact point)
    J(1,1)=1; J(1,2) = -R*sin(q3);
    // Row 2  (x-velocity of swing foot tip)
    J(2,0)=1;
    J(2,2) =  L1*cos(q3);
    J(2,3) =  L2*cos(q4);
    J(2,4) = -L2*cos(q5);
    J(2,5) = -(L1-R)*cos(q6) - R;
    // Row 3  (y-velocity of swing foot tip)
    J(3,1)=1;
    J(3,2) = -L1*sin(q3);
    J(3,3) = -L2*sin(q4);
    J(3,4) =  L2*sin(q5);
    J(3,5) =  (L1-R)*sin(q6);
    return J;
}

/// Single-contact Jacobian  J2  (2×6) – only stance foot.
inline Eigen::Matrix<double,2,6> J2(const State& q)
{
    using std::cos, std::sin;
    const double q3=q(2);
    Eigen::Matrix<double,2,6> J = Eigen::Matrix<double,2,6>::Zero();
    J(0,0)=1; J(0,2) = R*cos(q3)-R;
    J(1,1)=1; J(1,2) = -R*sin(q3);
    return J;
}

/// Time derivative  dJ1  (4×6)
inline Eigen::Matrix<double,4,6> dJ1(const State& q)
{
    using std::cos, std::sin;
    const double q3=q(2),q4=q(3),q5=q(4),q6=q(5);
    const double dq3=q(8),dq4=q(9),dq5=q(10),dq6=q(11);

    Eigen::Matrix<double,4,6> dJ = Eigen::Matrix<double,4,6>::Zero();
    dJ(0,2) = -R*sin(q3)*dq3;
    dJ(1,2) = -R*cos(q3)*dq3;
    dJ(2,2) = -L1*sin(q3)*dq3;
    dJ(2,3) = -L2*sin(q4)*dq4;
    dJ(2,4) =  L2*sin(q5)*dq5;
    dJ(2,5) =  (L1-R)*sin(q6)*dq6;
    dJ(3,2) = -L1*cos(q3)*dq3;
    dJ(3,3) = -L2*cos(q4)*dq4;
    dJ(3,4) =  L2*cos(q5)*dq5;
    dJ(3,5) =  (L1-R)*cos(q6)*dq6;
    return dJ;
}

/// Time derivative  dJ2  (2×6)
inline Eigen::Matrix<double,2,6> dJ2(const State& q)
{
    using std::sin, std::cos;
    const double q3=q(2), dq3=q(8);
    Eigen::Matrix<double,2,6> dJ = Eigen::Matrix<double,2,6>::Zero();
    dJ(0,2) = -R*dq3*sin(q3);
    dJ(1,2) = -R*dq3*cos(q3);
    return dJ;
}

} // namespace robot

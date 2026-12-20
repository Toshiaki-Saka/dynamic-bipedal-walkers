#pragma once
// jacobians.hpp
// Rolling constraints of the feet.  The leg columns are those of model 5; the
// upper body does not enter.  Rows 0-1: stance foot, rows 2-3: other foot.

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"

namespace robot {

using Jac4 = Eigen::Matrix<double, 4, NQ>;

inline Jac4 footJacobian(const State& q)
{
    using std::cos, std::sin;
    const double t1 = q(2), t2 = q(3), t3 = q(4), t4 = q(5);
    Jac4 J = Jac4::Zero();
    J(0,0) = 1;  J(0,2) = R*cos(t1) - R;
    J(1,1) = 1;  J(1,2) = -R*sin(t1);
    J(2,0) = 1;  J(2,2) =  L1*cos(t1);  J(2,3) =  L2*cos(t2);
                 J(2,4) = -L2*cos(t3);  J(2,5) = -(L1-R)*cos(t4) - R;
    J(3,1) = 1;  J(3,2) = -L1*sin(t1);  J(3,3) = -L2*sin(t2);
                 J(3,4) =  L2*sin(t3);  J(3,5) =  (L1-R)*sin(t4);
    return J;
}

/// dJ/dt * dq
inline Eigen::Vector4d footJdotQdot(const State& q)
{
    using std::cos, std::sin;
    const double t1 = q(2), t2 = q(3), t3 = q(4), t4 = q(5);
    const double w1 = q(NQ+2)*q(NQ+2), w2 = q(NQ+3)*q(NQ+3),
                 w3 = q(NQ+4)*q(NQ+4), w4 = q(NQ+5)*q(NQ+5);
    return Eigen::Vector4d(
        -R*sin(t1)*w1,
        -R*cos(t1)*w1,
        -L1*sin(t1)*w1 - L2*sin(t2)*w2 + L2*sin(t3)*w3 + (L1-R)*sin(t4)*w4,
        -L1*cos(t1)*w1 - L2*cos(t2)*w2 + L2*cos(t3)*w3 + (L1-R)*cos(t4)*w4);
}

} // namespace robot

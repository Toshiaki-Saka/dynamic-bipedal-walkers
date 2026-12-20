#pragma once
// change_stairs.hpp
// Inelastic touchdown on a step and exchange of the two legs.
//
// The impact model is that of model 5: both feet (4 rows) and the hip joint
// (1 row, locked for the instant of the impact) are constrained.  The sign of
// the rear-foot impulse decides whether double support follows; if it is
// negative the rear foot leaves at once and the impact is solved again without it.
// The equations do not contain the step height: it enters through the posture.

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"
#include "get_M.hpp"
#include "jacobians.hpp"

namespace robot {

struct Impact {
    State  q;                 // state after the impact, legs exchanged
    bool   double_support;    // rear foot stays on the ground
    double impulse_front;     // vertical impulse at the landing foot  [N s]
    double impulse_rear;      // vertical impulse at the rear foot, both-feet case [N s]
};

inline Impact impact(const State& q)
{
    const Eigen::Matrix<double,6,6> Minv = get_M(q).inverse();
    const Vec6 dq = q.segment<6>(6);
    const Eigen::Matrix<double,4,6> Jf = J1(q);
    Eigen::Matrix<double,1,6> hip;
    hip << 0, 0, 0, 1, -1, 0;

    Eigen::Matrix<double,5,6> Ja;  Ja << Jf, hip;
    Eigen::Matrix<double,3,6> Jb;  Jb << Jf.bottomRows<2>(), hip;

    const Eigen::Matrix<double,5,1> la = -(Ja*Minv*Ja.transpose()).inverse()*(Ja*dq);
    Impact out;
    out.impulse_rear   = la(1);
    out.impulse_front  = la(3);
    out.double_support = la(1) >= 0.0;
    Vec6 v = dq + Minv*Ja.transpose()*la;
    if (!out.double_support) {
        const Eigen::Vector3d lb = -(Jb*Minv*Jb.transpose()).inverse()*(Jb*dq);
        v = dq + Minv*Jb.transpose()*lb;
        out.impulse_front = lb(1);
    }

    // --- exchange of the legs ---
    using std::sin, std::cos;
    State n;
    n(0) = q(0) + L1*sin(q(2)) + L2*sin(q(3)) - L2*sin(q(4)) - L1*sin(q(5));
    n(1) = q(1) + L1*cos(q(2)) + L2*cos(q(3)) - L2*cos(q(4)) - L1*cos(q(5));
    n(6) = v(0) + L1*cos(q(2))*v(2) + L2*cos(q(3))*v(3)
                - L2*cos(q(4))*v(4) - L1*cos(q(5))*v(5);
    n(7) = v(1) - L1*sin(q(2))*v(2) - L2*sin(q(3))*v(3)
                + L2*sin(q(4))*v(4) + L1*sin(q(5))*v(5);
    for (int i = 0; i < 4; ++i) {
        n(2+i) = q(5-i);
        n(8+i) = v(5-i);
    }
    out.q = n;
    return out;
}

} // namespace robot

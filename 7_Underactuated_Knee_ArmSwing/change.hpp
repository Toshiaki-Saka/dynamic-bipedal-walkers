#pragma once
// change.hpp
// Inelastic touchdown and exchange of the legs (and of the arm labels).
//
// Impact model of model 5: both feet (4 rows) and the angle between the thighs
// (1 row) are constrained, the sign of the rear-foot impulse selects double
// support.  Torso and arms are free to rotate at the hip / shoulders.

#include <Eigen/Dense>
#include "parameter.hpp"
#include "body.hpp"
#include "jacobians.hpp"
#include "gait.hpp"

namespace robot {

struct Impact {
    State  q;                 // state after the impact, legs exchanged
    bool   double_support;    // rear foot stays on the ground
    double impulse_front;     // vertical impulse at the landing foot  [N s]
    double impulse_rear;      // vertical impulse at the rear foot, both-feet case [N s]
};

inline Impact impact(const State& q)
{
    const MatQ Minv = get_M(q).llt().solve(MatQ::Identity());
    const VecQ dq = q.tail<NQ>();
    Eigen::Matrix<double, 5, NQ> Ja;
    Ja << footJacobian(q), Eigen::Matrix<double, 1, NQ>::Zero();
    Ja(4,3) = 1; Ja(4,4) = -1;
    const Eigen::Matrix<double, 3, NQ> Jb = Ja.bottomRows<3>();

    Impact out;
    const Eigen::Matrix<double, 5, 1> la = -(Ja*Minv*Ja.transpose()).inverse()*(Ja*dq);
    out.impulse_rear   = la(1);
    out.impulse_front  = la(3);
    out.double_support = la(1) >= 0.0;
    VecQ v = dq + Minv*Ja.transpose()*la;
    if (!out.double_support) {
        const Eigen::Vector3d lb = -(Jb*Minv*Jb.transpose()).inverse()*(Jb*dq);
        v = dq + Minv*Jb.transpose()*lb;
        out.impulse_front = lb(1);
    }

    // --- exchange ---
    constexpr int from[NQ] = { 0, 1, 5, 4, 3, 2, 6, 8, 7 };
    for (int i = 2; i < NQ; ++i) {
        out.q(i)    = q(from[i]);
        out.q(NQ+i) = v(from[i]);
    }
    out.q.head<2>() = pose(q).tip2;
    auto rate = [](double th, double w) { return Eigen::Vector2d(std::cos(th)*w, -std::sin(th)*w); };
    out.q.segment<2>(NQ) = v.head<2>() + L1*rate(q(2), v(2)) + L2*rate(q(3), v(3))
                                       - L2*rate(q(4), v(4)) - L1*rate(q(5), v(5));
    return out;
}

} // namespace robot

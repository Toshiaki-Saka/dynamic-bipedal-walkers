#pragma once
// change.hpp
// Touchdown from flight and relabelling of the legs at takeoff.

#include <Eigen/Dense>
#include "parameter.hpp"
#include "body.hpp"
#include "jacobians.hpp"
#include "gait.hpp"

namespace robot {

struct Impact { State q; Eigen::Vector2d impulse; };   // impulse: [horizontal, vertical] [N s]

/// Inelastic impact of the foot of leg 1: it rolls without slip afterwards.
/// All joints are free to change their velocity.
inline Impact impact(const State& q)
{
    const MatQ Minv = get_M(q).llt().solve(MatQ::Identity());
    const VecQ dq = q.tail<NQ>();
    const Eigen::Matrix<double, 2, NQ> J = footJacobian(q).topRows<2>();
    Impact out;
    out.impulse = -(J*Minv*J.transpose()).inverse()*(J*dq);
    out.q = q;
    out.q.tail<NQ>() = dq + Minv*J.transpose()*out.impulse;
    return out;
}

/// Same motion with the two legs (and arms) relabelled.
inline State exchange(const State& q)
{
    constexpr int from[NQ] = { 0, 1, 5, 4, 3, 2, 6, 8, 7 };
    State n;
    for (int i = 2; i < NQ; ++i) { n(i) = q(from[i]); n(NQ+i) = q(NQ+from[i]); }
    n.head<2>() = pose(q).tip2;
    auto rate = [&](int i) { return Eigen::Vector2d(std::cos(q(i))*q(NQ+i), -std::sin(q(i))*q(NQ+i)); };
    n.segment<2>(NQ) = q.segment<2>(NQ) + L1*rate(2) + L2*rate(3) - L2*rate(4) - L1*rate(5);
    return n;
}

} // namespace robot

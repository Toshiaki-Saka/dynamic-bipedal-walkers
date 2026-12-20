#pragma once
// change.hpp
// Touchdown from flight and relabelling of the legs at takeoff.

#include <Eigen/Dense>
#include "parameter.hpp"
#include "body.hpp"

namespace robot {

struct Impact { State q; VecC impulse; };   // impulse: force x, y, z [N s], moment [N m s]

/// Inelastic impact of the foot of leg 1: afterwards it rolls without slip and
/// without spin.  All joints are free to change their velocity.
inline Impact impact(const State& q, int side)
{
    const Kin kin(q, side);
    MatQ M;
    VecQ h;
    massMatrix(kin, M, h);
    JacC J;
    VecC jq;
    contact(kin, J, jq);
    const Eigen::Matrix<double, NQ, NC> MiJ = M.llt().solve(J.transpose());
    Impact out;
    out.impulse = -(J*MiJ).inverse()*(J*q.tail<NQ>());
    out.q = q;
    out.q.tail<NQ>() += MiJ*out.impulse;
    return out;
}

/// Same motion with the two legs and arms relabelled (the side changes too).
inline State exchange(const State& q, int side)
{
    constexpr int from[NQ] = { X, Y, Z, A2, B2, TH4, TH3, A1, B1, TH2, TH1, PSI, RHO, PHI, AW, AS };
    const Kin kin(q, side);
    State n;
    for (int i = A1; i < NQ; ++i) { n(i) = q(from[i]); n(NQ+i) = q(NQ+from[i]); }
    n.head<3>()      = kin.pos(tipPoint2(side));
    n.segment<3>(NQ) = kin.vel(tipPoint2(side));
    return n;
}

} // namespace robot

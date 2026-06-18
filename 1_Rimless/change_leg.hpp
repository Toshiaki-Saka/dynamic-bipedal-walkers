#pragma once
// change_leg.hpp
// Impact map: velocity projection and spoke relabelling at heel-strike
// for the rimless wheel model of Asano (2013, JRSJ 31(4): 435-445).

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"

namespace rw {

/// Apply the impact map and return the post-impact re-labelled state.
/// @param q  State immediately before impact (6-element).
/// @return   Post-impact state q0.
inline State changeLeg(const State& q)
{
    const double th = q(2);

    // Impact Jacobian Ji (2×3): new stance foot must be stationary
    Eigen::Matrix<double,2,3> Ji;
    Ji(0,0) = 1;  Ji(0,1) = 0;  Ji(0,2) =  L*std::cos(th) - L*std::cos(alph - th);
    Ji(1,0) = 0;  Ji(1,1) = 1;  Ji(1,2) = -L*std::sin(th) - L*std::sin(alph - th);

    // Local 3×3 mass matrix (identical to makeM but reproduced for clarity)
    Eigen::Matrix3d M;
    M(0,0) = m;              M(0,1) = 0;              M(0,2) =  m*L*std::cos(th);
    M(1,0) = 0;              M(1,1) = m;              M(1,2) = -m*L*std::sin(th);
    M(2,0) = L*m*std::cos(th); M(2,1) = -L*m*std::sin(th); M(2,2) = I0 + m*L*L;

    // Velocity projection:
    //   Qp = (I - M⁻¹ Ji' (Ji M⁻¹ Ji')⁻¹ Ji) * dq_pre
    const Eigen::Vector3d dq_pre = q.tail<3>();
    const auto Minv   = M.inverse();
    const auto JiMinv = (Ji * Minv).eval();
    const auto Xi     = (JiMinv * Ji.transpose()).eval();   // 2×2
    const Eigen::Matrix3d Proj = Eigen::Matrix3d::Identity()
                                 - Minv * Ji.transpose() * Xi.inverse() * Ji;
    const Eigen::Vector3d Qp = Proj * dq_pre;

    // Relabel: new stance-spoke angle = old_angle - alph
    State q0;
    q0(0) = q(0) + L*std::sin(th) + L*std::sin(alph - th);   // x shifts forward
    q0(1) = q(1) + L*std::cos(th) - L*std::cos(alph - th);   // z shifts
    q0(2) = th - alph;                                         // new spoke angle
    q0(3) = 0.0;   // contact point velocity = 0 after impact
    q0(4) = 0.0;
    q0(5) = Qp(2); // angular velocity of new stance spoke

    return q0;
}

} // namespace rw

#pragma once
// change.hpp
// Impact map for the semicircular-foot passive walker.
//
// Key difference from non-semicircular version:
//   The impact Jacobian Ji for flg==1 uses (L−R) instead of L,
//   reflecting that the contact point is on the circular arc:
//     Ji = [tan(φ)  1
//            (L−R)(cos(θ₁)tan(φ) − sin(θ₁))
//           −(L−R)(cos(θ₂)tan(φ) − sin(θ₂))]
//

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"
#include "get_M.hpp"

namespace sc {

inline State change(const State& Q)
{
    using std::cos, std::sin, std::tan;
    const double th1 = Q(2), th2 = Q(3);
    const double tp  = tan(phi);

    const auto M    = get_M(Q);
    const auto Minv = M.inverse();
    const Eigen::Vector4d dq_pre = Q.tail<4>();

    State q0 = State::Zero();

    if constexpr (flg == 0) {
        // ── Point feet: 2×4 Ji ────────────────────────────────────────
        Eigen::Matrix<double,2,4> Ji;
        Ji << 1, 0,  L*cos(th1), -L*cos(th2),
              0, 1, -L*sin(th1),  L*sin(th2);

        const auto Xi   = (Ji * Minv * Ji.transpose()).eval();
        const Eigen::Matrix4d Proj = Eigen::Matrix4d::Identity()
                                     - Minv * Ji.transpose() * Xi.inverse() * Ji;
        const Eigen::Vector4d Qp = Proj * dq_pre;

        q0(0) = Q(0) + L*sin(th1) - L*sin(th2);
        q0(1) = Q(1) + L*cos(th1) - L*cos(th2);
        q0(2) = th2;  q0(3) = th1;
        q0(4) = 0.0;  q0(5) = 0.0;
        q0(6) = Qp(3); q0(7) = Qp(2);

    } else {
        // ── Semicircular feet: 1×4 impact Jacobian ────────────────────
        // The current stance-leg (th1) contribution uses L (the full
        // hip-to-contact length for the rolling contact point).
        // The incoming swing-leg (th2) contribution uses (L−R) because
        // the new heel contact is at the circular arc, offset by R from
        // the foot centre that is L from the hip.
        Eigen::Matrix<double,1,4> Ji;
        Ji << tp, 1.0,
               L    *(cos(th1)*tp - sin(th1)),
              -(L-R)*(cos(th2)*tp - sin(th2));

        // Scalar projection
        const double Xi_s = (Ji * Minv * Ji.transpose())(0, 0);
        const Eigen::Matrix4d Proj = Eigen::Matrix4d::Identity()
                                     - (1.0/Xi_s) * Minv * Ji.transpose() * Ji;
        const Eigen::Vector4d Qp = Proj * dq_pre;

        // Both flg branches share the same position relabelling
        q0(0) = Q(0) + L*sin(th1) - L*sin(th2);
        q0(1) = Q(1) + L*cos(th1) - L*cos(th2);
        q0(2) = th2;  q0(3) = th1;
        // Post-impact translational velocities (chain rule through kinematics)
        q0(4) = Qp(0) + L*cos(th1)*Qp(2) - L*cos(th2)*Qp(3);
        q0(5) = Qp(1) - L*sin(th1)*Qp(2) + L*sin(th2)*Qp(3);
        q0(6) = Qp(3);
        q0(7) = Qp(2);
    }

    return q0;
}

} // namespace sc

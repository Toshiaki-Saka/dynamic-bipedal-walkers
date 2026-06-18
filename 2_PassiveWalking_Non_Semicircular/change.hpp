#pragma once
// change.hpp
// Impact map: velocity projection + leg relabelling at heel-strike.
// Supports flg==0 (2-row Ji, contact point zeroed) and
//          flg==1 (1-row Ji on slope, velocities projected).

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"
#include "get_M.hpp"

namespace pw {

/// Apply the impact map and return the post-impact re-labelled state q0.
/// @param Q  State immediately before impact (8-element).
/// @return   Post-impact state.
inline State change(const State& Q)
{
    using std::cos, std::sin, std::tan;
    const double th1 = Q(2), th2 = Q(3);

    const auto M    = get_M(Q);
    const auto Minv = M.inverse();

    // Velocity sub-vector (4-element): dq(4..7) in 0-based indexing
    const Eigen::Vector4d dq_pre = Q.tail<4>();

    State q0 = State::Zero();

    if constexpr (flg == 0) {
        // ── Flat-ground: 2×4 impact Jacobian ─────────────────────────
        Eigen::Matrix<double,2,4> Ji;
        Ji << 1, 0,  L*cos(th1), -L*cos(th2),
              0, 1, -L*sin(th1),  L*sin(th2);

        // Velocity projection: Qp = (I - M⁻¹ Ji' (Ji M⁻¹ Ji')⁻¹ Ji) dq
        const auto Xi   = (Ji * Minv * Ji.transpose()).eval();
        const Eigen::Matrix4d Proj = Eigen::Matrix4d::Identity()
                                     - Minv * Ji.transpose() * Xi.inverse() * Ji;
        // (unused for flg==0 — contact velocities set to zero)

        q0(0) = Q(0) + L*sin(th1) - L*sin(th2);
        q0(1) = Q(1) + L*cos(th1) - L*cos(th2);
        q0(2) = th2;
        q0(3) = th1;
        q0(4) = 0.0;   // stance foot velocity zeroed after impact
        q0(5) = 0.0;
        // angular velocities relabelled (Qp not used in flg==0 original)
        const Eigen::Vector4d Qp = Proj * dq_pre;
        q0(6) = Qp(3);
        q0(7) = Qp(2);

    } else {
        // ── Slope: 1×4 impact Jacobian ───────────────────────────────
        Eigen::Matrix<double,1,4> Ji;
        Ji << tan(phi), 1.0,
              L*cos(th1)*tan(phi) - L*sin(th1),
             -L*cos(th2)*tan(phi) + L*sin(th2);

        // Velocity projection: Qp = (I - M⁻¹ Ji' (Ji M⁻¹ Ji')⁻¹ Ji) dq
        const double Xi_s = (Ji * Minv * Ji.transpose())(0, 0);
        const Eigen::Matrix4d Proj = Eigen::Matrix4d::Identity()
                                     - (1.0/Xi_s) * Minv * Ji.transpose() * Ji;
        const Eigen::Vector4d Qp = Proj * dq_pre;

        q0(0) = Q(0) + L*sin(th1) - L*sin(th2);
        q0(1) = Q(1) + L*cos(th1) - L*cos(th2);
        q0(2) = th2;
        q0(3) = th1;
        q0(4) = Qp(0) + L*cos(th1)*Qp(2) - L*cos(th2)*Qp(3);
        q0(5) = Qp(1) - L*sin(th1)*Qp(2) + L*sin(th2)*Qp(3);
        q0(6) = Qp(3);
        q0(7) = Qp(2);
    }

    return q0;
}

} // namespace pw

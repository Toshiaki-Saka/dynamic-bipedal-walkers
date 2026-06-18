#pragma once
// get_N.hpp
// Constraint + tanh friction force N = J_h' λ for semicircular feet.
//
// Key difference from non-semicircular version:
//   The rolling constraint Jacobian includes foot-radius R terms:
//     J   = [tan(φ)  1  R(cos(θ₁)tan(φ) − sin(θ₁))  0]
//   And its time derivative Jq (used for acceleration-level constraint):
//     Jq  = [0  0  −R·dθ₁(sin(θ₁)tan(φ) + cos(θ₁))  0]
//   Friction:
//     m_val = −m_ini·tanh(c_val·(dx + R·dθ₁·cos(θ₁)) / cos(φ))
//     J_m   = [1  −tan(φ)  R(cos(θ₁) + sin(θ₁)·tan(φ))  0] · m_val
//

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"
#include "get_M.hpp"
#include "get_h.hpp"

namespace sc {

struct NResult {
    Eigen::Matrix<double,4,1> N;
    double lambda_val = 0.0;
};

inline NResult get_N(double /*t*/, const State& q)
{
    const auto M    = get_M(q);
    const auto h    = get_h(q);
    const auto Minv = M.inverse();

    NResult res;
    res.N.setZero();

    if constexpr (flg == 0) {
        // ── Point feet, flat ground: 2×4 Jacobian ─────────────────────
        // J = [1 0 0 0; 0 1 0 0]
        const Eigen::Matrix2d JMinvJt = Minv.topLeftCorner<2,2>();
        const Eigen::Vector2d JMinvH  = (Minv * h).head<2>();
        const Eigen::Vector2d lambda  = JMinvJt.inverse() * JMinvH;
        res.N(0) = lambda(0);
        res.N(1) = lambda(1);
    } else {
        // ── Semicircular feet, slope: 1×4 rolling Jacobian ────────────
        const double th1  = q(2);
        const double dth1 = q(6);
        const double dx   = q(4);
        const double tp   = std::tan(phi);
        const double cp   = std::cos(phi);

        // Normal (rolling) Jacobian
        Eigen::Matrix<double,1,4> J;
        J << tp, 1.0, R*(std::cos(th1)*tp - std::sin(th1)), 0.0;

        // Time derivative of J (for acceleration-level constraint)
        Eigen::Matrix<double,1,4> Jq;
        Jq << 0.0, 0.0,
              -R*dth1*(std::sin(th1)*tp + std::cos(th1)),
               0.0;

        // Friction velocity: tangential contact velocity = dx + R*dth1*cos(th1)
        const double v_tan = dx + R*dth1*std::cos(th1);
        const double m_val = -m_ini * std::tanh((c_val * v_tan) / cp);

        // Tangential Jacobian (friction)
        Eigen::Matrix<double,1,4> J_m;
        J_m << m_val, -m_val*tp,
               m_val*R*(std::cos(th1) + std::sin(th1)*tp),
               0.0;

        const auto J_h = (J + J_m).eval();

        // Scalar constraint multiplier:
        //   λ = (J M⁻¹ J_h')⁻¹ · (J M⁻¹ h − Jq · dq)
        const double denom  = (J * Minv * J_h.transpose())(0,0);
        const double numer  = (J * Minv * h)(0) - (Jq * q.tail<4>())(0);
        const double lambda = numer / denom;

        res.lambda_val = lambda;
        res.N = (J_h.transpose() * lambda).eval();
    }

    return res;
}

} // namespace sc

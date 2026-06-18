#pragma once
// get_N.hpp
// Constraint (normal + friction) force vector N = J'λ.
// flg==0 : pure normal force (2-row Jacobian, flat ground)
// flg==1 : slope with tanh Coulomb friction model

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"
#include "get_M.hpp"
#include "get_h.hpp"

namespace pw {

/// Result of get_N: constraint force vector and logged lambda value.
struct NResult {
    Eigen::Vector<double,8> N;   // 8-element generalised force (4 pos + 4 vel, vel part zero)
    double lambda_val = 0.0;     // logged constraint multiplier (for flg==1)
};

inline NResult get_N(double t, const State& q)
{
    const auto M    = get_M(q);
    const auto h    = get_h(q);
    const auto Minv = M.inverse();

    NResult res;
    res.N.setZero();

    if constexpr (flg == 0) {
        // ── 2×4 Jacobian: stance foot fixed in x and z ────────────────
        // J = [1 0 0 0; 0 1 0 0]
        // λ = (J M⁻¹ J')⁻¹ J M⁻¹ h
        //   = upper-left 2×2 of M⁻¹ inverted × first 2 elements of M⁻¹ h
        const Eigen::Matrix2d JMinvJt = Minv.topLeftCorner<2,2>();
        const Eigen::Vector2d JMinvH  = (Minv * h).head<2>();
        const Eigen::Vector2d lambda  = JMinvJt.inverse() * JMinvH;
        // J' λ maps to first 2 generalised coordinates
        res.N(0) = lambda(0);
        res.N(1) = lambda(1);
    } else {
        // ── 1×4 slope Jacobian with tanh friction ─────────────────────
        // J   = [tan(phi)  1  0  0]   (normal to slope)
        // J_m = [m_val  -m_val*tan(phi)  0  0]  (friction, tangential)
        // J_h = J + J_m  (effective Jacobian)
        // λ = (J M⁻¹ J_h')⁻¹ J M⁻¹ h  (scalar)
        // N = J_h' λ

        const double m_val = -m_ini * std::tanh((c_val * q(4)) / std::cos(phi));

        Eigen::Matrix<double,1,4> J, J_m;
        J   << std::tan(phi), 1.0, 0.0, 0.0;
        J_m << m_val, -m_val*std::tan(phi), 0.0, 0.0;
        const auto J_h = (J + J_m).eval();

        // scalar: λ = (J M⁻¹ J_h') \ (J M⁻¹ h)
        const double denom  = (J * Minv * J_h.transpose())(0,0);
        const double numer  = (J * Minv * h)(0);
        const double lambda = numer / denom;

        res.lambda_val = lambda;
        res.N.head<4>() = J_h.transpose() * lambda;
    }

    return res;
}

} // namespace pw

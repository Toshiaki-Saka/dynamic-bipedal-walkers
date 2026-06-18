#pragma once
// dynamics.hpp
// Stance-phase ODE right-hand side and collision event for the rimless
// wheel model of Asano (2013, JRSJ 31(4): 435-445).
//
// Equations of motion:
//   M(q) * ddq = J'λ - h(q, dq)
//   constraint: J * ddq = 0  →  λ = (J M⁻¹ J')⁻¹ J M⁻¹ h
//
// The wheel rolls on a slope of angle phi.  The spoke angle th is
// measured from the vertical; positive = forward tilt.

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"

namespace rw {

// ── 3×3 inertia matrix M(q) ───────────────────────────────────────────
inline Eigen::Matrix3d makeM(const State& q)
{
    const double th = q(2);
    Eigen::Matrix3d M;
    M(0,0) = m;            M(0,1) = 0;             M(0,2) =  m*L*std::cos(th);
    M(1,0) = 0;            M(1,1) = m;             M(1,2) = -m*L*std::sin(th);
    M(2,0) = L*m*std::cos(th); M(2,1) = -L*m*std::sin(th); M(2,2) = I0 + m*L*L;
    return M;
}

// ── 3×1 bias vector h(q, dq) ─────────────────────────────────────────
inline Eigen::Vector3d makeH(const State& q)
{
    const double th  = q(2);
    const double dth = q(5);
    Eigen::Vector3d h;
    h(0) = -dth*dth * L*m * std::sin(th);
    h(1) =  m*(g - dth*dth * L * std::cos(th));
    h(2) = -m*g*L * std::sin(th);
    return h;
}

/// ODE right-hand side:  dq/dt = f(t, q).
/// Contact constraint J = [I₂ | 0] keeps the foot fixed in x and z.
inline State rimless(double /*t*/, const State& q)
{
    const auto M = makeM(q);
    const auto h = makeH(q);

    // Contact Jacobian J (2×3): constrains x and z of hub contact point
    // J = [1 0 0; 0 1 0]  →  λ = (J M⁻¹ J')⁻¹ J M⁻¹ h
    //   = first 2 rows/cols of M⁻¹ inverted × first 2 elements of M⁻¹ h
    const auto Minv  = M.inverse();
    // J M⁻¹ J'  = upper-left 2×2 of M⁻¹
    const Eigen::Matrix2d JMinvJt = Minv.topLeftCorner<2,2>();
    // J M⁻¹ h   = first 2 elements of M⁻¹ h
    const Eigen::Vector2d JMinvH  = (Minv * h).head<2>();
    const Eigen::Vector2d lambda  = JMinvJt.inverse() * JMinvH;

    // J' λ  =  [lambda; 0]  (3×1)
    Eigen::Vector3d Jtlambda;
    Jtlambda(0) = lambda(0);
    Jtlambda(1) = lambda(1);
    Jtlambda(2) = 0.0;

    const Eigen::Vector3d ddq = Minv * (Jtlambda - h);

    State dq;
    dq.head<3>() = q.tail<3>();   // dq(0:2) = q(3:5)
    dq.tail<3>() = ddq;
    return dq;
}

/// Collision event: detects swing-spoke contact with the slope.
/// Returns 0 when the leading spoke tip touches the sloped ground.
/// Zero-crossing from + to - triggers the impact map.
inline double detectCollision(const State& q)
{
    // value = L*cos(th) - L*cos(alph - th) + 2*L*sin(alph/2)*sin(phi)
    return L*std::cos(q(2)) - L*std::cos(alph - q(2))
           + 2.0*L*std::sin(alph/2.0)*std::sin(phi);
}

} // namespace rw

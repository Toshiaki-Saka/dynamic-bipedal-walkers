#pragma once
// dynamics.hpp
// Stance-phase ODE right-hand side and collision event detection.

#include <Eigen/Dense>
#include "parameter.hpp"
#include "get_M.hpp"
#include "get_h.hpp"
#include "get_N.hpp"

namespace pw {

/// ODE right-hand side:  dq/dt = f(t, q).
/// @param t   Current time (used by get_N for friction logging).
/// @param q   Current 8-element state.
/// @return    Time derivative dq/dt.
inline State passive_dynamic_walking(double t, const State& q)
{
    const auto M  = get_M(q);
    const auto h  = get_h(q);
    const auto nr = get_N(t, q);
    const auto& N = nr.N;

    State dq;
    dq(0) = q(4);
    dq(1) = q(5);
    dq(2) = q(6);
    dq(3) = q(7);
    // ddq = M⁻¹ (N - h)  — N contains only the first 4 elements filled
    dq.tail<4>() = M.inverse() * (N.head<4>() - h);
    return dq;
}

/// Collision event: detects swing-foot contact with the ground.
/// Trigger condition (upward zero-crossing):
///   value = theta1 + theta2 - 2*phi == 0
/// @return  Signed value; zero when swing foot strikes ground.
inline double collisionEvent(const State& q)
{
    return q(2) + q(3) - 2.0*phi;
}

} // namespace pw

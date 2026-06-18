#pragma once
// dynamics.hpp
// Stance-phase ODE right-hand side and collision event detection.

#include <Eigen/Dense>
#include "parameter.hpp"
#include "get_M.hpp"
#include "get_h.hpp"
#include "get_N.hpp"

namespace sc {

/// ODE right-hand side:  dq/dt = f(t, q)
inline State passive_dynamic_walking(double t, const State& q)
{
    const auto M  = get_M(q);
    const auto h  = get_h(q);
    const auto nr = get_N(t, q);

    State dq;
    dq(0) = q(4);
    dq(1) = q(5);
    dq(2) = q(6);
    dq(3) = q(7);
    dq.tail<4>() = M.inverse() * (nr.N - h);
    return dq;
}

/// Heel-strike event: upward zero-crossing of θ₁ + θ₂ − 2φ
inline double collisionEvent(const State& q)
{
    return q(2) + q(3) - 2.0*phi;
}

} // namespace sc

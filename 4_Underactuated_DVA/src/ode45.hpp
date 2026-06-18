#pragma once
#include <vector>
#include <functional>
#include "dynamics.hpp"

// ODE segment result
struct OdeSegment {
    std::vector<double> t;
    std::vector<State>  y;
    bool event_hit = false;   // true if terminated by event
};

// DOPRI5 (ode45) with adaptive step size, dense output, and event detection.
// rhs        : dy/dt = rhs(t, y, flags)  — may modify flags
// t0,t1      : integration interval
// y0         : initial state
// flags      : walker state (modified in place by rhs)
// rtol,atol  : tolerances (scalar applied to all components)
// refine     : output points per accepted step (dense output factor)
OdeSegment ode45_integrate(
    std::function<State(double, const State&, WalkerFlags&)> rhs,
    double t0, double t1,
    const State& y0,
    WalkerFlags& flags,
    double rtol   = 1e-12,
    double atol   = 1e-12,
    int    refine = 15
);

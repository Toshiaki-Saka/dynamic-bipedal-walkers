#pragma once
#include "parameters.hpp"

inline Vec6 get_f(const State& q)
{
    using namespace P;
    Vec6 F;
    F.setZero();
    const double eq = mw*g/k;
    F(4) = -k*(q[sLw1] - eq) - c*q[sdLw1];
    F(5) = -k*(q[sLw2] - eq) - c*q[sdLw2];
    return F;
}

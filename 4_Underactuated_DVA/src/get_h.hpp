#pragma once
#include <cmath>
#include "parameters.hpp"

inline Vec6 get_h(const State& q)
{
    using namespace P;
    Vec6 h;

    const double lw1  = q[sLw1],  lw2  = q[sLw2];
    const double th1  = q[sTh1],  th2  = q[sTh2];
    const double dlw1 = q[sdLw1], dlw2 = q[sdLw2];
    const double dth1 = q[sdTh1], dth2 = q[sdTh2];
    const double c1   = std::cos(th1), s1 = std::sin(th1);
    const double c2   = std::cos(th2), s2 = std::sin(th2);
    const double c12  = std::cos(th1-th2), s12 = std::sin(th1-th2);

    const double alp = lw1*mw + a*(ml+mw) + L*(ml+mw+mh) - (mh+2*(ml+mw))*R;
    const double bet = -lw2*mw + b*(ml+mw);

    h(0) = 2*dlw1*dth1*mw*c1 + 2*dlw2*dth2*mw*c2
         - dth1*dth1*alp*s1
         + dth2*dth2*bet*s2;

    h(1) = g*(2*(ml+mw)+mh)
         - dth1*dth1*alp*c1
         + dth2*dth2*bet*c2
         - 2*mw*(dlw1*dth1*s1 + dlw2*dth2*s2);

    h(2) = 2*dlw1*dth1*mw*(a + lw1 - R)
         + 2*dlw2*dth2*(L-R)*mw*c12
         - g*alp*s1
         + dth2*dth2*(-L+R)*bet*s12;

    h(3) = 2*dlw2*dth2*mw*(-b + lw2)
         + bet*(dth1*dth1*(L-R)*s12 + g*s2);

    h(4) = -mw*dth1*dth1*(a + lw1 - R) + g*mw*c1;

    h(5) = mw*(dth2*dth2*(b - lw2) + dth1*dth1*(-L+R)*c12 + g*c2);

    return h;
}

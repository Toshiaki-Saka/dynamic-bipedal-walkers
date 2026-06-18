#pragma once
#include <cmath>
#include "parameters.hpp"

inline Mat6 get_M(const State& q)
{
    using namespace P;
    Mat6 M;
    M.setZero();

    const double lw1 = q[sLw1], lw2 = q[sLw2];
    const double th1 = q[sTh1], th2 = q[sTh2];
    const double c1  = std::cos(th1), s1 = std::sin(th1);
    const double c2  = std::cos(th2), s2 = std::sin(th2);
    const double c12 = std::cos(th1 - th2), s12 = std::sin(th1 - th2);

    const double alp = lw1*mw + a*(ml+mw) + L*(ml+mw+mh) - (mh+2*(ml+mw))*R;
    const double bet = -lw2*mw + b*(ml+mw);

    // Row 0  (X)
    M(0,0) = 2*(ml+mw) + mh;
    M(0,2) =  alp*c1;
    M(0,3) = -bet*c2;
    M(0,4) =  mw*s1;
    M(0,5) =  mw*s2;

    // Row 1  (Z)
    M(1,1) = 2*(ml+mw) + mh;
    M(1,2) = -alp*s1;
    M(1,3) =  bet*s2;
    M(1,4) =  mw*c1;
    M(1,5) =  mw*c2;

    // Row 2  (Th1)
    M(2,0) =  alp*c1;
    M(2,1) = -alp*s1;
    M(2,2) =  I0 + Ih
             + lw1*(2*a + lw1)*mw
             + a*a*(ml+mw)
             + L*L*(ml+mw+mh)
             - 2*L*(mh+ml+mw)*R
             - 2*(lw1*mw + a*(ml+mw))*R
             + (mh+2*(ml+mw))*R*R;
    M(2,3) = -bet*(L-R)*c12;
    M(2,5) =  mw*(-L+R)*s12;

    // Row 3  (Th2)
    M(3,0) = -bet*c2;
    M(3,1) =  bet*s2;
    M(3,2) = -bet*(L-R)*c12;
    M(3,3) =  I0 + b*b*ml + (b-lw2)*(b-lw2)*mw;

    // Row 4  (Lw1)
    M(4,0) = mw*s1;
    M(4,1) = mw*c1;
    M(4,4) = mw;

    // Row 5  (Lw2)
    M(5,0) = mw*s2;
    M(5,1) = mw*c2;
    M(5,2) = mw*(-L+R)*s12;
    M(5,5) = mw;

    return M;
}

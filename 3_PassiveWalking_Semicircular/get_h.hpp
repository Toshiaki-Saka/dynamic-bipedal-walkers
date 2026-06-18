#pragma once
// get_h.hpp
// Coriolis / centrifugal / gravity bias vector h(q).
// Identical for flg==0 and flg==1 in this semicircular model.

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"

namespace sc {

inline Eigen::Vector4d get_h(const State& q)
{
    using std::sin, std::cos;
    const double th1  = q(2), th2  = q(3);
    const double dth1 = q(6), dth2 = q(7);
    const double dth  = th1 - th2;

    Eigen::Vector4d h;
    h(0) = -dth1*dth1*(a*m + L*(m + mh))*sin(th1) + b*dth2*dth2*m*sin(th2);
    h(1) =  g*(2.0*m + mh)
           - dth1*dth1*(a*m + L*(m + mh))*cos(th1)
           + b*dth2*dth2*m*cos(th2);
    h(2) = -g*(a*m + L*(m + mh))*sin(th1)
           - b*dth2*dth2*L*m*sin(dth);
    h(3) =  b*m*(dth1*dth1*L*sin(dth) + g*sin(th2));
    return h;
}

} // namespace sc

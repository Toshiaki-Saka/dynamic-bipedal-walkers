#pragma once
// get_h.hpp
// Coriolis / centrifugal / gravity vector  h(q, dq).

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"

namespace robot {

/// Compute the 6-element bias (Coriolis + gravity) vector h(q).
/// @param q  Full 12-element state; q(2..5) = angles, q(8..11) = ang. velocities.
/// @return   6×1 bias vector.
inline Eigen::Matrix<double,6,1> get_h(const State& q)
{
    using std::sin, std::cos;

    const double q3 = q(2), q4 = q(3), q5 = q(4), q6 = q(5);
    const double dq3= q(8), dq4= q(9), dq5= q(10), dq6= q(11);

    const double dq3_2 = dq3*dq3, dq4_2 = dq4*dq4,
                 dq5_2 = dq5*dq5, dq6_2 = dq6*dq6;

    Eigen::Matrix<double,6,1> h;

    h(0) = - dq3_2*(a1*m1 + L1*(m1 + 2.0*m2 + mh)) * sin(q3)
           - dq4_2*(a2*m2 + L2*(m1 + m2 + mh))      * sin(q4)
           + dq5_2*(L2*m1 + b2*m2)                   * sin(q5)
           + b1*dq6_2*m1                              * sin(q6);

    h(1) = g*(2.0*(m1 + m2) + mh)
           - dq3_2*(a1*m1 + L1*(m1 + 2.0*m2 + mh)) * cos(q3)
           - dq4_2*(a2*m2 + L2*(m1 + m2 + mh))      * cos(q4)
           + dq5_2*(L2*m1 + b2*m2)                   * cos(q5)
           + b1*dq6_2*m1                              * cos(q6);

    h(2) = - g*(a1*m1 + L1*(m1 + 2.0*m2 + mh)) * sin(q3)
           + L1*( dq4_2*(a2*m2 + L2*(m1 + m2 + mh)) * sin(q3 - q4)
                - dq5_2*(L2*m1 + b2*m2)              * sin(q3 - q5)
                - b1*dq6_2*m1                          * sin(q3 - q6));

    h(3) = - dq3_2*L1*(a2*m2 + L2*(m1 + m2 + mh)) * sin(q3 - q4)
           - g*(a2*m2 + L2*(m1 + m2 + mh))          * sin(q4)
           - L2*( dq5_2*(L2*m1 + b2*m2)             * sin(q4 - q5)
                + b1*dq6_2*m1                         * sin(q4 - q6));

    h(4) = (L2*m1 + b2*m2)*(dq3_2*L1*sin(q3 - q5)
                           + dq4_2*L2*sin(q4 - q5)
                           + g*sin(q5))
           + b1*dq6_2*L2*m1 * sin(q5 - q6);

    h(5) = b1*m1*( dq3_2*L1*sin(q3 - q6)
                 + dq4_2*L2*sin(q4 - q6)
                 - dq5_2*L2*sin(q5 - q6)
                 + g*sin(q6));

    return h;
}

} // namespace robot

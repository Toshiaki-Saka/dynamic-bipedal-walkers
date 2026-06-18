#pragma once
// get_M.hpp
// Mass / inertia matrix of the 4-link biped with semicircular feet.

#include <Eigen/Dense>
#include <cmath>
#include "parameter.hpp"

namespace robot {

/// Compute the 6×6 symmetric inertia matrix M(q).
/// @param q  Full 12-element state vector; only q(2..5) (angles) are used.
/// @return   6×6 symmetric positive-definite inertia matrix.
inline Eigen::Matrix<double,6,6> get_M(const State& q)
{
    using std::cos;
    const double q3 = q(2), q4 = q(3), q5 = q(4), q6 = q(5);

    Eigen::Matrix<double,6,6> M = Eigen::Matrix<double,6,6>::Zero();

    // Row / Col 0  (x translation)
    M(0,0) = 2.0*(m1 + m2) + mh;
    M(0,1) = 0.0;
    M(0,2) = (a1*m1 + L1*(m1 + 2.0*m2 + mh)) * cos(q3);
    M(0,3) = (a2*m2 + L2*(m1 + m2 + mh))     * cos(q4);
    M(0,4) = -(L2*m1 + b2*m2)                 * cos(q5);
    M(0,5) = -b1*m1                            * cos(q6);

    // Row / Col 1  (y translation)
    M(1,0) = 0.0;
    M(1,1) = 2.0*(m1 + m2) + mh;
    M(1,2) = -(a1*m1 + L1*(m1 + 2.0*m2 + mh)) * std::sin(q3);
    M(1,3) = -(a2*m2 + L2*(m1 + m2 + mh))      * std::sin(q4);
    M(1,4) =  (L2*m1 + b2*m2)                   * std::sin(q5);
    M(1,5) =   b1*m1                             * std::sin(q6);

    // Row / Col 2  (theta1)
    M(2,2) = a1*a1*m1 + L1*L1*(m1 + 2.0*m2 + mh);
    M(2,3) = L1*(a2*m2 + L2*(m1 + m2 + mh)) * cos(q3 - q4);
    M(2,4) = -L1*(L2*m1 + b2*m2)             * cos(q3 - q5);
    M(2,5) = -b1*L1*m1                        * cos(q3 - q6);

    // Row / Col 3  (theta2)
    M(3,3) = a2*a2*m2 + L2*L2*(m1 + m2 + mh);
    M(3,4) = -L2*(L2*m1 + b2*m2)  * cos(q4 - q5);
    M(3,5) = -b1*L2*m1             * cos(q4 - q6);

    // Row / Col 4  (theta3)
    M(4,4) = L2*L2*m1 + b2*b2*m2;
    M(4,5) =  b1*L2*m1 * cos(q5 - q6);

    // Row / Col 5  (theta4)
    M(5,5) = b1*b1*m1;

    // Symmetrise upper → lower triangle
    for (int i = 1; i < 6; ++i)
        for (int j = 0; j < i; ++j)
            M(i,j) = M(j,i);

    return M;
}

} // namespace robot

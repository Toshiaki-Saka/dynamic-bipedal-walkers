#pragma once

#include <Eigen/Dense>
#include <iostream>
#include <cmath>

#include "parameter.hpp"
#include "get_M.hpp"

namespace robot {

inline State change_DLS(const State& q_in, int& flag2, int& flag3)
{
    using Mat56 = Eigen::Matrix<double, 5, 6>;
    using Mat36 = Eigen::Matrix<double, 3, 6>;
    using Vec5  = Eigen::Matrix<double, 5, 1>;
    using Vec6  = Eigen::Matrix<double, 6, 1>;
    using Mat66 = Eigen::Matrix<double, 6, 6>;

    State q = q_in;
    Vec6 dq = q.segment<6>(6);

    const double q3 = q(2);
    const double q4 = q(3);
    const double q5 = q(4);
    const double q6 = q(5);

    Mat56 Ji1;
    Ji1 <<
        1.0, 0.0,  R * std::cos(q3) - R, 0.0, 0.0, 0.0,
        0.0, 1.0, -R * std::sin(q3),     0.0, 0.0, 0.0,
        1.0, 0.0,  L1 * std::cos(q3),    L2 * std::cos(q4), -L2 * std::cos(q5), -(L1 - R) * std::cos(q6) - R,
        0.0, 1.0, -L1 * std::sin(q3),   -L2 * std::sin(q4),  L2 * std::sin(q5),  (L1 - R) * std::sin(q6),
        0.0, 0.0,  0.0,                  1.0,               -1.0,                0.0;

    Mat36 Ji2;
    Ji2 <<
        1.0, 0.0,  L1 * std::cos(q3),    L2 * std::cos(q4), -L2 * std::cos(q5), -(L1 - R) * std::cos(q6) - R,
        0.0, 1.0, -L2 * std::sin(q3),   -L2 * std::sin(q4),  L2 * std::sin(q5),  (L1 - R) * std::sin(q6),
        0.0, 0.0,  0.0,                  1.0,               -1.0,                0.0;

    const auto Mv   = get_M(q);
    const auto Minv = Mv.inverse();

    Vec6 Qp = Vec6::Zero();

    if (flag3 == 1) {
        const auto Xi2 = (Ji2 * Minv * Ji2.transpose()).eval();
        Qp = (Mat66::Identity() - Minv * Ji2.transpose() * Xi2.inverse() * Ji2) * dq;

        flag2 = 3;
        flag3 = 0;

        State q0;
        q0(0) = q(0) + L1 * std::sin(q3) + L2 * std::sin(q4) - L2 * std::sin(q5) - L1 * std::sin(q6);
        q0(1) = q(1) + L1 * std::cos(q3) + L2 * std::cos(q4) - L2 * std::cos(q5) - L1 * std::cos(q6);
        q0(2) = q6;
        q0(3) = q5;
        q0(4) = q4;
        q0(5) = q3;

        q0(6)  = Qp(0) + L1 * std::cos(q3) * Qp(2) + L2 * std::cos(q4) * Qp(3)
                       - L2 * std::cos(q5) * Qp(4) - L1 * std::cos(q6) * Qp(5);
        q0(7)  = Qp(1) - L1 * std::sin(q3) * Qp(2) - L2 * std::sin(q4) * Qp(3)
                       + L2 * std::sin(q5) * Qp(4) + L1 * std::sin(q6) * Qp(5);
        q0(8)  = Qp(5);
        q0(9)  = Qp(4);
        q0(10) = Qp(3);
        q0(11) = Qp(2);

        std::cout << "restrict error\n";
        return q0;
    }

    const auto Xi = (Ji1 * Minv * Ji1.transpose()).eval();
    const Vec5 lambdai = -Xi.inverse() * Ji1 * dq;

    const double lambdai2 = lambdai(3);
    const double lambdai4 = lambdai(1);

    std::cout << "lambdai2 = " << lambdai2 << "\n";
    std::cout << "lambdai4 = " << lambdai4 << "\n";

    if (lambdai4 >= 0.0) {
        std::cout << "ryoukyaku\n";
        Qp = (Mat66::Identity() - Minv * Ji1.transpose() * Xi.inverse() * Ji1) * dq;
        flag2 = 1;
    } else {
        std::cout << "tankyaku\n";
        const auto Xi2 = (Ji2 * Minv * Ji2.transpose()).eval();
        Qp = (Mat66::Identity() - Minv * Ji2.transpose() * Xi2.inverse() * Ji2) * dq;
        flag2 = 3;
    }

    State q0;
    q0(0) = q(0) + L1 * std::sin(q3) + L2 * std::sin(q4) - L2 * std::sin(q5) - L1 * std::sin(q6);
    q0(1) = q(1) + L1 * std::cos(q3) + L2 * std::cos(q4) - L2 * std::cos(q5) - L1 * std::cos(q6);
    q0(2) = q6;
    q0(3) = q5;
    q0(4) = q4;
    q0(5) = q3;

    q0(6)  = Qp(0) + L1 * std::cos(q3) * Qp(2) + L2 * std::cos(q4) * Qp(3)
                   - L2 * std::cos(q5) * Qp(4) - L1 * std::cos(q6) * Qp(5);
    q0(7)  = Qp(1) - L1 * std::sin(q3) * Qp(2) - L2 * std::sin(q4) * Qp(3)
                   + L2 * std::sin(q5) * Qp(4) + L1 * std::sin(q6) * Qp(5);
    q0(8)  = Qp(5);
    q0(9)  = Qp(4);
    q0(10) = Qp(3);
    q0(11) = Qp(2);

    return q0;
}

} // namespace robot
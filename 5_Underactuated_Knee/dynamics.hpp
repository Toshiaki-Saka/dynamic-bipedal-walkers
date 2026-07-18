#pragma once
// dynamics.hpp
// ODE right-hand side for the biped walking simulation.
//
// The function dyn_DLS2 computes  dq/dt = f(t, q)  given the current
// mode flags.  Multiple call signatures are supported via default arguments
// (the 'init' and 'events' branches are handled separately).

#include <Eigen/Dense>
#include <iostream>
#include <stdexcept>
#include "parameter.hpp"
#include "get_M.hpp"
#include "get_h.hpp"
#include "jacobians.hpp"
#include "get_v.hpp"
#include "get_v2.hpp"
#include "change_DLS.hpp"

namespace robot {

/// Shared simulation state.
struct SimState {
    double t_tmp       = 0.0;
    int    flag1       = 0;   // 0 = initial phase, 1 = walking
    int    flag2       = 0;   // 1 = two-stance, 2 = single-stance free,
                               // 3 = single-stance controlled
    int    flag3       = 0;   // 1 = flag for forced single-stance transition
    State  tmp_qpre    = State::Zero();   // state just before last impact
    State  qq          = State::Zero();   // saved state at phase start
    int    a           = 1;   // first-time-in-phase sentinel
};

/// Evaluate the dynamics ODE at time t, state q.
/// @param t   Current simulation time.
/// @param q   Current 12-element state.
/// @param ss  Shared simulation state (mutable).
/// @return    Time derivative  dq/dt  (12-element vector).
inline State dyn_DLS2(double t, State q, SimState& ss)
{
    const auto  S   = makeS();
    const auto  S13 = makeS13();
    const auto  S2  = makeS2();

    auto M  = get_M(q);
    auto h  = get_h(q);
    const double tt = t - ss.t_tmp;

    State dq = State::Zero();
    dq(0) = q(6);  dq(1) = q(7);
    dq(2) = q(8);  dq(3) = q(9);
    dq(4) = q(10); dq(5) = q(11);

    auto Jv1  = J1(q);
    auto dJv1 = dJ1(q);
    auto Jv2  = J2(q);
    auto dJv2 = dJ2(q);

    const auto Minv = M.inverse();
    // Declare as a concrete matrix type rather than an expression template (reassigned later)
    Eigen::Matrix<double,2,2> Xi2 = Jv2 * Minv * Jv2.transpose();
    Eigen::Matrix<double,6,6> Y2  = Eigen::Matrix<double,6,6>::Identity() - Jv2.transpose()*Xi2.inverse()*Jv2*Minv;

    // ----------------------------------------------------------------
    // flag1 == 0 : pre-walking stabilisation
    // ----------------------------------------------------------------
    if (ss.flag1 == 0) {
        const Eigen::Vector3d y   { q(2)-q(3), q(3)-q(4), q(4)-q(5) };
        const Eigen::Vector3d dy  { q(8)-q(9), q(9)-q(10), q(10)-q(11) };
        const Eigen::Vector3d yd  { 0.0, 2.0*alpha1, 0.0 };
        const Eigen::Vector3d v   = -Kd*dy + Kp*(yd - y);

        const Eigen::Matrix<double,3,3> A = S.transpose()*Minv*Y2*S;
        const Eigen::Vector3d           B = S.transpose()*Minv*(Y2*h + Jv2.transpose()*Xi2.inverse()*dJv2*q.segment<6>(6));
        const Eigen::Vector3d           u = A.inverse()*(v + B);
        dq.segment<6>(6) = Minv*(Y2*(S*u - h) - Jv2.transpose()*Xi2.inverse()*dJv2*q.segment<6>(6));
        return dq;
    }

    // ----------------------------------------------------------------
    // flag1 == 1 : walking phases
    // ----------------------------------------------------------------
    auto computeSingleStance = [&](const Eigen::Vector3d& v) {
        const Eigen::Matrix<double,3,3> A = S.transpose()*Minv*Y2*S;
        const Eigen::Vector3d           B = S.transpose()*Minv*(Y2*h + Jv2.transpose()*Xi2.inverse()*dJv2*q.segment<6>(6));
        const Eigen::Vector3d           u = A.inverse()*(v + B);
        dq.segment<6>(6) = Minv*(Y2*(S*u - h) - Jv2.transpose()*Xi2.inverse()*dJv2*q.segment<6>(6));
    };

    if (ss.flag2 == 1) {
        // --- Just after impact – test two-stance viability ---
        const Eigen::Vector3d u_zero = Eigen::Vector3d::Zero();
        auto Xi1 = Jv1 * Minv * Jv1.transpose();
        Eigen::Matrix<double,4,1> lam = Xi1.inverse()*Jv1*Minv*(h - S*u_zero) - Xi1.inverse()*dJv1*q.segment<6>(6);
        const double lambda4 = lam(3);
        std::cout << "lambda2=" << lam(1) << "  lambda4=" << lambda4 << "\n";

        if (lambda4 >= 0.0) {
            auto Y1  = Eigen::Matrix<double,6,6>::Identity() - Jv1.transpose()*(Jv1*Minv*Jv1.transpose()).inverse()*Jv1*Minv;
            dq.segment<6>(6) = Minv*(Y1*(S*u_zero - h) - Jv1.transpose()*(Jv1*Minv*Jv1.transpose()).inverse()*dJv1*q.segment<6>(6));
            ss.flag2 = 2;
        } else {
            // Forced transition to single-stance
            ss.flag3 = 1;
            std::cout << "Check\n" << ss.tmp_qpre.transpose() << "\n";
            q = change_DLS(ss.tmp_qpre, ss.flag2, ss.flag3);
            std::cout << q.transpose() << "\n";
            M = get_M(q); h = get_h(q);
            Jv2  = J2(q);  dJv2 = dJ2(q);
            Xi2  = Jv2*M.inverse()*Jv2.transpose();
            Y2   = Eigen::Matrix<double,6,6>::Identity() - Jv2.transpose()*Xi2.inverse()*Jv2*M.inverse();
            const Eigen::Vector3d v = get_v(tt, q, ss.flag2);
            computeSingleStance(v);
        }
        return dq;
    }

    if (ss.flag2 == 2) {
        if (tt < T1) {
            // Phase 1 – free fall with constraint
            const Eigen::Vector3d u_zero = Eigen::Vector3d::Zero();
            auto Xi1 = Jv1 * Minv * Jv1.transpose();
            Eigen::Matrix<double,4,1> lam = Xi1.inverse()*Jv1*Minv*(h - S*u_zero) - Xi1.inverse()*dJv1*q.segment<6>(6);
            if (lam(3) >= 0.0) {
                auto Y1 = Eigen::Matrix<double,6,6>::Identity() - Jv1.transpose()*Xi1.inverse()*Jv1*Minv;
                dq.segment<6>(6) = Minv*(Y1*(S*u_zero - h) - Jv1.transpose()*Xi1.inverse()*dJv1*q.segment<6>(6));
            } else {
                dq.segment<6>(6) = Minv*(Y2*(S*u_zero - h) - Jv2.transpose()*Xi2.inverse()*dJv2*q.segment<6>(6));
            }

        } else if (tt >= T1 && tt < T2) {
            // Phase 2 – hip swing
            if (ss.a == 1) { ss.qq = q; ss.a = 2; }

            const Eigen::Vector2d u13 { 10.0, 0.1 };
            auto Xi1 = Jv1*Minv*Jv1.transpose();
            auto Y1  = Eigen::Matrix<double,6,6>::Identity() - Jv1.transpose()*Xi1.inverse()*Jv1*Minv;
            auto A2  = S2.transpose()*Minv*Y1*S2;
            auto B2  = (S2.transpose()*Minv*Y1*(S13*u13 - h) - S2.transpose()*Minv*Jv1.transpose()*Xi1.inverse()*dJv1*q.segment<6>(6)).eval();
            const double v2  = get_v2(tt, q, ss.flag2, ss.qq);
            const double u2  = (1.0/A2(0,0))*(v2 - B2(0));
            auto Su  = (S13*u13 + S2*u2).eval();
            std::cout << "[T1-T2] t=" << t << " A2=" << A2(0,0) << " B2=" << B2(0) << " v2=" << v2 << " u2=" << u2 << "\n";

            Eigen::Matrix<double,4,1> lam = (Jv1*Minv*Jv1.transpose()).inverse()*Jv1*Minv*(h - Su)
                                           -(Jv1*Minv*Jv1.transpose()).inverse()*dJv1*q.segment<6>(6);
            if (lam(3) >= 0.0) {
                auto Y1b = Eigen::Matrix<double,6,6>::Identity() - Jv1.transpose()*Xi1.inverse()*Jv1*Minv;
                dq.segment<6>(6) = Minv*(Y1b*(Su - h) - Jv1.transpose()*Xi1.inverse()*dJv1*q.segment<6>(6));
            } else {
                auto A2b = (S2.transpose()*Minv*Y2*S2).eval();
                auto B2b = (S2.transpose()*Minv*Y2*(S13*u13 - h) - S2.transpose()*Minv*Jv2.transpose()*Xi2.inverse()*dJv2*q.segment<6>(6)).eval();
                const double u2b = (1.0/A2b(0,0))*(v2 - B2b(0));
                Su = S13*u13 + S2*u2b;
                dq.segment<6>(6) = Minv*(Y2*(Su - h) - Jv2.transpose()*Xi2.inverse()*dJv2*q.segment<6>(6));
            }

        } else {
            // Phase 3 – full 3-DOF control
            const double dq3=q(8), dq4=q(9), dq5=q(10), dq6=q(11);
            const double v1 = -Kd*(dq3-dq4) + Kp*(0.0 - (q(2)-q(3)));
            const double v3 = -Kd*(dq5-dq6) + Kp*(0.0 - (q(4)-q(5)));
            const double v2 = get_v2(tt, q, ss.flag2, ss.qq);
            computeSingleStance(Eigen::Vector3d{v1, v2, v3});
        }
        return dq;
    }

    if (ss.flag2 == 3) {
        // Single-stance with full trajectory tracking
        if (ss.a == 1) { ss.qq = q; ss.a = 2; }
        const Eigen::Vector3d v = get_v(tt, q, ss.flag2);
        computeSingleStance(v);
        return dq;
    }

    throw std::runtime_error("dyn_DLS2: unknown flag2 value");
}

/// Heel-strike event: returns value2 < 0 when the swing foot tip reaches ground.
/// @return  Signed distance of swing foot tip above ground.
inline double heelStrikeEvent(double /*t*/, const State& q)
{
    return q(1) + L1*std::cos(q(2)) + L2*std::cos(q(3))
               - L2*std::cos(q(4)) - (L1-R)*std::cos(q(5)) - R;
}

} // namespace robot

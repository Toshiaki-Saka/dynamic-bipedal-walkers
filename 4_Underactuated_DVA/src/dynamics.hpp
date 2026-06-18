#pragma once
#include <cmath>
#include "parameters.hpp"
#include "get_M.hpp"
#include "get_h.hpp"
#include "get_f.hpp"

// Simulation flags shared between RHS, event, and main loop
struct WalkerFlags {
    bool RUN    = true;   // false → walker left ground
    bool OUT    = true;   // false → walker out of range (unused but kept)
    bool IMPACT = true;   // false → legs separated >= 0.01 rad; collision can trigger
    bool LOCK   = true;   // DVA locked (always true in this model)
    double TH_H0 = 0.0;  // hip angle at last impact (for trajectory reference)
    double Timp  = 0.0;   // time of last impact
};

// Jacobian for rolling + DVA-lock constraints (4×6, LOCK=1)
inline Mat46 make_J()
{
    using namespace P;
    Mat46 J;
    J.setZero();
    J(0,0) = 1.0; J(0,2) = -R;
    J(1,1) = 1.0;
    J(2,4) = 1.0;
    J(3,5) = 1.0;
    return J;
}

// Constraint Jacobian / contact normal force — 6×1 vector
inline Vec6 get_N(const State& q, const Vec6& U)
{
    const Mat6  M    = get_M(q);
    const Vec6  h    = get_h(q);
    const Vec6  F    = get_f(q);
    const Mat46 J    = make_J();
    const Mat6  Minv = M.inverse();

    const auto Xm     = (J * Minv * J.transpose()).eval();
    const Vec4 lambda = -Xm.inverse() * (J * Minv * (U + F - h));
    return J.transpose() * lambda;
}

// Control input u (input-output linearisation + PD on DVA displacement)
inline Vec6 get_u(const State& q, double t, const WalkerFlags& flags)
{
    using namespace P;
    const Mat6  M    = get_M(q);
    const Vec6  h    = get_h(q);
    const Vec6  F    = get_f(q);
    const Mat46 J    = make_J();
    const Mat6  Minv = M.inverse();

    const auto Xm  = (J * Minv * J.transpose()).eval();
    const Mat6 Ym  = Mat6::Identity() - J.transpose() * Xm.inverse() * J * Minv;

    Vec6 S1; S1 << 0, 0, 1, -1, 0, 0;

    const double A_sc = (S1.transpose() * Minv * Ym * S1)(0,0);
    const double B_sc = (S1.transpose() * Minv * Ym * (F - h))(0,0);

    // 5th-degree minimum-jerk trajectory
    const double diff = alfad - flags.TH_H0;
    const double T5   = Tset*Tset*Tset*Tset*Tset;
    const double T4   = Tset*Tset*Tset*Tset;
    const double T3   = Tset*Tset*Tset;
    const double a5   =  6.0*diff / T5;
    const double a4   = -15.0*diff / T4;
    const double a3   =  10.0*diff / T3;
    const double a0   = flags.TH_H0;

    const double tb = t - flags.Timp;
    double ddth_hd, dth_hd, th_hd;

    if (tb < Tset) {
        const double tb2 = tb*tb, tb3 = tb*tb2, tb4 = tb*tb3;
        ddth_hd = 20*a5*tb3 + 12*a4*tb2 + 6*a3*tb;
        dth_hd  =  5*a5*tb4 +  4*a4*tb3 + 3*a3*tb2;
        th_hd   =    a5*tb4*tb + a4*tb4 + a3*tb3 + a0;
    } else {
        const double T2 = Tset*Tset;
        ddth_hd = 20*a5*T3 + 12*a4*T2 + 6*a3*Tset;
        dth_hd  =  5*a5*T4 +  4*a4*T3 + 3*a3*T2;
        th_hd   =    a5*T5 +   a4*T4  +   a3*T3 + a0;
    }

    const double th_h  = q[sTh1] - q[sTh2];
    const double dth_h = q[sdTh1] - q[sdTh2];
    const double v     = ddth_hd + Kd*(dth_hd - dth_h) + Kp*(th_hd - th_h);
    const double u     = (v - B_sc) / A_sc;

    return S1 * u;
}

// ODE right-hand side: dq/dt = f(t, q) for the DVA biped
inline State rimless_rhs(double t, const State& q, WalkerFlags& flags)
{
    const Vec6 U = get_u(q, t, flags);
    const Vec6 N = get_N(q, U);
    const Mat6 M = get_M(q);
    const Vec6 h = get_h(q);
    const Vec6 F = get_f(q);

    // Ground-reaction check: N[sZ] * cos(Th1) < 0 → airborne
    if (N(1) * std::cos(q[sTh1]) < 0.0) flags.RUN = false;

    // When legs separate enough, allow next collision event
    if (q[sTh1] - q[sTh2] >= 0.01) flags.IMPACT = false;

    const Vec6 accel = M.inverse() * (U + F - h + N);

    State dq;
    dq[sX]    = q[sdX];
    dq[sZ]    = q[sdZ];
    dq[sTh1]  = q[sdTh1];
    dq[sTh2]  = q[sdTh2];
    dq[sLw1]  = q[sdLw1];
    dq[sLw2]  = q[sdLw2];
    dq[sdX]   = accel(0);
    dq[sdZ]   = accel(1);
    dq[sdTh1] = accel(2);
    dq[sdTh2] = accel(3);
    dq[sdLw1] = accel(4);
    dq[sdLw2] = accel(5);
    return dq;
}

// Post-impact state reset (LOCK=1: DVAs are mechanically locked)
inline State change(const State& Q)
{
    using namespace P;
    // Impact Jacobian (swing foot must have zero velocity at touchdown)
    Mat46 JI;
    JI.setZero();
    const double c1 = std::cos(Q[sTh1]), s1 = std::sin(Q[sTh1]);
    const double c2 = std::cos(Q[sTh2]), s2 = std::sin(Q[sTh2]);
    JI(0,0) = 1.0; JI(0,2) = (L-R)*c1 - R; JI(0,3) = -(L-R)*c2;
    JI(1,1) = 1.0; JI(1,2) = -(L-R)*s1;    JI(1,3) =  (L-R)*s2;
    JI(2,4) = 1.0;
    JI(3,5) = 1.0;

    const Mat6 M    = get_M(Q);
    const Mat6 Minv = M.inverse();

    Vec6 vel_pre;
    vel_pre << Q[sdX], Q[sdZ], Q[sdTh1], Q[sdTh2], Q[sdLw1], Q[sdLw2];

    const auto   XmI     = (JI * Minv * JI.transpose()).eval();
    const Vec4   lambdaI = -XmI.inverse() * (JI * vel_pre);
    const Vec6   Qp      = vel_pre + Minv * JI.transpose() * lambdaI;

    State q0{};
    q0[sX]   = Q[sX]   + (L-R)*std::sin(Q[sTh1]) - (L-R)*std::sin(Q[sTh2]);
    q0[sZ]   = Q[sZ]   + (L-R)*std::cos(Q[sTh1]) - (L-R)*std::cos(Q[sTh2]);
    q0[sTh1] = Q[sTh2];
    q0[sTh2] = Q[sTh1];
    q0[sLw1] = 0.0;
    q0[sLw2] = 0.0;
    q0[sdX]   = R * Qp(3);
    q0[sdZ]   = 0.0;
    q0[sdTh1] = Qp(3);
    q0[sdTh2] = Qp(2);
    q0[sdLw1] = 0.0;
    q0[sdLw2] = 0.0;
    return q0;
}

// Collision event value: zero-crossing triggers end of ODE segment
inline double collision_value(const State& q)
{
    using namespace P;
    return q[sZ] + (L-R)*std::cos(q[sTh1]) - (L-R)*std::cos(q[sTh2]);
}

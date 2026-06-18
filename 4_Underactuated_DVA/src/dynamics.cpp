#include "dynamics.hpp"
#include <cmath>

using namespace P;

// ─────────────────────────────────────────────
// Mass matrix M(q) — 6×6 inertia matrix for the DVA biped
// ─────────────────────────────────────────────
Mat6 get_M(const State& q) {
    Mat6 M;
    M.setZero();

    const double lw1 = q[sLw1], lw2 = q[sLw2];
    const double th1 = q[sTh1], th2 = q[sTh2];
    const double c1  = std::cos(th1), s1 = std::sin(th1);
    const double c2  = std::cos(th2), s2 = std::sin(th2);
    const double c12 = std::cos(th1 - th2), s12 = std::sin(th1 - th2);

    // α₁ and β₂ are recurring combinations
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

// ─────────────────────────────────────────────
// Coriolis / centrifugal / gravity term h(q, dq) — 6×1 vector
// ─────────────────────────────────────────────
Vec6 get_h(const State& q) {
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

// ─────────────────────────────────────────────
// Spring / damper force K(q, dq) — 6×1 vector (DVA mechanics)
// ─────────────────────────────────────────────
Vec6 get_f(const State& q) {
    Vec6 F;
    F.setZero();
    const double eq = mw*g/k;                           // equilibrium displacement
    F(4) = -k*(q[sLw1] - eq) - c*q[sdLw1];
    F(5) = -k*(q[sLw2] - eq) - c*q[sdLw2];
    return F;
}

// Jacobian for rolling + DVA-lock constraints (4×6, LOCK=1)
static Mat46 make_J() {
    Mat46 J;
    J.setZero();
    J(0,0) = 1.0; J(0,2) = -R;   // dX - R*dTh1 = 0
    J(1,1) = 1.0;                  // dZ = 0
    J(2,4) = 1.0;                  // dLw1 = 0
    J(3,5) = 1.0;                  // dLw2 = 0
    return J;
}

// ─────────────────────────────────────────────
// Constraint Jacobian / contact normal force — 6×1 vector
// ─────────────────────────────────────────────
Vec6 get_N(const State& q, const Vec6& U) {
    const Mat6  M    = get_M(q);
    const Vec6  h    = get_h(q);
    const Vec6  F    = get_f(q);
    const Mat46 J    = make_J();
    const Mat6  Minv = M.inverse();

    const auto Xm     = (J * Minv * J.transpose()).eval();
    const Vec4 lambda = -Xm.inverse() * (J * Minv * (U + F - h));
    return J.transpose() * lambda;
}

// ─────────────────────────────────────────────
// Control input u (input-output linearisation + PD on DVA displacement)
// ─────────────────────────────────────────────
Vec6 get_u(const State& q, double t, const WalkerFlags& flags) {
    const Mat6 M    = get_M(q);
    const Vec6 h    = get_h(q);
    const Vec6 F    = get_f(q);
    const Mat46 J   = make_J();
    const Mat6 Minv = M.inverse();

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

// ─────────────────────────────────────────────
// ODE right-hand side: dq/dt = f(t, q) for the DVA biped
// ─────────────────────────────────────────────
State rimless_rhs(double t, const State& q, WalkerFlags& flags) {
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

// ─────────────────────────────────────────────
// Post-impact state reset (LOCK=1: DVAs are mechanically locked)
// ─────────────────────────────────────────────
State change(const State& Q) {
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
    // Qp[0]=dX*, Qp[1]=dZ*, Qp[2]=dTh1*, Qp[3]=dTh2*, Qp[4]=dLw1*, Qp[5]=dLw2*

    State q0{};
    // Position update: pivot moves from old stance to new stance contact
    q0[sX]   = Q[sX]   + (L-R)*std::sin(Q[sTh1]) - (L-R)*std::sin(Q[sTh2]);
    q0[sZ]   = Q[sZ]   + (L-R)*std::cos(Q[sTh1]) - (L-R)*std::cos(Q[sTh2]);
    // Leg swap
    q0[sTh1] = Q[sTh2];
    q0[sTh2] = Q[sTh1];
    q0[sLw1] = 0.0;      // LOCK=1: DVA reset
    q0[sLw2] = 0.0;
    // Velocity update (Qp[3] = post-impact dTh2, which becomes new dTh1)
    q0[sdX]   = R * Qp(3);
    q0[sdZ]   = 0.0;
    q0[sdTh1] = Qp(3);
    q0[sdTh2] = Qp(2);
    q0[sdLw1] = 0.0;
    q0[sdLw2] = 0.0;
    return q0;
}

// ─────────────────────────────────────────────
// Collision event value (first component): swing-foot height above ground
// ─────────────────────────────────────────────
double collision_value(const State& q) {
    using namespace P;
    return q[sZ] + (L-R)*std::cos(q[sTh1]) - (L-R)*std::cos(q[sTh2]);
}

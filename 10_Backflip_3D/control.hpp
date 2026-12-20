#pragma once
// control.hpp
// Phases of the motion and the digital controller (the torques are updated every
// control period and held in between).

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <vector>
#include "parameter.hpp"
#include "body.hpp"

namespace robot {

enum class Phase { Crouch = 1, Thrust = 2, Tuck = 3, Open = 4, Land = 5 };

constexpr double pi = 3.14159265358979323846;

struct Ref { double y = 0, dy = 0, ddy = 0; };

/// 5th-order polynomial (y0, dy0, 0) -> (yf, 0, 0) in time T, then constant.
inline Ref quintic(double t, double T, double y0, double dy0, double yf)
{
    if (t >= T) return { yf, 0.0, 0.0 };
    const double s = std::max(0.0, t/T), d = yf - y0, v = dy0*T;
    const double c3 = 10*d - 6*v, c4 = -15*d + 8*v, c5 = 6*d - 3*v;
    Ref r;
    r.y   = y0 + s*(v + s*s*(c3 + s*(c4 + s*c5)));
    r.dy  = (v + s*s*(3*c3 + s*(4*c4 + s*5*c5))) / T;
    r.ddy = s*(6*c3 + s*(12*c4 + s*20*c5)) / (T*T);
    return r;
}

/// Forward dynamics for given torques, with the feet in `feet` on the floor:
///   ddq = F a + f ,   lambda = Lu a + l0 ,   a = (joint torques, ankle moments).
struct Dynamics {
    MatA F;
    VecQ f;
    Eigen::Matrix<double, Eigen::Dynamic, NU2, Eigen::RowMajor, 2*NC1, NU2> Lu;
    VecC l0;

    Dynamics(const Kin& kin, int feet)
    {
        MatQ M;
        VecQ h;
        massMatrix(kin, M, h);
        const Eigen::LLT<MatQ> llt(M);
        F = llt.solve(actuatorMatrix(kin));
        f = -llt.solve(h);
        if (!feet) return;
        JacC J;
        VecC jq;
        contact(kin, feet, J, jq);
        const Eigen::Matrix<double, NQ, Eigen::Dynamic, 0, NQ, 2*NC1> MiJ = llt.solve(J.transpose());
        const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, 0, 2*NC1, 2*NC1>
            X = (J*MiJ).eval().inverse();
        Lu = -X*(J*F);
        l0 = -X*(J*f + jq);
        F += MiJ*Lu;
        f += MiJ*l0;
    }
};

// Standing posture before the flip and after it.
constexpr double knee_stand = 0.40, torso_stand = 0.10;   // [rad]
constexpr double x_stand = 0.03;                          // CoM in front of the ankles [m]

/// Standing still with the arms hanging down.
inline State standing()
{
    State q = State::Zero();
    q(Y)   = w_hip;
    q(Z)   = h_foot;
    q(PHI) = torso_stand;
    q(AS)  = q(AW) = torso_stand;
    double lo = -0.5, hi = 1.2;                   // pitch of the shank
    for (int i = 0; i < 60; ++i) {
        const double th = 0.5*(lo + hi);
        q(TH1) = q(TH4) = th;
        q(TH2) = q(TH3) = th - knee_stand;
        (comPosition(Kin(q, 1)).x() < x_stand ? lo : hi) = th;
    }
    return q;
}

struct Control {
    FlipParam p{};
    Phase  phase = Phase::Crouch;
    double t0 = 0.0;                              // start of the phase
    double z_stand = 0.0;                         // CoM height above the ankles when standing [m]
    double turn = 0.0;                            // -2 pi after the flip
    Vec3   c0 = Vec3::Zero(), v0 = Vec3::Zero();  // CoM at the start of the phase
    State  q0 = State::Zero();                    // state at the start of the phase

    void enter(Phase ph, double t, const State& q)
    {
        phase = ph;
        t0 = t;
        q0 = q;
        const Kin kin(q, 1);
        c0 = comPosition(kin);
        v0 = comVelocity(kin);
    }

    VecA torque(double t, const State& q, int feet) const
    {
        return feet ? stance(t - t0, q, feet) : flight(t - t0, q);
    }

private:
    static constexpr double Kp = 400.0, Kd = 40.0;

    static double track(const Ref& r, double y, double dy)
    {
        return r.ddy + Kd*(r.dy - dy) + Kp*(r.y - y);
    }

    /// Flight: the ten joint torques make legs and arms follow their references;
    /// the rotation of the body follows from the conserved angular momentum.
    VecA flight(double s, const State& q) const
    {
        Eigen::Matrix<double, NU, NQ> C = Eigen::Matrix<double, NU, NQ>::Zero();
        VecU goal;
        const bool tuck = phase == Phase::Tuck;
        const double T = tuck ? p.T_tuck : p.T_open;
        constexpr int leg[2][4] = { { A1, B1, TH2, TH1 }, { A2, B2, TH3, TH4 } };
        for (int l = 0; l < 2; ++l) {
            const int r = 5*l, *c = leg[l], arm = l ? AW : AS;
            C(r, c[0]) = 1;    C(r, PSI) = -1;     goal(r)   = 0;   // legs parallel to the
            C(r+1, c[1]) = 1;  C(r+1, RHO) = -1;   goal(r+1) = 0;   // median plane of the torso
            C(r+2, c[2]) = 1;
            if (tuck) C(r+2, PHI) = -1;
            goal(r+2) = tuck ? p.hip_tuck : p.thigh_land + turn;
            C(r+3, c[3]) = 1;  C(r+3, c[2]) = -1;  goal(r+3) = tuck ? p.knee_tuck : p.knee_land;
            C(r+4, arm) = 1;   C(r+4, PHI) = -1;   goal(r+4) = tuck ? p.arm_tuck : p.arm_land;
        }
        const VecU y0 = C*q0.head<NQ>(), dy0 = C*q0.tail<NQ>();
        const VecU y  = C*q.head<NQ>(),  dy  = C*q.tail<NQ>();
        VecU v;
        for (int i = 0; i < NU; ++i) v(i) = track(quintic(s, T, y0(i), dy0(i), goal(i)), y(i), dy(i));
        const Dynamics d(Kin(q, 1), 0);
        const Eigen::Matrix<double, NU, NU> A = C*d.F.leftCols<NU>();
        VecA a = VecA::Zero();
        a.head<NU>() = A.partialPivLu().solve(v - C*d.f).cwiseMax(-u_max).cwiseMin(u_max);
        return a;
    }

    /// Stance: weighted least squares for the accelerations of the CoM, the torso
    /// and the arms, with limits on torques, CoP and friction.
    VecA stance(double s, const State& q, int feet) const
    {
        constexpr int NT = 8;                     // CoM 3, torso 3, arms 2
        const Kin kin(q, 1);
        const Dynamics d(kin, feet);
        Eigen::Matrix<double, NT, NQ> J = Eigen::Matrix<double, NT, NQ>::Zero();
        Eigen::Matrix<double, NT, 1> b, w;
        Jac3 Jc;
        Vec3 bc;
        comJacobian(kin, Jc, bc);
        J.topRows<3>() = Jc;
        J(3, PSI) = J(4, RHO) = J(5, PHI) = 1;
        J(6, AS)  = J(7, AW)  = 1;
        J(6, PHI) = J(7, PHI) = -1;

        const Vec3 c = comPosition(kin), v = comVelocity(kin);
        const Vec3 foot1 = kin.tip, foot2 = kin.pos(tipPoint2(1));
        const Vec3 foot = feet == 3 ? Vec3(0.5*(foot1 + foot2)) : feet == 1 ? foot1 : foot2;
        const VecQ dq = q.tail<NQ>();
        const double arm1 = q(AS) - q(PHI),    arm2 = q(AW) - q(PHI);
        const double darm1 = dq(AS) - dq(PHI), darm2 = dq(AW) - dq(PHI);

        if (phase == Phase::Land) {
            const double xg = foot.x() + x_stand + (p.x_land - x_stand)*std::exp(-s/0.3);
            b(0) = 45*(xg - c.x()) - 13*v.x();
            b(1) = 45*(foot.y() - c.y()) - 13*v.y();
            b(2) = std::max(-0.8*g, p.w_land*p.w_land*(z_stand + foot.z() - c.z()) - 2*p.w_land*v.z());
            b(3) = -60*q(PSI) - 15*dq(PSI);
            b(4) = -60*q(RHO) - 15*dq(RHO);
            b(5) = 60*(torso_stand + turn - q(PHI)) - 15*dq(PHI);
            b(6) = -25*arm1 - 10*darm1;
            b(7) = -25*arm2 - 10*darm2;
            w << 1, 1, 1, 0.1, 0.1, 0.1, 0.03, 0.03;
        } else {
            const bool cr = phase == Phase::Crouch;
            const double T  = cr ? p.T_crouch : p.T_thrust, Ta = cr ? p.T_crouch : p.T_arm;
            const double xg = cr ? p.x_crouch : p.x_thrust, zg = cr ? p.z_crouch : p.z_thrust;
            const double pg = cr ? p.torso_crouch : p.torso_thrust;
            const double ag = cr ? p.arm_crouch : p.arm_thrust;
            b(0) = track(quintic(s, T, c0.x(), v0.x(), foot.x() + xg), c.x(), v.x());
            b(1) = track(quintic(s, T, c0.y(), v0.y(), foot.y()), c.y(), v.y());
            b(2) = track(quintic(s, T, c0.z(), v0.z(), zg), c.z(), v.z());
            b(3) = track(quintic(s, T, q0(PSI), q0(NQ+PSI), 0), q(PSI), dq(PSI));
            b(4) = track(quintic(s, T, q0(RHO), q0(NQ+RHO), 0), q(RHO), dq(RHO));
            b(5) = track(quintic(s, T, q0(PHI), q0(NQ+PHI), pg), q(PHI), dq(PHI));
            b(6) = track(quintic(s, Ta, q0(AS) - q0(PHI), q0(NQ+AS) - q0(NQ+PHI), ag), arm1, darm1);
            b(7) = track(quintic(s, Ta, q0(AW) - q0(PHI), q0(NQ+AW) - q0(NQ+PHI), ag), arm2, darm2);
            w << 1, 1, 1, 0.3, 0.3, 0.3, 0.1, 0.1;
        }
        b.head<3>() -= bc;

        // minimise |w (J ddq - b)|^2 + eps |a|^2
        const Eigen::Matrix<double, NT, NU2> A = w.asDiagonal()*(J*d.F);
        const Eigen::Matrix<double, NT, 1>   r = w.cwiseProduct(b - J*d.f);
        Eigen::Matrix<double, NU2, NU2> H = A.transpose()*A;
        VecA k = A.transpose()*r;
        H.diagonal().array() += 1e-6;
        for (int f = 0; f < 2; ++f) if (!(feet >> f & 1))         // foot in the air: no moment
            for (int i = 0; i < 2; ++i) H(NU + 2*f + i, NU + 2*f + i) += 1e6;

        // limits  G a <= e
        struct Row { VecA G; double e; bool on = false; };
        std::vector<Row> rows;
        rows.reserve(40);
        for (int i = 0; i < NU; ++i) for (double sg : { 1.0, -1.0 })
            rows.push_back({ sg*VecA::Unit(i), u_max });
        for (int f = 0, n = 0; f < 2; ++f) if (feet >> f & 1) {
            const VecA Fx = d.Lu.row(n).transpose(), Fy = d.Lu.row(n+1).transpose();
            const VecA Fz = d.Lu.row(n+2).transpose();
            const double fx = d.l0(n), fy = d.l0(n+1), fz = d.l0(n+2);
            const VecA Mx = VecA::Unit(NU + 2*f), My = VecA::Unit(NU + 2*f + 1);
            auto add = [&](const VecA& G, double g0) {            // G a + g0 <= 0
                const double m = std::max(1e-9, G.norm());
                rows.push_back({ G/m, -g0/m });
            };
            // CoP from the ankle:  px = -(My + h Fx)/Fz ,  py = (Mx - h Fy)/Fz
            constexpr double in = 0.005;                          // margin to the edge [m]
            add(-(My + h_foot*Fx) - (foot_toe  - in)*Fz, -h_foot*fx - (foot_toe  - in)*fz);
            add( (My + h_foot*Fx) - (foot_heel - in)*Fz,  h_foot*fx - (foot_heel - in)*fz);
            add( (Mx - h_foot*Fy) - (foot_half - in)*Fz, -h_foot*fy - (foot_half - in)*fz);
            add(-(Mx - h_foot*Fy) - (foot_half - in)*Fz,  h_foot*fy - (foot_half - in)*fz);
            // friction pyramid inside the cone
            constexpr double mx = 0.9*mu_floor, my = 0.4*mu_floor;
            for (double sg : { 1.0, -1.0 }) {
                add(sg*Fx - mx*Fz, sg*fx - mx*fz);
                add(sg*Fy - my*Fz, sg*fy - my*fz);
            }
            if (phase != Phase::Thrust) add(-Fz, 15.0 - fz);      // keep the feet loaded
            n += NC1;
        }
        // Active set: add the most violated limit as an equation, release the limits
        // that would pull the solution the wrong way, until nothing changes.
        constexpr double big = 1e6;
        VecA a = H.ldlt().solve(k);
        for (int it = 0; it < 50; ++it) {
            bool changed = false;
            for (Row& o : rows) if (o.on && o.G.dot(a) < o.e) {
                o.on = false;
                H -= big*o.G*o.G.transpose();
                k -= big*o.e*o.G;
                changed = true;
            }
            if (!changed) {
                Row* worst = nullptr;
                double by = 1e-3;
                for (Row& o : rows) if (!o.on && o.G.dot(a) - o.e > by) { by = o.G.dot(a) - o.e; worst = &o; }
                if (!worst) break;
                worst->on = true;
                H += big*worst->G*worst->G.transpose();
                k += big*worst->e*worst->G;
            }
            a = H.ldlt().solve(k);
        }
        a.head<NU>() = a.head<NU>().cwiseMax(-u_max).cwiseMin(u_max);
        for (int f = 0; f < 2; ++f) if (!(feet >> f & 1)) a.segment<2>(NU + 2*f).setZero();
        return a;
    }
};

} // namespace robot

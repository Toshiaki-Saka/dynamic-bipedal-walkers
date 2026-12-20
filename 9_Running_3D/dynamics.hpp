#pragma once
// dynamics.hpp
// Dynamics and control law.
//
//   stance:  M ddq + h = S u + J^T lambda,  J ddq + dJ dq = 0   (rolling foot)
//   flight:  M ddq + h = S u
//
// Stance (12 degrees of freedom, 10 torques): the knee of the stance leg is a
// virtual spring; the three hip torques of the stance leg hold the torso, the
// other six torques move the swing leg and the arms.
// Flight (16 degrees of freedom, 10 torques): both legs and both arms are
// tracked.  The orientation of the torso follows from the conservation of the
// angular momentum and is corrected in the next stance.

#include <Eigen/Dense>
#include "parameter.hpp"
#include "body.hpp"
#include "gait.hpp"

namespace robot {

enum class Phase { Flexion = 1, Extension = 2, Flight = 3 };

constexpr double T_stiffen = 0.03;   // time to change the stiffness from K1 to K2 [s]

struct StepContext {
    Phase  phase = Phase::Flight;
    int    side  = 1;                      // +1: leg 1 is the left leg, -1: the right leg
    double t_leg = 0.0;                    // start of the leg and torso references
    double t_arm = 0.0;                    // start of the arm references (touchdown)
    double t_ext = 0.0;                    // start of the knee extension
    double dv = 0.0, vy = 0.0, yc = 0.0;   // CoM at takeoff: speed error, lateral speed, position
    VecY   y0 = VecY::Zero(), dy0 = VecY::Zero();
    RunParam rp{};
};

struct Eval {
    VecQ ddq;
    VecU u;
    VecC lambda;                           // ground force x, y, z [N], vertical moment [N m]
    VecU rate;                             // joint velocities; power = u * rate
};

/// Roll of the landing leg: the foot goes to the side towards which the body
/// moves (or is displaced), as the thigh pitch does for the forward speed.
inline double landingRoll(const StepContext& c)
{
    return c.side*c.rp.roll_land + c.rp.k_vy*c.vy + c.rp.k_y*c.yc;
}

inline VecY virtualInput(double t, const State& q, const StepContext& c)
{
    const RunParam& p = c.rp;
    const double tl = t - c.t_leg, ta = t - c.t_arm;
    const bool fl = c.phase == Phase::Flight;
    const double dir = fl ? 1.0 : -1.0;    // arm 1: forward in stance, backward in flight
    const double T2 = fl ? p.T_trail : p.T_swing;
    auto ref = [&](int i, double s, double T, double yf) { return quintic(s, T, c.y0(i), c.dy0(i), yf); };
    Ref r[NY];
    r[YAW1]        = ref(YAW1,   tl, p.T_land, 0.0);
    r[ROLL1]       = ref(ROLL1,  tl, p.T_land, landingRoll(c));
    r[THIGH1]      = ref(THIGH1, tl, p.T_land, p.thigh_land - p.k_thigh*c.dv);
    r[KNEE1]       = ref(KNEE1,  tl, p.T_land, p.knee_land);
    r[YAW2]        = ref(YAW2,   tl, T2, 0.0);
    r[ROLL2]       = ref(ROLL2,  tl, T2, -c.side*p.roll_swing);
    r[THIGH2]      = ref(THIGH2, tl, T2, fl ? p.thigh_trail : p.thigh_swing);
    r[KNEE2]       = ref(KNEE2,  tl, T2, fl ? p.knee_trail : p.knee_swing);
    r[ARM1]        = ref(ARM1,   ta, p.T_arm,  dir*p.arm);
    r[ARM2]        = ref(ARM2,   ta, p.T_arm, -dir*p.arm);
    r[TORSO_YAW]   = ref(TORSO_YAW,   tl, p.T_torso, 0.0);
    r[TORSO_ROLL]  = ref(TORSO_ROLL,  tl, p.T_torso, 0.0);
    r[TORSO_PITCH] = ref(TORSO_PITCH, tl, p.T_torso, p.torso);
    const VecY y = outputMatrix()*q.head<NQ>(), dy = outputMatrix()*q.tail<NQ>();
    VecY v;
    for (int i = 0; i < NY; ++i)
        v(i) = r[i].ddy + Kd*(r[i].dy - dy(i)) + Kp*(r[i].y - y(i));
    return v;
}

/// Torque of the stance knee (> 0 flexes, < 0 extends the leg), as in model 8.
inline double kneeSpring(double t, const State& q, const StepContext& c)
{
    const RunParam& p = c.rp;
    double K = p.K1;
    if (c.phase == Phase::Extension)
        K += (p.K2 - p.k_spring*c.dv - p.K1)*quintic(t - c.t_ext, T_stiffen, 0, 0, 1).y;
    return -K*(q(TH1) - q(TH2) - p.knee_land) - p.D*(q(NQ+TH1) - q(NQ+TH2));
}

inline Eval evaluate(double t, const State& q, const StepContext& c)
{
    const auto& C = outputMatrix();
    const Kin kin(q, c.side);
    MatQ M;
    VecQ h;
    massMatrix(kin, M, h);
    const MatS S = torqueMatrix(kin);
    const Eigen::LLT<MatQ> llt(M);
    const VecY v = virtualInput(t, q, c);

    // ddq = F u + f
    Eigen::Matrix<double, NQ, NU> F = llt.solve(S);
    VecQ f = -llt.solve(h);

    Eval out;
    out.lambda.setZero();
    if (c.phase == Phase::Flight) {
        const Eigen::Matrix<double, NU, NU> A = C.topRows<NU>()*F;
        out.u   = A.partialPivLu().solve(v.head<NU>() - C.topRows<NU>()*f);
        out.ddq = F*out.u + f;
    } else {
        JacC J;
        VecC jq;
        contact(kin, J, jq);
        const Eigen::Matrix<double, NQ, NC> MiJ = llt.solve(J.transpose());
        const Eigen::Matrix<double, NC, NC> X = (J*MiJ).inverse();
        const Eigen::Matrix<double, NC, NU> Lu = -X*J*F;      // lambda = Lu u + l0
        const VecC l0 = -X*(J*f + jq);
        F += MiJ*Lu;
        f += MiJ*l0;
        const Eigen::Matrix<double, 9, NQ> Cs = C.bottomRows<9>();
        const Eigen::Matrix<double, 9, 9>  A  = Cs*F.rightCols<9>();
        out.u(KNEE_1) = kneeSpring(t, q, c);
        out.u.tail<9>() = A.partialPivLu().solve(v.tail<9>() - Cs*(F.col(KNEE_1)*out.u(KNEE_1) + f));
        out.ddq    = F*out.u + f;
        out.lambda = Lu*out.u + l0;
    }
    out.rate = S.transpose()*q.tail<NQ>();
    return out;
}

inline State rhs(double t, const State& q, const StepContext& c)
{
    State d;
    d.head<NQ>() = q.tail<NQ>();
    d.tail<NQ>() = evaluate(t, q, c).ddq;
    return d;
}

} // namespace robot

#pragma once
// dynamics.hpp
// Dynamics and control law.
//
//   stance:  M ddq + h = S u + J^T lambda,  J ddq + dJ dq = 0   (rolling foot)
//   flight:  M ddq + h = S u
//
// Stance: the knee of the stance leg is a virtual spring; swing leg, torso and
// arms are tracked by input-output linearization (5 outputs, 5 torques).
// Flight: both legs and both arms are tracked (6 outputs, 6 torques).  Nothing
// can control the rotation of the whole body then; the torso takes up the
// angular momentum and is brought back in the next stance.

#include <Eigen/Dense>
#include "parameter.hpp"
#include "body.hpp"
#include "jacobians.hpp"
#include "gait.hpp"

namespace robot {

enum class Phase { Flexion = 1, Extension = 2, Flight = 3 };

constexpr double T_stiffen = 0.03;   // time to change the stiffness from K1 to K2 [s]

struct StepContext {
    Phase  phase = Phase::Flight;
    double t_leg = 0.0;                    // start of the leg and torso references
    double t_arm = 0.0;                    // start of the arm references (touchdown)
    double t_ext = 0.0;                    // start of the knee extension
    double dv    = 0.0;                    // takeoff speed minus target speed
    VecY   y0 = VecY::Zero(), dy0 = VecY::Zero();
    RunParam rp{};
};

struct Eval {
    VecQ ddq;
    VecU u;
    Eigen::Vector2d lambda;                // ground reaction [horizontal, vertical]
};

inline VecY virtualInput(double t, const State& q, const StepContext& c)
{
    const RunParam& p = c.rp;
    const double tl = t - c.t_leg, ta = t - c.t_arm;
    const bool fl = c.phase == Phase::Flight;
    const double side = fl ? 1.0 : -1.0;   // arm 1: forward in stance, backward in flight
    auto ref = [&](int i, double s, double T, double yf) { return quintic(s, T, c.y0(i), c.dy0(i), yf); };
    const Ref r[NY] = {
        ref(THIGH1, tl, p.T_land, p.thigh_land - p.k_thigh*c.dv),
        ref(KNEE1,  tl, p.T_land, p.knee_land),
        fl ? ref(THIGH2, tl, p.T_trail, p.thigh_trail) : ref(THIGH2, tl, p.T_swing, p.thigh_swing),
        fl ? ref(KNEE2,  tl, p.T_trail, p.knee_trail)  : ref(KNEE2,  tl, p.T_swing, p.knee_swing),
        ref(ARM1,   ta, p.T_arm,  side*p.arm),
        ref(ARM2,   ta, p.T_arm, -side*p.arm),
        ref(TORSO,  tl, p.T_torso, p.torso) };
    const VecY y = outputMatrix()*q.head<NQ>(), dy = outputMatrix()*q.tail<NQ>();
    VecY v;
    for (int i = 0; i < NY; ++i)
        v(i) = r[i].ddy + Kd*(r[i].dy - dy(i)) + Kp*(r[i].y - y(i));
    return v;
}

/// Torque of the stance knee (> 0 flexes, < 0 extends the leg).
inline double kneeSpring(double t, const State& q, const StepContext& c)
{
    const RunParam& p = c.rp;
    double K = p.K1;
    if (c.phase == Phase::Extension)
        K += (p.K2 - p.k_spring*c.dv - p.K1)*quintic(t - c.t_ext, T_stiffen, 0, 0, 1).y;
    return -K*(q(2) - q(3) - p.knee_land) - p.D*(q(NQ+2) - q(NQ+3));
}

inline Eval evaluate(double t, const State& q, const StepContext& c)
{
    static const Eigen::Matrix<double, NQ, NU> S = makeS();
    const auto& C = outputMatrix();
    const MatQ Minv = get_M(q).llt().solve(MatQ::Identity());
    const VecQ h = get_h(q);
    const VecY v = virtualInput(t, q, c);

    Eval out;
    out.lambda.setZero();
    if (c.phase == Phase::Flight) {
        const Eigen::Matrix<double, NU, NQ> Cf = C.topRows<NU>();
        const Eigen::Matrix<double, NU, NU> A = Cf*Minv*S;
        out.u   = A.partialPivLu().solve(v.head<NU>() + Cf*(Minv*h));
        out.ddq = Minv*(S*out.u - h);
        return out;
    }
    // Constraint eliminated:  ddq = P (S u - h) - c0
    const Eigen::Matrix<double, 2, NQ> J = footJacobian(q).topRows<2>();
    const Eigen::Vector2d jq = footJdotQdot(q).head<2>();
    const Eigen::Matrix2d X  = (J*Minv*J.transpose()).inverse();
    const Eigen::Matrix<double, NQ, 2> G = Minv*J.transpose()*X;
    const MatQ P  = Minv - G*J*Minv;
    const VecQ c0 = G*jq;
    const Eigen::Matrix<double, 5, NQ> Cs = C.bottomRows<5>();
    const Eigen::Matrix<double, 5, 5>  A  = Cs*P*S.rightCols<5>();
    out.u(0) = kneeSpring(t, q, c);
    out.u.tail<5>() = A.partialPivLu().solve(v.tail<5>() - Cs*(P*(S.col(0)*out.u(0) - h) - c0));
    const VecQ f = S*out.u - h;
    out.ddq    = P*f - c0;
    out.lambda = -X*(J*Minv*f + jq);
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

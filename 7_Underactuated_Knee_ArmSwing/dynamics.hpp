#pragma once
// dynamics.hpp
// Constrained dynamics and control law.
//
//   M ddq + h = S u + J^T lambda,   J ddq + dJ dq = 0
//
// Legs: the three control phases of model 5.  Torso and arms are tracked in all
// phases, with references that run on from touchdown to touchdown.

#include <Eigen/Dense>
#include "parameter.hpp"
#include "body.hpp"
#include "jacobians.hpp"
#include "gait.hpp"

namespace robot {

enum class Phase {
    DoubleFree   = 1,   // control phase I   : both feet down, legs free
    DoubleTorque = 2,   // control phase II  : both feet down, constant leg torques
    Single       = 3    // control phase III : single support, output tracking
};

struct StepContext {
    Phase  phase = Phase::Single;
    double t_leg = 0.0, t_up = 0.0;        // start of the leg / upper-body references
    VecU   y0 = VecU::Zero(), dy0 = VecU::Zero();
    GaitParam gp{};
};

struct Eval {
    VecQ ddq;
    VecU u;
    Eigen::Vector4d lambda;   // [front x, front y, rear x, rear y] ground reaction
};

inline VecU virtualInput(double t, const State& q, const StepContext& c)
{
    const GaitParam& p = c.gp;
    const double tl = t - c.t_leg, tu = t - c.t_up;
    Ref r[NU] = {
        quintic(tl, p.T_stance, c.y0(0), c.dy0(0),  p.knee_stance),
        quintic(tl, p.T_hip,    c.y0(1), c.dy0(1),  p.hip),
        quintic(tl, p.T_swing,  c.y0(2), c.dy0(2), -p.knee_land),
        quintic(tu, p.T_arm,    c.y0(3), c.dy0(3),  p.torso),
        quintic(tu, p.T_arm,    c.y0(4), c.dy0(4), -p.arm),    // stance side: forward
        quintic(tu, p.T_arm,    c.y0(5), c.dy0(5),  p.arm) };  // swing side: backward
    const Ref b = bump(tl, p.T_swing, -p.knee_lift);
    r[2].y += b.y; r[2].dy += b.dy; r[2].ddy += b.ddy;

    const VecU y = outputMatrix()*q.head<NQ>(), dy = outputMatrix()*q.tail<NQ>();
    VecU v;
    for (int i = 0; i < NU; ++i)
        v(i) = r[i].ddy + Kd*(r[i].dy - dy(i)) + Kp*(r[i].y - y(i));
    return v;
}

inline Eval evaluate(double t, const State& q, const StepContext& c)
{
    static const Eigen::Matrix<double, NQ, NU> S = makeS();
    const auto& C = outputMatrix();
    const MatQ Minv = get_M(q).llt().solve(MatQ::Identity());
    const VecQ h  = get_h(q);
    const Jac4 J4 = footJacobian(q);
    const Eigen::Vector4d jq4 = footJdotQdot(q);
    const VecU v = virtualInput(t, q, c);

    Eval out;
    out.lambda.setZero();

    // With the constraint eliminated:  ddq = P*(S u - h) - c0
    auto reduce = [&](const auto& J, const auto& jq, MatQ& P, VecQ& c0) {
        const auto Xinv = (J*Minv*J.transpose()).inverse().eval();
        const auto G    = (Minv*J.transpose()*Xinv).eval();
        P  = Minv - G*J*Minv;
        c0 = G*jq;
        return Xinv;
    };
    MatQ P;
    VecQ c0;

    if (c.phase == Phase::Single) {
        const Eigen::Matrix<double, 2, NQ> J = J4.topRows<2>();
        const Eigen::Vector2d jq = jq4.head<2>();
        const Eigen::Matrix2d Xinv = reduce(J, jq, P, c0);
        const Eigen::Matrix<double, NU, NU> A = C*P*S;
        out.u = A.partialPivLu().solve(v + C*(P*h + c0));
        const VecQ f = S*out.u - h;
        out.ddq = P*f - c0;
        out.lambda.head<2>() = -Xinv*(J*Minv*f + jq);
    } else {
        // Leg torques as in model 5; torso and arms by output tracking.  The
        // inter-thigh torque passes through both hips without loading the torso,
        // and the torso torque is shared equally by the two hips.
        const Eigen::Matrix4d Xinv = reduce(J4, jq4, P, c0);
        VecU u0 = VecU::Zero();
        if (c.phase == Phase::DoubleTorque)
            u0 << c.gp.u1, c.gp.u2, c.gp.u2, c.gp.u3, 0, 0;
        Eigen::Matrix<double, NU, 3> B = Eigen::Matrix<double, NU, 3>::Zero();
        B(1,0) = -0.5; B(2,0) = 0.5; B(4,1) = -1; B(5,2) = -1;
        const Eigen::Matrix<double, 3, NQ> Cu = C.bottomRows<3>();
        const Eigen::Matrix3d A = Cu*P*S*B;
        const Eigen::Vector3d w = A.partialPivLu().solve(
            v.tail<3>() - Cu*(P*(S*u0 - h) - c0));
        out.u = u0 + B*w;
        const VecQ f = S*out.u - h;
        out.ddq = P*f - c0;
        out.lambda = -Xinv*(J4*Minv*f + jq4);
    }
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

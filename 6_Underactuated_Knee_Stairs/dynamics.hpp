#pragma once
// dynamics.hpp
// Constrained dynamics and the control law of each phase.
//
//   M ddq + h = S u + J^T lambda,   J ddq + dJ dq = 0
//
// Double support uses J1 (4x6, both feet rolling), single support J2 (2x6).

#include <type_traits>
#include <Eigen/Dense>
#include "parameter.hpp"
#include "get_M.hpp"
#include "get_h.hpp"
#include "jacobians.hpp"
#include "gait.hpp"

namespace robot {

enum class Phase {
    DoubleFree   = 1,   // control phase I   : both feet down, joints free
    DoubleTorque = 2,   // control phase II  : both feet down, constant joint torques
    Single       = 3    // control phase III : single support, output tracking
};

/// Everything the control law needs to know about the current step.
struct StepContext {
    Phase     phase   = Phase::Single;
    double    t_phase = 0.0;                          // start time of the phase
    Eigen::Vector3d y0  = Eigen::Vector3d::Zero();    // outputs at that time
    Eigen::Vector3d dy0 = Eigen::Vector3d::Zero();
    GaitParam gp{};
    StepPlan  plan{};
};

struct Eval {
    Vec6 ddq;
    Eigen::Vector3d u;
    Eigen::Vector4d lambda;   // [front x, front y, rear x, rear y] ground reaction
};

inline Eigen::Vector3d virtualInput(double t, const State& q, const StepContext& c)
{
    const double tp = t - c.t_phase;
    const GaitParam& p = c.gp;
    Ref r[3] = { quintic(tp, p.T_stance, c.y0(0), c.dy0(0), c.plan.yd(0)),
                 quintic(tp, p.T_hip,    c.y0(1), c.dy0(1), c.plan.yd(1)),
                 quintic(tp, p.T_swing,  c.y0(2), c.dy0(2), c.plan.yd(2)) };
    const Ref b = bump(tp, p.T_swing, -p.knee_lift);
    r[2].y += b.y; r[2].dy += b.dy; r[2].ddy += b.ddy;

    const Eigen::Vector3d y = output(q), dy = outputRate(q);
    Eigen::Vector3d v;
    for (int i = 0; i < 3; ++i)
        v(i) = r[i].ddy + Kd*(r[i].dy - dy(i)) + Kp*(r[i].y - y(i));
    return v;
}

inline Eval evaluate(double t, const State& q, const StepContext& c)
{
    const Eigen::Matrix<double,6,6> Minv = get_M(q).inverse();
    const Vec6 h  = get_h(q);
    const Vec6 dq = q.segment<6>(6);
    const Eigen::Matrix<double,6,3> S = makeS();

    Eval out;
    out.lambda.setZero();
    out.u.setZero();

    // With the constraint eliminated:  ddq = P*(S u - h) - c0
    auto solve = [&](const auto& J, const auto& dJ) {
        constexpr int nc = std::decay_t<decltype(J)>::RowsAtCompileTime;
        const Eigen::Matrix<double,nc,nc> Xinv = (J*Minv*J.transpose()).inverse();
        const Eigen::Matrix<double,6,nc>  G    = Minv*J.transpose()*Xinv;
        const Eigen::Matrix<double,6,6>   P    = Minv - G*J*Minv;
        const Vec6 c0 = G*(dJ*dq);

        if (c.phase == Phase::Single) {
            const Eigen::Matrix3d A = S.transpose()*P*S;
            const Eigen::Vector3d B = S.transpose()*(P*h + c0);
            out.u = A.inverse()*(virtualInput(t, q, c) + B);
        } else if (c.phase == Phase::DoubleTorque) {
            out.u = Eigen::Vector3d(c.gp.u1, c.gp.u2, c.gp.u3);
        }
        const Vec6 f = S*out.u - h;
        out.ddq = P*f - c0;
        const Eigen::Matrix<double,nc,1> lam = -Xinv*(J*Minv*f + dJ*dq);
        out.lambda.head(nc) = lam;
    };

    if (c.phase == Phase::Single) solve(J2(q), dJ2(q));
    else                          solve(J1(q), dJ1(q));
    return out;
}

inline State rhs(double t, const State& q, const StepContext& c)
{
    State d;
    d.head<6>() = q.segment<6>(6);
    d.tail<6>() = evaluate(t, q, c).ddq;
    return d;
}

/// Total mechanical energy (kinetic + gravitational).
inline double energy(const State& q)
{
    const Vec6 dq = q.segment<6>(6);
    const double V = g*( (2*(m1+m2)+mh)*q(1)
                       + (a1*m1 + L1*(m1+2*m2+mh))*std::cos(q(2))
                       + (a2*m2 + L2*(m1+m2+mh))  *std::cos(q(3))
                       - (L2*m1 + b2*m2)          *std::cos(q(4))
                       - b1*m1                    *std::cos(q(5)) );
    return 0.5*dq.dot(get_M(q)*dq) + V;
}

} // namespace robot

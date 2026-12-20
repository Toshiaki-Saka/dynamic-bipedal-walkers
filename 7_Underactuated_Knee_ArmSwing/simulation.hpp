#pragma once
// simulation.hpp
// Hybrid simulation on level ground: Dormand-Prince RK45 inside each phase,
// bisection on the events between phases, impact map at touchdown.

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <string>
#include <vector>
#include "parameter.hpp"
#include "body.hpp"
#include "gait.hpp"
#include "dynamics.hpp"
#include "change.hpp"

namespace robot {

struct StepInfo {
    int    index = 0;
    double t_touchdown = 0, period = 0;
    double length = 0;                    // hip travel in this step [m]
    double speed = 0;                     // mean speed, length / period [m/s]
    double t_double = 0;                  // double-support time [s]
    double min_clearance = 0;             // swing foot, middle part of the swing [m]
    double mu = 0;                        // required friction |Fx/Fy|
    double min_normal = 0;                // smallest normal force [N]
    double max_torque = 0;                // [N m]
    double work_leg = 0, work_arm = 0;    // integral of |joint power| [J]
    double cot = 0;                       // (work_leg + work_arm) / (m g length)
    double com_range = 0;                 // vertical excursion of the CoM [m]
    double yaw_peak = 0, yaw_rms = 0;     // vertical-axis moment, single support [N m]
    double mu_twist = 0;                  // friction coefficient needed against twisting
    double twist = 0;                     // turn of the body caused by twisting slip [rad]
    double impact_loss = 0;               // energy lost at the touchdown [J]
    double impulse_front = 0, impulse_rear = 0;
};

struct Sample {
    double t; State q; Eigen::Vector4d lambda; VecU u;
    int phase, step; double clearance, energy, com, yaw, twist;
};

struct SimResult {
    bool ok = false;
    std::string message;
    std::vector<StepInfo> steps;
    double t_end = 0;
};

// Upper bound of the step size [s].  The integrator alone would allow more; the
// bound keeps the sampled quantities (work, clearance, peaks) accurate.
#ifndef ARM_MAX_STEP
#define ARM_MAX_STEP 0.002
#endif
constexpr double max_step = ARM_MAX_STEP;

/// Limits that end the simulation as a failure.
struct Limits { double trip_tol = 1e-4, knee_tol = 0.0; };

struct Floor { double mu = 0.6; };            // friction coefficient of the floor

using Logger = std::function<void(const Sample&)>;

/// Initial state: the standing posture of model 5 (stance leg upright, swing
/// leg 0.8 rad ahead, at rest), with the arms where a step begins.
inline State makeQ0(const GaitParam& gp)
{
    State q = State::Zero();
    q(4) = q(5) = -0.8;
    q(6) = gp.torso;
    q(7) = gp.torso + gp.arm;
    q(8) = gp.torso - gp.arm;
    return q;
}

/// One Dormand-Prince trial step.  Returns the RMS error norm.
inline double dopriStep(double t, double h, const State& q, const State& k1,
                        const StepContext& c, State& qn, State& k7)
{
    const State k2 = rhs(t + h/5,    q + h*(k1/5), c);
    const State k3 = rhs(t + 3*h/10, q + h*(3.0/40*k1 + 9.0/40*k2), c);
    const State k4 = rhs(t + 4*h/5,  q + h*(44.0/45*k1 - 56.0/15*k2 + 32.0/9*k3), c);
    const State k5 = rhs(t + 8*h/9,  q + h*(19372.0/6561*k1 - 25360.0/2187*k2
                                          + 64448.0/6561*k3 - 212.0/729*k4), c);
    const State k6 = rhs(t + h,      q + h*(9017.0/3168*k1 - 355.0/33*k2 + 46732.0/5247*k3
                                          + 49.0/176*k4 - 5103.0/18656*k5), c);
    qn = q + h*(35.0/384*k1 + 500.0/1113*k3 + 125.0/192*k4 - 2187.0/6784*k5 + 11.0/84*k6);
    k7 = rhs(t + h, qn, c);
    const State e = h*(71.0/57600*k1 - 71.0/16695*k3 + 71.0/1920*k4
                     - 17253.0/339200*k5 + 22.0/525*k6 - 1.0/40*k7);
    constexpr double rtol = 1e-6, atol = 1e-9;
    double s = 0;
    for (int i = 0; i < STATE_DIM; ++i) {
        const double sc = atol + rtol*std::max(std::abs(q(i)), std::abs(qn(i)));
        s += (e(i)/sc)*(e(i)/sc);
    }
    return std::sqrt(s/STATE_DIM);
}

inline SimResult simulate(const GaitParam& gp, int n_steps,
                          const Floor& floor = {}, const Logger& log = {},
                          const Limits& lim = {})
{
    static const Eigen::Matrix<double, NQ, NU> S = makeS();
    constexpr double inf = std::numeric_limits<double>::infinity();

    SimResult res;
    State  q = makeQ0(gp);
    double t = 0.0;
    auto fail = [&](int step, const std::string& m) {
        res.message = "step " + std::to_string(step) + ": " + m;
        res.t_end = t;
        return res;
    };

    StepContext c;
    c.gp = gp;
    bool double_support = false;              // model 5 starts in single support
    double x_prev = pose(q).hip.x();
    const double t_settle = std::max({gp.T_stance, gp.T_hip, gp.T_swing});

    for (int i = 1; i <= n_steps; ++i) {
        StepInfo info;
        info.index = i;
        const double t0 = t;
        info.min_clearance = info.min_normal = inf;
        double com_lo = inf, com_hi = -inf, yaw2 = 0, t_single = 0;
        double twist_rate = 0;

        // start_upper: restart the references of torso and arms (touchdown only)
        auto enter = [&](Phase p, bool start_upper) {
            const VecU y  = outputMatrix()*q.head<NQ>();
            const VecU dy = outputMatrix()*q.tail<NQ>();
            c.phase = p;
            c.t_leg = t;
            c.y0.head<3>()  = y.head<3>();
            c.dy0.head<3>() = dy.head<3>();
            if (start_upper) {
                c.t_up = t;
                c.y0.tail<3>()  = y.tail<3>();
                c.dy0.tail<3>() = dy.tail<3>();
            }
        };
        // T1 = 0 skips control phase I, T2 = T1 skips control phase II.
        if      (double_support && gp.T1 > 0)      enter(Phase::DoubleFree, true);
        else if (double_support && gp.T2 > gp.T1)  enter(Phase::DoubleTorque, true);
        else                                       enter(Phase::Single, true);

        bool touchdown = false;
        double h = 1e-3;
        State k1 = rhs(t, q, c);

        // Adds one accepted step (ta,qa) -> (tb,qb) to the time integrals.  Both
        // ends are evaluated in the current phase, so call it before enter().
        auto accumulate = [&](double ta, const State& qa, double tb, const State& qb) {
            const Eval e[2] = { evaluate(ta, qa, c), evaluate(tb, qb, c) };
            const State* s[2] = { &qa, &qb };
            const double dt = tb - ta;
            double yaw[2] = {}, M_max = 0;
            for (int k = 0; k < 2; ++k) {
                const VecU pw = e[k].u.cwiseProduct(S.transpose()*s[k]->tail<NQ>()).cwiseAbs();
                info.work_leg += 0.5*dt*pw.head<4>().sum();
                info.work_arm += 0.5*dt*pw.tail<2>().sum();
                if (c.phase != Phase::Single) continue;
                yaw[k] = yawMoment(*s[k], e[k].ddq);
                yaw2  += 0.5*dt*yaw[k]*yaw[k];
                M_max += 0.5*floor.mu*e[k].lambda(1)*twist_arm;
            }
            if (c.phase != Phase::Single) return;
            t_single += dt;
            // Twisting slip of the stance foot (Coulomb friction).  The body turns
            // as one piece; the small turn is not fed back to the planar motion.
            // Touchdown and double support are taken as slip-free.
            const double M = 0.5*(yaw[0] + yaw[1]);
            if (twist_rate == 0.0 && std::abs(M) <= M_max) return;
            const double along = twist_rate != 0.0 ? twist_rate : -M;   // slip direction
            double w = twist_rate + dt*(-std::copysign(M_max, along) - M)/yawInertia(qa);
            if (w*along <= 0.0) w = 0.0;                                // sticks again
            info.twist += 0.5*dt*(twist_rate + w);
            twist_rate = w;
        };

        while (!touchdown) {
            // --- monitor the accepted state -----------------------------------
            const Eval e = evaluate(t, q, c);
            const Pose p = pose(q);
            const double clr  = footClearance(p.c2, q(5));
            const bool single = c.phase == Phase::Single;
            const double yaw  = single ? yawMoment(q, e.ddq) : 0.0;
            const double com  = comHeight(q);
            if (log) log({ t, q, e.lambda, e.u, static_cast<int>(c.phase), i,
                           clr, energy(q), com, yaw, info.twist });
            if (single)
                info.mu_twist = std::max(info.mu_twist,
                                         std::abs(yaw)/(std::max(e.lambda(1), 1.0)*twist_arm));
            info.yaw_peak = std::max(info.yaw_peak, std::abs(yaw));
            com_lo = std::min(com_lo, com);
            com_hi = std::max(com_hi, com);

            for (int f = 0; f < (single ? 1 : 2); ++f) {
                info.min_normal = std::min(info.min_normal, e.lambda(2*f+1));
                // A foot about to lift off carries no load; its ratio is meaningless.
                if (e.lambda(2*f+1) > 5.0)
                    info.mu = std::max(info.mu, std::abs(e.lambda(2*f)/e.lambda(2*f+1)));
            }
            info.max_torque = std::max(info.max_torque, e.u.cwiseAbs().maxCoeff());

            if (e.lambda(1) < 0)       return fail(i, "stance foot leaves the ground");
            if (p.hip.y() < 0.6)       return fail(i, "fall (hip too low)");
            if (t - t0 > 2.0)          return fail(i, "fall (no touchdown within 2 s)");
            if (std::abs(q(2)) > foot_half_angle + 1e-6)
                return fail(i, "stance foot rolls over its edge");
            const double k_st = q(2) - q(3), k_sw = q(5) - q(4);
            if (std::max(k_st, k_sw) > knee_flex_max + lim.knee_tol ||
                std::min(k_st, k_sw) < knee_flex_min - lim.knee_tol)
                return fail(i, "knee exceeds its range of motion");
            if (single && clr < -lim.trip_tol)
                return fail(i, "swing foot trips");
            const double tl = t - c.t_leg;
            if (single && tl > 0.25*t_settle && tl < 0.75*t_settle)
                info.min_clearance = std::min(info.min_clearance, clr);

            // --- trial step ----------------------------------------------------
            double t_limit = inf;
            if (c.phase == Phase::DoubleFree)   t_limit = t0 + gp.T1;
            if (c.phase == Phase::DoubleTorque) t_limit = t0 + gp.T2;
            // Do not step across the time from which touchdown is detected.
            if (single && tl < t_settle - 1e-9) t_limit = c.t_leg + t_settle;
            h = std::min({h, max_step, t_limit - t});

            State qn, k7;
            const double err = dopriStep(t, h, q, k1, c, qn, k7);
            if (!std::isfinite(err)) return fail(i, "numerical divergence");
            if (err > 1.0) {
                h *= std::max(0.2, 0.9*std::pow(err, -0.2));
                if (h < 1e-12) return fail(i, "step size too small");
                continue;
            }

            // --- events --------------------------------------------------------
            // Positive before the event, negative after it.
            auto event = [&](double ts, const State& s) {
                if (single) return pose(s).c2.y() - R;    // touchdown
                return evaluate(ts, s, c).lambda(3);      // rear foot lifts off
            };
            const bool armed = !single || tl >= t_settle - 1e-9;
            if (armed && event(t + h, qn) < 0.0 && (!single || event(t, q) > 0.0)) {
                double lo = 0.0, hi = h;
                for (int it = 0; it < 50 && hi - lo > 1e-12; ++it) {
                    const double mid = 0.5*(lo + hi);
                    State qm, km;
                    dopriStep(t, mid, q, k1, c, qm, km);
                    (event(t + mid, qm) < 0.0 ? hi : lo) = mid;
                }
                dopriStep(t, hi, q, k1, c, qn, k7);
                accumulate(t, q, t + hi, qn);
                t += hi;
                q  = qn;
                if (single) {
                    touchdown = true;
                } else {
                    info.t_double = t - t0;
                    enter(Phase::Single, false);
                    k1 = rhs(t, q, c);
                    h  = 1e-3;
                }
                continue;
            }

            accumulate(t, q, t + h, qn);
            t += h;
            q  = qn;
            k1 = k7;
            h *= std::clamp(0.9*std::pow(std::max(err, 1e-10), -0.2), 0.2, 5.0);

            if (!single && t >= t_limit - 1e-12) {
                if (c.phase == Phase::DoubleFree && gp.T2 > gp.T1) {
                    enter(Phase::DoubleTorque, false);
                } else {
                    info.t_double = t - t0;
                    enter(Phase::Single, false);
                }
                k1 = rhs(t, q, c);
                h  = 1e-3;
            }
        }

        // --- touchdown ----------------------------------------------------------
        if (std::abs(q(5)) > foot_half_angle) return fail(i, "foot lands on its edge");
        const double E0 = energy(q), x_hip = pose(q).hip.x();
        const Impact im = impact(q);
        if (im.impulse_front <= 0) return fail(i, "no impulse at the landing foot");
        q = im.q;
        double_support = im.double_support;

        info.impact_loss   = E0 - energy(q);
        info.impulse_front = im.impulse_front;
        info.impulse_rear  = im.impulse_rear;
        info.t_touchdown   = t;
        info.period        = t - t0;
        info.length        = x_hip - x_prev;
        info.speed         = info.length/info.period;
        info.cot           = (info.work_leg + info.work_arm)/(m_total*g*info.length);
        info.com_range     = com_hi - com_lo;
        info.yaw_rms       = t_single > 0 ? std::sqrt(yaw2/t_single) : 0.0;
        x_prev = x_hip;
        res.steps.push_back(info);
    }
    res.ok = true;
    res.t_end = t;
    res.message = "completed";
    return res;
}

} // namespace robot

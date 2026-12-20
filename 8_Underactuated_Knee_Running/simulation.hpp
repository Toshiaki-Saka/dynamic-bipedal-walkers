#pragma once
// simulation.hpp
// Hybrid simulation of running on level ground.
//
//   touchdown -> flexion -> extension -> takeoff -> flight -> touchdown
//
// Dormand-Prince RK45 inside each phase, bisection on the events between them.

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

/// One step: from a touchdown to the next one (stance and the following flight).
struct StepInfo {
    int    index = 0;
    double t_touchdown = 0;               // start of the step [s]
    double period = 0, length = 0;        // [s], CoM travel [m]
    double speed = 0;                     // length / period [m/s]
    double t_stance = 0, t_flight = 0;    // [s]
    double peak_force = 0;                // largest vertical force / weight
    double mu = 0;                        // required friction |Fx/Fy| (Fy > 10 % of the weight)
    double knee_max = 0;                  // largest flexion of the stance knee [rad]
    double max_torque = 0, max_power = 0; // largest joint torque [N m], joint power [W]
    double work_leg = 0, work_arm = 0;    // integral of |joint power| [J]
    double cot = 0;                       // (work_leg + work_arm) / (m g length)
    double com_range = 0;                 // vertical excursion of the CoM [m]
    double foot_rise = 0;                 // highest clearance of the landing foot in flight [m]
    double min_clearance = 0;             // swing foot in stance [m]
    double yaw_peak = 0, yaw_rms = 0;     // vertical-axis moment in stance [N m]
    double mu_twist = 0;                  // friction coefficient needed against twisting
    double impact_loss = 0;               // energy lost at the touchdown [J]
};

struct Sample {
    double t; State q; Eigen::Vector2d lambda; VecU u;
    int phase, step, side;                // side: which body side leg 1 is on
    double clear1, clear2, energy, yaw;
    Eigen::Vector2d com, vcom;
};

struct SimResult {
    bool ok = false;
    std::string message;
    std::vector<StepInfo> steps;
    double t_end = 0;
};

/// Limits that end the simulation as a failure.
struct Limits { double trip_tol = 1e-4, knee_tol = 0.0; };

using Logger = std::function<void(const Sample&)>;

// Upper bound of the step size [s]; keeps work, clearances and peaks accurate.
#ifndef RUN_MAX_STEP
#define RUN_MAX_STEP 0.001
#endif
constexpr double max_step = RUN_MAX_STEP;

/// Horizontal position of the centre of mass.
inline double comX(const State& q)
{
    double x = q(0);
    for (int k = 0; k < NA; ++k) x += body().s(k)/body().mass*std::sin(q(2+k));
    return x;
}

/// Initial state: top of a flight phase, every link at its landing posture and
/// moving forward at speed v0; the landing foot is h0 above the floor.
inline State makeQ0(const RunParam& p, double v0, double h0)
{
    State q = State::Zero();
    q(3) = p.thigh_land - p.k_thigh*(v0 - p.speed);
    q(2) = q(3) + p.knee_land;
    q(4) = p.thigh_trail;
    q(5) = q(4) + p.knee_trail;
    q(6) = p.torso;
    q(7) = p.torso + p.arm;
    q(8) = p.torso - p.arm;
    q(1) = h0 - footClearance(pose(q).c1, q(2));
    q(NQ) = v0;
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

inline SimResult simulate(const RunParam& rp, int n_steps, double v0, double h0,
                          const Logger& log = {}, const Limits& lim = {})
{
    static const Eigen::Matrix<double, NQ, NU> S = makeS();
    constexpr double inf = std::numeric_limits<double>::infinity();
    const double weight = m_total*g;

    SimResult res;
    State  q = makeQ0(rp, v0, h0);
    double t = 0.0;
    int    side = 1;
    auto fail = [&](int step, const std::string& m) {
        res.message = "step " + std::to_string(step) + ": " + m;
        res.t_end = t;
        return res;
    };

    StepContext c;
    c.rp = rp;
    c.dv = v0 - rp.speed;
    auto enter = [&](Phase p) {
        const VecY y = outputMatrix()*q.head<NQ>(), dy = outputMatrix()*q.tail<NQ>();
        if (p == Phase::Extension) {
            c.t_ext = t;                  // all references continue
        } else {
            c.t_leg = t;
            for (int i : { THIGH1, KNEE1, THIGH2, KNEE2, TORSO }) { c.y0(i) = y(i); c.dy0(i) = dy(i); }
            if (p == Phase::Flexion) {    // the arms start a new swing
                c.t_arm = t;
                for (int i : { ARM1, ARM2 }) { c.y0(i) = y(i); c.dy0(i) = dy(i); }
            }
        }
        c.phase = p;
    };
    enter(Phase::Flight);
    for (int i : { ARM1, ARM2 }) c.y0(i) = (i == ARM1 ? 1 : -1)*rp.arm;

    // Step 0 is the initial fall to the first touchdown.
    StepInfo info;
    double loss = 0, t0 = 0, x0 = comX(q), t_off = 0;
    double com_lo = inf, com_hi = -inf, yaw2 = 0;
    info.min_clearance = inf;

    for (int i = 0; i <= n_steps; ) {
        double h = 1e-4;
        State k1 = rhs(t, q, c);
        const double t_phase = t;
        bool done = false;
        while (!done) {
            const bool flight = c.phase == Phase::Flight;
            // --- monitor the accepted state -----------------------------------
            const Eval e = evaluate(t, q, c);
            const Pose p = pose(q);
            const double c1 = footClearance(p.c1, q(2)), c2 = footClearance(p.c2, q(5));
            const double com = comHeight(q), yaw = flight ? 0.0 : yawMoment(q, e.ddq);
            if (log) log({ t, q, e.lambda, e.u, static_cast<int>(c.phase), i, side,
                           c1, c2, energy(q), yaw, { comX(q), com }, comVelocity(q) });
            com_lo = std::min(com_lo, com);
            com_hi = std::max(com_hi, com);
            const double k_1 = q(2) - q(3), k_2 = q(5) - q(4);
            info.max_torque = std::max(info.max_torque, e.u.cwiseAbs().maxCoeff());
            info.max_power  = std::max(info.max_power,
                e.u.cwiseProduct(S.transpose()*q.tail<NQ>()).cwiseAbs().maxCoeff());
            if (flight) {
                info.foot_rise = std::max(info.foot_rise, c1);
            } else {
                info.min_clearance = std::min(info.min_clearance, c2);
                info.knee_max   = std::max(info.knee_max, k_1);
                info.peak_force = std::max(info.peak_force, e.lambda(1)/weight);
                info.yaw_peak   = std::max(info.yaw_peak, std::abs(yaw));
                if (e.lambda(1) > 0.1*weight) {
                    info.mu = std::max(info.mu, std::abs(e.lambda(0)/e.lambda(1)));
                    info.mu_twist = std::max(info.mu_twist, std::abs(yaw)/(e.lambda(1)*twist_arm));
                }
            }

            if (p.hip.y() < 0.5)      return fail(i, "fall (hip too low)");
            if (std::abs(q(6)) > 1.2) return fail(i, "fall (torso)");
            if (t - t_phase > 1.0)    return fail(i, "phase does not end");
            if (!flight && std::abs(q(2)) > foot_half_angle + 1e-6)
                return fail(i, "stance foot rolls over its edge");
            if (std::max(k_1, k_2) > knee_flex_max + lim.knee_tol ||
                std::min(k_1, k_2) < knee_flex_min - lim.knee_tol)
                return fail(i, "knee exceeds its range of motion");
            if (c2 < -lim.trip_tol)
                return fail(i, flight ? "trailing foot hits the ground" : "swing foot trips");

            // --- trial step ----------------------------------------------------
            h = std::min(h, max_step);
            State qn, k7;
            const double err = dopriStep(t, h, q, k1, c, qn, k7);
            if (!std::isfinite(err)) return fail(i, "numerical divergence");
            if (err > 1.0) {
                h *= std::max(0.2, 0.9*std::pow(err, -0.2));
                if (h < 1e-12) return fail(i, "step size too small");
                continue;
            }

            // --- events: the phase ends when the function becomes negative ------
            auto event = [&](double ts, const State& s) {
                if (flight) return footClearance(pose(s).c1, s(2));
                const double load = evaluate(ts, s, c).lambda(1);
                if (c.phase == Phase::Extension) return load;
                return std::min(load, s(NQ+2) - s(NQ+3));    // knee still flexing
            };
            if (event(t + h, qn) < 0.0) {
                double lo = 0.0, hi = h;
                for (int it = 0; it < 50 && hi - lo > 1e-12; ++it) {
                    const double mid = 0.5*(lo + hi);
                    State qm, km;
                    dopriStep(t, mid, q, k1, c, qm, km);
                    (event(t + mid, qm) < 0.0 ? hi : lo) = mid;
                }
                h = hi;
                dopriStep(t, h, q, k1, c, qn, k7);
                done = true;
            }

            // --- time integrals over the accepted step (trapezoidal rule) -------
            const State* s[2] = { &q, &qn };
            const Eval  eb = evaluate(t + h, qn, c);
            const Eval* es[2] = { &e, &eb };
            for (int k = 0; k < 2; ++k) {
                const VecU pw = es[k]->u.cwiseProduct(S.transpose()*s[k]->tail<NQ>()).cwiseAbs();
                info.work_leg += 0.5*h*pw.head<4>().sum();
                info.work_arm += 0.5*h*pw.tail<2>().sum();
                if (!flight) yaw2 += 0.5*h*std::pow(yawMoment(*s[k], es[k]->ddq), 2);
            }
            t += h;
            q  = qn;
            k1 = k7;
            h *= std::clamp(0.9*std::pow(std::max(err, 1e-10), -0.2), 0.2, 5.0);
        }

        // --- end of the phase --------------------------------------------------
        if (c.phase == Phase::Flight) {                                // touchdown
            if (std::abs(q(2)) > foot_half_angle) return fail(i, "foot lands on its edge");
            const double E0 = energy(q);
            const Impact im = impact(q);
            if (im.impulse(1) <= 0) return fail(i, "no impulse at the landing foot");
            q = im.q;
            if (i > 0) {
                info.index       = i;
                info.t_touchdown = t0;
                info.period      = t - t0;
                info.length      = comX(q) - x0;
                info.speed       = info.length/info.period;
                info.t_stance    = t_off - t0;
                info.t_flight    = t - t_off;
                info.cot         = (info.work_leg + info.work_arm)/(weight*info.length);
                info.com_range   = com_hi - com_lo;
                info.yaw_rms     = std::sqrt(yaw2/info.t_stance);
                info.impact_loss = loss;                   // at the start of this step
                res.steps.push_back(info);
            }
            loss = E0 - energy(q);
            info = StepInfo{};
            info.min_clearance = inf;
            com_lo = inf; com_hi = -inf; yaw2 = 0;
            t0 = t;
            x0 = comX(q);
            ++i;
            enter(q(NQ+2) > q(NQ+3) ? Phase::Flexion : Phase::Extension);
            if (c.phase == Phase::Extension) return fail(i, "knee does not flex at touchdown");
        } else if (c.phase == Phase::Flexion && evaluate(t, q, c).lambda(1) > 1e-3*weight) {
            enter(Phase::Extension);                                   // deepest flexion
        } else {                                                       // takeoff
            if (c.phase == Phase::Flexion) return fail(i, "foot bounces off the ground");
            t_off = t;
            q = exchange(q);
            side = 1 - side;
            std::swap(c.y0(ARM1), c.y0(ARM2));
            std::swap(c.dy0(ARM1), c.dy0(ARM2));
            c.dv = comVelocity(q)(0) - rp.speed;
            enter(Phase::Flight);
        }
    }
    res.ok = true;
    res.t_end = t;
    res.message = "completed";
    return res;
}

} // namespace robot

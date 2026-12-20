#pragma once
// simulation.hpp
// Hybrid simulation: Dormand-Prince RK45 inside each phase, bisection on the
// events between phases, impact map at touchdown.

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <string>
#include <vector>
#include "parameter.hpp"
#include "terrain.hpp"
#include "gait.hpp"
#include "dynamics.hpp"
#include "change_stairs.hpp"

namespace robot {

struct Scenario {
    Stairs    stairs;             // x0 is set by simulate()
    int       n_approach = 3;     // touchdowns on the floor before the stairs
    int       n_exit     = 3;     // touchdowns on the top after the last riser
    double    stride     = 0.60;  // distance between footholds on flat ground [m]
    double    foothold   = 0.10;  // foothold position behind the edge of a tread [m]
    // A step is classified by the height gained now and in the previous step,
    // because the latter decides the posture it starts from.
    GaitParam flat{};             // level -> level
    GaitParam enter{};            // level -> up   (first riser)
    GaitParam climb{};            // up    -> up   (on the stairs)
    GaitParam leave{};            // up    -> level (reaching the top)
    double    trip_tol   = 1e-4;  // swing-leg penetration regarded as a trip [m]
    double    knee_tol   = 0.0;   // tolerated excess over the knee range [rad]
};

struct StepInfo {
    int    index = 0;
    double t_touchdown = 0, period = 0;
    double x_land = 0, h_land = 0;        // actual contact point, tread height
    double rise = 0;                      // height gained in this step
    double speed = 0;                     // hip forward speed after the impact
    double t_double = 0;                  // double-support time before this swing
    double min_clearance = 0;             // swing leg vs terrain, mid-swing
    double mu = 0;                        // required friction |Fx/Fy|
    double min_normal = 0;                // smallest normal force
    double max_torque = 0;
    double impulse_front = 0, impulse_rear = 0;
    double E_before = 0, E_after = 0;     // mechanical energy around the impact
};

struct Sample {
    double t; State q; Eigen::Vector4d lambda; Eigen::Vector3d u;
    int phase, step; double h_stance, clearance, energy;
};

struct SimResult {
    bool ok = false;
    std::string message;
    Stairs stairs;
    std::vector<StepInfo> steps;
    double t_end = 0;
};

using Logger = std::function<void(const Sample&)>;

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

inline SimResult simulate(const Scenario& sc, const Logger& log = {})
{
    SimResult res;
    State  q = makeQ0();
    double t = 0.0;
    double h_stance = 0.0;                    // height of the tread under the stance foot

    // The first foothold on the stairs is `foothold` behind the first riser.
    Stairs& st = res.stairs;
    st    = sc.stairs;
    st.x0 = sc.stride*(sc.n_approach + 1) - sc.foothold;
    const int n_steps = sc.n_approach + st.n + sc.n_exit;
    auto footholdX = [&](int i) {             // i = 0 : first touchdown
        const int k = i - sc.n_approach;      // >= 0 : tread number
        if (k < 0 || st.n == 0) return sc.stride*(i + 1);
        const int kt = std::min(k, st.n - 1);
        return st.riser(kt) + sc.foothold + sc.stride*(k - kt);
    };
    auto fail = [&](const std::string& m) { res.message = m; res.t_end = t; return res; };

    StepContext c;
    bool double_support = false;              // model 5 starts in single support

    for (int i = 0; i < n_steps; ++i) {
        StepInfo info;
        info.index = i + 1;
        const double x_land = footholdX(i);
        const double h_land = st.height(x_land);
        info.rise = h_land - h_stance;
        const bool up      = info.rise > 1e-9;
        const bool up_prev = i > 0 && res.steps.back().rise > 1e-9;
        c.gp   = up ? (up_prev ? sc.climb : sc.enter) : (up_prev ? sc.leave : sc.flat);
        c.plan = planStep(q, h_stance, x_land, h_land, c.gp);
        if (!c.plan.ok)
            return fail("step " + std::to_string(i+1) + ": foothold out of reach");

        const double t0 = t;
        const double t_settle = std::max({c.gp.T_stance, c.gp.T_hip, c.gp.T_swing});
        info.min_clearance = std::numeric_limits<double>::infinity();
        info.min_normal    = std::numeric_limits<double>::infinity();

        auto enter = [&](Phase p) {
            c.phase = p; c.t_phase = t; c.y0 = output(q); c.dy0 = outputRate(q);
        };
        // T1 = 0 skips control phase I, T2 = T1 skips control phase II.
        auto nextPhase = [&](bool first) {
            if (first && double_support && c.gp.T1 > 0)                return Phase::DoubleFree;
            if (double_support && c.gp.T2 > c.gp.T1 &&
                (first || c.phase == Phase::DoubleFree))               return Phase::DoubleTorque;
            return Phase::Single;
        };
        enter(nextPhase(true));

        auto gap = [&](const State& s) { return pose(s).c2.y() - R - h_land; };

        bool touchdown = false;
        double h = 1e-3;
        State k1 = rhs(t, q, c);

        while (!touchdown) {
            // --- monitor the accepted state -----------------------------------
            const Eval e = evaluate(t, q, c);
            const Pose p = pose(q);
            const double clr  = legClearance(p.c2, p.tip2, q(5), st);
            const bool single = c.phase == Phase::Single;
            if (log) log({ t, q, e.lambda, e.u, static_cast<int>(c.phase), i+1,
                           h_stance, clr, energy(q) });

            for (int f = 0; f < (single ? 1 : 2); ++f) {
                info.min_normal = std::min(info.min_normal, e.lambda(2*f+1));
                // A foot about to lift off carries no load; its ratio is meaningless.
                if (e.lambda(2*f+1) > 5.0)
                    info.mu = std::max(info.mu, std::abs(e.lambda(2*f)/e.lambda(2*f+1)));
            }
            info.max_torque = std::max(info.max_torque, e.u.cwiseAbs().maxCoeff());

            const std::string at = "step " + std::to_string(i+1) + ": ";
            if (e.lambda(1) < 0)             return fail(at + "stance foot leaves the ground");
            if (p.hip.y() - h_stance < 0.6)  return fail(at + "fall (hip too low)");
            const Eigen::Vector3d y = output(q);
            if (std::max(y(0), -y(2)) > knee_flex_max + sc.knee_tol ||
                std::min(y(0), -y(2)) < knee_flex_min - sc.knee_tol)
                return fail(at + "knee exceeds its range of motion");
            if (t - t0 > 2.0)                return fail(at + "fall (no touchdown within 2 s)");
            if (std::abs(q(2)) > foot_half_angle + 1e-6)
                return fail(at + "stance foot rolls over its edge");
            if (legClearance(p.c1, {q(0), q(1)}, q(2), st) < -1e-4)
                return fail(at + "stance leg hits the next riser");
            if (single && clr < -sc.trip_tol)
                return fail(at + "swing leg trips on the terrain");
            if (single && t - c.t_phase > 0.25*t_settle && t - c.t_phase < t_settle)
                info.min_clearance = std::min(info.min_clearance, clr);

            // --- trial step ----------------------------------------------------
            double t_limit = std::numeric_limits<double>::infinity();
            if (c.phase == Phase::DoubleFree)   t_limit = t0 + c.gp.T1;
            if (c.phase == Phase::DoubleTorque) t_limit = t0 + c.gp.T2;
            h = std::min({h, 0.005, t_limit - t});

            State qn, k7;
            double err = dopriStep(t, h, q, k1, c, qn, k7);
            if (!std::isfinite(err)) return fail(at + "numerical divergence");
            if (err > 1.0) {
                h *= std::max(0.2, 0.9*std::pow(err, -0.2));
                if (h < 1e-12) return fail(at + "step size too small");
                continue;
            }

            // --- events --------------------------------------------------------
            // Positive before the event, negative after it.
            auto event = [&](double ts, const State& s) {
                if (single) return gap(s);
                return evaluate(ts, s, c).lambda(3);      // rear foot lifts off
            };
            const bool armed = !single || t - c.t_phase >= t_settle;
            const bool hit   = armed && event(t + h, qn) < 0.0 &&
                               (!single || event(t, q) > 0.0);
            if (hit) {
                double lo = 0.0, hi = h;
                for (int it = 0; it < 50 && hi - lo > 1e-12; ++it) {
                    const double mid = 0.5*(lo + hi);
                    State qm, km;
                    dopriStep(t, mid, q, k1, c, qm, km);
                    (event(t + mid, qm) < 0.0 ? hi : lo) = mid;
                }
                dopriStep(t, hi, q, k1, c, qn, k7);
                t += hi;
                q  = qn;
                if (single) touchdown = true;
                else { info.t_double = t - t0; double_support = false; enter(Phase::Single); }
                if (!touchdown) k1 = rhs(t, q, c);
                h = 1e-3;
                continue;
            }

            t += h;
            q  = qn;
            k1 = k7;
            h *= std::clamp(0.9*std::pow(std::max(err, 1e-10), -0.2), 0.2, 5.0);

            if (!single && t >= t_limit - 1e-12) {
                const Phase next = nextPhase(false);
                if (next == Phase::Single) { info.t_double = t - t0; double_support = false; }
                enter(next);
                k1 = rhs(t, q, c);
                h  = 1e-3;
            }
        }

        // --- touchdown ----------------------------------------------------------
        const double x_contact = pose(q).c2.x();
        const double heel_room = x_contact - (st.n && h_land > 0 ?
                                 st.riser(st.level(x_contact) - 1) : x_contact);
        if (std::abs(q(5)) > foot_half_angle)
            return fail("step " + std::to_string(i+1) + ": foot lands on its edge");
        if (heel_room < 0 || std::abs(st.height(x_contact) - h_land) > 1e-9)
            return fail("step " + std::to_string(i+1) + ": foothold missed");

        info.E_before = energy(q);
        const Impact im = impact(q);
        if (im.impulse_front <= 0)
            return fail("step " + std::to_string(i+1) + ": no impulse at the landing foot");
        q = im.q;
        double_support = im.double_support;
        h_stance = h_land;

        info.E_after       = energy(q);
        info.impulse_front = im.impulse_front;
        info.impulse_rear  = im.impulse_rear;
        info.t_touchdown   = t;
        info.period        = t - t0;
        info.x_land        = x_contact;
        info.h_land        = h_land;
        // hip velocity = v_tip + L1*cos*dth1 + L2*cos*dth2
        info.speed = q(6) + L1*std::cos(q(2))*q(8) + L2*std::cos(q(3))*q(9);
        res.steps.push_back(info);
    }
    res.ok = true;
    res.t_end = t;
    res.message = "completed";
    return res;
}

} // namespace robot

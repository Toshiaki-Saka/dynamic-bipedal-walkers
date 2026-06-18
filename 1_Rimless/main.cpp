// main.cpp
// Rimless wheel simulation driver. Uses an embedded Dormand-Prince RK45
// (DOPRI5) integrator with dense output and event detection.
// Implements the model of Asano (2013, JRSJ 31(4): 435-445).
//
// Build (CMake):
//   cmake -B build && cmake --build build
//
// Output:
//   result.csv  – time + full state (columns: time,0,1,2,3,4,5)

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <vector>
#include <Eigen/Dense>

#include "parameter.hpp"
#include "dynamics.hpp"
#include "change_leg.hpp"

using namespace rw;

// ── DOPRI5 (ode45) coefficients ───────────────────────────────────────────
namespace dp5 {
    // Butcher tableau – stage coefficients
    constexpr double a21 = 1.0/5.0;
    constexpr double a31 = 3.0/40.0,      a32 = 9.0/40.0;
    constexpr double a41 = 44.0/45.0,     a42 = -56.0/15.0,     a43 = 32.0/9.0;
    constexpr double a51 = 19372.0/6561.0, a52 = -25360.0/2187.0,
                     a53 = 64448.0/6561.0, a54 = -212.0/729.0;
    constexpr double a61 = 9017.0/3168.0,  a62 = -355.0/33.0,
                     a63 = 46732.0/5247.0, a64 = 49.0/176.0,    a65 = -5103.0/18656.0;
    // 5th-order weights (b)
    constexpr double b1 =  35.0/384.0,   b3 = 500.0/1113.0,
                     b4 = 125.0/192.0,   b5 = -2187.0/6784.0,  b6 = 11.0/84.0;
    // Error coefficients (5th − 4th order)
    constexpr double e1 =  71.0/57600.0,    e3 = -71.0/16695.0,
                     e4 =  71.0/1920.0,     e5 = -17253.0/339200.0,
                     e6 =  22.0/525.0,      e7 = -1.0/40.0;
    // Dense-output coefficients (4th-order continuous extension, Hairer et al.)
    constexpr double d1 = -12715105075.0/11282082432.0;
    constexpr double d3 =  87487479700.0/32700410799.0;
    constexpr double d4 = -10690763975.0/1880347072.0;
    constexpr double d5 =  701980252875.0/199316789632.0;
    constexpr double d6 = -1453857185.0/822651844.0;
    constexpr double d7 =  69997945.0/29380423.0;
} // namespace dp5

// ── Dense-output interpolant (DOPRI5, 4th-order polynomial) ──────────────
// theta ∈ [0,1] maps to t ∈ [t_n, t_n + h]
static State dopri5_interp(double theta,
                            const State& y0, const State& y1,
                            const State& k1, const State& k3,
                            const State& k4, const State& k5,
                            const State& k6, const State& k7,
                            double h)
{
    using namespace dp5;
    const State rc2 = y1 - y0;
    const State rc3 = h*k1 - rc2;
    const State rc4 = rc2 - h*k7 - rc3;
    const State rc5 = h*(d1*k1 + d3*k3 + d4*k4 + d5*k5 + d6*k6 + d7*k7);
    return y0 + theta*(rc2 + (1.0-theta)*(rc3 + theta*(rc4 + (1.0-theta)*rc5)));
}

// ── Integration result ────────────────────────────────────────────────────
struct StepResult {
    std::vector<double> times;
    std::vector<State>  states;
    bool   event_hit = false;
    double t_event   = 0.0;
    State  q_event;
};

// ── ode45 integrator: DOPRI5 with adaptive step & dense output ────────────
// Outputs solution at every h_out interval using the continuous extension.
// Stops at a downward zero-crossing of detectCollision().
static StepResult ode45_integrate(double t0, double tf,
                                   const State& q0,
                                   double h_out = tdiv)
{
    using namespace dp5;

    StepResult res;
    res.times.push_back(t0);
    res.states.push_back(q0);

    double t   = t0;
    State  y   = q0;
    State  k1  = rimless(t, y);   // FSAL seed

    double h       = h_out;        // initial adaptive step
    double t_out   = t0 + h_out;   // next output time

    constexpr double H_MIN = 1.0e-12;
    constexpr double H_MAX = 0.5;
    constexpr int    MAX_ITER = 5000000;

    double prev_ev = detectCollision(y);

    for (int iter = 0; iter < MAX_ITER && t < tf; ++iter) {
        // Clamp step to integration horizon
        h = std::min(h, tf - t);

        // ── DOPRI5 stages ─────────────────────────────────────────────
        const State k2 = rimless(t + h/5.0,
                                  y + h*(a21*k1));
        const State k3 = rimless(t + 3.0*h/10.0,
                                  y + h*(a31*k1 + a32*k2));
        const State k4 = rimless(t + 4.0*h/5.0,
                                  y + h*(a41*k1 + a42*k2 + a43*k3));
        const State k5 = rimless(t + 8.0*h/9.0,
                                  y + h*(a51*k1 + a52*k2 + a53*k3 + a54*k4));
        const State k6 = rimless(t + h,
                                  y + h*(a61*k1 + a62*k2 + a63*k3 + a64*k4 + a65*k5));
        const State y1 = y + h*(b1*k1 + b3*k3 + b4*k4 + b5*k5 + b6*k6);
        const State k7 = rimless(t + h, y1);

        // ── Error norm ────────────────────────────────────────────────
        const State ev = h*(e1*k1 + e3*k3 + e4*k4 + e5*k5 + e6*k6 + e7*k7);
        double err = 0.0;
        for (int i = 0; i < STATE_DIM; ++i) {
            const double sc = ode_atol + std::max(std::abs(y(i)), std::abs(y1(i))) * ode_rtol;
            err += (ev(i)/sc) * (ev(i)/sc);
        }
        err = std::sqrt(err / STATE_DIM);

        if (err <= 1.0) {
            // ── Step accepted ─────────────────────────────────────────
            const double t1       = t + h;
            const double cur_ev   = detectCollision(y1);
            const bool   has_event = (prev_ev > 0.0 && cur_ev <= 0.0);

            if (has_event) {
                // Bisect to find event time using dense-output interpolant
                double ta = t, tb = t1;
                for (int bi = 0; bi < 64; ++bi) {
                    const double tm    = 0.5*(ta + tb);
                    const double theta = (tm - t) / h;
                    const State  ym    = dopri5_interp(theta, y, y1,
                                                       k1, k3, k4, k5, k6, k7, h);
                    const double fm = detectCollision(ym);
                    if (fm > 0.0) ta = tm; else tb = tm;
                    if (tb - ta < 1.0e-12) break;
                }
                const double t_ev     = 0.5*(ta + tb);
                const double theta_ev = (t_ev - t) / h;
                const State  y_ev     = dopri5_interp(theta_ev, y, y1,
                                                      k1, k3, k4, k5, k6, k7, h);

                // Output regular grid points strictly before the event
                while (t_out < t_ev - 1.0e-12) {
                    const double theta = std::min((t_out - t) / h, 1.0);
                    res.times.push_back(t_out);
                    res.states.push_back(dopri5_interp(theta, y, y1,
                                                       k1, k3, k4, k5, k6, k7, h));
                    t_out += h_out;
                }

                // Output the event time itself with the pre-impact state
                // (standard practice for event-based ODE integration)
                res.times.push_back(t_ev);
                res.states.push_back(y_ev);

                res.event_hit = true;
                res.t_event   = t_ev;
                res.q_event   = y_ev;
                return res;
            }

            // No event: output at all grid points within this step
            while (t_out <= t1 + 1.0e-14) {
                const double theta = std::min((t_out - t) / h, 1.0);
                res.times.push_back(t_out);
                res.states.push_back(dopri5_interp(theta, y, y1,
                                                   k1, k3, k4, k5, k6, k7, h));
                t_out += h_out;
            }

            // Advance (FSAL: k7 becomes k1 for the next step)
            t       = t1;
            y       = y1;
            k1      = k7;
            prev_ev = cur_ev;

            // ── PI step-size control ──────────────────────────────────
            const double fac = (err == 0.0)
                               ? 5.0
                               : std::clamp(0.9 * std::pow(1.0/err, 0.2), 0.1, 5.0);
            h = std::clamp(h * fac, H_MIN, H_MAX);

        } else {
            // Step rejected: reduce h
            const double fac = std::clamp(0.9 * std::pow(1.0/err, 0.2), 0.1, 1.0);
            h = std::clamp(h * fac, H_MIN, H_MAX);
        }
    }

    return res;
}

// ── main ──────────────────────────────────────────────────────────────────
int main()
{
    State q0 = makeQ0();

    std::vector<double> all_times;
    std::vector<State>  all_states;

    double tspan_start = tstt;
    bool   first_step  = true;

    for (int step = 1; step <= maxstep; ++step) {
        auto res = ode45_integrate(tspan_start, tend, q0);

        // Skip first point on subsequent segments to avoid duplicate at collision time
        const std::size_t start_idx = first_step ? 0 : 1;
        for (std::size_t i = start_idx; i < res.times.size(); ++i) {
            all_times.push_back(res.times[i]);
            all_states.push_back(res.states[i]);
        }
        first_step = false;

        if (res.event_hit) {
            std::printf("[Collision]: step = %3d, time: %.5f\n", step, res.t_event);
        }

        if (!res.event_hit || res.t_event >= tend) {
            std::printf("[SSP]: Time limit %.5f sec reached.\n\n", tend);
            break;
        }
        if (step == maxstep) {
            std::printf("[DSP]: Step limit %d reached.\n\n", maxstep);
            break;
        }

        // Apply impact map and restart
        tspan_start = res.t_event;
        q0 = changeLeg(res.q_event);
    }

    // ── Write CSV ─────────────────────────────────────────────────────────
    {
        std::ofstream f("result.csv");
        f << "time,0,1,2,3,4,5\n";
        f << std::scientific;
        f.precision(15);
        for (std::size_t i = 0; i < all_times.size(); ++i) {
            f << all_times[i];
            for (int j = 0; j < STATE_DIM; ++j) f << ',' << all_states[i](j);
            f << '\n';
        }
    }

    std::cout << "Done. Wrote result.csv  (" << all_times.size() << " points)\n";
    return 0;
}

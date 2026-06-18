// main.cpp
// Passive dynamic walking simulation (non-semicircular / point feet).
// Integrator: ode45 (Dormand-Prince RK45, adaptive step, FSAL).
// Dense output: Refine=4 (cubic-Hermite).
//
// Build:
//   cmake -B build && cmake --build build --config Release
//
// Output CSV files:
//   result.csv  -- time + 8-element state  (columns: result_1..8)
//   period.csv  -- step number + walking period per step
//   energy.csv  -- time + total mechanical energy

#include <iostream>
#include <fstream>
#include <iomanip>
#include <vector>
#include <cmath>
#include <algorithm>
#include <Eigen/Dense>

#include "parameter.hpp"
#include "dynamics.hpp"
#include "change.hpp"
#include "get_M.hpp"

using namespace pw;

// -----------------------------------------------------------------------
//  Dormand-Prince Butcher tableau  (RK45, FSAL)
// -----------------------------------------------------------------------
namespace dp {
    // Stage nodes
    constexpr double c2 = 1.0/5.0;
    constexpr double c3 = 3.0/10.0;
    constexpr double c4 = 4.0/5.0;
    constexpr double c5 = 8.0/9.0;
    // c6 = 1, c7 = 1  (FSAL)

    // Stage coefficients
    constexpr double a21 = 1.0/5.0;
    constexpr double a31 = 3.0/40.0;
    constexpr double a32 = 9.0/40.0;
    constexpr double a41 = 44.0/45.0;
    constexpr double a42 = -56.0/15.0;
    constexpr double a43 = 32.0/9.0;
    constexpr double a51 = 19372.0/6561.0;
    constexpr double a52 = -25360.0/2187.0;
    constexpr double a53 = 64448.0/6561.0;
    constexpr double a54 = -212.0/729.0;
    constexpr double a61 = 9017.0/3168.0;
    constexpr double a62 = -355.0/33.0;
    constexpr double a63 = 46732.0/5247.0;
    constexpr double a64 = 49.0/176.0;
    constexpr double a65 = -5103.0/18656.0;

    // 5th-order weights (local extrapolation)
    constexpr double b1 = 35.0/384.0;
    constexpr double b3 = 500.0/1113.0;
    constexpr double b4 = 125.0/192.0;
    constexpr double b5 = -2187.0/6784.0;
    constexpr double b6 = 11.0/84.0;
    // b7 = 0

    // Error coefficients  e_i = b5_i - b4_i  (y5 - y4)
    constexpr double e1 =  71.0/57600.0;
    constexpr double e3 = -71.0/16695.0;
    constexpr double e4 =  71.0/1920.0;
    constexpr double e5 = -17253.0/339200.0;
    constexpr double e6 =  22.0/525.0;
    constexpr double e7 = -1.0/40.0;
} // namespace dp

// -----------------------------------------------------------------------
//  Single Dormand-Prince step  (k1 supplied by caller for FSAL)
// -----------------------------------------------------------------------
struct DPStep {
    State y5;   // 5th-order accepted solution
    State err;  // error estimate  (y5 - y4)
    State k7;   // f(t+h, y5)  -- becomes k1 of the next step (FSAL)
};

static DPStep dp_step(double t, const State& yn, const State& k1, double h)
{
    using namespace dp;
    const State k2 = passive_dynamic_walking(t + c2*h, yn + h*a21*k1);
    const State k3 = passive_dynamic_walking(t + c3*h, yn + h*(a31*k1 + a32*k2));
    const State k4 = passive_dynamic_walking(t + c4*h, yn + h*(a41*k1 + a42*k2 + a43*k3));
    const State k5 = passive_dynamic_walking(t + c5*h, yn + h*(a51*k1 + a52*k2 + a53*k3 + a54*k4));
    const State k6 = passive_dynamic_walking(t + h,    yn + h*(a61*k1 + a62*k2 + a63*k3 + a64*k4 + a65*k5));

    DPStep r;
    r.y5  = yn + h*(b1*k1 + b3*k3 + b4*k4 + b5*k5 + b6*k6);
    r.k7  = passive_dynamic_walking(t + h, r.y5);
    r.err = h*(e1*k1 + e3*k3 + e4*k4 + e5*k5 + e6*k6 + e7*r.k7);
    return r;
}

// -----------------------------------------------------------------------
//  RMS error norm  (mixed relative/absolute tolerance, RMS norm)
// -----------------------------------------------------------------------
static double rms_err_norm(const State& err_vec,
                            const State& ya, const State& yb,
                            double rtol, double atol)
{
    double s = 0.0;
    for (int i = 0; i < STATE_DIM; ++i) {
        double sc = atol + rtol * std::max(std::abs(ya(i)), std::abs(yb(i)));
        s += (err_vec(i) / sc) * (err_vec(i) / sc);
    }
    return std::sqrt(s / STATE_DIM);
}

// -----------------------------------------------------------------------
//  Cubic-Hermite dense output  (order 4)
//  theta in (0,1]:  approximate  y(t_n + theta*h)
// -----------------------------------------------------------------------
static State hermite_interp(const State& ya, const State& yb,
                             const State& fa, const State& fb,
                             double h, double theta)
{
    const double th2 = theta * theta;
    const double th3 = th2  * theta;
    const double H00 =  2.0*th3 - 3.0*th2 + 1.0;
    const double H10 =      th3 - 2.0*th2 + theta;
    const double H01 = -2.0*th3 + 3.0*th2;
    const double H11 =      th3 -     th2;
    return H00*ya + (h*H10)*fa + H01*yb + (h*H11)*fb;
}

// -----------------------------------------------------------------------
//  ode45 integrator with Refine=4 dense output and event detection
// -----------------------------------------------------------------------
struct StepResult {
    std::vector<double> times;
    std::vector<State>  states;
    bool   event_hit = false;
    double t_event   = 0.0;
    State  q_event;
    StepResult() : q_event(State::Zero()) {}
};

static StepResult ode45_integrate(double t0, double t_end,
                                   const State& q_init,
                                   double rtol   = 1e-3,
                                   double atol   = 1e-6,
                                   int    refine  = 4,
                                   bool   dbg     = false)
{
    StepResult res;

    double t = t0;
    State  y = q_init;

    // Initial step size  (standard adaptive RK45 starting heuristic)
    // w_i = atol + rtol * |y_i|  (mixed-tolerance scaling)
    // Same weight is used for both the initial step heuristic
    // selection and the per-step error norm, giving identical h_0.

    State fn0 = passive_dynamic_walking(t, y);

    double d0 = 0.0, d1 = 0.0;
    for (int i = 0; i < STATE_DIM; ++i) {
        double wi = atol + rtol * std::abs(y(i));
        d0 += (y(i)  / wi) * (y(i)  / wi);
        d1 += (fn0(i) / wi) * (fn0(i) / wi);
    }
    d0 = std::sqrt(d0 / STATE_DIM);
    d1 = std::sqrt(d1 / STATE_DIM);

    double h_try;
    if (d0 < 1e-5 || d1 < 1e-5) {
        h_try = 1e-6;
    } else {
        h_try = 0.01 * d0 / d1;
    }
    // Euler estimate for second derivative (curvature)
    State  fn1_euler = passive_dynamic_walking(t + h_try, y + h_try * fn0);
    double d2 = 0.0;
    for (int i = 0; i < STATE_DIM; ++i) {
        double wi = atol + rtol * std::abs(y(i));
        double df = (fn1_euler(i) - fn0(i)) / h_try;
        d2 += (df / wi) * (df / wi);
    }
    d2 = std::sqrt(d2 / STATE_DIM);

    double h;
    if (std::max(d1, d2) <= 1e-15) {
        h = std::max(1e-6, h_try * 1e-3);
    } else {
        h = std::pow(0.01 / std::max(d1, d2), 1.0 / 5.0);
    }
    h = std::min(h, 100.0 * h_try);
    h = std::min(h, t_end - t);
    h = std::max(h, 1e-14);
    if (dbg) std::printf("  [ode45 init] d0=%.3e d1=%.3e d2=%.3e h_try=%.3e h0=%.3e prev_ev=%.3e\n",
                         d0, d1, d2, h_try, h, collisionEvent(y));

    State k1 = fn0;   // FSAL: k1 = f(t, y)

    res.times.push_back(t);
    res.states.push_back(y);

    double prev_ev = collisionEvent(y);

    constexpr double safety = 0.9;
    constexpr double facmax = 5.0;
    constexpr double facmin = 0.2;

    // Adaptive integration loop
    while (t < t_end - 1e-14) {
        h = std::min(h, t_end - t);
        if (h < 1e-14) break;

        DPStep r = dp_step(t, y, k1, h);
        double en = rms_err_norm(r.err, y, r.y5, rtol, atol);

        if (dbg) std::printf("  [step] t=%.6f h=%.3e en=%.3e prev_ev=%.3e cur_ev=%.3e\n",
                             t, h, en, prev_ev, collisionEvent(r.y5));

        if (en > 1.0) {
            // Reject: shrink step
            double fac = safety * std::pow(1.0 / std::max(en, 1e-10), 1.0 / 5.0);
            h *= std::min(facmax, std::max(facmin, fac));
            continue;
        }

        // ----- Accept step -----
        const double t_next  = t + h;
        const double cur_ev  = collisionEvent(r.y5);

        if (prev_ev < 0.0 && cur_ev >= 0.0) {
            // Event detected: bisect to zero-crossing
            // Invariant: event(ta) < 0 <= event(tb)
            // We return tb/yb_ev (event >= 0) so that after change(),
            // collisionEvent(new_q0) >= 0 -> no false re-trigger.
            double ta = t,      tb = t_next;
            State  ya_ev = y,   yb_ev = r.y5;

            for (int iter = 0; iter < 60; ++iter) {
                if (tb - ta < 1e-13) break;
                double theta_m = std::min(std::max((0.5*(ta + tb) - t) / h, 0.0), 1.0);
                double tm = t + theta_m * h;
                State  ym = hermite_interp(y, r.y5, k1, r.k7, h, theta_m);
                double fm = collisionEvent(ym);
                if (fm < 0.0) {
                    ta = tm; ya_ev = ym;   // root in right half
                } else {
                    tb = tm; yb_ev = ym;   // root in left half
                }
            }
            (void)ya_ev;   // ta/ya_ev used only for dense-output boundary

            // Emit dense output points strictly before the event (tb)
            for (int ri = 1; ri <= refine; ++ri) {
                double theta = static_cast<double>(ri) / refine;
                double t_ref = t + theta * h;
                if (t_ref >= tb - 1e-14) break;
                State  y_ref = hermite_interp(y, r.y5, k1, r.k7, h, theta);
                res.times.push_back(t_ref);
                res.states.push_back(y_ref);
            }

            // Emit event at tb (collisionEvent >= 0)
            // After change(), new q0 has collisionEvent >= 0 -> prev_ev >= 0
            res.times.push_back(tb);
            res.states.push_back(yb_ev);
            res.event_hit = true;
            res.t_event   = tb;
            res.q_event   = yb_ev;
            return res;
        }

        // No event: dense output at Refine equidistant interior points
        for (int ri = 1; ri < refine; ++ri) {
            double theta = static_cast<double>(ri) / refine;
            res.times.push_back(t + theta * h);
            res.states.push_back(hermite_interp(y, r.y5, k1, r.k7, h, theta));
        }
        // Exact endpoint (theta = 1)
        res.times.push_back(t_next);
        res.states.push_back(r.y5);

        // FSAL: carry k7 as k1 for next step
        prev_ev = cur_ev;
        t   = t_next;
        y   = r.y5;
        k1  = r.k7;

        // Step size update for next step
        double fac = safety * std::pow(1.0 / std::max(en, 1e-10), 1.0 / 5.0);
        h *= std::min(facmax, std::max(facmin, fac));
    }

    return res;
}

// -----------------------------------------------------------------------
//  Mechanical energy
// -----------------------------------------------------------------------
static double computeEnergy(const State& q)
{
    const auto   M   = get_M(q);
    const auto   dq  = q.tail<4>().eval();
    const double KE  = 0.5 * (dq.transpose() * M * dq)(0);
    const double z   = q(1);
    const double th1 = q(2);
    const double th2 = q(3);
    const double PE  = m  * g * (z + a * std::cos(th1))
                     + mh * g * (z + L * std::cos(th1))
                     + m  * g * (z + L * std::cos(th1) - b * std::cos(th2));
    return KE + PE;
}

// -----------------------------------------------------------------------
//  main
// -----------------------------------------------------------------------
int main()
{
    State q0 = makeQ0();

    std::vector<double> all_times;
    std::vector<State>  all_states;
    std::vector<std::array<double,2>> period_log;   // {step, period}

    double tspan_start = 0.0;
    bool   first_step  = true;

    for (int step = 1; step <= max_steps; ++step) {
        if (tspan_start >= simulation_time) {
            std::printf("Simulation time reached at step %d.\n", step);
            break;
        }

        std::printf("[step %d start] t=%.6f  th1=%.6f th2=%.6f  dth1=%.4f dth2=%.4f  dx=%.4f dz=%.4f\n",
                    step, tspan_start, q0(2), q0(3), q0(6), q0(7), q0(4), q0(5));
        if (step <= 3) {
            State f0 = passive_dynamic_walking(tspan_start, q0);
            auto nr = get_N(tspan_start, q0);
            auto M0 = get_M(q0);
            auto Minv = M0.inverse();
            Eigen::Matrix<double,1,4> J, J_m;
            double dx_loc = q0(4);
            double m_val = -m_ini * std::tanh((c_val * dx_loc) / std::cos(phi));
            J   << std::tan(phi), 1.0, 0.0, 0.0;
            J_m << m_val, -m_val*std::tan(phi), 0.0, 0.0;
            auto J_h = (J + J_m).eval();
            double denom = (J * Minv * J_h.transpose())(0,0);
            double numer = (J * Minv * get_h(q0))(0);
            std::printf("  f0=[%.2f %.2f %.2f %.2f | %.1f %.1f %.1f %.1f]  lambda=%.2f  denom=%.6f\n",
                        f0(0),f0(1),f0(2),f0(3),f0(4),f0(5),f0(6),f0(7),nr.lambda_val,denom);
        }
        bool dbg = (step == 2);
        StepResult res = ode45_integrate(tspan_start, simulation_time, q0,
                                         1e-8, 1e-11, 4, dbg);

        // Append (skip duplicate first point after step > 1)
        std::size_t si = first_step ? 0 : 1;
        for (std::size_t i = si; i < res.times.size(); ++i) {
            all_times.push_back(res.times[i]);
            all_states.push_back(res.states[i]);
        }
        first_step = false;

        if (res.event_hit) {
            const State& Q  = res.q_event;
            const double ev = Q(2) + Q(3) - 2.0 * phi;
            std::printf("step=%d  t=%.6f  th1=%.6f  th2=%.6f  event_val=%.2e\n",
                        step, res.t_event, Q(2), Q(3), ev);
            period_log.push_back({ static_cast<double>(step),
                                   res.t_event - tspan_start });
        }

        if (!res.event_hit || res.t_event >= simulation_time) {
            std::printf("Time limit %.2f s reached.\n", simulation_time);
            break;
        }
        if (step == max_steps) {
            std::printf("Step limit %d reached.\n", max_steps);
            break;
        }

        tspan_start = res.t_event;
        q0 = change(res.q_event);
    }

    // Write result.csv  (column layout consistent with the post-processing scripts)
    {
        std::ofstream f("result.csv");
        f << std::setprecision(10);
        f << "time,result_1,result_2,result_3,result_4,"
             "result_5,result_6,result_7,result_8\n";
        for (std::size_t i = 0; i < all_times.size(); ++i) {
            f << all_times[i];
            for (int j = 0; j < 8; ++j) f << "," << all_states[i](j);
            f << "\n";
        }
    }
    // Write period.csv
    {
        std::ofstream f("period.csv");
        f << std::setprecision(10);
        f << "step,period\n";
        for (auto& pl : period_log)
            f << pl[0] << "," << pl[1] << "\n";
    }
    // Write energy.csv
    {
        std::ofstream f("energy.csv");
        f << std::setprecision(10);
        f << "time,energy\n";
        for (std::size_t i = 0; i < all_times.size(); ++i)
            f << all_times[i] << "," << computeEnergy(all_states[i]) << "\n";
    }

    std::cout << "Done.  result.csv  period.csv  energy.csv\n";
    std::cout << "Total output points: " << all_times.size() << "\n";
    return 0;
}

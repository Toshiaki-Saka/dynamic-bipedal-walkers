// main.cpp
// Passive dynamic walking simulation – semicircular feet.
// Integrator: Dormand-Prince RK45 (ode45 equivalent), adaptive step.
//
// Build (example):
//   g++ -std=c++20 -O2 -I/path/to/eigen main.cpp -o sc_walker
//
// Output CSV files:
//   result.csv   – time + full 8-element state  (standard CSV layout)
//   period.csv   – step + walking period per step
//   lambda.csv   – time + constraint multiplier λ
//   energy.csv   – time + total mechanical energy
//   lambda_theory.csv – analytical λ₁, λ₂ at each impact

#include <iostream>
#include <fstream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <Eigen/Dense>

#include "parameter.hpp"
#include "dynamics.hpp"
#include "change.hpp"
#include "get_M.hpp"

using namespace sc;

// ── Dormand-Prince RK45 Butcher tableau ──────────────────────────────────
namespace dp45 {
    // Node coefficients
    constexpr double c2 = 1.0/5.0,       c3 = 3.0/10.0,
                     c4 = 4.0/5.0,       c5 = 8.0/9.0;
    // Stage coefficients
    constexpr double a21 = 1.0/5.0;
    constexpr double a31 = 3.0/40.0,    a32 = 9.0/40.0;
    constexpr double a41 = 44.0/45.0,   a42 = -56.0/15.0,      a43 = 32.0/9.0;
    constexpr double a51 = 19372.0/6561.0, a52 = -25360.0/2187.0,
                     a53 = 64448.0/6561.0, a54 = -212.0/729.0;
    constexpr double a61 = 9017.0/3168.0,  a62 = -355.0/33.0,
                     a63 = 46732.0/5247.0, a64 = 49.0/176.0,   a65 = -5103.0/18656.0;
    // 5th-order weights  (= a71..a76 for FSAL)
    constexpr double b1 = 35.0/384.0,   b3 = 500.0/1113.0,  b4 = 125.0/192.0,
                     b5 = -2187.0/6784.0, b6 = 11.0/84.0;
    // Error coefficients  e = b5th - b4th
    constexpr double e1 =  71.0/57600.0,   e3 = -71.0/16695.0,
                     e4 =  71.0/1920.0,    e5 = -17253.0/339200.0,
                     e6 =  22.0/525.0,     e7 = -1.0/40.0;
}

// ── Mixed-tolerance RMS error norm ───────────────────────────────────────
static double errorNorm(const State& err,
                        const State& y_old, const State& y_new,
                        double reltol, double abstol)
{
    double s = 0.0;
    for (int i = 0; i < STATE_DIM; ++i) {
        double sc = abstol + reltol * std::max(std::abs(y_old(i)),
                                               std::abs(y_new(i)));
        double r  = err(i) / sc;
        s += r * r;
    }
    return std::sqrt(s / STATE_DIM);
}

// ── Hairer initial step-size selection ───────────────────────────────────
static double initialStep(double t0, const State& y0,
                          double reltol, double abstol)
{
    const State f0 = passive_dynamic_walking(t0, y0);

    double d0 = 0.0, d1 = 0.0;
    for (int i = 0; i < STATE_DIM; ++i) {
        double sc = abstol + std::abs(y0(i)) * reltol;
        d0 += (y0(i)/sc)*(y0(i)/sc);
        d1 += (f0(i)/sc)*(f0(i)/sc);
    }
    d0 = std::sqrt(d0 / STATE_DIM);
    d1 = std::sqrt(d1 / STATE_DIM);

    const double h0 = (d0 < 1e-5 || d1 < 1e-5) ? 1e-6 : 0.01 * (d0 / d1);

    const State  y1 = y0 + h0 * f0;
    const State  f1 = passive_dynamic_walking(t0 + h0, y1);

    double d2 = 0.0;
    for (int i = 0; i < STATE_DIM; ++i) {
        double sc   = abstol + std::abs(y0(i)) * reltol;
        double diff = (f1(i) - f0(i)) / sc;
        d2 += diff * diff;
    }
    d2 = std::sqrt(d2 / STATE_DIM) / h0;

    const double h1 = (std::max(d1, d2) <= 1e-15)
                      ? std::max(1e-6, h0 * 1e-3)
                      : std::pow(0.01 / std::max(d1, d2), 0.2);

    return std::min(100.0 * h0, h1);
}

// ── ode45 integration over one walking step (stops at heel-strike event) ─
struct StepResult {
    std::vector<double> times;
    std::vector<State>  states;
    std::vector<double> lambdas;
    bool   event_hit = false;
    double t_event   = 0.0;
    State  q_event   = State::Zero();
};

StepResult integrate(double t0, double t_lim, const State& q0,
                     double reltol = 1e-3, double abstol = 1e-6)
{
    using namespace dp45;

    StepResult res;
    double t = t0;
    State  y = q0;

    // ── Initial step size ────────────────────────────────────────────────
    double h = initialStep(t0, q0, reltol, abstol);
    const double span = t_lim - t0;
    h = std::clamp(h, 1e-12 * span, 0.1 * span);

    // FSAL: k1 at current point
    State k1 = passive_dynamic_walking(t, y);

    // Initialize prev_event as non-negative to prevent spurious detection when
    // integration starts exactly on the event surface (collisionEvent == 0).
    // Floating-point rounding can make collisionEvent(y0) a tiny negative,
    // which would trigger a false heel-strike on the very first step.
    double prev_event = std::max(collisionEvent(y), 0.0);

    res.times.push_back(t);
    res.states.push_back(y);
    res.lambdas.push_back(get_N(t, y).lambda_val);

    while (t < t_lim) {
        const double h_try = std::min(h, t_lim - t);

        // ── Dormand-Prince stages ────────────────────────────────────────
        const State k2 = passive_dynamic_walking(
            t + c2*h_try,  y + h_try*a21*k1);
        const State k3 = passive_dynamic_walking(
            t + c3*h_try,  y + h_try*(a31*k1 + a32*k2));
        const State k4 = passive_dynamic_walking(
            t + c4*h_try,  y + h_try*(a41*k1 + a42*k2 + a43*k3));
        const State k5 = passive_dynamic_walking(
            t + c5*h_try,  y + h_try*(a51*k1 + a52*k2 + a53*k3 + a54*k4));
        const State k6 = passive_dynamic_walking(
            t + h_try,     y + h_try*(a61*k1 + a62*k2 + a63*k3
                                    + a64*k4 + a65*k5));

        // 5th-order solution
        const State y_new = y + h_try*(b1*k1 + b3*k3 + b4*k4 + b5*k5 + b6*k6);

        // 7th stage (FSAL for next step)
        const State k7 = passive_dynamic_walking(t + h_try, y_new);

        // Error estimate (difference between 5th and embedded 4th order)
        const State err = h_try*(e1*k1 + e3*k3 + e4*k4 + e5*k5 + e6*k6 + e7*k7);
        const double err_norm = errorNorm(err, y, y_new, reltol, abstol);

        // ── Step-size control (PI controller simplification) ─────────────
        const double fac = std::clamp(
            0.9 * std::pow(1.0 / std::max(err_norm, 1e-30), 0.2),
            0.1, 5.0);
        const double h_new = std::clamp(h_try * fac, 1e-12 * span, 0.1 * span);

        if (err_norm > 1.0) {
            // ── Rejected: shrink and retry ────────────────────────────────
            h = h_new;
            if (h_try <= 1e-12 * span) {
                std::cerr << "Warning: minimum step size reached at t=" << t << "\n";
                break;
            }
            continue;
        }

        // ── Accepted ─────────────────────────────────────────────────────
        const double tn  = t + h_try;
        const double cur_event = collisionEvent(y_new);

        if (prev_event < 0.0 && cur_event >= 0.0) {
            // ── Heel-strike event detected: locate precisely via ──────────
            // cubic Hermite bisection on θ ∈ [0,1] over the accepted step.
            // Hermite uses k1 = f(t,y) and k7 = f(t+h,y_new) as slopes.
            auto hermite = [&](double theta) -> State {
                const double t2 = theta * theta;
                const double t3 = t2 * theta;
                const double h1 =  2.0*t3 - 3.0*t2 + 1.0;
                const double h2 =       t3 - 2.0*t2 + theta;
                const double h3 = -2.0*t3 + 3.0*t2;
                const double h4 =       t3 -      t2;
                return h1*y + h2*(h_try*k1) + h3*y_new + h4*(h_try*k7);
            };

            double theta_lo = 0.0, theta_hi = 1.0;
            for (int iter = 0; iter < 60; ++iter) {
                if (theta_hi - theta_lo < 1e-14) break;
                const double theta_mid = 0.5*(theta_lo + theta_hi);
                if (collisionEvent(hermite(theta_mid)) < 0.0)
                    theta_lo = theta_mid;
                else
                    theta_hi = theta_mid;
            }
            const double t_ev = t + theta_hi * h_try;
            const State  y_ev = hermite(theta_hi);

            res.times.push_back(t_ev);
            res.states.push_back(y_ev);
            res.lambdas.push_back(get_N(t_ev, y_ev).lambda_val);
            res.event_hit = true;
            res.t_event   = t_ev;
            res.q_event   = y_ev;
            return res;
        }

        // Normal accepted step
        t          = tn;
        y          = y_new;
        k1         = k7;          // FSAL
        prev_event = cur_event;
        h          = h_new;

        res.times.push_back(t);
        res.states.push_back(y);
        res.lambdas.push_back(get_N(t, y).lambda_val);
    }

    return res;
}

// ── Mechanical energy ─────────────────────────────────────────────────────
static double computeEnergy(const State& q)
{
    const auto   M  = get_M(q);
    const auto   dq = q.tail<4>().eval();
    const double KE = 0.5*(dq.transpose()*M*dq)(0);
    const double z  = q(1), th1 = q(2), th2 = q(3);
    const double PE = m *g*(z + a*std::cos(th1))
                    + mh*g*(z + L*std::cos(th1))
                    + m *g*(z + L*std::cos(th1) - b*std::cos(th2));
    return KE + PE;
}

// ── Analytical closed-form expressions for impact forces ───────────────
struct LambdaTheory { double lam1, lam2; };
static LambdaTheory analyticalLambda(const State& Q)
{
    const double temp_alpha = (Q(2) - Q(3)) / 2.0;
    const double temp_beta  = a / L;
    const double temp_gamma = mh / m;

    const double ca  = std::cos(temp_alpha);
    const double ca2 = std::cos(2.0*temp_alpha);
    const double ca4 = std::cos(4.0*temp_alpha);
    const double csa = 1.0 / std::sin(temp_alpha);

    const double a2 = 4.0*(1.0-ca2+temp_gamma);
    const double a1 = -8.0*ca*ca*(1.0-ca2+temp_gamma);
    const double a0 =  4.0*temp_gamma*ca*ca*ca2;
    const double N1 = a2*temp_beta*temp_beta + a1*temp_beta + a0;

    const double b2_ = 2.0*(1.0-ca2+temp_gamma);
    const double b1_ = -4.0*ca*ca*(1.0-ca2+temp_gamma);
    const double b0_ = 1.0+temp_gamma*(3.0+temp_gamma)
                       -temp_gamma*(1.0+temp_gamma)*ca2 - ca4;
    const double N2  = b2_*temp_beta*temp_beta + b1_*temp_beta + b0_;

    const double c2_ = 4.0*(2.0+temp_gamma);
    const double c1_ = -8.0*(2.0+temp_gamma)*ca*ca;
    const double c0_ = (2.0+temp_gamma)*(2.0+temp_gamma)
                       -(temp_gamma*temp_gamma-4.0)*ca2;
    const double D   = c2_*temp_beta*temp_beta + c1_*temp_beta + c0_;

    const double dth_sum = Q(6) + Q(7);
    const double lam1 = -m*L*dth_sum*(1.0-temp_beta)*(1.0-temp_beta)
                        *csa*std::cos(phi)*N1 / (2.0*D);
    const double lam2 =  m*L*dth_sum*(1.0-temp_beta)*(1.0-temp_beta)
                        *csa*std::cos(phi)*N2 / D;
    return {lam1, lam2};
}

// ── main ──────────────────────────────────────────────────────────────────
int main()
{
    // Tight tolerances to stay close to the limit cycle.
    constexpr double RELTOL = 1e-8;
    constexpr double ABSTOL = 1e-11;

    State q0 = makeQ0();

    std::vector<double> all_times;
    std::vector<State>  all_states;
    std::vector<double> all_lambdas;
    std::vector<std::array<double,2>> period_log;
    std::vector<std::array<double,3>> lam_theory_log;

    double tspan_start = 0.0;
    bool   first_step  = true;

    for (int step = 1; step <= max_steps; ++step) {
        if (tspan_start >= simulation_time) {
            std::cout << "Simulation time limit reached.\n";
            break;
        }

        auto res = integrate(tspan_start, simulation_time, q0, RELTOL, ABSTOL);

        std::size_t si = first_step ? 0 : 1;
        for (std::size_t i = si; i < res.times.size(); ++i) {
            all_times.push_back(res.times[i]);
            all_states.push_back(res.states[i]);
            all_lambdas.push_back(res.lambdas[i]);
        }
        first_step = false;

        if (res.event_hit) {
            const State& Q = res.q_event;
            std::printf("\nstep=%d  time=%.5f  th2=%.6f  debug=%.6f\n",
                        step, res.t_event, Q(3), Q(2)+Q(3)-2.0*phi);
            period_log.push_back({ (double)step, res.t_event - tspan_start });

            auto [l1, l2] = analyticalLambda(Q);
            lam_theory_log.push_back({ (double)step, l1, l2 });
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
        std::printf("  post-change: th1=%.6f th2=%.6f dth1=%.6f dth2=%.6f dx=%.6f dz=%.6f ev=%.6f\n",
                    q0(2), q0(3), q0(6), q0(7), q0(4), q0(5),
                    q0(2)+q0(3)-2.0*phi);
    }

    // ── Write CSV files (format matches PassiveWalking_secmicircular_cpp.csv) ──
    {
        std::ofstream f("result.csv");
        f << "time,col1,col2,col3,col4,col5,col6,col7,col8\n";
        f.precision(15);
        for (std::size_t i = 0; i < all_times.size(); ++i) {
            f << all_times[i];
            for (int j = 0; j < 8; ++j) f << "," << all_states[i](j);
            f << "\n";
        }
    }
    {
        std::ofstream f("period.csv");
        f << "step,period\n";
        for (auto& [s, p] : period_log) f << s << "," << p << "\n";
    }
    {
        std::ofstream f("lambda.csv");
        f << "time,lambda\n";
        for (std::size_t i = 0; i < all_times.size(); ++i)
            f << all_times[i] << "," << all_lambdas[i] << "\n";
    }
    {
        std::ofstream f("energy.csv");
        f << "time,energy\n";
        for (std::size_t i = 0; i < all_times.size(); ++i)
            f << all_times[i] << "," << computeEnergy(all_states[i]) << "\n";
    }
    {
        std::ofstream f("lambda_theory.csv");
        f << "step,lambda1,lambda2\n";
        for (auto& v : lam_theory_log)
            f << v[0] << "," << v[1] << "," << v[2] << "\n";
    }

    std::cout << "Done. Wrote result.csv, period.csv, lambda.csv, "
                 "energy.csv, lambda_theory.csv\n";
    std::cout << "Total points: " << all_times.size() << "\n";
    return 0;
}

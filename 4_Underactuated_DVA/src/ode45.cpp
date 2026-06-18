#include "ode45.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>

// ── Dormand-Prince (DOPRI5) Butcher tableau ──────────────────────────────────
static constexpr double C2 = 1.0/5.0,  C3 = 3.0/10.0, C4 = 4.0/5.0, C5 = 8.0/9.0;

static constexpr double A21 = 1.0/5.0;
static constexpr double A31 = 3.0/40.0,       A32 = 9.0/40.0;
static constexpr double A41 = 44.0/45.0,       A42 = -56.0/15.0,       A43 = 32.0/9.0;
static constexpr double A51 = 19372.0/6561.0,  A52 = -25360.0/2187.0,  A53 = 64448.0/6561.0, A54 = -212.0/729.0;
static constexpr double A61 = 9017.0/3168.0,   A62 = -355.0/33.0,      A63 = 46732.0/5247.0,
                         A64 = 49.0/176.0,      A65 = -5103.0/18656.0;
// 5th-order weights (= 7th-stage coefficients, FSAL)
static constexpr double B1 = 35.0/384.0, B3 = 500.0/1113.0, B4 = 125.0/192.0,
                         B5 = -2187.0/6784.0, B6 = 11.0/84.0;
// Error = (5th order) - (4th order)
static constexpr double E1 =  71.0/57600.0,   E3 = -71.0/16695.0,    E4 =  71.0/1920.0,
                         E5 = -17253.0/339200.0, E6 = 22.0/525.0,    E7 = -1.0/40.0;

// ── State arithmetic ─────────────────────────────────────────────────────────
static inline State s_add(const State& a, const State& b) {
    State r; for (int i=0;i<12;++i) r[i]=a[i]+b[i]; return r;
}
static inline State s_axpy(double s, const State& a, const State& b) {
    State r; for (int i=0;i<12;++i) r[i]=s*a[i]+b[i]; return r;
}
static inline State s_scale(double s, const State& a) {
    State r; for (int i=0;i<12;++i) r[i]=s*a[i]; return r;
}
static inline State s_add4(const State& a,const State& b,const State& c,const State& d){
    State r; for(int i=0;i<12;++i) r[i]=a[i]+b[i]+c[i]+d[i]; return r;
}

// ── Mixed-tolerance RMS error norm ──────────────────────────────────
static double err_norm(const State& e, const State& y0, const State& y1,
                       double atol, double rtol) {
    double s = 0.0;
    for (int i=0;i<12;++i){
        double sc = atol + rtol * std::max(std::abs(y0[i]), std::abs(y1[i]));
        s += (e[i]/sc)*(e[i]/sc);
    }
    return std::sqrt(s / 12.0);
}

// ── Cubic Hermite dense output ───────────────────────────────────────────────
// θ ∈ [0,1] maps t_cur → t_cur+h
static State hermite(double theta, double h,
                     const State& y0, const State& f0,
                     const State& y1, const State& f1) {
    const double A = (1+2*theta)*(1-theta)*(1-theta);
    const double B = theta*(1-theta)*(1-theta)*h;
    const double C = theta*theta*(3-2*theta);
    const double D = theta*theta*(theta-1)*h;
    State r;
    for (int i=0;i<12;++i)
        r[i] = A*y0[i] + B*f0[i] + C*y1[i] + D*f1[i];
    return r;
}

// ── Initial step-size heuristic (Hairer §II.4) ──────────────────────────────
static double initial_h(const State& y0, const State& f0, double atol, double rtol) {
    double d0=0.0, d1=0.0;
    for (int i=0;i<12;++i){
        double sc = atol + std::abs(y0[i])*rtol;
        d0 += (y0[i]/sc)*(y0[i]/sc);
        d1 += (f0[i]/sc)*(f0[i]/sc);
    }
    d0 = std::sqrt(d0/12); d1 = std::sqrt(d1/12);
    return (d0<1e-5||d1<1e-5) ? 1e-6 : 0.01*(d0/d1);
}

// ── Main integrator ──────────────────────────────────────────────────────────
OdeSegment ode45_integrate(
    std::function<State(double, const State&, WalkerFlags&)> rhs,
    double t0, double t1, const State& y0,
    WalkerFlags& flags,
    double rtol, double atol, int refine)
{
    OdeSegment seg;
    seg.t.push_back(t0);
    seg.y.push_back(y0);

    // k1 (FSAL: k1 of next step = k7 of current step)
    State k1 = rhs(t0, y0, flags);

    double h = initial_h(y0, k1, atol, rtol);
    h = std::min(h, t1 - t0);

    const double safety = 0.9, maxfac = 10.0, minfac = 0.2;
    constexpr int MAX_STEPS = 10'000'000;

    double t_cur = t0;
    State  y_cur = y0;

    // Collision event value at start of segment
    double ev_prev = collision_value(y_cur);

    // Save a copy of flags at step start for event check
    bool impact_at_step_start = flags.IMPACT;

    for (int step = 0; step < MAX_STEPS; ++step) {
        if (t_cur >= t1) break;
        h = std::min(h, t1 - t_cur);
        if (h < 1e-14*(1.0 + std::abs(t_cur))) break;

        // ── DOPRI5 stages ────────────────────────────────────────────────
        const State k2 = rhs(t_cur+C2*h, s_axpy(A21*h, k1, y_cur), flags);
        const State k3 = rhs(t_cur+C3*h,
            s_add(s_axpy(A31*h, k1, y_cur), s_scale(A32*h, k2)), flags);
        const State k4 = rhs(t_cur+C4*h,
            s_add4(y_cur, s_scale(A41*h,k1), s_scale(A42*h,k2), s_scale(A43*h,k3)), flags);
        const State k5 = rhs(t_cur+C5*h,
            s_add4(y_cur, s_scale(A51*h,k1), s_scale(A52*h,k2),
                   s_add(s_scale(A53*h,k3), s_scale(A54*h,k4))), flags);
        const State k6 = rhs(t_cur+h,
            s_add4(y_cur, s_scale(A61*h,k1), s_scale(A62*h,k2),
                   s_add4(State{}, s_scale(A63*h,k3), s_scale(A64*h,k4), s_scale(A65*h,k5))), flags);

        // 5th-order solution
        State y_new;
        for (int i=0;i<12;++i)
            y_new[i] = y_cur[i] + h*(B1*k1[i]+B3*k3[i]+B4*k4[i]+B5*k5[i]+B6*k6[i]);

        const State k7 = rhs(t_cur+h, y_new, flags);   // FSAL

        // Error estimate
        State err;
        for (int i=0;i<12;++i)
            err[i] = h*(E1*k1[i]+E3*k3[i]+E4*k4[i]+E5*k5[i]+E6*k6[i]+E7*k7[i]);

        const double en = err_norm(err, y_cur, y_new, atol, rtol);

        if (en > 1.0) {
            // Reject step
            h *= std::max(minfac, safety * std::pow(en, -0.2));
            continue;
        }

        // ── Step accepted ────────────────────────────────────────────────
        const double t_new  = t_cur + h;
        const double ev_new = collision_value(y_new);

        // Event detection: value crosses zero going negative AND legs were separated
        const bool sign_change   = (ev_prev > 0.0) && (ev_new <= 0.0);
        const bool can_terminate = !flags.IMPACT;  // IMPACT==false means legs separated

        if (sign_change && can_terminate) {
            // Bisect using Hermite interpolation to locate crossing precisely
            double ta = t_cur, tb_ev = t_new;
            double va = ev_prev, vb = ev_new;
            State  ya = y_cur,  yb = y_new;
            (void)vb; (void)yb;

            for (int bi = 0; bi < 60; ++bi) {
                double tm    = 0.5*(ta + tb_ev);
                double theta = (tm - t_cur) / h;
                State  ym    = hermite(theta, h, y_cur, k1, y_new, k7);
                double vm    = collision_value(ym);
                if (std::abs(tb_ev - ta) < 1e-13) break;
                if (vm * va < 0.0) { tb_ev = tm; }
                else               { ta = tm; va = vm; ya = ym; }
            }

            // Dense output up to event time ta
            if (refine > 1) {
                const double seg_h = ta - t_cur;
                for (int r = 1; r < refine; ++r) {
                    double theta = (double)r / refine;
                    if (t_cur + theta*seg_h >= ta) break;
                    seg.t.push_back(t_cur + theta * seg_h);
                    seg.y.push_back(hermite(theta, seg_h, y_cur, k1, ya, k7));
                }
            }
            seg.t.push_back(ta);
            seg.y.push_back(ya);
            seg.event_hit = true;
            return seg;
        }

        // ── Dense output (Refine=15) ─────────────────────────────────────
        if (refine > 1) {
            for (int r = 1; r < refine; ++r) {
                double theta = (double)r / refine;
                seg.t.push_back(t_cur + theta * h);
                seg.y.push_back(hermite(theta, h, y_cur, k1, y_new, k7));
            }
        }
        seg.t.push_back(t_new);
        seg.y.push_back(y_new);

        // Update
        t_cur    = t_new;
        y_cur    = y_new;
        k1       = k7;          // FSAL
        ev_prev  = ev_new;
        impact_at_step_start = flags.IMPACT;

        // Step-size control
        h *= std::min(maxfac, std::max(minfac, safety * std::pow(en, -0.2)));
    }

    return seg;
}

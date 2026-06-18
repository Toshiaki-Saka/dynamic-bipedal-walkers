#include <iostream>
#include <fstream>
#include <iomanip>
#include <chrono>
#include "parameters.hpp"
#include "dynamics.hpp"
#include "ode45.hpp"

int main() {
    using namespace P;

    // ── Initial conditions (reference initial conditions) ────────────────────────────
    State q0{};
    q0[sX]    = 0.0;
    q0[sZ]    = 0.0;
    q0[sTh1]  = 0.0;
    q0[sTh2]  = -alfad;
    q0[sLw1]  = 0.0;
    q0[sLw2]  = 0.0;
    q0[sdX]   = 0.0;
    q0[sdZ]   = 0.0;
    q0[sdTh1] = 1.5;
    q0[sdTh2] = 1.5;
    q0[sdLw1] = 0.0;
    q0[sdLw2] = 0.0;

    // ── Simulation parameters ──────────────────────────────────────────────
    constexpr double T_START  = 0.0;
    constexpr double T_END    = 10.0;
    constexpr double RTOL     = 1e-12;
    constexpr double ATOL     = 1e-12;
    constexpr int    REFINE   = 15;
    constexpr int    MAX_SEGS = 100;

    // ── Output CSV ─────────────────────────────────────────────────────────
    std::ofstream csv("../data/output_cpp.csv");
    if (!csv) {
        std::cerr << "Cannot open output file.\n";
        return 1;
    }
    csv << std::setprecision(16);
    csv << "time,result_01,result_02,result_03,result_04,result_05,result_06,"
           "result_07,result_08,result_09,result_10,result_11,result_12\n";

    auto write_row = [&](double t, const State& y) {
        csv << t;
        for (int i = 0; i < 12; ++i) csv << ',' << y[i];
        csv << '\n';
    };

    // ── Main simulation loop (step-by-step time integration) ──────────────
    WalkerFlags flags;
    flags.RUN    = true;
    flags.OUT    = true;
    flags.IMPACT = true;
    flags.LOCK   = true;
    flags.TH_H0  = 0.0;
    flags.Timp   = 0.0;

    double t_span_start = T_START;
    State  q = q0;

    auto rhs_fn = [](double t, const State& y, WalkerFlags& fl) {
        return rimless_rhs(t, y, fl);
    };

    auto t_wall_start = std::chrono::high_resolution_clock::now();

    for (int seg = 0; seg < MAX_SEGS; ++seg) {
        if (t_span_start >= T_END) {
            std::cout << "Simulation complete!\n";
            break;
        }
        if (!flags.RUN) {
            std::cout << "========== Walker is Jumping!! ==========\n";
            break;
        }
        if (!flags.OUT) {
            std::cout << "========== Walker cannot walk!! ==========\n";
            break;
        }
        if (seg > 0) {
            std::printf("Segment %d  impact_time=%.6f\n", seg, t_span_start);
        }

        // Hip angle at start of this segment (for trajectory reference)
        flags.TH_H0  = q[sTh1] - q[sTh2];
        flags.IMPACT  = true;   // reset: new segment starts fresh

        OdeSegment res = ode45_integrate(
            rhs_fn, t_span_start, T_END, q, flags,
            RTOL, ATOL, REFINE);

        // Write all output points
        for (size_t i = 0; i < res.t.size(); ++i) {
            write_row(res.t[i], res.y[i]);
        }

        if (res.t.empty()) {
            std::cerr << "ODE returned empty result at t=" << t_span_start << "\n";
            break;
        }

        t_span_start = res.t.back();
        q            = res.y.back();

        if (!res.event_hit) {
            // Reached T_END without collision
            std::cout << "Reached T_END.\n";
            break;
        }

        // Post-impact state update
        flags.Timp = t_span_start;
        q = change(q);
    }

    csv.close();
    auto t_wall_end = std::chrono::high_resolution_clock::now();
    double elapsed  = std::chrono::duration<double>(t_wall_end - t_wall_start).count();
    std::printf("Elapsed: %.3f s\n", elapsed);
    std::cout << "Output written to data/output_cpp.csv\n";
    return 0;
}

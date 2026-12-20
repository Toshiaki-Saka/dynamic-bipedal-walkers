// main.cpp
// Kneed underactuated biped climbing a staircase (model 6).
//
// usage: stair_walker [--rise H] [--tread D] [--steps N]
//                     [--approach N] [--exit N] [--quiet]
//
// Exit code: 0 = the robot walked the whole course,
//            1 = it tripped / fell (the CSV files still hold the motion up to
//                that moment), 2 = bad arguments.

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "simulation.hpp"
#include "gait_table.hpp"

using namespace robot;

static void usage()
{
    std::cerr << "usage: stair_walker [--rise H] [--tread D] [--steps N]"
                 " [--approach N] [--exit N] [--quiet]\n";
}

static std::ofstream openCsv(const std::string& name, const std::string& header)
{
    std::ofstream f(name);
    if (!f) { std::cerr << "cannot write " << name << "\n"; std::exit(2); }
    f << std::setprecision(12) << header << "\n";
    return f;
}

int main(int argc, char** argv)
{
    Scenario sc = defaultScenario();
    bool quiet = false;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--quiet") { quiet = true; continue; }
        if (i + 1 >= argc) { usage(); return 2; }
        char* end = nullptr;
        const double v = std::strtod(argv[++i], &end);
        if (end == argv[i] || *end != '\0' || !(v >= 0.0 && v < 1e4)) { usage(); return 2; }
        if      (a == "--rise")               sc.stairs.rise  = v;
        else if (a == "--tread" && v > 0.0)   sc.stairs.tread = v;
        else if (a == "--steps")              sc.stairs.n     = static_cast<int>(v);
        else if (a == "--approach")           sc.n_approach   = static_cast<int>(v);
        else if (a == "--exit")               sc.n_exit       = static_cast<int>(v);
        else { usage(); return 2; }
    }

    std::vector<Sample> samples;
    const SimResult r = simulate(sc, [&](const Sample& s) { samples.push_back(s); });

    // --- time series ---
    auto fr = openCsv("result.csv",
        "time,result_0,result_1,result_2,result_3,result_4,result_5,"
        "result_6,result_7,result_8,result_9,result_10,result_11");
    auto fl = openCsv("lambda.csv", "time,l1,l2,l3,l4");
    auto fu = openCsv("input.csv",  "time,u1,u2,u3");
    auto fp = openCsv("phase.csv",  "time,step,phase,h_stance,clearance,energy");
    for (const Sample& s : samples) {
        fr << s.t; for (int j = 0; j < STATE_DIM; ++j) fr << ',' << s.q(j);      fr << '\n';
        fl << s.t; for (int j = 0; j < 4; ++j)         fl << ',' << s.lambda(j); fl << '\n';
        fu << s.t; for (int j = 0; j < 3; ++j)         fu << ',' << s.u(j);      fu << '\n';
        fp << s.t << ',' << s.step << ',' << s.phase << ',' << s.h_stance
           << ',' << s.clearance << ',' << s.energy << '\n';
    }

    // --- per-step summary and terrain ---
    auto fs = openCsv("steps.csv",
        "step,t_touchdown,period,x_land,h_land,rise,speed,t_double,min_clearance,"
        "mu,min_normal,max_torque,impulse_front,impulse_rear,E_before,E_after");
    for (const StepInfo& s : r.steps)
        fs << s.index << ',' << s.t_touchdown << ',' << s.period << ',' << s.x_land << ','
           << s.h_land << ',' << s.rise << ',' << s.speed << ',' << s.t_double << ','
           << s.min_clearance << ',' << s.mu << ',' << s.min_normal << ',' << s.max_torque << ','
           << s.impulse_front << ',' << s.impulse_rear << ',' << s.E_before << ',' << s.E_after << '\n';
    openCsv("terrain.csv", "x0,rise,tread,n")
        << r.stairs.x0 << ',' << r.stairs.rise << ',' << r.stairs.tread << ',' << r.stairs.n << '\n';

    if (!quiet) {
        std::cout << "step  height[m]  period[s]  DLS[s]  speed[m/s]  clearance[m]  mu    torque[Nm]\n"
                  << std::fixed;
        for (const StepInfo& s : r.steps)
            std::cout << std::setw(4) << s.index
                      << std::setw(11) << std::setprecision(3) << s.h_land
                      << std::setw(11) << s.period << std::setw(8) << s.t_double
                      << std::setw(12) << s.speed  << std::setw(14) << s.min_clearance
                      << std::setw(6)  << std::setprecision(2) << s.mu
                      << std::setw(14) << std::setprecision(1) << s.max_torque << '\n';
    }
    std::cout << std::defaultfloat << std::setprecision(6)
              << "rise " << r.stairs.rise << " m, tread " << r.stairs.tread << " m, "
              << r.stairs.n << " steps: " << r.message << " (t = " << r.t_end << " s)\n";
    return r.ok ? 0 : 1;
}

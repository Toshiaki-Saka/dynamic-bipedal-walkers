// main.cpp
// Running of the kneed biped with torso and arms (model 8).
//
// usage: biped_runner [--speed V] [--v0 V] [--steps N] [--arm A] [--quiet]
//
//   --speed V   target speed [m/s], 2.5 to 3.5 (default 3.0)
//   --v0 V      forward speed at the start [m/s] (default: the target speed)
//   --arm A     arm swing amplitude [rad]; > 0 opposite to the leg of the same
//               side, < 0 together with it, 0 arms held still
//
// The run starts at the top of a flight phase.
// Exit code: 0 = all steps completed, 1 = the robot tripped / fell (the CSV
// files hold the motion up to that moment), 2 = bad arguments.

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "simulation.hpp"
#include "gait_table.hpp"

using namespace robot;

static constexpr double kStartHeight = 0.045;   // clearance of the landing foot at the start [m]

static int usage()
{
    std::cerr << "usage: biped_runner [--speed V (2.5 to 3.5)] [--v0 V] [--steps N] [--arm A] [--quiet]\n";
    return 2;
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
    double speed = 3.0, v0 = -1.0, arm = 0.0;
    int n_steps = 20;
    bool quiet = false, has_arm = false;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--quiet") { quiet = true; continue; }
        if (i + 1 >= argc) return usage();
        char* end = nullptr;
        const double v = std::strtod(argv[++i], &end);
        if (end == argv[i] || *end != '\0') return usage();
        if      (a == "--speed" && v >= speed_min && v <= speed_max) speed = v;
        else if (a == "--v0"    && v >= 0.0 && v <= 10.0)            v0 = v;
        else if (a == "--steps" && v >= 1.0 && v <= 1e4)             n_steps = static_cast<int>(v);
        else if (a == "--arm"   && std::abs(v) <= 1.5)               { arm = v; has_arm = true; }
        else return usage();
    }
    RunParam rp = gaitFor(speed);
    if (has_arm) rp.arm = arm;
    if (v0 < 0.0) v0 = speed;

    std::vector<Sample> samples;
    const SimResult r = simulate(rp, n_steps, v0, kStartHeight,
                                 [&](const Sample& s) { samples.push_back(s); });

    // --- time series ---
    std::string header = "time";
    for (int j = 0; j < STATE_DIM; ++j) header += ",result_" + std::to_string(j);
    auto fr = openCsv("result.csv", header);
    auto fl = openCsv("lambda.csv", "time,l1,l2");
    auto fu = openCsv("input.csv",  "time,u1,u2,u3,u4,u5,u6");
    auto fp = openCsv("phase.csv",  "time,step,phase,side,clearance1,clearance2,energy,"
                                    "com_x,com_y,com_vx,com_vy,yaw_moment");
    for (const Sample& s : samples) {
        fr << s.t; for (int j = 0; j < STATE_DIM; ++j) fr << ',' << s.q(j); fr << '\n';
        fl << s.t << ',' << s.lambda(0) << ',' << s.lambda(1) << '\n';
        fu << s.t; for (int j = 0; j < NU; ++j) fu << ',' << s.u(j); fu << '\n';
        fp << s.t << ',' << s.step << ',' << s.phase << ',' << s.side << ','
           << s.clear1 << ',' << s.clear2 << ',' << s.energy << ',' << s.com(0) << ','
           << s.com(1) << ',' << s.vcom(0) << ',' << s.vcom(1) << ',' << s.yaw << '\n';
    }

    // --- per-step summary ---
    auto fs = openCsv("steps.csv", "step,t_touchdown,period,length,speed,t_stance,t_flight,"
                                   "peak_force,mu,knee_max,max_torque,max_power,work_leg,work_arm,"
                                   "cot,com_range,foot_rise,min_clearance,yaw_peak,yaw_rms,"
                                   "mu_twist,impact_loss");
    for (const StepInfo& s : r.steps)
        fs << s.index << ',' << s.t_touchdown << ',' << s.period << ',' << s.length << ','
           << s.speed << ',' << s.t_stance << ',' << s.t_flight << ',' << s.peak_force << ','
           << s.mu << ',' << s.knee_max << ',' << s.max_torque << ',' << s.max_power << ','
           << s.work_leg << ',' << s.work_arm << ',' << s.cot << ',' << s.com_range << ','
           << s.foot_rise << ',' << s.min_clearance << ',' << s.yaw_peak << ',' << s.yaw_rms << ','
           << s.mu_twist << ',' << s.impact_loss << '\n';

    if (!quiet) {
        std::cout << "step  period[s]  length[m]  speed[m/s]  stance[s]  flight[s]"
                     "  peak force[BW]  torque[Nm]     CoT\n" << std::fixed;
        for (const StepInfo& s : r.steps)
            std::cout << std::setw(4) << s.index << std::setprecision(3)
                      << std::setw(11) << s.period << std::setw(11) << s.length
                      << std::setw(12) << s.speed  << std::setw(11) << s.t_stance
                      << std::setw(11) << s.t_flight << std::setprecision(2)
                      << std::setw(16) << s.peak_force << std::setprecision(1)
                      << std::setw(12) << s.max_torque << std::setprecision(3)
                      << std::setw(8)  << s.cot << '\n';
    }
    std::cout << std::defaultfloat << std::setprecision(6) << "target " << speed << " m/s: "
              << r.message << " (t = " << r.t_end << " s)\n";
    return r.ok ? 0 : 1;
}

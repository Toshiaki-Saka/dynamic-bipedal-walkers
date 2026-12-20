// main.cpp
// Kneed underactuated biped with a torso and swinging arms (model 7).
//
// usage: arm_swing_walker [--arm A] [--mu MU] [--steps N] [--fixed-gait] [--quiet]
//        arm_swing_walker --sweep
//
//   --arm A       arm swing amplitude [rad]; > 0 opposite to the leg of the same
//                 side, < 0 together with it, 0 arms held still
//   --mu MU       friction coefficient of the floor (only used for twisting slip)
//   --fixed-gait  use the gait that was optimised with the arms held still
//   --sweep       vary the amplitude for both gaits and write arm_sweep.csv
//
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

static void usage()
{
    std::cerr << "usage: arm_swing_walker [--arm A] [--mu MU] [--steps N] [--fixed-gait] [--quiet]\n"
                 "       arm_swing_walker --sweep\n";
}

static std::ofstream openCsv(const std::string& name, const std::string& header)
{
    std::ofstream f(name);
    if (!f) { std::cerr << "cannot write " << name << "\n"; std::exit(2); }
    f << std::setprecision(12) << header << "\n";
    return f;
}

static const char* kStepHeader =
    "period,length,speed,t_double,min_clearance,mu,min_normal,max_torque,"
    "work_leg,work_arm,cot,com_range,yaw_peak,yaw_rms,mu_twist,twist,impact_loss";

static void writeStep(std::ostream& f, const StepInfo& s)
{
    f << s.period << ',' << s.length << ',' << s.speed << ',' << s.t_double << ','
      << s.min_clearance << ',' << s.mu << ',' << s.min_normal << ',' << s.max_torque << ','
      << s.work_leg << ',' << s.work_arm << ',' << s.cot << ',' << s.com_range << ','
      << s.yaw_peak << ',' << s.yaw_rms << ',' << s.mu_twist << ',' << s.twist << ',' << s.impact_loss;
}

// Friction coefficient of the sweep: low enough for the stance foot to slip.
static constexpr double kSweepMu = 0.25;

static int sweep()
{
    auto f = openCsv("arm_sweep.csv", std::string("gait,arm,ok,") + kStepHeader);
    const GaitParam gaits[2] = { gaitSwing(), gaitFixed() };
    const char* names[2] = { "swing", "fixed" };
    for (int k = 0; k < 2; ++k)
        for (int i = -20; i <= 20; ++i) {
            GaitParam gp = gaits[k];
            gp.arm = 0.05*i;
            const SimResult r = simulate(gp, 40, { kSweepMu });
            f << names[k] << ',' << gp.arm << ',' << r.ok << ',';
            writeStep(f, r.ok ? r.steps.back() : StepInfo{});
            f << '\n';
        }
    std::cout << "Wrote arm_sweep.csv\n";
    return 0;
}

int main(int argc, char** argv)
{
    GaitParam gp = gaitSwing();
    Floor floor;
    int n_steps = 12;
    bool quiet = false, has_arm = false;
    double arm = 0.0;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--sweep")      return sweep();
        if (a == "--quiet")      { quiet = true; continue; }
        if (a == "--fixed-gait") { gp = gaitFixed(); continue; }
        if (i + 1 >= argc) { usage(); return 2; }
        char* end = nullptr;
        const double v = std::strtod(argv[++i], &end);
        if (end == argv[i] || *end != '\0') { usage(); return 2; }
        if      (a == "--arm"   && std::abs(v) <= 1.5)     { arm = v; has_arm = true; }
        else if (a == "--mu"    && v > 0.0 && v <= 2.0)    floor.mu = v;
        else if (a == "--steps" && v >= 1.0 && v <= 1e4)   n_steps = static_cast<int>(v);
        else { usage(); return 2; }
    }
    if (has_arm) gp.arm = arm;

    std::vector<Sample> samples;
    const SimResult r = simulate(gp, n_steps, floor, [&](const Sample& s) { samples.push_back(s); });

    // --- time series ---
    std::string header = "time";
    for (int j = 0; j < STATE_DIM; ++j) header += ",result_" + std::to_string(j);
    auto fr = openCsv("result.csv", header);
    auto fl = openCsv("lambda.csv", "time,l1,l2,l3,l4");
    auto fu = openCsv("input.csv",  "time,u1,u2,u3,u4,u5,u6");
    auto fp = openCsv("phase.csv",  "time,step,phase,clearance,energy,com_height,yaw_moment,twist");
    for (const Sample& s : samples) {
        fr << s.t; for (int j = 0; j < STATE_DIM; ++j) fr << ',' << s.q(j);      fr << '\n';
        fl << s.t; for (int j = 0; j < 4; ++j)         fl << ',' << s.lambda(j); fl << '\n';
        fu << s.t; for (int j = 0; j < NU; ++j)        fu << ',' << s.u(j);      fu << '\n';
        fp << s.t << ',' << s.step << ',' << s.phase << ',' << s.clearance << ','
           << s.energy << ',' << s.com << ',' << s.yaw << ',' << s.twist << '\n';
    }

    // --- per-step summary ---
    auto fs = openCsv("steps.csv", std::string("step,t_touchdown,") + kStepHeader);
    for (const StepInfo& s : r.steps) {
        fs << s.index << ',' << s.t_touchdown << ',';
        writeStep(fs, s);
        fs << '\n';
    }

    if (!quiet) {
        std::cout << "step  period[s]  length[m]  speed[m/s]  DLS[s]     CoT  arm work[J]"
                     "  torque[Nm]  mu_twist  twist[deg]\n" << std::fixed;
        for (const StepInfo& s : r.steps)
            std::cout << std::setw(4) << s.index << std::setprecision(3)
                      << std::setw(11) << s.period << std::setw(11) << s.length
                      << std::setw(12) << s.speed  << std::setw(8)  << s.t_double
                      << std::setprecision(4) << std::setw(8) << s.cot
                      << std::setprecision(3) << std::setw(13) << s.work_arm
                      << std::setprecision(1) << std::setw(12) << s.max_torque
                      << std::setprecision(2) << std::setw(10) << s.mu_twist
                      << std::setw(12) << s.twist*180.0/3.14159265358979 << '\n';
    }
    std::cout << std::defaultfloat << std::setprecision(6) << "arm amplitude " << gp.arm
              << " rad: " << r.message << " (t = " << r.t_end << " s)\n";
    return r.ok ? 0 : 1;
}

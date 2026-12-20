// main.cpp
// Three-dimensional running of the kneed biped with torso and arms (model 9).
//
// usage: biped_runner_3d [--speed V] [--v0 V] [--steps N] [--arm A]
//                        [--push J] [--push-step N] [--quiet]
//
//   --speed V      target speed [m/s] (range: see gait_table.hpp, default 3.0)
//   --v0 V         forward speed at the start [m/s] (default: the target speed)
//   --arm A        arm swing amplitude [rad]; > 0 opposite to the leg of the same
//                  side, < 0 together with it, 0 arms held still
//   --push J       sideways push [N s], > 0 to the left
//   --push-step N  the push acts at the takeoff of this step (default 8)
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
    std::cerr << "usage: biped_runner_3d [--speed V (" << speed_min << " to " << speed_max
              << ")] [--v0 V] [--steps N] [--arm A]\n"
                 "                       [--push J] [--push-step N] [--quiet]\n";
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
    Push push{ 8, 0.0 };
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
        else if (a == "--push"  && std::abs(v) <= 100.0)             push.impulse = v;
        else if (a == "--push-step" && v >= 1.0 && v <= 1e4)         push.step = static_cast<int>(v);
        else return usage();
    }
    RunParam rp = gaitFor(speed);
    if (has_arm) rp.arm = arm;
    if (v0 < 0.0) v0 = speed;

    std::vector<Sample> samples;
    const SimResult r = simulate(rp, n_steps, v0, kStartHeight, push,
                                 [&](const Sample& s) { samples.push_back(s); });

    // --- time series ---
    std::string header = "time";
    for (int j = 0; j < STATE_DIM; ++j) header += ",result_" + std::to_string(j);
    auto fr = openCsv("result.csv", header);
    auto fl = openCsv("lambda.csv", "time,fx,fy,fz,mz");
    auto fu = openCsv("input.csv",  "time,knee1,hip1_x,hip1_y,hip1_z,hip2_x,hip2_y,hip2_z,knee2,"
                                    "shoulder1,shoulder2");
    auto fp = openCsv("phase.csv",  "time,step,phase,side,clearance1,clearance2,energy,"
                                    "com_x,com_y,com_z,com_vx,com_vy,com_vz,H_x,H_y,H_z");
    auto fk = openCsv("links.csv",  "time,tip1_x,tip1_y,tip1_z,knee1_x,knee1_y,knee1_z,"
                                    "hip1_x,hip1_y,hip1_z,hip2_x,hip2_y,hip2_z,"
                                    "knee2_x,knee2_y,knee2_z,tip2_x,tip2_y,tip2_z,"
                                    "shoulder1_x,shoulder1_y,shoulder1_z,"
                                    "shoulder2_x,shoulder2_y,shoulder2_z,"
                                    "hand1_x,hand1_y,hand1_z,hand2_x,hand2_y,hand2_z");
    for (const Sample& s : samples) {
        fr << s.t; for (int j = 0; j < STATE_DIM; ++j) fr << ',' << s.q(j); fr << '\n';
        fl << s.t; for (int j = 0; j < NC; ++j) fl << ',' << s.lambda(j);   fl << '\n';
        fu << s.t; for (int j = 0; j < NU; ++j) fu << ',' << s.u(j);        fu << '\n';
        fp << s.t << ',' << s.step << ',' << s.phase << ',' << s.side << ','
           << s.clear1 << ',' << s.clear2 << ',' << s.energy;
        for (const Vec3* v : { &s.com, &s.vcom, &s.H })
            for (int j = 0; j < 3; ++j) fp << ',' << (*v)(j);
        fp << '\n';

        const Kin kin(s.q, s.side);
        Coef hand1 = shoulderPoint1(s.side), hand2 = shoulderPoint2(s.side);
        hand1(E_A1) = -La;
        hand2(E_A2) = -La;
        fk << s.t;
        for (const Coef& c : { point(0, 0, 0, 0), kneePoint1(), hipPoint1(), hipPoint2(s.side),
                               kneePoint2(s.side), tipPoint2(s.side), shoulderPoint1(s.side),
                               shoulderPoint2(s.side), hand1, hand2 }) {
            const Vec3 p = kin.pos(c);
            fk << ',' << p.x() << ',' << p.y() << ',' << p.z();
        }
        fk << '\n';
    }

    // --- per-step summary ---
    auto fs = openCsv("steps.csv", "step,t_touchdown,period,length,speed,t_stance,t_flight,"
                                   "peak_force,mu,knee_max,max_torque,max_power,work_leg,work_arm,"
                                   "cot,com_range,foot_rise,min_clearance,twist_peak,mu_twist,"
                                   "impact_loss,yaw_max,yaw_range,roll_max,com_y,foot_y,foot_tilt,"
                                   "leg_gap");
    for (const StepInfo& s : r.steps) {
        fs << s.index;
        for (double v : { s.t_touchdown, s.period, s.length, s.speed, s.t_stance, s.t_flight,
                          s.peak_force, s.mu, s.knee_max, s.max_torque, s.max_power, s.work_leg,
                          s.work_arm, s.cot, s.com_range, s.foot_rise, s.min_clearance,
                          s.twist_peak, s.mu_twist, s.impact_loss, s.yaw_max, s.yaw_range,
                          s.roll_max, s.com_y, s.foot_y, s.foot_tilt, s.leg_gap })
            fs << ',' << v;
        fs << '\n';
    }

    if (!quiet) {
        constexpr double deg = 180.0/3.14159265358979;
        std::cout << "step  period[s]  speed[m/s]  flight[s]  peak force[BW]     CoT"
                     "  yaw[deg]  roll[deg]  CoM y[cm]  foot y[cm]\n" << std::fixed;
        for (const StepInfo& s : r.steps)
            std::cout << std::setw(4) << s.index << std::setprecision(3)
                      << std::setw(11) << s.period << std::setw(12) << s.speed
                      << std::setw(11) << s.t_flight << std::setprecision(2)
                      << std::setw(16) << s.peak_force << std::setprecision(3)
                      << std::setw(8)  << s.cot << std::setprecision(1)
                      << std::setw(10) << s.yaw_max*deg << std::setw(11) << s.roll_max*deg
                      << std::setw(11) << 100*s.com_y << std::setw(12) << 100*s.foot_y << '\n';
    }
    std::cout << std::defaultfloat << std::setprecision(6) << "target " << speed << " m/s: "
              << r.message << " (t = " << r.t_end << " s)\n";
    return r.ok ? 0 : 1;
}

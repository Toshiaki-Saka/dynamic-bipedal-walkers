// main.cpp
// Backflip on the spot of the kneed biped with torso and arms (model 10).
//
// usage: biped_backflip [--push-x J] [--push-y J] [--twist W] [--floor H]
//                       [--time T] [--quiet]
//
//   --push-x J, --push-y J   impulse on the whole body at takeoff [N s]
//                            (x: forward, y: to the left)
//   --twist W                yaw rate added to the whole body at takeoff [rad/s]
//   --floor H                height of the floor at the landing [m]; the
//                            controller does not know it
//   --time T                 duration of the simulation [s] (default 3.5)
//
// Exit code: 0 = landed and standing still, 1 = failed (the CSV files hold the
// motion up to that moment), 2 = bad arguments.

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "simulation.hpp"
#include "motion.hpp"

using namespace robot;

static int usage()
{
    std::cerr << "usage: biped_backflip [--push-x J] [--push-y J] [--twist W] [--floor H]\n"
                 "                      [--time T] [--quiet]\n";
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
    Setup su;
    su.t_end = 3.5;
    bool quiet = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--quiet") { quiet = true; continue; }
        if (i + 1 >= argc) return usage();
        char* end = nullptr;
        const double v = std::strtod(argv[++i], &end);
        if (end == argv[i] || *end != '\0') return usage();
        if      (a == "--push-x" && std::abs(v) <= 100.0)   su.push.x() = v;
        else if (a == "--push-y" && std::abs(v) <= 100.0)   su.push.y() = v;
        else if (a == "--twist"  && std::abs(v) <= 20.0)    su.twist = v;
        else if (a == "--floor"  && std::abs(v) <= 0.5)     su.floor = v;
        else if (a == "--time"   && v >= 0.1 && v <= 60.0)  su.t_end = v;
        else return usage();
    }

    std::vector<Sample> samples;
    const Result r = simulate(backflip(), su, [&](const Sample& s) { samples.push_back(s); });

    // --- time series ---
    std::string header = "time";
    for (int j = 0; j < STATE_DIM; ++j) header += ",result_" + std::to_string(j);
    auto fr = openCsv("result.csv", header);
    auto fu = openCsv("input.csv",  "time,knee1,hip1_x,hip1_y,hip1_z,hip2_x,hip2_y,hip2_z,knee2,"
                                    "shoulder1,shoulder2,ankle1_x,ankle1_y,ankle2_x,ankle2_y");
    auto fl = openCsv("lambda.csv", "time,fx1,fy1,fz1,mz1,fx2,fy2,fz2,mz2,"
                                    "cop1_x,cop1_y,cop2_x,cop2_y");
    auto fp = openCsv("phase.csv",  "time,phase,feet,energy,clearance,"
                                    "com_x,com_y,com_z,com_vx,com_vy,com_vz,H_x,H_y,H_z");
    auto fk = openCsv("links.csv",  "time,ankle1_x,ankle1_y,ankle1_z,knee1_x,knee1_y,knee1_z,"
                                    "hip1_x,hip1_y,hip1_z,hip2_x,hip2_y,hip2_z,"
                                    "knee2_x,knee2_y,knee2_z,ankle2_x,ankle2_y,ankle2_z,"
                                    "shoulder1_x,shoulder1_y,shoulder1_z,"
                                    "shoulder2_x,shoulder2_y,shoulder2_z,"
                                    "hand1_x,hand1_y,hand1_z,hand2_x,hand2_y,hand2_z");
    for (const Sample& s : samples) {
        fr << s.t; for (int j = 0; j < STATE_DIM; ++j) fr << ',' << s.q(j);  fr << '\n';
        fu << s.t; for (int j = 0; j < NU2; ++j) fu << ',' << s.a(j);        fu << '\n';
        fl << s.t; for (int j = 0; j < 8; ++j) fl << ',' << s.lambda(j);
        for (int j = 0; j < 4; ++j) fl << ',' << s.cop(j);                   fl << '\n';
        fp << s.t << ',' << s.phase << ',' << s.feet << ',' << s.energy << ',' << s.clearance;
        for (const Vec3* v : { &s.com, &s.vcom, &s.H })
            for (int j = 0; j < 3; ++j) fp << ',' << (*v)(j);
        fp << '\n';

        const Kin kin(s.q, 1);
        Coef hand1 = shoulderPoint1(1), hand2 = shoulderPoint2(1);
        hand1(E_A1) = -La;
        hand2(E_A2) = -La;
        fk << s.t;
        for (const Coef& c : { point(0, 0, 0, 0), kneePoint1(), hipPoint1(), hipPoint2(1),
                               kneePoint2(1), tipPoint2(1), shoulderPoint1(1), shoulderPoint2(1),
                               hand1, hand2 }) {
            const Vec3 p = kin.pos(c);
            fk << ',' << p.x() << ',' << p.y() << ',' << p.z();
        }
        fk << '\n';
    }

    // --- summary ---
    const double t_flight = r.t_land > 0 ? r.t_land - r.t_takeoff : 0.0;
    auto fs = openCsv("summary.csv", "t_takeoff,t_flight,rise,H_takeoff,rate_max,torso_land,dx,dy,"
                                     "peak_takeoff,peak_land,max_torque,max_ankle,max_power,work,mu,"
                                     "clearance,impact_loss,landings");
    fs << r.t_takeoff << ',' << t_flight << ',' << r.rise << ',' << r.H_takeoff << ',' << r.rate_max
       << ',' << r.torso_land << ',' << r.dx << ',' << r.dy << ',' << r.peak_takeoff << ','
       << r.peak_land << ',' << r.max_torque << ',' << r.max_ankle << ',' << r.max_power << ','
       << r.work << ',' << r.mu << ',' << r.clearance << ',' << r.impact_loss << ',' << r.landings << '\n';

    if (!quiet && r.t_takeoff > 0) {
        constexpr double deg = 180.0/pi;
        std::cout << std::fixed << std::setprecision(2)
                  << "takeoff at " << r.t_takeoff << " s, flight " << t_flight << " s\n"
                  << "CoM rises " << 100*r.rise << " cm above standing\n"
                  << "fastest rotation of the torso " << r.rate_max*deg << " deg/s\n"
                  << "feet land " << 100*r.dx << " cm forward, " << 100*r.dy << " cm to the left\n"
                  << "peak vertical force " << r.peak_takeoff << " (takeoff), " << r.peak_land
                  << " (landing) x weight\n"
                  << "largest joint torque " << r.max_torque << " N m, power " << r.max_power << " W\n";
    }
    std::cout << std::defaultfloat << std::setprecision(6)
              << r.message << " (t = " << r.t_end << " s)\n";
    return r.ok ? 0 : 1;
}

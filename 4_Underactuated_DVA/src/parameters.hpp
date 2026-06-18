#pragma once
#include <array>
#include <Eigen/Dense>

using State  = std::array<double, 12>;
using Vec4   = Eigen::Matrix<double, 4, 1>;
using Vec6   = Eigen::Matrix<double, 6, 1>;
using Mat6   = Eigen::Matrix<double, 6, 6>;
using Mat46  = Eigen::Matrix<double, 4, 6>;

// Physical parameters for the DVA-equipped underactuated biped.
namespace P {
    inline constexpr double mh    = 10.0;
    inline constexpr double m     = 5.0;
    inline constexpr double mw    = 2.5;
    inline constexpr double ml    = m - mw;      // 2.5
    inline constexpr double L     = 1.0;
    inline constexpr double a     = 0.5;
    inline constexpr double b     = L - a;        // 0.5
    inline constexpr double R     = 0.178;
    inline constexpr double L0    = a;
    inline constexpr double pi    = 3.1415;       // (kept to reproduce the original numeric value)
    inline constexpr double Ih    = 1.0e-3;
    inline constexpr double I0    = 1.0e-3;
    inline constexpr double phi   = 0.0;
    inline constexpr double g     = 9.81;
    inline constexpr double k     = 50.0;
    inline constexpr double c     = 10.0;
    inline constexpr double Kd    = 100.0;
    inline constexpr double Kp    = 2500.0;
    inline constexpr double alfad = 30.0 * pi / 180.0;   // ~0.52358333...
    inline constexpr double Tset  = 0.5;
    inline constexpr double EPS   = 1.0e-8;
}

// State-vector indices (0-based)
enum StateIndex {
    sX=0,  sZ=1,  sTh1=2,  sTh2=3,  sLw1=4,  sLw2=5,
    sdX=6, sdZ=7, sdTh1=8, sdTh2=9, sdLw1=10, sdLw2=11
};

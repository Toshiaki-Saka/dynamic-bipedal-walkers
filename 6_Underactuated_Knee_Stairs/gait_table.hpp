#pragma once
// gait_table.hpp
// Default staircase and gait parameters.
//
// The gait parameters were found numerically (CMA-ES, raising the step height
// gradually from level ground).  They are not taken from a paper.

#include "simulation.hpp"

namespace robot {

inline Scenario defaultScenario()
{
    Scenario s;
    s.stairs.rise  = 0.10;   // [m]
    s.stairs.tread = 0.50;   // [m]
    s.stairs.n     = 6;
    s.n_approach   = 2;
    s.n_exit       = 3;
    s.stride       = 0.50;   // [m]
    s.foothold     = 0.07;   // [m]

    //           k_stance k_land k_lift  T_stance T_hip  T_swing   T1     T2       u1       u2       u3
    s.flat  = { 0.0248, 0.4967, 0.8748, 0.3777, 0.4661, 0.4969, 0.0242, 0.0657, -13.236,  11.268,  -1.377 };   // level -> level
    s.enter = { 0.0010, 0.8600, 0.7922, 0.3792, 0.4197, 0.4733, 0.0054, 0.0349, -15.113,   0.113,  -4.897 };   // level -> up
    s.climb = { 0.0244, 0.8704, 0.0551, 0.3896, 0.3226, 0.4876, 0.0330, 0.0864,   5.323,  17.301, -17.400 };   // up    -> up
    s.leave = { 0.0041, 0.4225, 0.4082, 0.3453, 0.6103, 0.4503, 0.0084, 0.0408,   8.728,  29.603, -16.599 };   // up    -> level
    return s;
}

} // namespace robot

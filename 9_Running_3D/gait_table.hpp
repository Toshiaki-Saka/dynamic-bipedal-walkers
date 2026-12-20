#pragma once
// gait_table.hpp
// Running gait found by a numerical search (CMA-ES) at 3.0 m/s, started from the
// 3.0 m/s gait of model 8.  The cost function is evaluated for seven runs with
// different starting speeds, foot heights and sideways pushes, so the gait also
// recovers from disturbances.  It is an example of a gait that works, not a
// proven optimum.  Other target speeds use the same parameters.

#include "parameter.hpp"

namespace robot {

constexpr double speed_min = 2.5, speed_max = 3.1;    // usable target speeds [m/s]

inline RunParam gaitFor(double speed)
{
    //       speed  knee_land thigh_land T_land  K1        K2        D       k_thigh k_spring
    return { speed, 0.6433, -0.5137, 0.1694, 113.9910, 161.0553, 5.4352, 0.2790, 63.1376,
    //       thigh_trail knee_trail T_trail   thigh_swing knee_swing T_swing
             -0.2655, 1.3970, 0.1887,         -0.6533, 1.4048, 0.1988,
    //       torso   T_torso  arm     T_arm
             0.2856, 0.2719,  0.3796, 0.2110,
    //       roll_land roll_swing k_vy  k_y
             -0.0573, -0.0275,  0.2028, 0.0463 };
}

} // namespace robot

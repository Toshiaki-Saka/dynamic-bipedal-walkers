#pragma once
// gait_table.hpp
// Running gaits found by a numerical search (CMA-ES) at 2.5, 3.0 and 3.5 m/s,
// the outer two started from the 3.0 m/s result.  The cost function is
// evaluated for five different starts (speed -0.9 to +0.4 m/s, foot clearance 4 to
// 12 cm), so the gaits also recover from disturbances.  Speeds in between are
// interpolated.
// They are examples of gaits that work, not proven optima.

#include <algorithm>
#include "parameter.hpp"

namespace robot {

constexpr double speed_min = 2.5, speed_max = 3.5;   // range of the table [m/s]

inline RunParam gaitFor(double speed)
{
    constexpr int NP = 18;
    // knee_land thigh_land T_land  K1  K2  D   k_thigh k_spring
    // thigh_trail knee_trail T_trail   thigh_swing knee_swing T_swing
    // torso T_torso   arm T_arm
    static constexpr double tab[3][NP] = {
        { 0.6594, -0.5204, 0.1719, 97.1288, 137.6314, 4.0406, 0.3439, 63.1599,
          -0.2088, 1.5581, 0.1910, -0.7112, 1.4657, 0.2526, 0.3024, 0.2888, 0.2735, 0.2988 },
        { 0.6775, -0.5539, 0.1675, 104.8644, 138.1116, 4.6098, 0.3015, 56.2012,
          -0.2613, 1.4788, 0.1862, -0.7224, 1.4674, 0.2314, 0.3196, 0.2716, 0.2888, 0.2686 },
        { 0.6562, -0.5701, 0.1770, 99.3670, 113.1151, 4.7987, 0.2663, 63.5042,
          -0.3406, 1.5006, 0.2032, -0.7850, 1.4854, 0.2295, 0.3370, 0.2685, 0.2877, 0.2541 } };
    const double s = (std::clamp(speed, speed_min, speed_max) - speed_min)/0.5;
    const int    i = s < 1.0 ? 0 : 1;
    double v[NP];
    for (int k = 0; k < NP; ++k) v[k] = tab[i][k] + (s - i)*(tab[i+1][k] - tab[i][k]);
    return { speed, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10],
             v[11], v[12], v[13], v[14], v[15], v[16], v[17] };
}

} // namespace robot

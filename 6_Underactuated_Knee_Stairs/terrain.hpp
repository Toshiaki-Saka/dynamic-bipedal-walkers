#pragma once
// terrain.hpp
// Staircase geometry:  flat floor -> n risers of height H, spacing D -> flat top.

#include <algorithm>
#include <cmath>

namespace robot {

struct Stairs {
    double x0    = 0.0;   // x of the first riser [m]
    double rise  = 0.0;   // riser height H [m]
    double tread = 1.0;   // tread depth  D [m]
    int    n     = 0;     // number of risers

    /// Number of risers located at or before x.
    int level(double x) const {
        if (n == 0 || x < x0) return 0;
        return std::min(n, 1 + static_cast<int>(std::floor((x - x0) / tread)));
    }
    double height(double x) const { return rise * level(x); }
    double riser(int k) const { return x0 + tread * k; }   // k = 0 .. n-1
};

} // namespace robot

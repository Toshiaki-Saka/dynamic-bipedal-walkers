#pragma once
// gait_table.hpp
// Gait parameters found by a numerical search (CMA-ES) at a target speed of
// 1.4 m/s.  Both searches had the same cost function (cost of transport plus
// penalties), the same limit of 0.33 on the friction coefficient needed against
// twisting, the same starting point and the same number of evaluations.
// They are examples of gaits that work, not proven optima.

#include "parameter.hpp"

namespace robot {

/// Arm amplitude left free.  The search chose 0.196 rad; the default is set to
/// 0.30 rad, where the vertical-axis moment is smaller still (see --sweep).
inline GaitParam gaitSwing()
{
    //       knee_stance land    lift    hip     T_stance T_hip  T_swing  T1      T2
    return { 0.0273, 0.0024, 0.8912, 0.8063, 0.1666, 0.4347, 0.5467, 0.0035, 0.0177,
    //       u1       u2      u3      torso   arm   T_arm
             -19.370, 30.959, -1.657, 0.0449, 0.30, 0.5568 };
}

/// Arms held still during the search.
inline GaitParam gaitFixed()
{
    return { 0.0009, 0.0077, 1.0872, 0.8630, 0.3203, 0.4637, 0.5827, 0.0027, 0.0133,
             -18.041, 38.148, -8.469, 0.0258, 0.00, 0.5620 };
}

} // namespace robot

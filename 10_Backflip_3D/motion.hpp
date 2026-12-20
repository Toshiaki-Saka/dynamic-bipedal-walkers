#pragma once
// motion.hpp
// Parameters of the backflip, found by a numerical search (CMA-ES).  The cost
// function is evaluated for six runs: undisturbed, pushed forwards, backwards
// and sideways with a twist, and landing on a floor 4 cm higher and lower.  It
// is an example of a motion that works, not a proven optimum.

#include "parameter.hpp"

namespace robot {

inline FlipParam backflip()
{
    return {
        // x_crouch, z_crouch, torso_crouch, arm_crouch, T_crouch
        0.0218, 0.6070, 0.7689, 0.6272, 0.5734,
        // x_thrust, z_thrust, torso_thrust, arm_thrust, T_thrust, T_arm
        -0.0929, 0.9500, -0.9672, -3.1000, 0.2557, 0.2251,
        // hip_tuck, knee_tuck, arm_tuck, T_tuck
        -2.0189, 2.1414, -1.2799, 0.1891,
        // open, thigh_land, knee_land, arm_land, T_open
        4.2361, -0.4179, 0.8406, -0.9480, 0.1865,
        // w_land, x_land
        4.4528, 0.0380
    };
}

} // namespace robot

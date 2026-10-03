#pragma once

#include <common/types.hpp>

namespace lunokhod::axle_steered::ackermann {

// Rear-wheel-derived motion plus measured front-wheel configuration.
// Pure forward math does not validate their mutual consistency.
struct ForwardOutput {
    Twist twist_;     // Rear-axle midpoint; body frame; m/s, m/s, rad/s.
    float steer_fl_;  // Measured front-left steering angle, rad.
    float steer_fr_;  // Measured front-right steering angle, rad.
};

} // namespace lunokhod::axle_steered::ackermann

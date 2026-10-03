#pragma once

#include <common/types.hpp>

namespace lunokhod {

// Requested body-frame motion at the reference point defined by the model.
// Linear velocity: m/s. Angular velocity: rad/s.
// +x points forward, +y points left, and +wz is counterclockwise.
struct TwistRequest {
    Twist twist_;
};




}

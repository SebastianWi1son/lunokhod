#pragma once

#include "contracts.hpp"

namespace lunokhod {

// Requested body-frame motion at the reference point defined by the model.
// Linear velocity: m/s. Angular velocity: rad/s.
// +x points forward, +y points left, and +wz is counterclockwise.
struct TwistRequest {
    Twist twist_;
};

// Native request for the current front-steered vehicle model.
// Reference point: the midpoint of the rear axle.
// Curvature retains the steering intent even when speed is zero.
struct CurvatureRequest {
    float speed_;           // m/s
    float curvature_;       // 1/m; positive for left steering
};


}


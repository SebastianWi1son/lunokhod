#pragma once

namespace lunokhod::axle_steered {

// Native request at the rear-axle midpoint.
// Curvature preserves steering intent at zero speed.
struct CurvatureRequest {
    float speed_;       // m/s
    float curvature_;   // 1/m; positive for left steering
};

} // namespace lunokhod::axle_steered

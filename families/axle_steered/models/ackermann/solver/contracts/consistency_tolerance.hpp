#pragma once

namespace lunokhod::axle_steered::ackermann {

// Explicit caller-supplied comparison tolerances, not sensor trust or safety limits.
// Every value must be finite and nonnegative; zero requests exact comparison.
struct ConsistencyTolerance {
    float curvature_absolute_;        // 1/m
    float curvature_relative_;        // dimensionless
    float lateral_velocity_absolute_; // m/s
    float lateral_velocity_relative_; // dimensionless
};

} // namespace lunokhod::axle_steered::ackermann

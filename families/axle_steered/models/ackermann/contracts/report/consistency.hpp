#pragma once

namespace lunokhod::axle_steered::ackermann {

// Values and comparisons under the supplied model/tolerances, not sensor trust.
struct ConsistencyReport {
    double curvature_fl_;       // 1/m, independently inferred from each front wheel.
    double curvature_fr_;       // 1/m
    double lateral_velocity_fl_; // m/s, signed wheel-point no-side-slip residual.
    double lateral_velocity_fr_; // m/s
    bool steering_within_tolerance_;
    bool rolling_fl_within_tolerance_;
    bool rolling_fr_within_tolerance_;

    bool within_tolerance() const {
        return steering_within_tolerance_
            && rolling_fl_within_tolerance_ && rolling_fr_within_tolerance_;
    }
};

} // namespace lunokhod::axle_steered::ackermann

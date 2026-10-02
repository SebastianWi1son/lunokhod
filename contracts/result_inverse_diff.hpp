#pragma once

#include <optional>

#include "contracts.hpp"
#include "request_status_diff.hpp"
#include "geometry_diff.hpp"
#include "inverse_numerics_status_diff.hpp"

namespace lunokhod {

enum class DiffInverseOutputStatus {
    valid,
    unexpected_wheel_count,
    left_non_finite,
    right_non_finite,
    both_non_finite,
};

struct DiffInverseResult {
    // Absent means that this check was not performed.
    std::optional<DiffRequestStatus> request_status_;
    std::optional<DiffGeometryStatus> geometry_status_;
    std::optional<DiffInverseNumericsStatus> numerics_status_;
    std::optional<DiffInverseOutputStatus> output_status_;
    // Present only after successful inverse solving and output validation.
    // Ideal wheel velocities before actuator constraints are applied.
    // Wheel order: left, right. Unit: rad/s.
    std::optional<WheelSpeeds> wheel_speeds_;
};


}
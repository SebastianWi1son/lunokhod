#pragma once

#include <optional>

#include "contracts.hpp"
#include "diff/request_status.hpp"
#include "diff/geometry.hpp"
#include "diff/inverse_numerics_status.hpp"

namespace lunokhod::diff {

enum class InverseOutputStatus {
    valid,
    unexpected_wheel_count,
    left_non_finite,
    right_non_finite,
    both_non_finite,
};

struct InverseResult {
    // Absent means that this check was not performed.
    std::optional<RequestStatus> request_status_;
    std::optional<GeometryStatus> geometry_status_;
    std::optional<InverseNumericsStatus> numerics_status_;
    std::optional<InverseOutputStatus> output_status_;
    // Present only after successful inverse solving and output validation.
    // Ideal wheel velocities before actuator constraints are applied.
    // Wheel order: left, right. Unit: rad/s.
    std::optional<WheelSpeeds> wheel_speeds_;
};


}
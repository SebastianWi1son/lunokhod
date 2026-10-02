#pragma once

#include <optional>

#include "contracts.hpp"
#include "mecanum/geometry.hpp"
#include "mecanum/request_status.hpp"
#include "mecanum/inverse_numerics_status.hpp"
#include "mecanum/inverse_output_status.hpp"

namespace lunokhod::mecanum {

struct InverseResult {
    // Absent means that this check was not performed.
    std::optional<RequestStatus> request_status_;
    std::optional<GeometryStatus> geometry_status_;
    std::optional<InverseNumericsStatus> numerics_status_;
    std::optional<InverseOutputStatus> output_status_;

    // Present only after successful inverse solving and output validation.
    // Ideal wheel velocities before actuator constraints are applied.
    // Wheel order: front-left, front-right, rear-left, rear-right.
    // Unit: rad/s.
    std::optional<WheelSpeeds> wheel_speeds_;
};

} // namespace lunokhod::mecanum
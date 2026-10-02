#pragma once

#include <optional>

#include <contracts/contracts.hpp>
#include <families/fixed_wheel/models/diff/contracts/report/inverse_output_status.hpp>
#include <families/fixed_wheel/models/diff/contracts/report/request_status.hpp>
#include <families/fixed_wheel/models/diff/contracts/report/geometry_status.hpp>
#include <families/fixed_wheel/models/diff/contracts/report/inverse_numerics_status.hpp>

namespace lunokhod::fixed_wheel::diff {


struct InverseResult {
    // Absent means this branch did not reach the corresponding stage.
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

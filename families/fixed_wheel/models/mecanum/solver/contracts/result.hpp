#pragma once

#include <optional>
#include <common/types.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/report/configuration.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/report/inverse.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/report/forward.hpp>

namespace lunokhod::fixed_wheel::mecanum {

struct InverseResult {
    // Absent means this branch did not reach the corresponding stage.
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

struct ForwardResult {
    // Absent means this branch did not reach the corresponding stage.
    std::optional<FeedbackReport> feedback_report_;
    std::optional<GeometryStatus> geometry_status_;
    std::optional<ForwardNumericsStatus> numerics_status_;
    std::optional<ForwardOutputStatus> output_status_;

    // Present only after successful forward solving and output validation.
    // Body motion inferred from wheel measurements under the model.
    // This is not guaranteed ground-truth motion.
    // Reference point: the center of the wheel rectangle.
    std::optional<Twist> twist_;
};

struct SolveResult {
    // Requested motion -> ideal wheel velocities.
    InverseResult inverse_;

    // Measured wheel velocities -> inferred body motion.
    ForwardResult forward_;
};

} // namespace lunokhod::fixed_wheel::mecanum

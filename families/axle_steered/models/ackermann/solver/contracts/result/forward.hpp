#pragma once

#include <optional>
#include <families/axle_steered/models/ackermann/kinematics/contracts/forward_output.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/feedback.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/geometry_status.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/tolerance_status.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/steering_feedback_domain.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/forward_numerics_status.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/forward_output_status.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/consistency.hpp>

namespace lunokhod::axle_steered::ackermann {

struct ForwardResult {
    // Absent means this branch did not reach the corresponding stage.
    std::optional<FeedbackReport> feedback_report_;
    std::optional<GeometryStatus> geometry_status_;
    std::optional<ToleranceStatus> tolerance_status_;
    std::optional<SteeringFeedbackDomainReport> steering_report_;
    std::optional<ForwardNumericsStatus> numerics_status_;
    std::optional<ForwardOutputStatus> output_status_;
    std::optional<ConsistencyReport> consistency_report_;
    // Present only when the complete feedback fits the configured model/tolerances.
    // Inferred motion/configuration, not guaranteed ground truth.
    std::optional<ForwardOutput> output_;
};

} // namespace lunokhod::axle_steered::ackermann

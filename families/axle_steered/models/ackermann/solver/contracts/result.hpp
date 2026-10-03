#pragma once

#include <optional>
#include <families/axle_steered/shared/request_finite_status.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/inverse_output.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/configuration.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/inverse.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/forward_output.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/forward.hpp>

namespace lunokhod::axle_steered::ackermann {

struct InverseResult {
    // Absent means this branch did not reach the corresponding stage.
    std::optional<RequestFiniteStatus> request_status_;
    std::optional<GeometryStatus> geometry_status_;
    std::optional<SteeringDomainStatus> steering_status_;
    std::optional<InverseNumericsStatus> numerics_status_;
    std::optional<InverseOutputStatus> output_status_;
    // Ideal wheel targets, present only after all inverse checks pass.
    // This does not imply actuator reachability.
    std::optional<InverseOutput> output_;
};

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

struct SolveResult {
    InverseResult inverse_;
    ForwardResult forward_;
};

} // namespace lunokhod::axle_steered::ackermann

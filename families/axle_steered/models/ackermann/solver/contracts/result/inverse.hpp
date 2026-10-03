#pragma once

#include <optional>
#include <families/axle_steered/shared/request_finite_status.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/inverse_output.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/geometry_status.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/steering_domain_status.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/inverse_numerics_status.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/inverse_output_status.hpp>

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

} // namespace lunokhod::axle_steered::ackermann

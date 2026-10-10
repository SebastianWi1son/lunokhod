#pragma once

#include <actuator/axis/velocity/braking/trajectory_types.hpp>
#include <actuator/axis/velocity/shared/brake_request.hpp>
#include <actuator/axis/velocity/shared/update_report.hpp>

#include <optional>

namespace lunokhod::actuator::velocity {

enum class BrakeExecutionStatus {
    not_executed,
    request_unavailable,
    request_rejected,
    speed_scale_rejected,
    reference_failed,
    reference_conversion_failed,
    axis_failed,
    completed,
};

struct BrakeExecutionReport {
    BrakeExecutionStatus status_ = BrakeExecutionStatus::not_executed;
    // Validation of the stored planning request; absent if unavailable.
    std::optional<BrakeRequestStatus> request_status_;
    BrakeReferenceResult reference_;
    // Present only when VelocityAxisController::track_brake was called.
    std::optional<BrakeRequestStatus> tracking_status_;
    // Present only when VelocityAxisController::update was called.
    std::optional<UpdateReport> axis_report_;
};

}  // namespace lunokhod::actuator::velocity

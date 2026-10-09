#pragma once

#include <actuator/wheel/brake_reference.hpp>
#include <actuator/wheel/brake_request.hpp>
#include <actuator/wheel/update_report.hpp>

#include <optional>

namespace lunokhod::wheel {

enum class BrakeExecutionStatus {
    not_executed,
    request_unavailable,
    request_rejected,
    speed_scale_rejected,
    reference_failed,
    reference_conversion_failed,
    wheel_failed,
    completed,
};

struct BrakeExecutionReport {
    BrakeExecutionStatus status_ = BrakeExecutionStatus::not_executed;
    // Validation of the stored planning request; absent if unavailable.
    std::optional<BrakeRequestStatus> request_status_;
    BrakeReferenceResult reference_;
    // Present only when Wheel::track_brake was called.
    std::optional<BrakeRequestStatus> tracking_status_;
    // Present only when Wheel::update was called.
    std::optional<UpdateReport> wheel_report_;
};

}  // namespace lunokhod::wheel

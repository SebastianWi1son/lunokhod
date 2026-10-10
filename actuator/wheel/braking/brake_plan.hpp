#pragma once

#include <actuator/wheel/shared/brake_request.hpp>
#include <planning/trapezoid/solver/contracts/result.hpp>

#include <optional>

namespace lunokhod::wheel {

enum class BrakePlanStatus {
    not_planned,
    request_rejected,
    planning_failed,
    ready,
};

struct BrakePlanResult {
    BrakePlanStatus status_ = BrakePlanStatus::not_planned;
    std::optional<BrakeRequestStatus> request_status_;
    std::optional<ctl::planning::trapezoid::SolverError> planning_error_;
    std::optional<ctl::planning::trapezoid::TargetIssue> target_issue_;

    // value = angular speed, rate = angular acceleration, accel = angular jerk.
    // A ready profile does not guarantee physical tracking or stopping.
    std::optional<ctl::planning::trapezoid::RateTrapezoidProfile> profile_;

    // Original request snapshot, including rejected inputs.
    // Presence does not imply validity or execution acceptance.
    std::optional<PlannedBrakeRequest> request_;
};

}  // namespace lunokhod::wheel

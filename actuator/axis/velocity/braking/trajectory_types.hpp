#pragma once

#include <actuator/axis/velocity/shared/brake_request.hpp>
#include <planning/trapezoid/core/contracts/reference_state.hpp>
#include <planning/trapezoid/solver/contracts/result.hpp>

#include <optional>

namespace lunokhod::actuator::velocity {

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

enum class BrakeReferenceStatus {
    not_evaluated,
    plan_unavailable,
    elapsed_rejected,
    dt_rejected,
    elapsed_unrepresentable,
    profile_rejected,
    evaluation_failed,
    ready,
};

struct BrakeReferenceResult {
    BrakeReferenceStatus status_ = BrakeReferenceStatus::not_evaluated;
    std::optional<ctl::planning::trapezoid::SolverError> evaluation_error_;

    // value = angular speed, rate = angular acceleration, accel = angular jerk.
    std::optional<ctl::planning::trapezoid::ReferenceState> reference_;

    // True only after successful evaluation at or beyond the profile end.
    // This does not indicate that the physical wheel has stopped.
    bool profile_finished_ = false;
};

}  // namespace lunokhod::actuator::velocity

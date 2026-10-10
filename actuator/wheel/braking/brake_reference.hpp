#pragma once

#include <planning/trapezoid/core/contracts/reference_state.hpp>
#include <planning/trapezoid/solver/contracts/error.hpp>

#include <optional>

namespace lunokhod::wheel {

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

}  // namespace lunokhod::wheel

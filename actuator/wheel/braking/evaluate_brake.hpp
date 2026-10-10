#pragma once

#include <actuator/wheel/braking/brake_plan.hpp>
#include <actuator/wheel/braking/brake_reference.hpp>
#include <planning/trapezoid/core/planner.hpp>
#include <planning/trapezoid/solver/check/evaluate.hpp>
#include <planning/trapezoid/solver/check/evaluate_numerics.hpp>
#include <planning/trapezoid/solver/check/profile.hpp>

#include <cmath>

namespace lunokhod::wheel {

// elapsed is measured from the profile start, not the current tick's dt.
// Evaluation does not accept or reject the plan's target issue for the caller.
inline BrakeReferenceResult evaluate_brake(const BrakePlanResult& plan,
                                          float elapsed) {
    namespace trapezoid = ctl::planning::trapezoid;
    BrakeReferenceResult result;

    if (plan.status_ != BrakePlanStatus::ready || !plan.profile_) {
        result.status_ = BrakeReferenceStatus::plan_unavailable;
        return result;
    }
    if (!std::isfinite(elapsed) || elapsed < 0.0f) {
        result.status_ = BrakeReferenceStatus::elapsed_rejected;
        return result;
    }

    const auto& profile = *plan.profile_;
    auto error = trapezoid::check::validate_profile_structure(profile);
    result.evaluation_error_ = error;
    if (error != trapezoid::SolverError::none) {
        result.status_ = BrakeReferenceStatus::profile_rejected;
        return result;
    }

    error = trapezoid::check::validate_profile_evaluation_numerics(profile, elapsed);
    if (error != trapezoid::SolverError::none) {
        result.evaluation_error_ = error;
        result.status_ = BrakeReferenceStatus::evaluation_failed;
        return result;
    }

    const auto reference = trapezoid::RateTrapezoidPlanner::reference_at(profile, elapsed);
    error = trapezoid::check::validate_reference(reference);
    result.evaluation_error_ = error;
    if (error != trapezoid::SolverError::none) {
        result.status_ = BrakeReferenceStatus::evaluation_failed;
        return result;
    }

    result.reference_ = reference;
    result.profile_finished_ = elapsed >= profile.duration_;
    result.status_ = BrakeReferenceStatus::ready;
    return result;
}

}  // namespace lunokhod::wheel

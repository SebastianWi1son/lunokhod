#pragma once

#include <actuator/wheel/braking/brake_plan.hpp>
#include <actuator/wheel/shared/check_brake_request.hpp>
#include <planning/trapezoid/core/planner.hpp>
#include <planning/trapezoid/solver/check/braking_span.hpp>
#include <planning/trapezoid/solver/check/evaluate_numerics.hpp>
#include <planning/trapezoid/solver/check/input.hpp>
#include <planning/trapezoid/solver/check/plan_numerics.hpp>
#include <planning/trapezoid/solver/check/profile.hpp>

namespace lunokhod::wheel {

// Initial conditions describe the reference trajectory, not verified hardware state.
inline BrakePlanResult plan_brake(const PlannedBrakeRequest& request,
                                 float initial_speed, float initial_acceleration) {
    namespace trapezoid = ctl::planning::trapezoid;
    BrakePlanResult result;
    result.request_ = request;  // Preserve the input before any rejection.

    const auto request_status = check::check_brake_request(request);
    result.request_status_ = request_status;
    if (request_status != BrakeRequestStatus::valid) {
        result.status_ = BrakePlanStatus::request_rejected;
        return result;
    }

    // Request checks establish finite positive limits for the upstream checks.
    const trapezoid::RateTrapezoidConstrains constraints{
        request.max_deceleration_, request.max_jerk_
    };

    auto error = trapezoid::check::validate_initial_state(
        initial_speed, initial_acceleration, constraints);

    if (error == trapezoid::SolverError::none) {
        error = trapezoid::check::validate_plan_base_numerics(
            initial_speed, 0.0f, constraints, initial_acceleration);
    }
    if (error == trapezoid::SolverError::none) {
        error = trapezoid::check::validate_plan_timing_numerics(
            initial_speed, 0.0f, constraints, initial_acceleration);
    }

    result.planning_error_ = error;
    if (error != trapezoid::SolverError::none) {
        result.status_ = BrakePlanStatus::planning_failed;
        return result;
    }

    const bool crossing = trapezoid::check::insufficient_braking_span(
        initial_speed, 0.0f, constraints, initial_acceleration);

    const auto profile = trapezoid::RateTrapezoidPlanner::plan_trajectory(
        initial_speed, 0.0f, constraints, initial_acceleration);

    error = trapezoid::check::validate_profile_structure(profile);
    if (error == trapezoid::SolverError::none) {
        for (const auto& phase : profile.phase_) {
            error = trapezoid::check::validate_phase_evaluation_numerics(
                phase, phase.duration_);
            if (error != trapezoid::SolverError::none) {
                break;
            }
        }
    }

    result.planning_error_ = error;
    if (error != trapezoid::SolverError::none) {
        result.status_ = BrakePlanStatus::planning_failed;
        return result;
    }

    result.target_issue_ = crossing
        ? trapezoid::TargetIssue::insufficient_braking_span
        : trapezoid::TargetIssue::none;
    result.profile_ = profile;
    result.status_ = BrakePlanStatus::ready;
    return result;
}

}  // namespace lunokhod::wheel

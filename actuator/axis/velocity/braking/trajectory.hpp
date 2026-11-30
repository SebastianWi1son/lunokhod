#pragma once

#include <actuator/axis/velocity/braking/trajectory_types.hpp>
#include <actuator/axis/velocity/shared/check_brake_request.hpp>
#include <planning/trapezoid/core/trapezoid.hpp>
#include <planning/trapezoid/solver/check/braking_span.hpp>
#include <planning/trapezoid/solver/check/evaluate.hpp>
#include <planning/trapezoid/solver/check/evaluate_numerics.hpp>
#include <planning/trapezoid/solver/check/input.hpp>
#include <planning/trapezoid/solver/check/plan_numerics.hpp>
#include <planning/trapezoid/solver/check/profile.hpp>

#include <cmath>

namespace lunokhod::actuator::velocity {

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

class BrakePlayback {
public:
    // The caller decides whether to accept the plan's target issue.
    // Failed starts preserve the current profile and progress.
    BrakeReferenceResult start(const BrakePlanResult& accepted_plan) {
        const auto result = evaluate_brake(accepted_plan, 0.0f);
        if (result.status_ == BrakeReferenceStatus::ready) {
            plan_ = accepted_plan;
            elapsed_ = 0.0f;
        }
        return result;
    }

    // dt advances reference time, not a hardware or wall-clock observation.
    // Only successful evaluation commits the new progress.
    BrakeReferenceResult advance(float dt) {
        BrakeReferenceResult rejected;
        if (plan_.status_ != BrakePlanStatus::ready || !plan_.profile_) {
            rejected.status_ = BrakeReferenceStatus::plan_unavailable;
            return rejected;
        }
        if (!std::isfinite(dt) || dt <= 0.0f) {
            rejected.status_ = BrakeReferenceStatus::dt_rejected;
            return rejected;
        }

        // Once finished, retain the endpoint without accumulating more time.
        if (elapsed_ >= plan_.profile_->duration_) {
            return evaluate_brake(plan_, elapsed_);
        }

        const float next_elapsed = elapsed_ + dt;
        if (!std::isfinite(next_elapsed) || next_elapsed <= elapsed_) {
            rejected.status_ = BrakeReferenceStatus::elapsed_unrepresentable;
            return rejected;
        }

        const auto result = evaluate_brake(plan_, next_elapsed);
        if (result.status_ == BrakeReferenceStatus::ready) {
            elapsed_ = next_elapsed;
        }
        return result;
    }

    void reset() {
        plan_ = BrakePlanResult{};
        elapsed_ = 0.0f;
    }

    float elapsed() const { return elapsed_; }

    // A snapshot of the stored input, not an execution acceptance.
    std::optional<PlannedBrakeRequest> request() const { return plan_.request_; }

private:
    BrakePlanResult plan_;
    float elapsed_ = 0.0f;
};

}  // namespace lunokhod::actuator::velocity

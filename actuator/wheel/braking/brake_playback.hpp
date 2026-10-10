#pragma once

#include <actuator/wheel/braking/evaluate_brake.hpp>

#include <cmath>

namespace lunokhod::wheel {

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

}  // namespace lunokhod::wheel

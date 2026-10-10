#include <actuator/wheel/braking/evaluate_brake.hpp>
#include <actuator/wheel/braking/plan_brake.hpp>

#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <limits>

using namespace lunokhod::wheel;
namespace trapezoid = ctl::planning::trapezoid;

static int failures = 0;
#define CHECK(condition) do { \
    if (!(condition)) { \
        std::printf("FAIL %d: %s\n", __LINE__, #condition); \
        ++failures; \
    } \
} while (false)

static bool near(float actual, float expected) {
    return std::fabs(actual - expected) < 1e-5f;
}

static void check_reference(const BrakeReferenceResult& result, float speed,
                            float acceleration, float jerk, bool finished) {
    CHECK(result.status_ == BrakeReferenceStatus::ready);
    CHECK(result.evaluation_error_ == trapezoid::SolverError::none);
    CHECK(result.reference_.has_value());
    CHECK(result.profile_finished_ == finished);
    if (!result.reference_) return;
    CHECK(near(result.reference_->value_, speed));
    CHECK(near(result.reference_->rate_, acceleration));
    CHECK(near(result.reference_->accel_, jerk));
}

static void test_independent_anchors_and_time() {
    const PlannedBrakeRequest request{2.0f, 4.0f, 30.0f};
    const auto plan = plan_brake(request, 4.0f, 0.0f);
    // First ramp: omega=4-4*t*t/2, acceleration=-4*t, jerk=-4.
    // Ramps take .5 s each; constant deceleration takes 1.5 s: total 2.5 s.
    check_reference(evaluate_brake(plan, 0.0f), 4.0f, 0.0f, -4.0f, false);
    check_reference(evaluate_brake(plan, .25f), 3.875f, -1.0f, -4.0f, false);
    check_reference(evaluate_brake(plan, .5f), 3.5f, -2.0f, 0.0f, false);
    check_reference(evaluate_brake(plan, 1.0f), 2.5f, -2.0f, 0.0f, false);
    // Final ramp starts at omega=.5, acceleration=-2; jerk=+4.
    check_reference(evaluate_brake(plan, 2.0f), .5f, -2.0f, 4.0f, false);
    check_reference(evaluate_brake(plan, 2.25f), .125f, -1.0f, 4.0f, false);
    for (float elapsed : {2.5f, 3.0f, std::numeric_limits<float>::max()}) {
        check_reference(evaluate_brake(plan, elapsed), 0.0f, 0.0f, 0.0f, true);
    }

    // No running clock: earlier/repeated queries remain independent.
    check_reference(evaluate_brake(plan, .25f), 3.875f, -1.0f, -4.0f, false);
    check_reference(evaluate_brake(plan, .25f), 3.875f, -1.0f, -4.0f, false);
    const auto negative = plan_brake(request, -4.0f, 0.0f);
    check_reference(evaluate_brake(negative, .25f), -3.875f, 1.0f, 4.0f, false);
    check_reference(evaluate_brake(plan_brake(request, 0.0f, 0.0f), 0.0f),
                    0.0f, 0.0f, 0.0f, true);

    // Cancellation span a*a/(2*j)=.125 exceeds .1: do not hide crossing.
    const auto crossing = plan_brake(request, .1f, -1.0f);
    CHECK(crossing.target_issue_ == trapezoid::TargetIssue::insufficient_braking_span);
    const auto sample = evaluate_brake(crossing, .25f);
    CHECK(sample.status_ == BrakeReferenceStatus::ready && sample.reference_);
    if (sample.reference_) CHECK(sample.reference_->value_ < 0.0f);
    CHECK(crossing.target_issue_ == trapezoid::TargetIssue::insufficient_braking_span);
    CHECK(plan.profile_ && plan.profile_->duration_ == 2.5f);
}

static void test_unavailable_and_elapsed() {
    const BrakeReferenceResult empty;
    CHECK(empty.status_ == BrakeReferenceStatus::not_evaluated);
    CHECK(!empty.reference_ && !empty.evaluation_error_ && !empty.profile_finished_);
    const auto plan = plan_brake({2.0f, 4.0f, 30.0f}, 4.0f, 0.0f);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();

    for (auto status : {BrakePlanStatus::not_planned, BrakePlanStatus::request_rejected,
                        BrakePlanStatus::planning_failed}) {
        auto unavailable = plan;
        unavailable.status_ = status;
        const auto result = evaluate_brake(unavailable, nan);
        CHECK(result.status_ == BrakeReferenceStatus::plan_unavailable);
        CHECK(!result.reference_ && !result.evaluation_error_ && !result.profile_finished_);
    }
    auto missing = plan;
    missing.profile_.reset();
    const auto unavailable = evaluate_brake(missing, 0.0f);
    CHECK(unavailable.status_ == BrakeReferenceStatus::plan_unavailable);
    CHECK(!unavailable.reference_ && !unavailable.evaluation_error_ && !unavailable.profile_finished_);

    for (float elapsed : {-1.0f, nan, inf, -inf}) {
        const auto result = evaluate_brake(plan, elapsed);
        CHECK(result.status_ == BrakeReferenceStatus::elapsed_rejected);
        CHECK(!result.reference_ && !result.evaluation_error_ && !result.profile_finished_);
    }
}

static void test_corrupted_profiles_and_overflow() {
    const auto plan = plan_brake({2.0f, 4.0f, 30.0f}, 4.0f, 0.0f);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    for (int mutation = 0; mutation < 6; ++mutation) {
        auto broken = plan;
        switch (mutation) {
            case 0: broken.profile_->duration_ = -1.0f; break;
            case 1: broken.profile_->duration_ = 3.0f; break;
            case 2: broken.profile_->target_ = nan; break;
            case 3: broken.profile_->phase_[0].duration_ = -.5f; break;
            case 4: broken.profile_->phase_[1].phase_start_.value_ = inf; break;
            case 5: broken.profile_->phase_[2].phase_start_.accel_ = nan; break;
        }
        // Even a post-end query must not hide malformed stored fields.
        for (float elapsed : {0.0f, 4.0f}) {
            const auto result = evaluate_brake(broken, elapsed);
            CHECK(result.status_ == BrakeReferenceStatus::profile_rejected);
            CHECK(result.evaluation_error_ == trapezoid::SolverError::numerical_failure);
            CHECK(!result.reference_ && !result.profile_finished_);
        }
        CHECK(evaluate_brake(broken, -1.0f).status_ == BrakeReferenceStatus::elapsed_rejected);
    }

    // Finite fields pass structure checks but the queried rate overflows.
    auto overflow = plan;
    overflow.profile_->phase_[0].phase_start_.rate_ = std::numeric_limits<float>::max();
    overflow.profile_->phase_[0].phase_start_.accel_ = std::numeric_limits<float>::max();
    const auto failed = evaluate_brake(overflow, .25f);
    CHECK(failed.status_ == BrakeReferenceStatus::evaluation_failed);
    CHECK(failed.evaluation_error_ == trapezoid::SolverError::numerical_failure);
    CHECK(!failed.reference_ && !failed.profile_finished_);
}

int main() {
    test_independent_anchors_and_time();
    test_unavailable_and_elapsed();
    test_corrupted_profiles_and_overflow();
    if (failures == 0) {
        std::puts("ALL PASS");
        return 0;
    }
    std::printf("%d FAILED\n", failures);
    return 1;
}

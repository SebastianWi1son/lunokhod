#include <actuator/axis/velocity/braking/trajectory.hpp>

#include <cmath>
#include <cstdio>
#include <limits>

using namespace lunokhod::actuator::velocity;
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

static bool same_input(float actual, float expected) {
    if (std::isnan(expected)) return std::isnan(actual);
    return actual == expected && std::signbit(actual) == std::signbit(expected);
}

static void check_snapshot(const BrakePlanResult& result,
                           const PlannedBrakeRequest& expected) {
    CHECK(result.request_.has_value());
    if (!result.request_) return;
    CHECK(same_input(result.request_->max_deceleration_, expected.max_deceleration_));
    CHECK(same_input(result.request_->max_jerk_, expected.max_jerk_));
    CHECK(same_input(result.request_->limit_effort_, expected.limit_effort_));
}

static void test_independent_anchors() {
    const PlannedBrakeRequest request{2.0f, 4.0f, 30.0f};
    const auto result = plan_brake(request, 4.0f, 0.0f);
    check_snapshot(result, request);
    CHECK(result.status_ == BrakePlanStatus::ready);
    CHECK(result.request_status_ == BrakeRequestStatus::valid);
    CHECK(result.planning_error_ == trapezoid::SolverError::none);
    CHECK(result.target_issue_ == trapezoid::TargetIssue::none);
    CHECK(result.profile_.has_value());
    if (!result.profile_) return;

    // Ramp time = 2/4 = .5; each ramp removes .5 rad/s.
    // The remaining 3 rad/s takes 1.5 s at 2 rad/s^2: total 2.5 s.
    CHECK(near(result.profile_->duration_, 2.5f));
    const auto ramp = trapezoid::RateTrapezoidPlanner::reference_at(*result.profile_, .25f);
    CHECK(near(ramp.value_, 3.875f));  // omega = 4 - 4*t*t/2.
    CHECK(near(ramp.rate_, -1.0f));
    CHECK(near(ramp.accel_, -4.0f));
    const auto middle = trapezoid::RateTrapezoidPlanner::reference_at(*result.profile_, 1.0f);
    CHECK(near(middle.value_, 2.5f));
    CHECK(near(middle.rate_, -2.0f));
    CHECK(middle.accel_ == 0.0f);
    for (float elapsed : {2.5f, 3.0f}) {
        const auto end = trapezoid::RateTrapezoidPlanner::reference_at(*result.profile_, elapsed);
        CHECK(end.value_ == 0.0f && end.rate_ == 0.0f && end.accel_ == 0.0f);
    }

    const auto negative = plan_brake(request, -4.0f, 0.0f);
    CHECK(negative.status_ == BrakePlanStatus::ready && negative.profile_);
    if (negative.profile_) {
        const auto mirror = trapezoid::RateTrapezoidPlanner::reference_at(*negative.profile_, .25f);
        CHECK(near(mirror.value_, -3.875f));
        CHECK(near(mirror.rate_, 1.0f));
        CHECK(near(mirror.accel_, 4.0f));
    }

    const auto triangle = plan_brake(request, .5f, 0.0f);
    CHECK(triangle.status_ == BrakePlanStatus::ready && triangle.profile_);
    if (triangle.profile_) {
        // Delta omega = jerk*t_ramp^2; total time = 2*sqrt(.5/4).
        CHECK(near(triangle.profile_->duration_, 2.0f * std::sqrt(.5f / 4.0f)));
    }
    const auto zero = plan_brake(request, 0.0f, 0.0f);
    CHECK(zero.status_ == BrakePlanStatus::ready && zero.profile_);
    if (zero.profile_) CHECK(zero.profile_->duration_ == 0.0f);

    // Effort is validated but does not change the independent reference profile.
    const auto other_effort = plan_brake({2.0f, 4.0f, 1.0f}, 4.0f, 0.0f);
    check_snapshot(other_effort, {2.0f, 4.0f, 1.0f});
    CHECK(other_effort.status_ == BrakePlanStatus::ready && other_effort.profile_);
    if (other_effort.profile_) CHECK(near(other_effort.profile_->duration_, 2.5f));
}

static void test_crossing_report() {
    const PlannedBrakeRequest request{2.0f, 4.0f, 30.0f};
    // Cancelling initial acceleration needs omega span = a*a/(2*j) = .125.
    const auto crossing = plan_brake(request, .1f, -1.0f);
    CHECK(crossing.status_ == BrakePlanStatus::ready && crossing.profile_);
    CHECK(crossing.target_issue_ == trapezoid::TargetIssue::insufficient_braking_span);
    if (crossing.profile_) {
        const auto state = trapezoid::RateTrapezoidPlanner::reference_at(*crossing.profile_, .25f);
        CHECK(state.value_ < 0.0f);  // Preserve the crossing instead of clamping to zero.
    }
    const auto exact = plan_brake(request, .125f, -1.0f);
    CHECK(exact.status_ == BrakePlanStatus::ready && exact.profile_);
    CHECK(exact.target_issue_ == trapezoid::TargetIssue::none);
    const auto at_zero = plan_brake(request, 0.0f, 1.0f);
    CHECK(at_zero.status_ == BrakePlanStatus::ready && at_zero.profile_);
    CHECK(at_zero.target_issue_ == trapezoid::TargetIssue::insufficient_braking_span);
}

static void test_limits_as_properties() {
    const PlannedBrakeRequest request{2.0f, 4.0f, 30.0f};
    for (float speed : {-10.0f, -4.0f, -.5f, .5f, 4.0f, 10.0f}) {
        const auto result = plan_brake(request, speed, 0.0f);
        CHECK(result.status_ == BrakePlanStatus::ready && result.profile_);
        CHECK(result.target_issue_ == trapezoid::TargetIssue::none);
        if (!result.profile_) continue;
        float previous = std::fabs(speed);
        for (int step = 0; step <= 100; ++step) {
            const float elapsed = result.profile_->duration_ * (step / 100.0f);
            const auto state = trapezoid::RateTrapezoidPlanner::reference_at(*result.profile_, elapsed);
            CHECK(std::isfinite(state.value_) && std::isfinite(state.rate_) && std::isfinite(state.accel_));
            CHECK(std::fabs(state.rate_) <= 2.0f + 1e-5f);
            CHECK(std::fabs(state.accel_) <= 4.0f + 1e-5f);
            CHECK(state.value_ * speed >= -1e-5f);
            CHECK(std::fabs(state.value_) <= previous + 1e-5f);
            previous = std::fabs(state.value_);
        }
    }
}

static void test_rejections_and_optionals() {
    const BrakePlanResult empty;
    CHECK(empty.status_ == BrakePlanStatus::not_planned);
    CHECK(!empty.request_);
    CHECK(!empty.request_status_ && !empty.planning_error_ && !empty.target_issue_ && !empty.profile_);
    const PlannedBrakeRequest request{2.0f, 4.0f, 30.0f};
    const auto rejected = plan_brake({}, 4.0f, 0.0f);
    check_snapshot(rejected, {});
    CHECK(rejected.status_ == BrakePlanStatus::request_rejected);
    CHECK(rejected.request_status_ == BrakeRequestStatus::limit_effort_non_positive);
    CHECK(!rejected.planning_error_ && !rejected.target_issue_ && !rejected.profile_);

    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    for (float speed : {nan, inf, -inf}) {
        const auto failed = plan_brake(request, speed, 0.0f);
        check_snapshot(failed, request);
        CHECK(failed.status_ == BrakePlanStatus::planning_failed);
        CHECK(failed.request_status_ == BrakeRequestStatus::valid);
        CHECK(failed.planning_error_ == trapezoid::SolverError::invalid_initial_state);
        CHECK(!failed.target_issue_ && !failed.profile_);
    }
    for (float acceleration : {nan, inf, -inf, 3.0f, -3.0f}) {
        const auto failed = plan_brake(request, 4.0f, acceleration);
        check_snapshot(failed, request);
        CHECK(failed.status_ == BrakePlanStatus::planning_failed);
        CHECK(failed.planning_error_ == trapezoid::SolverError::invalid_initial_state);
        CHECK(!failed.target_issue_ && !failed.profile_);
    }
    const auto overflow = plan_brake({std::numeric_limits<float>::max(), 4.0f, 30.0f}, 4.0f, 0.0f);
    check_snapshot(overflow, {std::numeric_limits<float>::max(), 4.0f, 30.0f});
    CHECK(overflow.status_ == BrakePlanStatus::planning_failed);
    CHECK(overflow.request_status_ == BrakeRequestStatus::valid);
    CHECK(overflow.planning_error_ == trapezoid::SolverError::numerical_failure);
    CHECK(!overflow.target_issue_ && !overflow.profile_);
}

static void test_request_snapshot_ownership_and_dirty_inputs() {
    PlannedBrakeRequest request{2.0f, 4.0f, 30.0f};
    const auto result = plan_brake(request, 4.0f, 0.0f);
    CHECK(result.status_ == BrakePlanStatus::ready);
    request = {10.0f, 20.0f, 1.0f};
    check_snapshot(result, {2.0f, 4.0f, 30.0f});

    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    const PlannedBrakeRequest rejected_requests[] = {
        {2.0f, 4.0f, nan},
        {2.0f, 4.0f, inf},
        {2.0f, 4.0f, -inf},
        {2.0f, 4.0f, -0.0f},
        {2.0f, 4.0f, 40000.0f},
        {nan, 4.0f, 30.0f},
        {inf, 4.0f, 30.0f},
        {-inf, 4.0f, 30.0f},
        {-0.0f, 4.0f, 30.0f},
        {2.0f, nan, 30.0f},
        {2.0f, inf, 30.0f},
        {2.0f, -inf, 30.0f},
        {2.0f, -0.0f, 30.0f},
        {nan, inf, -1.0f},
    };
    for (const auto& rejected_request : rejected_requests) {
        const auto rejected = plan_brake(rejected_request, 4.0f, 0.0f);
        CHECK(rejected.status_ == BrakePlanStatus::request_rejected);
        check_snapshot(rejected, rejected_request);
        CHECK(!rejected.planning_error_ && !rejected.target_issue_ && !rejected.profile_);
    }
}

int main() {
    test_independent_anchors();
    test_crossing_report();
    test_limits_as_properties();
    test_rejections_and_optionals();
    test_request_snapshot_ownership_and_dirty_inputs();
    if (failures == 0) {
        std::puts("ALL PASS");
        return 0;
    }
    std::printf("%d FAILED\n", failures);
    return 1;
}

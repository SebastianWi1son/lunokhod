#include <actuator/wheel/braking/brake_playback.hpp>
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

static void check_speed(const BrakeReferenceResult& result, float expected) {
    CHECK(result.status_ == BrakeReferenceStatus::ready && result.reference_);
    CHECK(result.evaluation_error_ == trapezoid::SolverError::none);
    if (result.reference_) CHECK(near(result.reference_->value_, expected));
}

static void test_progress_and_candidate_copy() {
    const auto plan = plan_brake({2.0f, 4.0f, 30.0f}, 4.0f, 0.0f);
    BrakePlayback playback;
    CHECK(playback.elapsed() == 0.0f);
    const auto unavailable = playback.advance(.25f);
    CHECK(unavailable.status_ == BrakeReferenceStatus::plan_unavailable);
    CHECK(!unavailable.reference_ && !unavailable.evaluation_error_ && !unavailable.profile_finished_);
    check_speed(playback.start(plan), 4.0f);
    // First ramp: omega=4-4*t*t/2; ramp boundary at t=.5 has omega=3.5.
    check_speed(playback.advance(.25f), 3.875f);
    CHECK(playback.elapsed() == .25f);
    auto candidate = playback;
    check_speed(candidate.advance(.25f), 3.5f);
    CHECK(candidate.elapsed() == .5f && playback.elapsed() == .25f);
    playback = candidate;
    CHECK(playback.elapsed() == .5f);
    const auto endpoint = playback.advance(2.0f);
    check_speed(endpoint, 0.0f);
    CHECK(endpoint.profile_finished_ && playback.elapsed() == 2.5f);
    const auto held = playback.advance(std::numeric_limits<float>::max());
    check_speed(held, 0.0f);
    CHECK(held.profile_finished_ && playback.elapsed() == 2.5f);
    CHECK(playback.advance(-1.0f).status_ == BrakeReferenceStatus::dt_rejected);
    CHECK(playback.elapsed() == 2.5f);
}

static void test_start_reset_and_ownership() {
    const auto plan = plan_brake({2.0f, 4.0f, 30.0f}, 4.0f, 0.0f);
    BrakePlayback playback;
    check_speed(playback.start(plan), 4.0f);
    check_speed(playback.advance(.25f), 3.875f);
    auto broken = plan;
    broken.profile_->duration_ = -1.0f;
    CHECK(playback.start(broken).status_ == BrakeReferenceStatus::profile_rejected);
    CHECK(playback.elapsed() == .25f);
    CHECK(playback.start({}).status_ == BrakeReferenceStatus::plan_unavailable);
    CHECK(playback.elapsed() == .25f);
    check_speed(playback.advance(.25f), 3.5f);  // The old plan is still active.

    auto mutable_plan = plan;
    check_speed(playback.start(mutable_plan), 4.0f);
    CHECK(playback.elapsed() == 0.0f);  // Successful start explicitly restarts.
    mutable_plan.profile_->duration_ = -1.0f;
    check_speed(playback.advance(.25f), 3.875f);
    playback.reset();
    CHECK(playback.elapsed() == 0.0f);
    CHECK(playback.advance(.25f).status_ == BrakeReferenceStatus::plan_unavailable);

    const auto stopped_reference = plan_brake({2.0f, 4.0f, 30.0f}, 0.0f, 0.0f);
    CHECK(playback.start(stopped_reference).profile_finished_);
    CHECK(playback.advance(.01f).profile_finished_ && playback.elapsed() == 0.0f);

    // Preserve a caller-accepted crossing; never infer a safety policy.
    const auto crossing = plan_brake({2.0f, 4.0f, 30.0f}, .1f, -1.0f);
    CHECK(crossing.target_issue_ == trapezoid::TargetIssue::insufficient_braking_span);
    CHECK(playback.start(crossing).status_ == BrakeReferenceStatus::ready);
    const auto sample = playback.advance(.25f);
    CHECK(sample.status_ == BrakeReferenceStatus::ready && sample.reference_);
    if (sample.reference_) CHECK(sample.reference_->value_ < 0.0f);
}

static void test_dt_and_time_failures() {
    BrakePlayback playback;
    check_speed(playback.start(plan_brake({2.0f, 4.0f, 30.0f}, 4.0f, 0.0f)), 4.0f);
    check_speed(playback.advance(.25f), 3.875f);
    for (float dt : {0.0f, -0.0f, -1.0f, std::numeric_limits<float>::quiet_NaN(),
                     std::numeric_limits<float>::infinity(),
                     -std::numeric_limits<float>::infinity()}) {
        const auto result = playback.advance(dt);
        CHECK(result.status_ == BrakeReferenceStatus::dt_rejected);
        CHECK(!result.reference_ && !result.evaluation_error_ && !result.profile_finished_);
        CHECK(playback.elapsed() == .25f);
    }
    const auto precision = playback.advance(std::numeric_limits<float>::denorm_min());
    CHECK(precision.status_ == BrakeReferenceStatus::elapsed_unrepresentable);
    CHECK(!precision.reference_ && !precision.evaluation_error_ && !precision.profile_finished_);
    CHECK(playback.elapsed() == .25f);
    check_speed(playback.advance(.25f), 3.5f);

    // A manually specified constant reference isolates clock overflow from math.
    BrakePlanResult long_plan;
    long_plan.status_ = BrakePlanStatus::ready;
    long_plan.profile_ = trapezoid::RateTrapezoidProfile{};
    auto& profile = *long_plan.profile_;
    profile.duration_ = std::numeric_limits<float>::max();
    profile.phase_[0].duration_ = profile.duration_;
    profile.phase_[0].phase_start_.value_ = 4.0f;
    check_speed(playback.start(long_plan), 4.0f);
    const float huge_dt = .75f * std::numeric_limits<float>::max();
    check_speed(playback.advance(huge_dt), 4.0f);
    CHECK(playback.elapsed() == huge_dt);
    const auto overflow = playback.advance(huge_dt);
    CHECK(overflow.status_ == BrakeReferenceStatus::elapsed_unrepresentable);
    CHECK(!overflow.reference_ && !overflow.evaluation_error_ && !overflow.profile_finished_);
    CHECK(playback.elapsed() == huge_dt);
}

static void test_evaluation_failure_preserves_progress() {
    auto plan = plan_brake({2.0f, 4.0f, 30.0f}, 4.0f, 0.0f);
    // Finite stored fields permit t=0, but rate overflows at t=.25.
    plan.profile_->phase_[0].phase_start_.rate_ = std::numeric_limits<float>::max();
    plan.profile_->phase_[0].phase_start_.accel_ = std::numeric_limits<float>::max();
    BrakePlayback playback;
    check_speed(playback.start(plan), 4.0f);
    for (int attempt = 0; attempt < 2; ++attempt) {
        const auto result = playback.advance(.25f);
        CHECK(result.status_ == BrakeReferenceStatus::evaluation_failed);
        CHECK(result.evaluation_error_ == trapezoid::SolverError::numerical_failure);
        CHECK(!result.reference_ && !result.profile_finished_);
        CHECK(playback.elapsed() == 0.0f);
    }
}

int main() {
    test_progress_and_candidate_copy();
    test_start_reset_and_ownership();
    test_dt_and_time_failures();
    test_evaluation_failure_preserves_progress();
    if (failures == 0) {
        std::puts("ALL PASS");
        return 0;
    }
    std::printf("%d FAILED\n", failures);
    return 1;
}

#include <actuator/axis/velocity/braking/execute_brake.hpp>

#include <cmath>
#include <cstdio>
#include <limits>

using namespace lunokhod::actuator::velocity;

namespace {
int failures = 0;
float measured = 4.0f;
int reads = 0;
int writes = 0;
int16_t output = 0;
float measure(uint8_t, float) { ++reads; return measured; }
void set(uint8_t, int16_t value) { output = value; ++writes; }
bool near(float a, float b) { return std::fabs(a - b) < 1e-5f; }
const float nan = std::numeric_limits<float>::quiet_NaN();
const float inf = std::numeric_limits<float>::infinity();

#define CHECK(x) do { if (!(x)) { \
    std::printf("FAIL %d: %s\n", __LINE__, #x); ++failures; \
} } while (false)

void anchors_and_progress() {
    const auto plan = plan_brake({2.0f, 4.0f, 30.0f}, 4.0f, 0.0f);
    VelocityAxisController wheel(0, {1.0f, .02f}, ctl::pid::Config{}.kp(100.0f).out_range(1000.0f),
                measure, set);
    BrakePlayback playback;
    const int before = writes;
    auto r = execute_brake(playback, wheel, .25f, 1.0f);
    CHECK(r.status_ == BrakeExecutionStatus::request_unavailable);
    CHECK(!r.request_status_ && !r.tracking_status_ && !r.axis_report_);
    CHECK(writes == before && !wheel.has_brake_request());
    CHECK(playback.start(plan).status_ == BrakeReferenceStatus::ready);
    CHECK(playback.request() && playback.request()->limit_effort_ == 30.0f);
    auto request_copy = playback.request();
    request_copy->limit_effort_ = 1.0f;
    CHECK(playback.request()->limit_effort_ == 30.0f);

    r = execute_brake(playback, wheel, .25f, 1.0f);
    // jerk=-4: omega(t)=4-2*t^2 on [0,.5]. P=100*(3.875-4)=-12.5.
    CHECK(r.status_ == BrakeExecutionStatus::completed && playback.elapsed() == .25f);
    CHECK(r.request_status_ == BrakeRequestStatus::valid);
    CHECK(r.tracking_status_ == BrakeRequestStatus::valid);
    CHECK(r.reference_.reference_ && near(r.reference_.reference_->value_, 3.875f));
    CHECK(r.axis_report_ && r.axis_report_->speed_reference_ == 3.875f);
    CHECK(r.axis_report_->measured_speed_ == 4.0f);
    CHECK(output == -12 && writes == before + 1);

    measured = nan;
    r = execute_brake(playback, wheel, .25f, 1.0f);
    CHECK(r.status_ == BrakeExecutionStatus::axis_failed && playback.elapsed() == .25f);
    CHECK(r.axis_report_ && r.axis_report_->status_ == UpdateStatus::measurement_non_finite);
    CHECK(!r.axis_report_->output_callback_called_ && !r.axis_report_->speed_reference_);
    CHECK(r.axis_report_->measured_speed_ && std::isnan(*r.axis_report_->measured_speed_));
    CHECK(wheel.has_brake_request() && std::isnan(wheel.get_speed()));
    CHECK(writes == before + 1 && wheel.effort() == -12);
    // Acceptance is not rolled back: direct update follows the newly held 3.5.
    measured = 4.0f;
    const auto held = wheel.update(.25f);
    CHECK(held.status_ == UpdateStatus::completed && held.speed_reference_ == 3.5f);
    CHECK(playback.elapsed() == .25f && output == -30);
    r = execute_brake(playback, wheel, .25f, 1.0f);
    CHECK(r.status_ == BrakeExecutionStatus::completed && playback.elapsed() == .5f);
    CHECK(r.axis_report_->speed_reference_ == 3.5f && output == -30);
    CHECK(r.axis_report_->brake_effort_limited_);
    r = execute_brake(playback, wheel, .25f, 2.0f);
    // Constant acceleration -2 on [.5,2]: omega(.75)=3, scale=2 gives 6.
    CHECK(r.status_ == BrakeExecutionStatus::completed && playback.elapsed() == .75f);
    CHECK(r.reference_.reference_ && r.reference_.reference_->value_ == 3.0f);
    CHECK(r.axis_report_->speed_reference_ == 6.0f && output == 30);

    CHECK(playback.start(plan).status_ == BrakeReferenceStatus::ready);
    for (int tick = 0; tick < 10; ++tick) {
        r = execute_brake(playback, wheel, .25f, 1.0f);
        CHECK(r.status_ == BrakeExecutionStatus::completed);
    }
    // Duration=2*.5 + (4-1)/2=2.5. Endpoint reference does not imply measured rest.
    CHECK(r.reference_.profile_finished_ && playback.elapsed() == 2.5f);
    CHECK(r.axis_report_->speed_reference_ == 0.0f && measured == 4.0f && output == -30);
    r = execute_brake(playback, wheel, .25f, 1.0f);
    CHECK(r.status_ == BrakeExecutionStatus::completed && playback.elapsed() == 2.5f);
    CHECK(wheel.has_brake_request());
    playback.reset();
    CHECK(!playback.request() && wheel.has_brake_request());
}

void rejected_inputs_and_conversion() {
    const auto plan = plan_brake({2.0f, 4.0f, 30.0f}, 4.0f, 0.0f);
    VelocityAxisController wheel(0, {}, ctl::pid::Config{}.kp(1.0f), measure, set);
    BrakePlayback playback;
    CHECK(playback.start(plan).status_ == BrakeReferenceStatus::ready);
    const int before = writes;
    const int before_reads = reads;
    for (float scale : {0.0f, -1.0f, inf, nan}) {
        const auto r = execute_brake(playback, wheel, .25f, scale);
        CHECK(r.status_ == BrakeExecutionStatus::speed_scale_rejected);
        CHECK(!r.tracking_status_ && !r.axis_report_);
        CHECK(playback.elapsed() == 0.0f && writes == before && reads == before_reads);
    }
    for (float dt : {0.0f, -.1f, inf, nan}) {
        const auto r = execute_brake(playback, wheel, dt, 1.0f);
        CHECK(r.status_ == BrakeExecutionStatus::reference_failed);
        CHECK(r.reference_.status_ == BrakeReferenceStatus::dt_rejected);
        CHECK(!r.tracking_status_ && !r.axis_report_ && playback.elapsed() == 0.0f);
    }
    auto r = execute_brake(playback, wheel, .6f, 1.0f);
    CHECK(r.status_ == BrakeExecutionStatus::axis_failed && r.axis_report_);
    CHECK(r.axis_report_->status_ == UpdateStatus::invalid_dt);
    CHECK(!r.axis_report_->measured_speed_);
    CHECK(playback.elapsed() == 0.0f && writes == before && reads == before_reads);
    CHECK(wheel.has_brake_request());

    auto broken = plan;
    broken.request_.reset();
    CHECK(playback.start(broken).status_ == BrakeReferenceStatus::ready);
    r = execute_brake(playback, wheel, .25f, 1.0f);
    CHECK(r.status_ == BrakeExecutionStatus::request_unavailable && !r.request_status_);
    broken.request_ = PlannedBrakeRequest{2.0f, 4.0f, 0.0f};
    CHECK(playback.start(broken).status_ == BrakeReferenceStatus::ready);
    r = execute_brake(playback, wheel, .25f, 1.0f);
    CHECK(r.status_ == BrakeExecutionStatus::request_rejected);
    CHECK(r.request_status_ == BrakeRequestStatus::limit_effort_non_positive);
    CHECK(!r.tracking_status_ && !r.axis_report_ && playback.elapsed() == 0.0f);
    broken.request_ = PlannedBrakeRequest{nan, 4.0f, 30.0f};
    CHECK(playback.start(broken).status_ == BrakeReferenceStatus::ready);
    r = execute_brake(playback, wheel, .25f, 1.0f);
    CHECK(r.status_ == BrakeExecutionStatus::request_rejected);
    CHECK(r.request_status_ == BrakeRequestStatus::deceleration_non_finite);

    CHECK(playback.start(plan).status_ == BrakeReferenceStatus::ready);
    r = execute_brake(playback, wheel, .25f, std::numeric_limits<float>::max());
    CHECK(r.status_ == BrakeExecutionStatus::reference_conversion_failed);
    CHECK(!r.tracking_status_ && !r.axis_report_ && playback.elapsed() == 0.0f);
    // A manually specified constant reference isolates nonzero-to-zero underflow.
    auto tiny = plan;
    tiny.profile_ = ctl::planning::trapezoid::RateTrapezoidProfile{};
    tiny.profile_->duration_ = 1.0f;
    tiny.profile_->phase_[0].duration_ = 1.0f;
    tiny.profile_->phase_[0].phase_start_.value_ = std::numeric_limits<float>::min();
    CHECK(playback.start(tiny).status_ == BrakeReferenceStatus::ready);
    r = execute_brake(playback, wheel, .25f, std::numeric_limits<float>::denorm_min());
    CHECK(r.status_ == BrakeExecutionStatus::reference_conversion_failed);
    CHECK(!r.axis_report_ && playback.elapsed() == 0.0f && writes == before);
}

void missing_callbacks_and_pid_failure() {
    const auto plan = plan_brake({2.0f, 4.0f, 30.0f}, 4.0f, 0.0f);
    BrakePlayback playback;
    CHECK(playback.start(plan).status_ == BrakeReferenceStatus::ready);
    VelocityAxisController no_measure(0, {}, ctl::pid::Config{}, nullptr, set);
    const int before = writes;
    const auto missing = execute_brake(playback, no_measure, .25f, 1.0f);
    CHECK(missing.status_ == BrakeExecutionStatus::axis_failed);
    CHECK(missing.axis_report_->status_ == UpdateStatus::measurement_unavailable);
    CHECK(!missing.axis_report_->measured_speed_);
    VelocityAxisController no_output(0, {}, ctl::pid::Config{}, measure, nullptr);
    const auto absent = execute_brake(playback, no_output, .25f, 1.0f);
    CHECK(absent.status_ == BrakeExecutionStatus::axis_failed);
    CHECK(absent.axis_report_->status_ == UpdateStatus::output_unavailable);
    CHECK(!absent.axis_report_->measured_speed_);
    VelocityAxisController overflow(0, {}, ctl::pid::Config{}.kp(std::numeric_limits<float>::max())
                      .out_range(ctl::pid::LimitMode::unlimited), measure, set);
    measured = -4.0f;
    const auto failed = execute_brake(playback, overflow, .25f, 1.0f);
    CHECK(failed.status_ == BrakeExecutionStatus::axis_failed);
    CHECK(failed.axis_report_->status_ == UpdateStatus::pid_failed);
    CHECK(failed.axis_report_->speed_reference_ == 3.875f);
    CHECK(failed.axis_report_->measured_speed_ == -4.0f);
    CHECK(!failed.axis_report_->pid_status_ && !failed.axis_report_->output_callback_called_);
    CHECK(writes == before && playback.elapsed() == 0.0f);
    measured = 4.0f;
}

void signed_references_and_caller_acceptance() {
    BrakePlayback playback;
    VelocityAxisController wheel(0, {}, ctl::pid::Config{}.kp(100.0f).out_range(1000.0f), measure, set);
    const auto negative = plan_brake({2.0f, 4.0f, 30.0f}, -4.0f, 0.0f);
    CHECK(playback.start(negative).status_ == BrakeReferenceStatus::ready);
    measured = -4.0f;
    auto r = execute_brake(playback, wheel, .25f, 1.0f);
    CHECK(r.status_ == BrakeExecutionStatus::completed);
    CHECK(r.axis_report_->speed_reference_ == -3.875f && output == 12);
    const auto crossing = plan_brake({2.0f, 4.0f, 30.0f}, .1f, -1.0f);
    CHECK(crossing.target_issue_ == ctl::planning::trapezoid::TargetIssue::insufficient_braking_span);
    CHECK(playback.start(crossing).status_ == BrakeReferenceStatus::ready);
    r = execute_brake(playback, wheel, .25f, 1.0f);
    CHECK(r.status_ == BrakeExecutionStatus::completed && r.reference_.reference_);
    CHECK(r.reference_.reference_->value_ < 0.0f);
    measured = 4.0f;
}
}  // namespace

int main() {
    anchors_and_progress();
    rejected_inputs_and_conversion();
    missing_callbacks_and_pid_failure();
    signed_references_and_caller_acceptance();
    std::puts(failures ? "FAILED" : "ALL PASS");
    return failures ? 1 : 0;
}

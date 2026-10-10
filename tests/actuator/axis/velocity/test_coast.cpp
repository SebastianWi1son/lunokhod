#include <actuator/axis/velocity/velocity_axis_controller.hpp>

#include <cmath>
#include <cstdio>
#include <limits>

using namespace lunokhod::actuator::velocity;

namespace {
int failures = 0;
int reads = 0;
int writes = 0;
int coasts = 0;
uint8_t last_id = 0;
float measured = 0.0f;
int16_t output = 0;
float measure(uint8_t id, float) { last_id = id; ++reads; return measured; }
void set(uint8_t id, int16_t value) { last_id = id; output = value; ++writes; }
void freewheel(uint8_t id) { last_id = id; ++coasts; }

#define CHECK(x) do { if (!(x)) { \
    std::printf("FAIL %d: %s\n", __LINE__, #x); ++failures; \
} } while (false)

void held_coast_and_release() {
    measured = 0.0f;
    VelocityAxisController wheel(42, {1000.0f, 0.0f}, ctl::pid::Config{}.kp(1.0f), measure, set, freewheel);
    wheel.set_cmd(7.0f);
    CHECK(wheel.update(.01f).status_ == UpdateStatus::completed);
    CHECK(wheel.effort() == 7);
    const int before_writes = writes;
    const int before_reads = reads;
    const int before_coasts = coasts;
    CHECK(wheel.coast() == CoastRequestStatus::accepted);
    CHECK(wheel.mode() == OutputMode::coast && !wheel.has_brake_request());
    CHECK(writes == before_writes && coasts == before_coasts);
    // Bad data in a disused measurement path does not block a coast callback.
    measured = std::numeric_limits<float>::quiet_NaN();
    wheel.set_cmd(100.0f);
    wheel.release_brake();
    CHECK(wheel.coast() == CoastRequestStatus::accepted);
    const auto report = wheel.update(.01f);
    CHECK(report.status_ == UpdateStatus::completed && report.mode_ == OutputMode::coast);
    CHECK(report.coast_callback_called_ && !report.output_callback_called_);
    CHECK(!report.braking_ && !report.pid_status_ && !report.speed_reference_);
    CHECK(!report.measured_speed_);
    CHECK(report.pid_error_ == ctl::pid::Error::none);
    CHECK(reads == before_reads && writes == before_writes && coasts == before_coasts + 1);
    CHECK(last_id == 42 && wheel.effort() == 7 && wheel.get_speed() == 0.0f);
    wheel.stop();
    CHECK(wheel.mode() == OutputMode::coast && coasts == before_coasts + 2);
    CHECK(writes == before_writes && wheel.effort() == 7);

    for (float dt : {0.0f, -1.0f, .5001f, std::numeric_limits<float>::infinity(),
                     std::numeric_limits<float>::quiet_NaN()}) {
        const auto failed = wheel.update(dt);
        CHECK(failed.status_ == UpdateStatus::invalid_dt && failed.mode_ == OutputMode::coast);
        CHECK(!failed.coast_callback_called_ && !failed.output_callback_called_);
    }
    CHECK(coasts == before_coasts + 2 && reads == before_reads && writes == before_writes);
    wheel.release_coast();
    CHECK(wheel.mode() == OutputMode::speed_control);
    CHECK(writes == before_writes && coasts == before_coasts + 2);
    measured = 0.0f;
    const auto released = wheel.update(.01f);
    CHECK(released.status_ == UpdateStatus::completed && released.speed_reference_ == 0.0f);
    CHECK(released.measured_speed_ == 0.0f);
    CHECK(released.output_callback_called_ && !released.coast_callback_called_ && output == 0);
    wheel.set_cmd(3.0f);
    wheel.release_coast();
    CHECK(wheel.update(.01f).speed_reference_ == 3.0f && output == 3);
}

void missing_output_is_not_faked() {
    measured = 0.0f;
    VelocityAxisController legacy(1, {}, ctl::pid::Config{}.kp(1.0f), measure, set);
    CHECK(legacy.track_brake({5.0f, 30.0f}) == BrakeRequestStatus::valid);
    CHECK(legacy.coast() == CoastRequestStatus::output_unavailable);
    CHECK(legacy.mode() == OutputMode::brake_reference && legacy.has_brake_request());
    const auto report = legacy.update(.01f);
    CHECK(report.speed_reference_ == 5.0f && output == 5);
    CHECK(!report.coast_callback_called_);
    VelocityAxisController coast_only(2, {}, ctl::pid::Config{}, nullptr, nullptr, freewheel);
    CHECK(coast_only.coast() == CoastRequestStatus::accepted);
    const int before = coasts;
    CHECK(coast_only.update(.01f).status_ == UpdateStatus::completed);
    CHECK(coasts == before + 1 && last_id == 2);
    coast_only.release_coast();
    CHECK(coast_only.update(.01f).status_ == UpdateStatus::measurement_unavailable);
}

void all_mode_transitions() {
    for (OutputMode from : {OutputMode::speed_control, OutputMode::immediate_brake,
                            OutputMode::brake_reference, OutputMode::coast}) {
        for (OutputMode to : {OutputMode::speed_control, OutputMode::immediate_brake,
                              OutputMode::brake_reference, OutputMode::coast}) {
            VelocityAxisController wheel(3, {1000.0f, 0.0f}, ctl::pid::Config{}.kp(1.0f), measure, set, freewheel);
            measured = 2.0f;
            const auto select = [&](OutputMode mode) {
                switch (mode) {
                case OutputMode::speed_control:
                    wheel.release_brake();
                    wheel.release_coast();
                    wheel.set_cmd(6.0f);
                    break;
                case OutputMode::immediate_brake:
                    CHECK(wheel.brake({30.0f}) == BrakeRequestStatus::valid);
                    break;
                case OutputMode::brake_reference:
                    CHECK(wheel.track_brake({5.0f, 30.0f}) == BrakeRequestStatus::valid);
                    break;
                case OutputMode::coast:
                    CHECK(wheel.coast() == CoastRequestStatus::accepted);
                    break;
                }
            };
            select(from);
            CHECK(wheel.update(.01f).status_ == UpdateStatus::completed);
            CHECK(wheel.brake({0.0f}) == BrakeRequestStatus::limit_effort_non_positive);
            CHECK(wheel.track_brake({std::numeric_limits<float>::quiet_NaN(), 30.0f})
                  == BrakeRequestStatus::speed_reference_non_finite);
            CHECK(wheel.mode() == from);
            const int old_writes = writes;
            const int old_coasts = coasts;
            select(to);
            CHECK(writes == old_writes && coasts == old_coasts);
            CHECK(wheel.mode() == to);
            const auto report = wheel.update(.01f);
            CHECK(report.status_ == UpdateStatus::completed && report.mode_ == to);
            CHECK(wheel.has_brake_request()
                  == (to == OutputMode::immediate_brake || to == OutputMode::brake_reference));
            if (to == OutputMode::coast) {
                CHECK(coasts == old_coasts + 1 && writes == old_writes);
                CHECK(!report.speed_reference_ && !report.pid_status_ && !report.braking_);
            } else {
                CHECK(writes == old_writes + 1 && coasts == old_coasts);
                // Pure P, transparent planner: output = selected reference - 2.
                const int expected = to == OutputMode::speed_control ? 4
                                   : to == OutputMode::immediate_brake ? -2 : 3;
                CHECK(output == expected);
            }
        }
    }
}

void history_does_not_survive_coast() {
    measured = 0.0f;
    const auto integral = ctl::pid::Config{}.ki(100.0f).out_range(1000.0f);
    VelocityAxisController wheel(4, {}, integral, measure, set, freewheel);
    CHECK(wheel.track_brake({10.0f, 100.0f}) == BrakeRequestStatus::valid);
    CHECK(wheel.update(.01f).status_ == UpdateStatus::completed && output == 5);
    CHECK(wheel.update(.01f).status_ == UpdateStatus::completed && output == 15);
    CHECK(wheel.coast() == CoastRequestStatus::accepted);
    CHECK(wheel.update(.01f).status_ == UpdateStatus::completed);
    CHECK(wheel.track_brake({10.0f, 100.0f}) == BrakeRequestStatus::valid);
    // New entry starts integral history at zero: .5*(10+0)*100*.01 = 5.
    CHECK(wheel.update(.01f).status_ == UpdateStatus::completed && output == 5);
    CHECK(wheel.coast() == CoastRequestStatus::accepted);
    wheel.release_coast();
    CHECK(wheel.update(.01f).status_ == UpdateStatus::completed && output == 0);
}
}  // namespace

int main() {
    held_coast_and_release();
    missing_output_is_not_faked();
    all_mode_transitions();
    history_does_not_survive_coast();
    std::puts(failures ? "FAILED" : "ALL PASS");
    return failures ? 1 : 0;
}

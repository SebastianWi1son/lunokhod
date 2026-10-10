#include <actuator/observation/standstill.hpp>

#include <cmath>
#include <cstdio>
#include <limits>

using namespace lunokhod::actuator::observation;

namespace {
int failures = 0;
const float nan = std::numeric_limits<float>::quiet_NaN();
const float inf = std::numeric_limits<float>::infinity();

#define CHECK(x) do { if (!(x)) { \
    std::printf("FAIL %d: %s\n", __LINE__, #x); ++failures; \
} } while (false)

void sample_intervals_and_boundaries() {
    StandstillMonitor monitor({1.0f, .5f});
    auto r = monitor.observe(1.0f, .25f);
    CHECK(r.status_ == StandstillStatus::observed && r.speed_condition_met_);
    CHECK(r.measured_speed_ == 1.0f && r.credited_duration_ == 0.0f);
    CHECK(!r.duration_condition_met_);
    r = monitor.observe(-1.0f, .25f);
    CHECK(r.speed_condition_met_ && r.credited_duration_ == .25f);
    CHECK(!r.duration_condition_met_);
    r = monitor.observe(0.0f, .25f);
    CHECK(r.credited_duration_ == .5f && r.duration_condition_met_);
    r = monitor.observe(0.0f, std::numeric_limits<float>::max());
    CHECK(r.status_ == StandstillStatus::observed && r.credited_duration_ == .5f);
    r = monitor.observe(1.001f, .25f);
    CHECK(r.status_ == StandstillStatus::observed && !r.speed_condition_met_);
    CHECK(r.credited_duration_ == 0.0f && !r.duration_condition_met_);
    r = monitor.observe(0.0f, .25f);
    CHECK(r.credited_duration_ == 0.0f && !r.duration_condition_met_);
    r = monitor.observe(0.0f, .6f);
    CHECK(r.credited_duration_ == .5f && r.duration_condition_met_);
    monitor.reset();
    CHECK(monitor.observe(0.0f, .25f).credited_duration_ == 0.0f);

    StandstillMonitor instantaneous({0.0f, 0.0f});
    CHECK(instantaneous.observe(-0.0f, .01f).duration_condition_met_);
    CHECK(!instantaneous.observe(std::numeric_limits<float>::denorm_min(), .01f)
          .duration_condition_met_);
}

void interrupted_evidence() {
    StandstillMonitor monitor({1.0f, .25f});
    for (float invalid : {nan, inf, -inf}) {
        CHECK(monitor.observe(0.0f, .25f).status_ == StandstillStatus::observed);
        CHECK(monitor.observe(0.0f, .25f).duration_condition_met_);
        const auto r = monitor.observe(invalid, .25f);
        CHECK(r.status_ == StandstillStatus::measurement_non_finite);
        CHECK(r.measured_speed_ && !std::isfinite(*r.measured_speed_));
        CHECK(!r.speed_condition_met_ && !r.duration_condition_met_);
        CHECK(r.credited_duration_ == 0.0f);
        CHECK(monitor.observe(0.0f, .25f).credited_duration_ == 0.0f);
    }
    CHECK(monitor.observe(0.0f, .25f).duration_condition_met_);
    const auto missing = monitor.observe(std::nullopt, .25f);
    CHECK(missing.status_ == StandstillStatus::measurement_unavailable);
    CHECK(!missing.measured_speed_ && !missing.duration_condition_met_);
    CHECK(monitor.observe(0.0f, .25f).credited_duration_ == 0.0f);
    for (float dt : {0.0f, -.1f, nan, inf}) {
        CHECK(monitor.observe(0.0f, .25f).duration_condition_met_);
        const auto r = monitor.observe(0.0f, dt);
        CHECK(r.status_ == StandstillStatus::dt_rejected && r.measured_speed_ == 0.0f);
        CHECK(!r.duration_condition_met_ && r.credited_duration_ == 0.0f);
        CHECK(monitor.observe(0.0f, .25f).credited_duration_ == 0.0f);
    }
}

void configuration_and_numeric_limits() {
    for (StandstillConfig config : {StandstillConfig{-1.0f, 0.0f}, {nan, 0.0f},
                                     {inf, 0.0f}, {0.0f, -1.0f}, {0.0f, nan}, {0.0f, inf}}) {
        StandstillMonitor monitor(config);
        const auto r = monitor.observe(0.0f, .01f);
        CHECK(r.status_ == StandstillStatus::configuration_rejected);
        CHECK(!r.duration_condition_met_ && r.credited_duration_ == 0.0f);
    }
    StandstillMonitor large({0.0f, std::numeric_limits<float>::max()});
    CHECK(large.observe(0.0f, 1.0f).credited_duration_ == 0.0f);
    CHECK(large.observe(0.0f, 1.0f).credited_duration_ == 1.0f);
    const auto lost = large.observe(0.0f, std::numeric_limits<float>::denorm_min());
    CHECK(lost.status_ == StandstillStatus::duration_unrepresentable);
    CHECK(!lost.duration_condition_met_ && lost.credited_duration_ == 0.0f);
    CHECK(large.observe(0.0f, 1.0f).credited_duration_ == 0.0f);
    CHECK(large.observe(0.0f, std::numeric_limits<float>::max()).duration_condition_met_);
}
}  // namespace

int main() {
    sample_intervals_and_boundaries();
    interrupted_evidence();
    configuration_and_numeric_limits();
    std::puts(failures ? "FAILED" : "ALL PASS");
    return failures ? 1 : 0;
}

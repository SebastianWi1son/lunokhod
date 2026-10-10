#include <actuator/axis/velocity/shared/check_brake_request.hpp>

#include <cmath>
#include <cstdio>
#include <limits>

using lunokhod::actuator::velocity::BrakeRequestStatus;
using lunokhod::actuator::velocity::BrakeReferenceRequest;
using lunokhod::actuator::velocity::ImmediateBrakeRequest;
using lunokhod::actuator::velocity::PlannedBrakeRequest;
using lunokhod::actuator::velocity::check::check_brake_request;
using lunokhod::actuator::velocity::check::check_effort_limit;

static int failures = 0;
#define CHECK(condition) do { \
    if (!(condition)) { \
        std::printf("FAIL %d: %s\n", __LINE__, #condition); \
        ++failures; \
    } \
} while (false)

static void test_effort_limits() {
    const float infinity = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    struct Case {
        float effort;
        BrakeRequestStatus expected;
    };
    // Expected outcomes follow the contract, not another checker or PID.
    const Case cases[] = {
        {nan, BrakeRequestStatus::limit_effort_non_finite},
        {infinity, BrakeRequestStatus::limit_effort_non_finite},
        {-infinity, BrakeRequestStatus::limit_effort_non_finite},
        {0.0f, BrakeRequestStatus::limit_effort_non_positive},
        {-0.0f, BrakeRequestStatus::limit_effort_non_positive},
        {-1.0f, BrakeRequestStatus::limit_effort_non_positive},
        {0.5f, BrakeRequestStatus::valid},
        {1000.0f, BrakeRequestStatus::valid},
        {32767.0f, BrakeRequestStatus::valid},
        {std::nextafter(32767.0f, infinity),
         BrakeRequestStatus::limit_effort_out_of_range},
        {32768.0f, BrakeRequestStatus::limit_effort_out_of_range},
        {std::numeric_limits<float>::max(),
         BrakeRequestStatus::limit_effort_out_of_range},
    };
    for (const auto& item : cases) {
        CHECK(check_effort_limit(item.effort) == item.expected);
        CHECK(check_brake_request(ImmediateBrakeRequest{item.effort}) == item.expected);
        CHECK(check_brake_request(PlannedBrakeRequest{20.0f, 50.0f, item.effort})
              == item.expected);
        CHECK(check_brake_request(BrakeReferenceRequest{2.0f, item.effort})
              == item.expected);
    }
}

static void test_planning_limits() {
    const float infinity = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    struct Case {
        float value;
        BrakeRequestStatus deceleration_status;
        BrakeRequestStatus jerk_status;
    };
    const Case cases[] = {
        {nan, BrakeRequestStatus::deceleration_non_finite,
              BrakeRequestStatus::jerk_non_finite},
        {infinity, BrakeRequestStatus::deceleration_non_finite,
                   BrakeRequestStatus::jerk_non_finite},
        {-infinity, BrakeRequestStatus::deceleration_non_finite,
                    BrakeRequestStatus::jerk_non_finite},
        {0.0f, BrakeRequestStatus::deceleration_non_positive,
               BrakeRequestStatus::jerk_non_positive},
        {-0.0f, BrakeRequestStatus::deceleration_non_positive,
                BrakeRequestStatus::jerk_non_positive},
        {-1.0f, BrakeRequestStatus::deceleration_non_positive,
                BrakeRequestStatus::jerk_non_positive},
        {std::numeric_limits<float>::min(), BrakeRequestStatus::valid,
                                          BrakeRequestStatus::valid},
        {1.0f, BrakeRequestStatus::valid, BrakeRequestStatus::valid},
        {std::numeric_limits<float>::max(), BrakeRequestStatus::valid,
                                          BrakeRequestStatus::valid},
    };
    for (const auto& item : cases) {
        CHECK(check_brake_request(PlannedBrakeRequest{item.value, 50.0f, 1000.0f})
              == item.deceleration_status);
        CHECK(check_brake_request(PlannedBrakeRequest{20.0f, item.value, 1000.0f})
              == item.jerk_status);
    }
}

static void test_defaults_and_priority() {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    CHECK(check_brake_request(ImmediateBrakeRequest{})
          == BrakeRequestStatus::limit_effort_non_positive);
    CHECK(check_brake_request(PlannedBrakeRequest{})
          == BrakeRequestStatus::limit_effort_non_positive);

    // Priority is effort, deceleration, then jerk, even for mixed error kinds.
    CHECK(check_brake_request(PlannedBrakeRequest{nan, nan, 0.0f})
          == BrakeRequestStatus::limit_effort_non_positive);
    CHECK(check_brake_request(PlannedBrakeRequest{nan, 0.0f, 32768.0f})
          == BrakeRequestStatus::limit_effort_out_of_range);
    CHECK(check_brake_request(PlannedBrakeRequest{nan, 0.0f, 1000.0f})
          == BrakeRequestStatus::deceleration_non_finite);
    CHECK(check_brake_request(PlannedBrakeRequest{0.0f, nan, 1000.0f})
          == BrakeRequestStatus::deceleration_non_positive);
    CHECK(check_brake_request(PlannedBrakeRequest{20.0f, nan, 1000.0f})
          == BrakeRequestStatus::jerk_non_finite);

    const PlannedBrakeRequest request{20.0f, 50.0f, 32768.0f};
    CHECK(check_brake_request(request) == BrakeRequestStatus::limit_effort_out_of_range);
    CHECK(request.limit_effort_ == 32768.0f);
    CHECK(request.max_deceleration_ == 20.0f);
    CHECK(request.max_jerk_ == 50.0f);
}

static void test_reference_limits() {
    const float infinity = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    CHECK(check_brake_request(BrakeReferenceRequest{})
          == BrakeRequestStatus::limit_effort_non_positive);
    const float finite_references[] = {
        -std::numeric_limits<float>::max(), -2.0f, -0.0f, 0.0f,
        std::numeric_limits<float>::denorm_min(), 2.0f,
        std::numeric_limits<float>::max(),
    };
    for (const float speed : finite_references) {
        const BrakeReferenceRequest request{speed, 30.0f};
        CHECK(check_brake_request(request) == BrakeRequestStatus::valid);
        CHECK(request.speed_reference_ == speed && request.limit_effort_ == 30.0f);
        CHECK(std::signbit(request.speed_reference_) == std::signbit(speed));
    }
    const float rejected_references[] = {nan, infinity, -infinity};
    for (const float speed : rejected_references) {
        const BrakeReferenceRequest request{speed, 30.0f};
        CHECK(check_brake_request(request) == BrakeRequestStatus::speed_reference_non_finite);
        if (std::isnan(speed)) CHECK(std::isnan(request.speed_reference_));
        else CHECK(request.speed_reference_ == speed);
        CHECK(request.limit_effort_ == 30.0f);
    }
    // Effort rejection precedes reference validation; never wash either input.
    CHECK(check_brake_request(BrakeReferenceRequest{nan, 0.0f})
          == BrakeRequestStatus::limit_effort_non_positive);
    CHECK(check_brake_request(BrakeReferenceRequest{nan, 32768.0f})
          == BrakeRequestStatus::limit_effort_out_of_range);
}

int main() {
    test_effort_limits();
    test_planning_limits();
    test_defaults_and_priority();
    test_reference_limits();
    if (failures == 0) {
        std::puts("ALL PASS");
        return 0;
    }
    std::printf("%d FAILED\n", failures);
    return 1;
}

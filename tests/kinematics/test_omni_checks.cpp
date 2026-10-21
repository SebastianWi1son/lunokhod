#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <families/fixed_wheel/models/omni/solver/contracts/result.hpp>
#include <families/fixed_wheel/models/omni/solver/check/configuration.hpp>
#include <families/fixed_wheel/models/omni/solver/check/inverse.hpp>
#include <families/fixed_wheel/models/omni/solver/check/forward.hpp>

namespace o = lunokhod::fixed_wheel::omni;
static int checks = 0;
static void check(bool value, int line) {
    ++checks;
    if (!value) { std::fprintf(stderr, "FAIL line %d\n", line); std::exit(1); }
}
#define CHECK(x) check(bool(x), __LINE__)

template<std::size_t N>
void wheel_checks() {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    const o::SolveResult<N> empty{};
    CHECK(!empty.inverse_.request_status_ && !empty.inverse_.geometry_status_);
    CHECK(!empty.inverse_.numerics_status_ && !empty.inverse_.output_report_);
    CHECK(!empty.inverse_.wheel_speeds_ && !empty.forward_.feedback_report_);
    CHECK(!empty.forward_.geometry_status_ && !empty.forward_.numerics_status_);
    CHECK(!empty.forward_.output_status_ && !empty.forward_.twist_);
    for (auto state : o::FeedbackReport<N>{}.wheel_)
        CHECK(state == o::WheelFeedbackStatus::not_checked);
    // Every combination of missing, dirty and finite measurements.
    int combinations = 1;
    for (std::size_t i = 0; i < N; ++i) combinations *= 3;
    for (int mask = 0; mask < combinations; ++mask) {
        lunokhod::fixed_wheel::FixedWheelFeedback<N> feedback{};
        int digits = mask;
        for (std::size_t i = 0; i < N; ++i) {
            const int digit = digits % 3;
            digits /= 3;
            feedback.wheel_[i] = {digit == 2 ? float(i) : nan, digit != 0};
        }
        const auto report = o::check::check_feedback(feedback);
        digits = mask;
        for (std::size_t i = 0; i < N; ++i) {
            const o::WheelFeedbackStatus expected[] = {
                o::WheelFeedbackStatus::missing_measurement,
                o::WheelFeedbackStatus::non_finite,
                o::WheelFeedbackStatus::finite_measurement};
            CHECK(report.wheel_[i] == expected[digits % 3]);
            digits /= 3;
        }
    }
    for (unsigned int count = 0; count < 256; ++count) {
        lunokhod::WheelSpeeds speeds{};
        speeds.count_ = static_cast<uint8_t>(count);
        const auto report = o::check::check_inverse_output<N>(speeds);
        CHECK(report.status_ == (count == N ? o::InverseOutputStatus::valid
                                          : o::InverseOutputStatus::unexpected_wheel_count));
        CHECK(!report.wheel_index_);
    }
    for (unsigned int mask = 1; mask < (1u << N); ++mask) {
        for (float dirty : {nan, inf, -inf}) {
            lunokhod::WheelSpeeds speeds{};
            speeds.count_ = N;
            std::size_t first = N;
            for (std::size_t i = 0; i < N; ++i) {
                if (mask & (1u << i)) {
                    speeds.values_[i] = dirty;
                    if (first == N) first = i;
                }
            }
            const auto report = o::check::check_inverse_output<N>(speeds);
            CHECK(report.status_ == o::InverseOutputStatus::wheel_non_finite);
            CHECK(report.wheel_index_ == first);
        }
    }
    lunokhod::WheelSpeeds speeds{};
    speeds.count_ = N;
    for (std::size_t i = N; i < 6; ++i) speeds.values_[i] = nan;
    CHECK(o::check::check_inverse_output<N>(speeds).status_ == o::InverseOutputStatus::valid);
}
int main() {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    for (int field = 0; field < 3; ++field) {
        for (float dirty : {nan, inf, -inf}) {
            o::Geometry g{0.5f, 0, 0.125f};
            if (field == 0) g.center_radius_ = dirty;
            if (field == 1) g.angle_offset_ = dirty;
            if (field == 2) g.wheel_radius_ = dirty;
            CHECK(o::check::check_geometry(g) == o::GeometryStatus::non_finite);
            lunokhod::Twist t{};
            if (field == 0) t.vx_ = dirty;
            if (field == 1) t.vy_ = dirty;
            if (field == 2) t.wz_ = dirty;
            CHECK(o::check::check_request({t}) == o::RequestStatus::non_finite);
        }
    }
    for (float value : {-1.0f, -0.0f, 0.0f}) {
        CHECK(o::check::check_geometry({value, 0, 1}) == o::GeometryStatus::non_positive);
        CHECK(o::check::check_geometry({1, 0, value}) == o::GeometryStatus::non_positive);
        CHECK(o::check::check_geometry({1, value, 1}) == o::GeometryStatus::valid);
    }
    CHECK(o::check::check_geometry({0, nan, 1}) == o::GeometryStatus::non_finite);
    CHECK(o::check::check_geometry({0, 0, inf}) == o::GeometryStatus::non_finite);
    CHECK(o::check::check_request({{1, -2, 3}}) == o::RequestStatus::compatible);
    CHECK(o::check::check_forward_output({nan, inf, inf}) == o::ForwardOutputStatus::vx_non_finite);
    CHECK(o::check::check_forward_output({0, inf, nan}) == o::ForwardOutputStatus::vy_non_finite);
    CHECK(o::check::check_forward_output({0, 0, -inf}) == o::ForwardOutputStatus::wz_non_finite);
    wheel_checks<3>(); wheel_checks<4>(); wheel_checks<5>(); wheel_checks<6>();
    std::printf("PASS: Omni checks, %d checks\n", checks);
}

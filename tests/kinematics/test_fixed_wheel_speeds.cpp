#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <limits>

#include <families/fixed_wheel/feedback/wheel_speeds.hpp>

using namespace lunokhod;
using namespace lunokhod::fixed_wheel;
static int checks = 0;

static void require(bool condition) {
    ++checks;
    if (!condition) {
        std::fprintf(stderr, "FAIL: check %d\n", checks);
        std::exit(EXIT_FAILURE);
    }
}

template<std::size_t N>
static void test_copy() {
    FixedWheelFeedback<N> feedback{};
    for (std::size_t wheel = 0; wheel < N; ++wheel) {
        feedback.wheel_[wheel] = {float(wheel) * 0.25f - 2.0f, true};
    }
    const auto speeds = fixed_wheel::feedback::copy_wheel_speeds(feedback);
    require(speeds.count_ == N);
    for (std::size_t wheel = 0; wheel < N; ++wheel) {
        const float expected = float(wheel) * 0.25f - 2.0f;
        require(speeds.values_[wheel] == expected);
        require(feedback.wheel_[wheel].velocity_ == expected);
        require(feedback.wheel_[wheel].has_meas_);
    }
    constexpr auto capacity = std::extent_v<decltype(WheelSpeeds::values_)>;
    for (std::size_t wheel = N; wheel < capacity; ++wheel) {
        require(speeds.values_[wheel] == 0.0f);
    }

    const float fixtures[] = {0.0f, -0.0f,
        std::numeric_limits<float>::denorm_min(), std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max(), std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN()};
    for (std::size_t wheel = 0; wheel < N; ++wheel) {
        for (float value : fixtures) {
            for (bool provided : {false, true}) {
                feedback.wheel_[wheel] = {value, provided};
                const auto copied = fixed_wheel::feedback::copy_wheel_speeds(feedback);
                require(copied.count_ == N);
                if (std::isnan(value)) {
                    require(std::isnan(copied.values_[wheel]));
                    require(std::isnan(feedback.wheel_[wheel].velocity_));
                } else {
                    require(copied.values_[wheel] == value);
                    require(std::signbit(copied.values_[wheel]) == std::signbit(value));
                    require(feedback.wheel_[wheel].velocity_ == value);
                }
                // Packaging is not validation: even unprovided values are copied unchanged.
                require(feedback.wheel_[wheel].has_meas_ == provided);
            }
        }
        feedback.wheel_[wheel] = {float(wheel) * 0.25f - 2.0f, true};
    }
}

int main() {
    test_copy<1>();
    test_copy<2>();
    test_copy<3>();
    test_copy<4>();
    test_copy<5>();
    test_copy<6>();
    std::printf("PASS: fixed wheel feedback packaging, %d checks\n", checks);
}

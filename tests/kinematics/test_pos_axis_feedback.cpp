#include "ackermann_test_support.hpp"
#include <array>
#include <cstring>
#include <common/check_pos_axis_feedback.hpp>

using namespace ackermann_test;
using Status = lunokhod::PosAxisFeedbackStatus;

int main() {
    const std::array<float, 9> values{0, -0.0f, 1, -1, tiny, max, quiet_nan, inf, -inf};
    for (int i = 0; i < 9; ++i) {
        for (bool provided : {false, true}) {
            const lunokhod::PosAxisFeedback feedback{values[i], provided};
            const float before = feedback.position_;
            const auto expected = !provided ? Status::missing_measurement
                : i < 6 ? Status::finite_measurement : Status::non_finite;
            CHECK(lunokhod::check::check_pos_axis_feedback(feedback) == expected);
            CHECK(std::memcmp(&before, &feedback.position_, sizeof(float)) == 0);
            CHECK(feedback.has_meas_ == provided);
        }
    }
    std::printf("PASS: shared position-axis feedback, %d checks\n", checks);
}

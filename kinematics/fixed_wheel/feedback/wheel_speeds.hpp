#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "contracts.hpp"
#include "feedback/feedback_fixed_wheel.hpp"

namespace lunokhod::kinematics::fixed_wheel {

// Copies values in array order; does not validate presence or finiteness.
// Callers must check feedback before interpreting these values as measurements.
template<std::size_t N>
inline WheelSpeeds copy_wheel_speeds(const FixedWheelFeedback<N>& feedback) {
    static_assert(N > 0, "Wheel count must be positive");
    static_assert(N <= std::extent_v<decltype(WheelSpeeds::values_)>,
                  "Wheel count exceeds WheelSpeeds capacity");

    WheelSpeeds measured{};
    measured.count_ = static_cast<std::uint8_t>(N);
    for (std::size_t wheel = 0; wheel < N; ++wheel) {
        measured.values_[wheel] = feedback.wheel_[wheel].velocity_;
    }
    return measured;
}

} // namespace lunokhod::kinematics::fixed_wheel

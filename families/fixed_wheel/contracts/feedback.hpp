#pragma once

#include <array>
#include <cstddef>

#include <contracts/feedback/axis_feedback.hpp>

namespace lunokhod::fixed_wheel {


template<std::size_t N>
struct FixedWheelFeedback {
    static_assert(N > 0, "Wheel count must be positive");
    // Array indices must match the wheel order in the model's geometry configuration.
    std::array<VelAxisFeedback, N> wheel_;
};


}

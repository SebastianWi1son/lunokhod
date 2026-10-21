#pragma once

#include <array>
#include <cstddef>
#include <common/vel_axis_feedback_status.hpp>
#include <common/twist_finite_status.hpp>

namespace lunokhod::fixed_wheel::omni {

using WheelFeedbackStatus = VelAxisFeedbackStatus;

template<std::size_t N>
struct FeedbackReport {
    static_assert(N >= 3 && N <= 6, "Omni wheel count must be in [3, 6]");
    // Same index order as FixedWheelFeedback<N>; value-initialized to not_checked.
    std::array<WheelFeedbackStatus, N> wheel_{};
};

enum class ForwardNumericsStatus {
    valid,
    wheel_angle_resolution_lost,
    angular_denominator_non_finite,
    angular_denominator_non_positive,
    linear_speed_non_finite,
    linear_speed_underflow,
    accumulation_non_finite,
};

using ForwardOutputStatus = TwistFiniteStatus;

} // namespace lunokhod::fixed_wheel::omni

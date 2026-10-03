#pragma once

#include <common/vel_axis_feedback_status.hpp>
#include <cstdint>
#include <common/twist_finite_status.hpp>

namespace lunokhod::fixed_wheel::mecanum {

using WheelFeedbackStatus = VelAxisFeedbackStatus;

struct FeedbackReport {
    // Same wheel order as FixedWheelFeedback<4>.
    WheelFeedbackStatus front_left_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus front_right_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus rear_left_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus rear_right_ = WheelFeedbackStatus::not_checked;
};

enum class ForwardNumericsStatus {
    valid,
    half_spacing_sum_non_finite,
    angular_denominator_non_finite,
    angular_denominator_non_positive,
};

using ForwardOutputStatus = TwistFiniteStatus;

} // namespace lunokhod::fixed_wheel::mecanum

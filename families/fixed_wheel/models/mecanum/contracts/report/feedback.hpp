#pragma once

#include <contracts/report/vel_axis_feedback_status.hpp>

namespace lunokhod::fixed_wheel::mecanum {

using WheelFeedbackStatus = VelAxisFeedbackStatus;

struct FeedbackReport {
    // Same wheel order as FixedWheelFeedback<4>.
    WheelFeedbackStatus front_left_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus front_right_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus rear_left_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus rear_right_ = WheelFeedbackStatus::not_checked;
};

} // namespace lunokhod::fixed_wheel::mecanum

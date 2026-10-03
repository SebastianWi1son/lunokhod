#pragma once

#include <common/vel_axis_feedback_status.hpp>

namespace lunokhod::fixed_wheel::diff {

using WheelFeedbackStatus = VelAxisFeedbackStatus;

struct FeedbackReport {
    WheelFeedbackStatus left_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus right_ = WheelFeedbackStatus::not_checked;
};

} // namespace lunokhod::fixed_wheel::diff

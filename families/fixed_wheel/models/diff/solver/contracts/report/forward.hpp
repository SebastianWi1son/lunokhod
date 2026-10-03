#pragma once

#include <common/vel_axis_feedback_status.hpp>
#include <common/twist_finite_status.hpp>

namespace lunokhod::fixed_wheel::diff {

using WheelFeedbackStatus = VelAxisFeedbackStatus;

struct FeedbackReport {
    WheelFeedbackStatus left_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus right_ = WheelFeedbackStatus::not_checked;
};

using ForwardOutputStatus = TwistFiniteStatus;

} // namespace lunokhod::fixed_wheel::diff

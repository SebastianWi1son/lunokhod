#pragma once

#include <families/fixed_wheel/shared/feedback.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/report/feedback.hpp>
#include <common/check_vel_axis_feedback.hpp>

namespace lunokhod::fixed_wheel::mecanum::check {

inline FeedbackReport check_feedback(const FixedWheelFeedback<4>& feedback) {
    return {
        lunokhod::check::check_vel_axis_feedback(feedback.wheel_[0]),
        lunokhod::check::check_vel_axis_feedback(feedback.wheel_[1]),
        lunokhod::check::check_vel_axis_feedback(feedback.wheel_[2]),
        lunokhod::check::check_vel_axis_feedback(feedback.wheel_[3]),
    };
}

} // namespace lunokhod::fixed_wheel::mecanum::check

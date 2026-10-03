#pragma once

#include <families/fixed_wheel/shared/feedback.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/report/forward.hpp>
#include <common/check_vel_axis_feedback.hpp>
#include <common/check_twist_finite.hpp>

namespace lunokhod::fixed_wheel::mecanum::check {

inline FeedbackReport check_feedback(const FixedWheelFeedback<4>& feedback) {
    return {
        lunokhod::check::check_vel_axis_feedback(feedback.wheel_[0]),
        lunokhod::check::check_vel_axis_feedback(feedback.wheel_[1]),
        lunokhod::check::check_vel_axis_feedback(feedback.wheel_[2]),
        lunokhod::check::check_vel_axis_feedback(feedback.wheel_[3]),
    };
}

inline ForwardOutputStatus check_forward_output(const Twist& twist) {
    return lunokhod::check::check_twist_finite(twist);
}

} // namespace lunokhod::fixed_wheel::mecanum::check

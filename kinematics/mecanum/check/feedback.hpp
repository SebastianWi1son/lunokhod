#pragma once

#include "feedback/feedback_fixed_wheel.hpp"
#include "mecanum/report/feedback.hpp"
#include "check/vel_axis_feedback.hpp"

namespace lunokhod::mecanum::check {

inline FeedbackReport check_feedback(const FixedWheelFeedback<4>& feedback) {
    return {
        kinematics::check::check_vel_axis_feedback(feedback.wheel_[0]),
        kinematics::check::check_vel_axis_feedback(feedback.wheel_[1]),
        kinematics::check::check_vel_axis_feedback(feedback.wheel_[2]),
        kinematics::check::check_vel_axis_feedback(feedback.wheel_[3]),
    };
}

} // namespace lunokhod::mecanum::check

#pragma once

#include "feedback/feedback_fixed_wheel.hpp"
#include "diff/report/feedback.hpp"
#include "check/vel_axis_feedback.hpp"

namespace lunokhod::diff::check {

inline FeedbackReport check_feedback(const FixedWheelFeedback<2>& feedback) {
    return {
        kinematics::check::check_vel_axis_feedback(feedback.wheel_[0]),
        kinematics::check::check_vel_axis_feedback(feedback.wheel_[1]),
    };
}

} // namespace lunokhod::diff::check

#pragma once

#include <families/fixed_wheel/contracts/feedback.hpp>
#include <families/fixed_wheel/models/diff/contracts/report/feedback.hpp>
#include <check/vel_axis_feedback.hpp>

namespace lunokhod::fixed_wheel::diff::check {

inline FeedbackReport check_feedback(const FixedWheelFeedback<2>& feedback) {
    return {
        lunokhod::check::check_vel_axis_feedback(feedback.wheel_[0]),
        lunokhod::check::check_vel_axis_feedback(feedback.wheel_[1]),
    };
}

} // namespace lunokhod::fixed_wheel::diff::check

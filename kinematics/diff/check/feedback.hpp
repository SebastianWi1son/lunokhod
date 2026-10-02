#pragma once

#include <cmath>

#include "feedback_fixed_wheel.hpp"
#include "diff/report/feedback.hpp"

namespace lunokhod::diff::check {


inline WheelFeedbackStatus check_wheel_feedback(const VelAxisFeedback& wheel) {
    if (!wheel.has_meas_) { return WheelFeedbackStatus::missing_measurement; }
    if (!std::isfinite(wheel.velocity_)) { return WheelFeedbackStatus::non_finite; }
    return WheelFeedbackStatus::finite_measurement;
}

inline FeedbackReport check_feedback(const FixedWheelFeedback<2>& feedback) {
    return {
        check_wheel_feedback(feedback.wheel_[0]),
        check_wheel_feedback(feedback.wheel_[1])
    };
}


}

#pragma once

#include <cmath>

#include "feedback_fixed_wheel.hpp"
#include "feedback_status_diff.hpp"

namespace lunokhod::detail {


inline DiffWheelFeedbackStatus check_wheel_feedback_diff(const VelAxisFeedback& wheel) {
    if (!wheel.has_meas_) { return DiffWheelFeedbackStatus::missing_measurement; }
    if (!std::isfinite(wheel.velocity_)) { return DiffWheelFeedbackStatus::non_finite; }
    return DiffWheelFeedbackStatus::finite_measurement;
}

inline DiffFeedbackReport check_feedback_diff(const FixedWheelFeedback<2>& feedback) {
    return {
        check_wheel_feedback_diff(feedback.wheel_[0]),
        check_wheel_feedback_diff(feedback.wheel_[1])
    };
}


}
#pragma once

#include <cmath>

#include <contracts/feedback/axis_feedback.hpp>
#include <contracts/report/vel_axis_feedback_status.hpp>

namespace lunokhod::check {

inline VelAxisFeedbackStatus check_vel_axis_feedback(
    const VelAxisFeedback& feedback) {
    if (!feedback.has_meas_) {
        return VelAxisFeedbackStatus::missing_measurement;
    }
    if (!std::isfinite(feedback.velocity_)) {
        return VelAxisFeedbackStatus::non_finite;
    }
    return VelAxisFeedbackStatus::finite_measurement;
}

} // namespace lunokhod::check

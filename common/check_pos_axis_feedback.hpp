#pragma once

#include <cmath>
#include <common/axis_feedback.hpp>
#include <common/pos_axis_feedback_status.hpp>

namespace lunokhod::check {

inline PosAxisFeedbackStatus check_pos_axis_feedback(const PosAxisFeedback& feedback) {
    if (!feedback.has_meas_) { return PosAxisFeedbackStatus::missing_measurement; }
    if (!std::isfinite(feedback.position_)) { return PosAxisFeedbackStatus::non_finite; }
    return PosAxisFeedbackStatus::finite_measurement;
}

} // namespace lunokhod::check

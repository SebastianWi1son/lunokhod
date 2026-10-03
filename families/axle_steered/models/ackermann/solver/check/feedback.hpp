#pragma once

#include <common/check_pos_axis_feedback.hpp>
#include <common/check_vel_axis_feedback.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/feedback.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/feedback.hpp>

namespace lunokhod::axle_steered::ackermann::check {

// Classify every axis, including axes after a missing or non-finite measurement.
inline FeedbackReport check_feedback(const AckermannFeedback& feedback) {
    return {
        lunokhod::check::check_pos_axis_feedback(feedback.steer_fl_),
        lunokhod::check::check_pos_axis_feedback(feedback.steer_fr_),
        lunokhod::check::check_vel_axis_feedback(feedback.drive_rl_),
        lunokhod::check::check_vel_axis_feedback(feedback.drive_rr_),
    };
}

} // namespace lunokhod::axle_steered::ackermann::check

#pragma once

#include <common/pos_axis_feedback_status.hpp>
#include <common/vel_axis_feedback_status.hpp>

namespace lunokhod::axle_steered::ackermann {

struct FeedbackReport {
    PosAxisFeedbackStatus steer_fl_ = PosAxisFeedbackStatus::not_checked;
    PosAxisFeedbackStatus steer_fr_ = PosAxisFeedbackStatus::not_checked;
    VelAxisFeedbackStatus drive_rl_ = VelAxisFeedbackStatus::not_checked;
    VelAxisFeedbackStatus drive_rr_ = VelAxisFeedbackStatus::not_checked;

    bool complete() const {
        return steer_fl_ == PosAxisFeedbackStatus::finite_measurement
            && steer_fr_ == PosAxisFeedbackStatus::finite_measurement
            && drive_rl_ == VelAxisFeedbackStatus::finite_measurement
            && drive_rr_ == VelAxisFeedbackStatus::finite_measurement;
    }
};

} // namespace lunokhod::axle_steered::ackermann

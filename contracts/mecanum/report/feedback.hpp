#pragma once

namespace lunokhod::mecanum {


enum class WheelFeedbackStatus {
    not_checked,
    missing_measurement,
    non_finite,
    finite_measurement,
};

struct FeedbackReport {
    // Same wheel order as FixedWheelFeedback<4>.
    WheelFeedbackStatus front_left_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus front_right_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus rear_left_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus rear_right_ = WheelFeedbackStatus::not_checked;
};


}

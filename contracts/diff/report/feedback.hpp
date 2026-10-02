#pragma once

namespace lunokhod::diff {


enum class WheelFeedbackStatus {
    not_checked,
    missing_measurement,
    non_finite,
    finite_measurement,
};

struct FeedbackReport {
    WheelFeedbackStatus left_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus right_ = WheelFeedbackStatus::not_checked;
};


}

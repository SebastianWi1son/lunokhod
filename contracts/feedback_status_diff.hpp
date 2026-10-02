#pragma once

namespace lunokhod {


enum class DiffWheelFeedbackStatus {
    not_checked,
    missing_measurement,
    non_finite,
    finite_measurement,
};

struct DiffFeedbackReport {
    DiffWheelFeedbackStatus left_ = DiffWheelFeedbackStatus::not_checked;
    DiffWheelFeedbackStatus right_ = DiffWheelFeedbackStatus::not_checked;
};


}
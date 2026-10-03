#pragma once

namespace lunokhod {

// Numerical classification, not a sensor reliability judgment.
enum class PosAxisFeedbackStatus {
    not_checked,
    missing_measurement,
    non_finite,
    finite_measurement,
};

} // namespace lunokhod

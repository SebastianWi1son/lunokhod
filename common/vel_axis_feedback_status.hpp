#pragma once

namespace lunokhod {

// Numerical classification, not a sensor reliability judgment.
enum class VelAxisFeedbackStatus {
    not_checked,
    missing_measurement,
    non_finite,
    finite_measurement,
};

} // namespace lunokhod

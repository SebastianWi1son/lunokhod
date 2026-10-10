#pragma once

#include <optional>

namespace lunokhod::actuator::observation {

struct StandstillConfig {
    // Same speed units as the supplied measurements.
    float speed_tolerance_ = 0.0f;
    float minimum_duration_ = 0.0f;
};

enum class StandstillStatus {
    not_observed,
    configuration_rejected,
    dt_rejected,
    measurement_unavailable,
    measurement_non_finite,
    duration_unrepresentable,
    observed,
};

struct StandstillReport {
    StandstillStatus status_ = StandstillStatus::not_observed;
    // Raw input, including rejected values; not a freshness guarantee.
    std::optional<float> measured_speed_;
    bool speed_condition_met_ = false;
    // Credited time between consecutive in-band samples, capped at the requirement.
    float credited_duration_ = 0.0f;
    bool duration_condition_met_ = false;
};

}  // namespace lunokhod::actuator::observation

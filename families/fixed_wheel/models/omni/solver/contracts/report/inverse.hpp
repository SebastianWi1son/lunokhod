#pragma once

#include <cstddef>
#include <optional>

namespace lunokhod::fixed_wheel::omni {

enum class RequestStatus { compatible, non_finite };

enum class InverseNumericsStatus {
    valid,
    wheel_angle_resolution_lost,
    linear_coefficient_non_finite,
    linear_coefficient_underflow,
    angular_coefficient_non_finite,
    angular_coefficient_non_positive,
};

enum class InverseOutputStatus {
    valid,
    unexpected_wheel_count,
    wheel_non_finite,
};

struct InverseOutputReport {
    InverseOutputStatus status_ = InverseOutputStatus::valid;
    // First non-finite active wheel, present only for wheel_non_finite.
    std::optional<std::size_t> wheel_index_;
};

} // namespace lunokhod::fixed_wheel::omni

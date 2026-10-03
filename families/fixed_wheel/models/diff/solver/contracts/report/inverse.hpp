#pragma once

#include <optional>
#include <common/types.hpp>

namespace lunokhod::fixed_wheel::diff {

// input valid
enum class RequestStatus {
    compatible,
    non_finite,
    lateral_motion,
};

enum class InverseNumericsStatus {
    valid,
    diameter_non_finite,
    linear_coefficient_non_finite,
    linear_coefficient_non_positive,
    angular_coefficient_non_finite,
    angular_coefficient_non_positive,
};

enum class InverseOutputStatus {
    valid,
    unexpected_wheel_count,
    left_non_finite,
    right_non_finite,
    both_non_finite,
};

} // namespace lunokhod::fixed_wheel::diff

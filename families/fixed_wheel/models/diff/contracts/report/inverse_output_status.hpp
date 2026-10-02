#pragma once

namespace lunokhod::fixed_wheel::diff {

enum class InverseOutputStatus {
    valid,
    unexpected_wheel_count,
    left_non_finite,
    right_non_finite,
    both_non_finite,
};

} // namespace lunokhod::fixed_wheel::diff

#pragma once

#include <array>
#include <cmath>
#include <cstddef>

#include "report/positive_lengths_status.hpp"

namespace lunokhod::kinematics::check {

template<std::size_t N>
inline PositiveLengthsStatus check_positive_lengths(
    const std::array<float, N>& lengths) {
    static_assert(N > 0, "At least one length is required");

    // Preserve non-finite priority across the entire group.
    for (float length : lengths) {
        if (!std::isfinite(length)) {
            return PositiveLengthsStatus::non_finite;
        }
    }
    for (float length : lengths) {
        if (length <= 0.0f) {
            return PositiveLengthsStatus::non_positive;
        }
    }
    return PositiveLengthsStatus::valid;
}

} // namespace lunokhod::kinematics::check

#pragma once

#include <cmath>

#include "result_inverse_diff.hpp"

namespace lunokhod::detail {


inline DiffInverseOutputStatus check_inverse_output_diff(const WheelSpeeds& ws) {
    if (ws.count_ != 2) { return DiffInverseOutputStatus::unexpected_wheel_count; }
    const bool left_finite = std::isfinite(ws.values_[0]);
    const bool right_finite = std::isfinite(ws.values_[1]);

    if (!left_finite && !right_finite) { return DiffInverseOutputStatus::both_non_finite; }
    if (!left_finite) { return DiffInverseOutputStatus::left_non_finite; }
    if (!right_finite) { return DiffInverseOutputStatus::right_non_finite; }
    return DiffInverseOutputStatus::valid;
}


}
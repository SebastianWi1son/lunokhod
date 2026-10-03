#pragma once

#include <cmath>

#include <common/types.hpp>
#include <families/fixed_wheel/models/diff/solver/contracts/report/inverse_output_status.hpp>

namespace lunokhod::fixed_wheel::diff::check {


inline InverseOutputStatus check_inverse_output(const WheelSpeeds& ws) {
    if (ws.count_ != 2) { return InverseOutputStatus::unexpected_wheel_count; }
    const bool left_finite = std::isfinite(ws.values_[0]);
    const bool right_finite = std::isfinite(ws.values_[1]);

    if (!left_finite && !right_finite) { return InverseOutputStatus::both_non_finite; }
    if (!left_finite) { return InverseOutputStatus::left_non_finite; }
    if (!right_finite) { return InverseOutputStatus::right_non_finite; }
    return InverseOutputStatus::valid;
}


}

#pragma once

#include <cmath>

#include "contracts.hpp"
#include "mecanum/report/forward_output_status.hpp"

namespace lunokhod::mecanum::check {

// Reports the first failure in vx, vy, wz order.
inline ForwardOutputStatus check_forward_output(const Twist& twist) {
    if (!std::isfinite(twist.vx_)) {
        return ForwardOutputStatus::vx_non_finite;
    }
    if (!std::isfinite(twist.vy_)) {
        return ForwardOutputStatus::vy_non_finite;
    }
    if (!std::isfinite(twist.wz_)) {
        return ForwardOutputStatus::wz_non_finite;
    }

    return ForwardOutputStatus::valid;
}

} // namespace lunokhod::mecanum::check

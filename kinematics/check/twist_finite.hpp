#pragma once

#include <cmath>

#include "contracts.hpp"
#include "report/twist_finite_status.hpp"

namespace lunokhod::kinematics::check {

// Reports the first non-finite component in vx, vy, wz order.
inline TwistFiniteStatus check_twist_finite(const Twist& twist) {
    if (!std::isfinite(twist.vx_)) {
        return TwistFiniteStatus::vx_non_finite;
    }
    if (!std::isfinite(twist.vy_)) {
        return TwistFiniteStatus::vy_non_finite;
    }
    if (!std::isfinite(twist.wz_)) {
        return TwistFiniteStatus::wz_non_finite;
    }
    return TwistFiniteStatus::valid;
}

} // namespace lunokhod::kinematics::check

#pragma once

#include <common/twist_request.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/report/inverse.hpp>
#include <common/check_twist_finite.hpp>
#include <cmath>
#include <common/types.hpp>

namespace lunokhod::fixed_wheel::mecanum::check {

inline RequestStatus check_request(const TwistRequest& request) {
    const Twist& t = request.twist_;
    if (lunokhod::check::check_twist_finite(t) != TwistFiniteStatus::valid) {
        return RequestStatus::non_finite;
    }
    return RequestStatus::compatible;
}

inline InverseOutputStatus check_inverse_output(const WheelSpeeds& wheel_speeds) {
   if (wheel_speeds.count_ != 4) { return InverseOutputStatus::unexpected_wheel_count; }
   if (!std::isfinite(wheel_speeds.values_[0])) { return InverseOutputStatus::front_left_non_finite; }
   if (!std::isfinite(wheel_speeds.values_[1])) { return InverseOutputStatus::front_right_non_finite; }
   if (!std::isfinite(wheel_speeds.values_[2])) { return InverseOutputStatus::rear_left_non_finite; }
   if (!std::isfinite(wheel_speeds.values_[3])) { return InverseOutputStatus::rear_right_non_finite; }
   return InverseOutputStatus::valid;
}

} // namespace lunokhod::fixed_wheel::mecanum::check

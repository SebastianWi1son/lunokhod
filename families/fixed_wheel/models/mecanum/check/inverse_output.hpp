#pragma once

#include <cmath>

#include <contracts/contracts.hpp>
#include <families/fixed_wheel/models/mecanum/contracts/report/inverse_output_status.hpp>

namespace lunokhod::fixed_wheel::mecanum::check {


inline InverseOutputStatus check_inverse_output(const WheelSpeeds& wheel_speeds) {
   if (wheel_speeds.count_ != 4) { return InverseOutputStatus::unexpected_wheel_count; }
   if (!std::isfinite(wheel_speeds.values_[0])) { return InverseOutputStatus::front_left_non_finite; }
   if (!std::isfinite(wheel_speeds.values_[1])) { return InverseOutputStatus::front_right_non_finite; }
   if (!std::isfinite(wheel_speeds.values_[2])) { return InverseOutputStatus::rear_left_non_finite; }
   if (!std::isfinite(wheel_speeds.values_[3])) { return InverseOutputStatus::rear_right_non_finite; }
   return InverseOutputStatus::valid;
}


}

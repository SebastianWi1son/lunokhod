#pragma once

#include "mecanum/report/forward_output_status.hpp"
#include "check/twist_finite.hpp"

namespace lunokhod::mecanum::check {

inline ForwardOutputStatus check_forward_output(const Twist& twist) {
    return kinematics::check::check_twist_finite(twist);
}

} // namespace lunokhod::mecanum::check

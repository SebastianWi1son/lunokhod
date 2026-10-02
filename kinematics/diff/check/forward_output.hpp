#pragma once

#include "diff/report/forward_output_status.hpp"
#include "check/twist_finite.hpp"

namespace lunokhod::diff::check {

inline ForwardOutputStatus check_forward_output(const Twist& twist) {
    return kinematics::check::check_twist_finite(twist);
}

} // namespace lunokhod::diff::check

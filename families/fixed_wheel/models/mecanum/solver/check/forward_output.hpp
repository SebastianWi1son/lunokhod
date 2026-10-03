#pragma once

#include <families/fixed_wheel/models/mecanum/solver/contracts/report/forward_output_status.hpp>
#include <common/check_twist_finite.hpp>

namespace lunokhod::fixed_wheel::mecanum::check {

inline ForwardOutputStatus check_forward_output(const Twist& twist) {
    return lunokhod::check::check_twist_finite(twist);
}

} // namespace lunokhod::fixed_wheel::mecanum::check

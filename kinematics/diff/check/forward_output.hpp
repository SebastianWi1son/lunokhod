#pragma once

#include <cmath>

#include "contracts.hpp"
#include "diff/report/forward_output_status.hpp"

namespace lunokhod::diff::check {


inline ForwardOutputStatus check_forward_output(const Twist& twist) {
    if (!std::isfinite(twist.vx_)) { return ForwardOutputStatus::vx_non_finite; }
    if (!std::isfinite(twist.vy_)) { return ForwardOutputStatus::vy_non_finite; }
    if (!std::isfinite(twist.wz_)) { return ForwardOutputStatus::wz_non_finite; }
    return ForwardOutputStatus::valid;
}







}

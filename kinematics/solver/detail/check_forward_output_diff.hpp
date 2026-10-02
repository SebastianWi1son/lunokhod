#pragma once

#include <cmath>

#include "result_forward_diff.hpp"

namespace lunokhod {


inline DiffForwardOutputStatus check_forward_output_diff(const Twist& twist) {
    if (!std::isfinite(twist.vx_)) { return DiffForwardOutputStatus::vx_non_finite; }
    if (!std::isfinite(twist.vy_)) { return DiffForwardOutputStatus::vy_non_finite; }
    if (!std::isfinite(twist.wz_)) { return DiffForwardOutputStatus::wz_non_finite; }
    return DiffForwardOutputStatus::valid;
}







}
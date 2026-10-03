#pragma once

#include <cmath>

#include <families/fixed_wheel/models/mecanum/kinematics/contracts/geometry.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/report/forward_numerics_status.hpp>

namespace lunokhod::fixed_wheel::mecanum::check {

inline ForwardNumericsStatus check_forward_numerics(const Geometry& g) {
    
    const float half_spacing_sum = g.half_wheelbase_ + g.half_track_width_;
    if (!std::isfinite(half_spacing_sum)) { return ForwardNumericsStatus::half_spacing_sum_non_finite; }

    const float angular_denominator = 4.0f * half_spacing_sum;
    if (!std::isfinite(angular_denominator)) { return ForwardNumericsStatus::angular_denominator_non_finite; }
    if (angular_denominator <= 0.0f) { return ForwardNumericsStatus::angular_denominator_non_positive; }

    return ForwardNumericsStatus::valid;
}



}

#pragma once

#include <cmath>

#include <families/fixed_wheel/models/mecanum/kinematics/contracts/geometry.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/report/inverse_numerics_status.hpp>

namespace lunokhod::fixed_wheel::mecanum::check {


inline InverseNumericsStatus check_inverse_numerics(const Geometry& g) {
    const float half_spacing_sum = g.half_wheelbase_ + g.half_track_width_;
    if (!std::isfinite(half_spacing_sum)) { return InverseNumericsStatus::half_spacing_sum_non_finite; }

    const float linear_coefficient = 1.0f / g.wheel_radius_;
    if (!std::isfinite(linear_coefficient)) { return InverseNumericsStatus::linear_coefficient_non_finite; }
    if (linear_coefficient <= 0.0f) { return InverseNumericsStatus::linear_coefficient_non_positive; }

    const float angular_coefficient = half_spacing_sum / g.wheel_radius_;
    if (!std::isfinite(angular_coefficient)) { return InverseNumericsStatus::angular_coefficient_non_finite; }
    if (angular_coefficient <= 0.0f) { return InverseNumericsStatus::angular_coefficient_non_positive; }

    return InverseNumericsStatus::valid;
}


}

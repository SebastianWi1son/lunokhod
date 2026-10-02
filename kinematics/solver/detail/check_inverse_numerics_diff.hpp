#pragma once

#include <cmath>

#include "geometry_diff.hpp"
#include "inverse_numerics_status_diff.hpp"

namespace lunokhod::detail {


inline DiffInverseNumericsStatus check_inverse_numerics_diff(const DiffGeometry& g) {
    // is diameter finite check
    const float diameter = 2.0f * g.wheel_radius_;
    if (!std::isfinite(diameter)) { return DiffInverseNumericsStatus::diameter_non_finite; }
    // is linear coefficient finite/positive check
    const float linear_coefficient = 1.0f / g.wheel_radius_;
    if (!std::isfinite(linear_coefficient)) { return DiffInverseNumericsStatus::linear_coefficient_non_finite; }
    if (linear_coefficient <= 0.0f) { return DiffInverseNumericsStatus::linear_coefficient_non_positive; }
    // is angular coefficient finite/positive check
    const float angular_coefficient = g.track_width_ / diameter;
    if (!std::isfinite(angular_coefficient)) { return DiffInverseNumericsStatus::angular_coefficient_non_finite; }
    if (angular_coefficient <= 0.0f) { return DiffInverseNumericsStatus::angular_coefficient_non_positive; }

    return DiffInverseNumericsStatus::valid;
}


}
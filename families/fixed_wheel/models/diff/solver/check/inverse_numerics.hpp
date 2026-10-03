#pragma once

#include <cmath>

#include <families/fixed_wheel/models/diff/kinematics/contracts/geometry.hpp>
#include <families/fixed_wheel/models/diff/solver/contracts/report/inverse_numerics_status.hpp>

namespace lunokhod::fixed_wheel::diff::check {


inline InverseNumericsStatus check_inverse_numerics(const Geometry& g) {
    // is diameter finite check
    const float diameter = 2.0f * g.wheel_radius_;
    if (!std::isfinite(diameter)) { return InverseNumericsStatus::diameter_non_finite; }
    // is linear coefficient finite/positive check
    const float linear_coefficient = 1.0f / g.wheel_radius_;
    if (!std::isfinite(linear_coefficient)) { return InverseNumericsStatus::linear_coefficient_non_finite; }
    if (linear_coefficient <= 0.0f) { return InverseNumericsStatus::linear_coefficient_non_positive; }
    // is angular coefficient finite/positive check
    const float angular_coefficient = g.track_width_ / diameter;
    if (!std::isfinite(angular_coefficient)) { return InverseNumericsStatus::angular_coefficient_non_finite; }
    if (angular_coefficient <= 0.0f) { return InverseNumericsStatus::angular_coefficient_non_positive; }

    return InverseNumericsStatus::valid;
}


}

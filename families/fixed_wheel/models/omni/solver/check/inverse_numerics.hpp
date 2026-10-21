#pragma once

#include <families/fixed_wheel/models/omni/solver/check/angle_numerics.hpp>
#include <families/fixed_wheel/models/omni/solver/contracts/report/inverse.hpp>

namespace lunokhod::fixed_wheel::omni::check {

template<std::size_t N>
inline InverseNumericsStatus check_inverse_numerics(const Geometry& geometry) {
    if (!wheel_angles_resolved<N>(geometry)) {
        return InverseNumericsStatus::wheel_angle_resolution_lost;
    }
    for (std::size_t wheel = 0; wheel < N; ++wheel) {
        const float angle = (wheel * kinematics::k2PI) / N + geometry.angle_offset_;
        const float x = -sinf(angle);
        const float y = cosf(angle);
        if (!std::isfinite(x / geometry.wheel_radius_) || !std::isfinite(y / geometry.wheel_radius_)) {
            return InverseNumericsStatus::linear_coefficient_non_finite;
        }
        if ((x != 0.0f && x / geometry.wheel_radius_ == 0.0f)
            || (y != 0.0f && y / geometry.wheel_radius_ == 0.0f)) {
            return InverseNumericsStatus::linear_coefficient_underflow;
        }
    }
    const float angular = geometry.center_radius_ / geometry.wheel_radius_;
    if (!std::isfinite(angular)) { return InverseNumericsStatus::angular_coefficient_non_finite; }
    if (angular <= 0.0f) { return InverseNumericsStatus::angular_coefficient_non_positive; }
    return InverseNumericsStatus::valid;
}

} // namespace lunokhod::fixed_wheel::omni::check

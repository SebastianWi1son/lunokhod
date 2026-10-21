#pragma once

#include <cmath>
#include <common/check_positive_lengths.hpp>
#include <families/fixed_wheel/models/omni/kinematics/contracts/geometry.hpp>
#include <families/fixed_wheel/models/omni/solver/contracts/report/configuration.hpp>

namespace lunokhod::fixed_wheel::omni::check {

inline GeometryStatus check_geometry(const Geometry& geometry) {
    const auto lengths = lunokhod::check::check_positive_lengths(
        std::array<float, 2>{geometry.center_radius_, geometry.wheel_radius_});
    if (!std::isfinite(geometry.angle_offset_) || lengths == PositiveLengthsStatus::non_finite) {
        return GeometryStatus::non_finite;
    }
    return lengths == PositiveLengthsStatus::valid
        ? GeometryStatus::valid : GeometryStatus::non_positive;
}

} // namespace lunokhod::fixed_wheel::omni::check

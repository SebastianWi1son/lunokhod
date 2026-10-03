#pragma once

#include <families/fixed_wheel/models/mecanum/kinematics/contracts/geometry.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/report/geometry_status.hpp>
#include <common/check_positive_lengths.hpp>

namespace lunokhod::fixed_wheel::mecanum::check {

inline GeometryStatus check_geometry(const Geometry& geometry) {
    return lunokhod::check::check_positive_lengths(
        std::array<float, 3>{geometry.half_wheelbase_,
                            geometry.half_track_width_,
                            geometry.wheel_radius_});
}

} // namespace lunokhod::fixed_wheel::mecanum::check

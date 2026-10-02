#pragma once

#include "mecanum/geometry.hpp"
#include "mecanum/report/geometry_status.hpp"
#include "check/positive_lengths.hpp"

namespace lunokhod::mecanum::check {

inline GeometryStatus check_geometry(const Geometry& geometry) {
    return kinematics::check::check_positive_lengths(
        std::array<float, 3>{geometry.half_wheelbase_,
                            geometry.half_track_width_,
                            geometry.wheel_radius_});
}

} // namespace lunokhod::mecanum::check

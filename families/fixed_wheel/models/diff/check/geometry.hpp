#pragma once

#include <families/fixed_wheel/models/diff/contracts/geometry.hpp>
#include <families/fixed_wheel/models/diff/contracts/report/geometry_status.hpp>
#include <common/check_positive_lengths.hpp>

namespace lunokhod::fixed_wheel::diff::check {

inline GeometryStatus check_geometry(const Geometry& geometry) {
    return lunokhod::check::check_positive_lengths(
        std::array<float, 2>{geometry.track_width_, geometry.wheel_radius_});
}

} // namespace lunokhod::fixed_wheel::diff::check

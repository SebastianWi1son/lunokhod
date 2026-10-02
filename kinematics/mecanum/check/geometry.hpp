#pragma once

#include <cmath>

#include "mecanum/geometry.hpp"
#include "mecanum/report/geometry_status.hpp"

namespace lunokhod::mecanum::check {


inline GeometryStatus check_geometry(const Geometry& g) {
    // is finite check
    if (!std::isfinite(g.half_wheelbase_)
        || !std::isfinite(g.half_track_width_)
        || !std::isfinite(g.wheel_radius_)) {
        return GeometryStatus::non_finite;
    }
    // is positive check
    if (g.half_wheelbase_ <= 0.0f
        || g.half_track_width_ <= 0.0f
        || g.wheel_radius_ <= 0.0f) {
        return GeometryStatus::non_positive;
    }

    return GeometryStatus::valid;
}


}

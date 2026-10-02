#pragma once

#include <cmath>

#include "geometry_diff.hpp"
#include "check_geometry_diff.hpp"

namespace lunokhod::detail {


inline DiffGeometryStatus check_geometry_diff(const DiffGeometry& g) {
    // is finite check
    if (!std::isfinite(g.track_width_)
        || !std::isfinite(g.wheel_radius_)) {
        return DiffGeometryStatus::non_finite;
    }
    // positive check
    if (g.track_width_ <= 0.0f
        || g.wheel_radius_ <= 0.0f) {
        return DiffGeometryStatus::non_positive;
    }
    return DiffGeometryStatus::valid;
}


}

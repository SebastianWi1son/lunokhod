#pragma once

#include <cmath>

#include "diff/geometry.hpp"
#include "diff/report/geometry_status.hpp"
#include "diff/check/geometry.hpp"

namespace lunokhod::diff::check {


inline GeometryStatus check_geometry(const Geometry& g) {
    // is finite check
    if (!std::isfinite(g.track_width_)
        || !std::isfinite(g.wheel_radius_)) {
        return GeometryStatus::non_finite;
    }
    // positive check
    if (g.track_width_ <= 0.0f
        || g.wheel_radius_ <= 0.0f) {
        return GeometryStatus::non_positive;
    }
    return GeometryStatus::valid;
}


}

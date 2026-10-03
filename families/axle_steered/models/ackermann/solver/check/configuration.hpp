#pragma once

#include <array>
#include <common/check_positive_lengths.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/geometry.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/configuration.hpp>
#include <cmath>
#include <families/axle_steered/models/ackermann/solver/contracts/consistency_tolerance.hpp>

namespace lunokhod::axle_steered::ackermann::check {

inline GeometryStatus check_geometry(const Geometry& g) {
    return lunokhod::check::check_positive_lengths(std::array<float, 4>{
        g.wheelbase_,
        g.front_track_width_,
        g.rear_track_width_,
        g.wheel_radius_,
    });
}

inline ToleranceStatus check_tolerance(const ConsistencyTolerance& tolerance) {
    const std::array<float, 4> values{tolerance.curvature_absolute_, tolerance.curvature_relative_,
        tolerance.lateral_velocity_absolute_, tolerance.lateral_velocity_relative_};
    for (float value : values) {
        if (!std::isfinite(value)) { return ToleranceStatus::non_finite; }
    }
    for (float value : values) {
        if (value < 0) { return ToleranceStatus::negative; }
    }
    return ToleranceStatus::valid;
}

} // namespace lunokhod::axle_steered::ackermann::check

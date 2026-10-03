#pragma once

#include <array>
#include <cmath>
#include <families/axle_steered/models/ackermann/solver/contracts/consistency_tolerance.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/tolerance_status.hpp>

namespace lunokhod::axle_steered::ackermann::check {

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

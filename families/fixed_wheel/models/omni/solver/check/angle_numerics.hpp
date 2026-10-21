#pragma once

#include <cmath>
#include <cstddef>
#include <families/fixed_wheel/shared/jacobian.hpp>
#include <families/fixed_wheel/models/omni/kinematics/contracts/geometry.hpp>

namespace lunokhod::fixed_wheel::omni::check {

// Match the existing float angle expression; do not wrap or repair the offset.
template<std::size_t N>
inline bool wheel_angles_resolved(const Geometry& geometry) {
    static_assert(N >= 3 && N <= 6, "Omni wheel count must be in [3, 6]");
    float previous = geometry.angle_offset_;
    for (std::size_t wheel = 1; wheel < N; ++wheel) {
        const float angle = (wheel * kinematics::k2PI) / N + geometry.angle_offset_;
        if (!std::isfinite(angle) || angle <= previous) { return false; }
        previous = angle;
    }
    return true;
}

} // namespace lunokhod::fixed_wheel::omni::check

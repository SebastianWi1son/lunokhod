#pragma once

namespace lunokhod::fixed_wheel::omni {

// Equally spaced wheels on a circle; lengths in m, angle in rad.
struct Geometry {
    float center_radius_;
    float angle_offset_;
    float wheel_radius_;
};

} // namespace lunokhod::fixed_wheel::omni

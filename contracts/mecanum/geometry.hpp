#pragma once

namespace lunokhod::mecanum {


// Four equal-radius wheels arranged symmetrically in a rectangle.
// Body reference point: the center of the wheel rectangle.
// Body frame: +x forward, +y left, +wz counterclockwise.
//
// Wheel order: front-left, front-right, rear-left, rear-right.
// Positive wheel speed drives that wheel forward.
//
// Roller axes projected onto the ground plane:
// front-left and rear-right: parallel to (1, 1).
// front-right and rear-left: parallel to (1, -1).
struct Geometry {
    float half_wheelbase_;    // Half the front-to-rear wheel spacing, in meters.
    float half_track_width_;  // Half the left-to-right wheel spacing, in meters.
    float wheel_radius_;      // Common wheel radius, in meters.
};

enum class GeometryStatus {
    valid,
    non_finite,
    non_positive,
};


}
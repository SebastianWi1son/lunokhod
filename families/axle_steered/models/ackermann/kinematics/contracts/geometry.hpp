#pragma once

namespace lunokhod::axle_steered::ackermann {


// Ideal planar, no-slip model:
// independently steered front wheels and independently driven rear wheels.
// Rear wheels have equal radii; each axle is symmetric about the body x-axis.
// Steering axes have no ground-plane offset from the wheel contact points.
//
// Body reference point: the rear-axle midpoint.
// Body frame: +x forward, +y left, +yaw counterclockwise.
// Steering angle: zero points forward; positive turns toward +y.
// Positive rear wheel angular velocity drives that wheel forward.
//
// All dimensions are in meters and must be finite and strictly positive.
// This structure stores configuration only; validation is performed separately.
struct Geometry {
    float wheelbase_;          // Longitudinal distance between the axles.
    float front_track_width_;  // Full left-to-right spacing of the front wheels.
    float rear_track_width_;   // Full left-to-right spacing of the rear wheels.
    float wheel_radius_;       // Common rear drive wheel radius.
};


}

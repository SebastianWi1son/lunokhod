#pragma once

namespace lunokhod::axle_steered::ackermann {


// Raw inverse-kinematics output, before validation and actuator constraints.
// Steering: zero points forward; positive turns toward body +y.
// Positive rear wheel angular velocity drives that wheel forward.
struct InverseOutput {
    float steer_fl_;  // Front-left steering angle, rad.
    float steer_fr_;  // Front-right steering angle, rad.
    float drive_rl_;  // Rear-left wheel angular velocity, rad/s.
    float drive_rr_;  // Rear-right wheel angular velocity, rad/s.
};


} // namespace lunokhod::axle_steered::ackermann

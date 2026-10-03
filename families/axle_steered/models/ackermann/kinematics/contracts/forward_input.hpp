#pragma once

namespace lunokhod::axle_steered::ackermann {

// Wheel measurements unpacked from feedback; presence is checked separately.
// These are observations, not inverse targets or servo commands.
struct ForwardInput {
    float steer_fl_;  // rad
    float steer_fr_;  // rad
    float drive_rl_;  // rad/s
    float drive_rr_;  // rad/s
};

} // namespace lunokhod::axle_steered::ackermann

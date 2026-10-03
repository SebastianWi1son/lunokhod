#pragma once

namespace lunokhod::axle_steered::ackermann {

enum class ForwardNumericsStatus {
    valid,
    drive_rl_velocity_non_finite,
    drive_rr_velocity_non_finite,
    drive_rl_velocity_underflow,
    drive_rr_velocity_underflow,
    velocity_sum_non_finite,
    speed_underflow,
    velocity_difference_non_finite,
    yaw_rate_underflow,
};

} // namespace lunokhod::axle_steered::ackermann

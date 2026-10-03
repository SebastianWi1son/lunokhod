#pragma once

namespace lunokhod::axle_steered::ackermann {

// Describes numerical finiteness only, not mechanical reachability.
enum class InverseOutputStatus {
    finite,
    steer_fl_non_finite,
    steer_fr_non_finite,
    drive_rl_non_finite,
    drive_rr_non_finite,
};

} // namespace lunokhod::axle_steered::ackermann

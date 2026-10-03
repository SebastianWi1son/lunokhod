#pragma once

namespace lunokhod::axle_steered::ackermann {

enum class ForwardOutputStatus {
    finite,
    vx_non_finite,
    vy_non_finite,
    wz_non_finite,
    steer_fl_non_finite,
    steer_fr_non_finite,
};

} // namespace lunokhod::axle_steered::ackermann

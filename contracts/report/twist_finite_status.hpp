#pragma once

namespace lunokhod {

// "valid" means finite components only, not model compatibility.
enum class TwistFiniteStatus {
    valid,
    vx_non_finite,
    vy_non_finite,
    wz_non_finite,
};

} // namespace lunokhod

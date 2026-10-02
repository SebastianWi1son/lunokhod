#pragma once

namespace lunokhod::diff {

enum class ForwardOutputStatus {
    valid,
    vx_non_finite,
    vy_non_finite,
    wz_non_finite,
};

} // namespace lunokhod::diff

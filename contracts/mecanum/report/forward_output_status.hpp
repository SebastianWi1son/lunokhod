#pragma once

namespace lunokhod::mecanum {


enum class ForwardOutputStatus {
    valid,
    vx_non_finite,
    vy_non_finite,
    wz_non_finite,
};


}

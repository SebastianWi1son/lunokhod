#pragma once

namespace lunokhod::mecanum {


enum class InverseOutputStatus {
    valid,
    unexpected_wheel_count,
    front_left_non_finite,
    front_right_non_finite,
    rear_left_non_finite,
    rear_right_non_finite,
};


}
